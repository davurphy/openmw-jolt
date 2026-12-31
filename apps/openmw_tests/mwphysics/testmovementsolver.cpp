#include "apps/openmw/mwbase/environment.hpp"
#include "apps/openmw/mwclass/static.hpp"
#include "apps/openmw/mwmechanics/creaturestats.hpp"
#include "apps/openmw/mwphysics/actor.hpp"
#include "apps/openmw/mwphysics/constants.hpp"
#include "apps/openmw/mwphysics/dynamicobject.hpp"
#include "apps/openmw/mwphysics/joltlayers.hpp"
#include "apps/openmw/mwphysics/movementsolver.hpp"
#include "apps/openmw/mwphysics/object.hpp"
#include "apps/openmw/mwphysics/physicssystem.hpp"
#include "apps/openmw/mwworld/esmstore.hpp"
#include "apps/openmw/mwworld/livecellref.hpp"
#include "apps/openmw/mwworld/registeredclass.hpp"
#include "apps/openmw/mwworld/worldimp.hpp"

#include <components/esm3/loadprob.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/settings/values.hpp>
#include <components/testing/util.hpp>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// The movement solver on small scenes made of triangles, as the game's own collision meshes are. Every test moves one
// actor for a number of physics steps and looks at where it ends up.
//
// With OPENMW_SOLVER_TRACE set to a file name, every step of every test is added to that file with exact numbers. Two
// such files, from before and after a change that must not alter behaviour, have to be the same byte for byte.

namespace MWPhysics
{
    namespace
    {
        constexpr VFS::Path::NormalizedView sSquareMesh("solversquare.osgt");
        constexpr VFS::Path::NormalizedView sLongMesh("solverlong.osgt");
        constexpr VFS::Path::NormalizedView sWallMesh("solverwall.osgt");
        constexpr VFS::Path::NormalizedView sItemMesh("solveritem.osgt");

        constexpr float sStep = 1.f / 60.f;
        constexpr float sNoWater = -100000.f;

        // An actor with nothing but the statistics that physics asks for. It uses the record type of probes, which no
        // other test gives to a class of their own.
        class SolverActorClass final : public MWWorld::RegisteredClass<SolverActorClass>
        {
            friend MWWorld::RegisteredClass<SolverActorClass>;

            SolverActorClass()
                : MWWorld::RegisteredClass<SolverActorClass>(ESM::Probe::sRecordId)
            {
            }

        public:
            static inline MWMechanics::CreatureStats* sStats = nullptr;

            std::string_view getName(const MWWorld::ConstPtr& /*ptr*/) const override { return {}; }

            bool isActor() const override { return true; }

            MWMechanics::CreatureStats& getCreatureStats(const MWWorld::Ptr& /*ptr*/) const override { return *sStats; }
        };

        struct ShapeCase
        {
            const char* mName;
            DetourNavigator::CollisionShapeType mSetting;
            // The long actor is twice as deep as it is wide, so it gets a box that turns with it under every setting
            bool mLong;
            // Half of the actor's size along its direction of movement in these tests
            float mHalfDepth;
        };

        std::ostream& operator<<(std::ostream& stream, const ShapeCase& value)
        {
            return stream << value.mName;
        }

        struct Box
        {
            osg::Vec3f mHalfExtents;
            osg::Vec3f mCentre;
            osg::Quat mRotation;
        };

        // A box whose faces lie between two corners
        Box boxBetween(const osg::Vec3f& low, const osg::Vec3f& high)
        {
            return Box{ (high - low) / 2.f, (high + low) / 2.f, osg::Quat() };
        }

        osg::Quat aboutX(float degrees)
        {
            return osg::Quat(osg::DegreesToRadians(degrees), osg::Vec3f(1, 0, 0));
        }

        osg::Quat aboutZ(float degrees)
        {
            return osg::Quat(osg::DegreesToRadians(degrees), osg::Vec3f(0, 0, 1));
        }

        void addTriangles(JPH::TriangleList& triangles, const Box& box)
        {
            osg::Vec3f corners[8];
            for (int i = 0; i < 8; ++i)
            {
                const osg::Vec3f local((i & 1) ? box.mHalfExtents.x() : -box.mHalfExtents.x(),
                    (i & 2) ? box.mHalfExtents.y() : -box.mHalfExtents.y(),
                    (i & 4) ? box.mHalfExtents.z() : -box.mHalfExtents.z());
                corners[i] = box.mRotation * local + box.mCentre;
            }
            static constexpr int sFaces[6][4] = {
                { 0, 2, 6, 4 },
                { 1, 3, 7, 5 },
                { 0, 1, 5, 4 },
                { 2, 3, 7, 6 },
                { 0, 1, 3, 2 },
                { 4, 5, 7, 6 },
            };
            for (const auto& face : sFaces)
            {
                for (int half = 0; half < 2; ++half)
                {
                    osg::Vec3f a = corners[face[0]];
                    osg::Vec3f b = corners[face[1 + half]];
                    osg::Vec3f c = corners[face[2 + half]];
                    // The front of a triangle is the side from which its corners run anticlockwise
                    if (((b - a) ^ (c - a)) * ((a + b + c) / 3.f - box.mCentre) < 0)
                        std::swap(b, c);
                    triangles.emplace_back(Misc::Convert::toJolt<JPH::Vec3>(a), Misc::Convert::toJolt<JPH::Vec3>(b),
                        Misc::Convert::toJolt<JPH::Vec3>(c));
                }
            }
        }

        struct Sample
        {
            osg::Vec3f mPosition;
            osg::Vec3f mInertia;
            bool mOnGround;
            bool mOnSlope;
            bool mWalkingOnWater;
            unsigned int mStuckFrames;
        };

        struct MovementSolverTest : testing::TestWithParam<ShapeCase>
        {
            MWBase::Environment mEnvironment;
            MWWorld::World mWorld{ nullptr, -1, {}, {} };
            MWWorld::ESMStore mStore;
            std::optional<MWMechanics::CreatureStats> mStats;
            ESM::Probe mBase;
            std::unique_ptr<MWWorld::LiveCellRef<ESM::Probe>> mRef;
            std::unique_ptr<MWWorld::LiveCellRef<ESM::Probe>> mOtherRef;
            // A collision-only triangle gives the actor a box of 32 by 32 by 128 units
            TestingOpenMW::VFSTestFile mSquareFile{ R"(#Ascii Scene
#Version 161
#Generator OpenMW 1.0
osg::Geode {
    UniqueID 1
    Name "Collision"
    NodeMask 0
    Drawables 1 { osg::Geometry {
        UniqueID 2
        PrimitiveSetList 1 { osg::DrawArrays { UniqueID 3 Mode TRIANGLES First 0 Count 3 } }
        VertexArray TRUE { osg::Vec3Array { UniqueID 4 Binding BIND_PER_VERTEX vector 3 { -16 -16 0 16 -16 0 0 16 128 } } }
    } }
}
)" };
            // And this one a box of 32 by 64 by 128 units
            TestingOpenMW::VFSTestFile mLongFile{ R"(#Ascii Scene
#Version 161
#Generator OpenMW 1.0
osg::Geode {
    UniqueID 1
    Name "Collision"
    NodeMask 0
    Drawables 1 { osg::Geometry {
        UniqueID 2
        PrimitiveSetList 1 { osg::DrawArrays { UniqueID 3 Mode TRIANGLES First 0 Count 3 } }
        VertexArray TRUE { osg::Vec3Array { UniqueID 4 Binding BIND_PER_VERTEX vector 3 { -16 -32 0 16 -32 0 0 32 128 } } }
    } }
}
)" };
            // A wall of one triangle, 600 units wide and high, that faces the way the actor comes from
            TestingOpenMW::VFSTestFile mWallFile{ R"(#Ascii Scene
#Version 161
#Generator OpenMW 1.0
osg::Geode {
    UniqueID 1
    Name "Collision"
    NodeMask 0
    Drawables 1 { osg::Geometry {
        UniqueID 2
        PrimitiveSetList 1 { osg::DrawArrays { UniqueID 3 Mode TRIANGLES First 0 Count 3 } }
        VertexArray TRUE { osg::Vec3Array { UniqueID 4 Binding BIND_PER_VERTEX vector 3 { -300 0 0 300 0 0 0 0 600 } } }
    } }
}
)" };
            // An item of 20 by 20 by 40 units
            TestingOpenMW::VFSTestFile mItemFile{ R"(#Ascii Scene
#Version 161
#Generator OpenMW 1.0
osg::Geode {
    UniqueID 1
    Name "Collision"
    NodeMask 0
    Drawables 1 { osg::Geometry {
        UniqueID 2
        PrimitiveSetList 1 { osg::DrawArrays { UniqueID 3 Mode TRIANGLES First 0 Count 3 } }
        VertexArray TRUE { osg::Vec3Array { UniqueID 4 Binding BIND_PER_VERTEX vector 3 { -10 -10 0 10 -10 0 0 10 40 } } }
    } }
}
)" };
            ESM::Static mObjectBase;
            std::unique_ptr<MWWorld::LiveCellRef<ESM::Static>> mObjectRef;
            std::unique_ptr<VFS::Manager> mVFS;
            std::unique_ptr<Resource::ResourceSystem> mResources;
            std::unique_ptr<PhysicsSystem> mPhysics;
            std::vector<JPH::BodyID> mBodies;
            std::vector<Sample> mTrace;
            WorldFrameData mCalm{ false, osg::Vec3f(0, 1, 0), 0.f };

            void SetUp() override
            {
                mEnvironment.setWorld(mWorld);
                mEnvironment.setESMStore(mStore);
                mStats.emplace();
                SolverActorClass::sStats = &*mStats;
                SolverActorClass::registerSelf();
                mBase.blank();
                ESM::CellRef cellRef;
                cellRef.blank();
                mRef = std::make_unique<MWWorld::LiveCellRef<ESM::Probe>>(cellRef, &mBase);
                mOtherRef = std::make_unique<MWWorld::LiveCellRef<ESM::Probe>>(cellRef, &mBase);
                MWClass::Static::registerSelf();
                mObjectBase.blank();
                mObjectRef = std::make_unique<MWWorld::LiveCellRef<ESM::Static>>(cellRef, &mObjectBase);
                mVFS = TestingOpenMW::createTestVFS({ { sSquareMesh, &mSquareFile }, { sLongMesh, &mLongFile },
                    { sWallMesh, &mWallFile }, { sItemMesh, &mItemFile } });
                mResources = std::make_unique<Resource::ResourceSystem>(mVFS.get(), 1.0, nullptr);
                mPhysics = std::make_unique<PhysicsSystem>(mResources.get(), nullptr, GetNodeTransformRelativeToBase{});
                Settings::game().mActorCollisionShapeType.set(GetParam().mSetting);
            }

            void TearDown() override
            {
                writeTrace();
                JPH::BodyInterface& bodies = mPhysics->getJoltSystem()->GetBodyInterface();
                for (const JPH::BodyID body : mBodies)
                {
                    bodies.RemoveBody(body);
                    bodies.DestroyBody(body);
                }
                Settings::game().mActorCollisionShapeType.set(DetourNavigator::CollisionShapeType::Aabb);
                mPhysics.reset();
                SolverActorClass::sStats = nullptr;
            }

            void writeTrace() const
            {
                const char* const path = std::getenv("OPENMW_SOLVER_TRACE");
                if (path == nullptr || mTrace.empty())
                    return;
                std::FILE* const file = std::fopen(path, "a");
                if (file == nullptr)
                    return;
                const testing::TestInfo* const info = testing::UnitTest::GetInstance()->current_test_info();
                std::fprintf(file, "%s.%s\n", info->test_suite_name(), info->name());
                for (const Sample& v : mTrace)
                    std::fprintf(file, "%a %a %a %a %a %a %d %d %d %u\n", v.mPosition.x(), v.mPosition.y(),
                        v.mPosition.z(), v.mInertia.x(), v.mInertia.y(), v.mInertia.z(), v.mOnGround, v.mOnSlope,
                        v.mWalkingOnWater, v.mStuckFrames);
                std::fclose(file);
            }

            float halfDepth() const { return GetParam().mHalfDepth; }

            // The static part of a scene, as one collision mesh
            void addScene(const std::vector<Box>& boxes)
            {
                JPH::TriangleList triangles;
                for (const Box& box : boxes)
                    addTriangles(triangles, box);
                const JPH::MeshShapeSettings shapeSettings(triangles);
                const JPH::ShapeSettings::ShapeResult shape = shapeSettings.Create();
                ASSERT_TRUE(shape.IsValid());
                const JPH::BodyCreationSettings settings(
                    shape.Get(), JPH::RVec3::sZero(), JPH::Quat::sIdentity(), JPH::EMotionType::Static, Layers::WORLD);
                const JPH::BodyID body = mPhysics->getJoltSystem()->GetBodyInterface().CreateAndAddBody(
                    settings, JPH::EActivation::DontActivate);
                ASSERT_FALSE(body.IsInvalid());
                mBodies.push_back(body);
            }

            // Level ground with its surface at height 0
            static Box ground() { return boxBetween(osg::Vec3f(-2000, -2000, -100), osg::Vec3f(2000, 2000, 0)); }

            Actor* addActor(MWWorld::LiveCellRef<ESM::Probe>& ref, const osg::Vec3f& place)
            {
                ESM::Position position{};
                for (int i = 0; i < 3; ++i)
                    position.pos[i] = place[i];
                ref.mData.setPosition(position);
                const MWWorld::Ptr ptr(&ref);
                mPhysics->addActor(ptr, GetParam().mLong ? sLongMesh : sSquareMesh);
                return mPhysics->getActor(ptr);
            }

            static ActorFrameParams onLand()
            {
                ActorFrameParams params;
                params.mWaterlevel = sNoWater;
                params.mSwimLevel = sNoWater;
                return params;
            }

            // Water whose surface is at the given height. An actor swims when its feet are below the swim level.
            static ActorFrameParams inWater(float surface, float swimLevel)
            {
                ActorFrameParams params;
                params.mWaterlevel = surface;
                params.mSwimLevel = swimLevel;
                return params;
            }

            // The actor under test, with its feet at the given place
            // The object or item of a scene, put at the given place. It is added to the physics by the test.
            MWWorld::Ptr object(const osg::Vec3f& place)
            {
                ESM::Position position{};
                for (int i = 0; i < 3; ++i)
                    position.pos[i] = place[i];
                mObjectRef->mData.setPosition(position);
                return MWWorld::Ptr(mObjectRef.get());
            }

            ActorFrameData start(const osg::Vec3f& place, ActorFrameParams params = onLand())
            {
                Actor* const actor = addActor(*mRef, place);
                if (actor == nullptr)
                    throw std::runtime_error("The test actor has no collision shape");
                if (actor->getCollisionShapeType() != expectedShape())
                    throw std::runtime_error("The test actor did not get the shape this test is for");
                params.mPhysicsBody = actor->getPhysicsBody();
                params.mCollisionMask |= actor->getCollisionMask();
                params.mStance = actor->getStance();
                ActorFrameData data(params);
                data.mPosition = place;
                return data;
            }

            DetourNavigator::CollisionShapeType expectedShape() const
            {
                return GetParam().mLong ? DetourNavigator::CollisionShapeType::RotatingBox : GetParam().mSetting;
            }

            // One physics step for the actor under test, in the order the game uses
            void step(ActorFrameData& data, const WorldFrameData& world)
            {
                stepWithoutContacts(data, world);
                MovementSolver::applyContacts(data, mPhysics->getJoltSystem());
            }

            // The same without acting on what the actor ran into
            void stepWithoutContacts(ActorFrameData& data, const WorldFrameData& world)
            {
                JPH::PhysicsSystem* const jolt = mPhysics->getJoltSystem();
                MovementSolver::unstuck(data, jolt);
                MovementSolver::move(data, sStep, jolt, world);
                ESM::Position position{};
                for (int i = 0; i < 3; ++i)
                    position.pos[i] = data.mPosition[i];
                mRef->mData.setPosition(position);
                Actor* const actor = mPhysics->getActor(MWWorld::Ptr(mRef.get()));
                actor->updatePosition();
                actor->updateCollisionObjectPosition();
                mTrace.push_back(Sample{ data.mPosition, data.mInertia, data.mIsOnGround, data.mIsOnSlope,
                    data.mWalkingOnWater, data.mStuckFrames });
            }

            void run(ActorFrameData& data, float seconds, const osg::Vec3f& movement)
            {
                data.mMovement = movement;
                const int steps = static_cast<int>(std::lround(seconds / sStep));
                for (int i = 0; i < steps; ++i)
                    step(data, mCalm);
            }

            // Lets the actor come to rest where it was put
            void settle(ActorFrameData& data) { run(data, 0.5f, osg::Vec3f()); }

            static osg::Vec3f forward(float speed) { return osg::Vec3f(0, speed, 0); }

            // How far the actor moved in the last step
            float lastStepLength() const
            {
                if (mTrace.size() < 2)
                    return 0;
                return (mTrace[mTrace.size() - 1].mPosition - mTrace[mTrace.size() - 2].mPosition).length();
            }
        };

        // An actor stands this far above the ground it rests on
        constexpr float sRestHeight = 2.5f;

        TEST_P(MovementSolverTest, actorDroppedAboveGroundLandsOnIt)
        {
            addScene({ ground() });
            ActorFrameData data = start(osg::Vec3f(0, 0, 300));
            run(data, 2, osg::Vec3f());

            EXPECT_TRUE(data.mIsOnGround);
            EXPECT_FALSE(data.mIsOnSlope);
            EXPECT_GE(data.mPosition.z(), 0);
            EXPECT_LE(data.mPosition.z(), sRestHeight);
            EXPECT_EQ(data.mInertia, osg::Vec3f());
        }

        TEST_P(MovementSolverTest, actorFallsFasterWithEveryStep)
        {
            addScene({ ground() });
            ActorFrameData data = start(osg::Vec3f(0, 0, 3000));
            run(data, 0.5f, osg::Vec3f());

            EXPECT_FALSE(data.mIsOnGround);
            EXPECT_NEAR(data.mInertia.z(), -0.5f * Constants::GravityUnits, 1.f);
            EXPECT_LT(mTrace[20].mPosition.z() - mTrace[21].mPosition.z(),
                mTrace[28].mPosition.z() - mTrace[29].mPosition.z());
        }

        TEST_P(MovementSolverTest, slowFallingActorFallsLessFar)
        {
            addScene({ ground() });
            ActorFrameParams params = onLand();
            params.mSlowFall = 0.5f;
            ActorFrameData data = start(osg::Vec3f(0, 0, 3000), params);
            run(data, 0.5f, osg::Vec3f());

            // Without slow fall the actor drops by about 120 units in this time
            EXPECT_GT(data.mPosition.z(), 2940);
            EXPECT_LT(data.mPosition.z(), 3000);
        }

        TEST_P(MovementSolverTest, actorWalksOnLevelGroundAtItsSpeed)
        {
            addScene({ ground() });
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            run(data, 1, forward(100));

            EXPECT_NEAR(data.mPosition.x(), 0, 0.01f);
            EXPECT_NEAR(data.mPosition.y(), 100, 1.f);
            EXPECT_LE(data.mPosition.z(), sRestHeight);
            EXPECT_TRUE(data.mIsOnGround);
        }

        TEST_P(MovementSolverTest, actorWalksWhereItFaces)
        {
            addScene({ ground() });
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            // A quarter turn to the right
            data.mRotation = osg::Vec2f(0, osg::PIf / 2);
            run(data, 1, forward(100));

            EXPECT_NEAR(data.mPosition.x(), 100, 1.f);
            EXPECT_NEAR(data.mPosition.y(), 0, 0.01f);
        }

        TEST_P(MovementSolverTest, actorWithoutCollisionGoesThroughAWall)
        {
            addScene({ ground(), boxBetween(osg::Vec3f(-500, 100, 0), osg::Vec3f(500, 120, 400)) });
            ActorFrameParams params = onLand();
            params.mSkipCollisionDetection = true;
            ActorFrameData data = start(osg::Vec3f(0, 0, 1), params);
            run(data, 2, forward(100));

            EXPECT_NEAR(data.mPosition.y(), 200, 1.f);
            EXPECT_NEAR(data.mPosition.z(), 1, 0.01f);
        }

        TEST_P(MovementSolverTest, actorStopsAtAWall)
        {
            addScene({ ground(), boxBetween(osg::Vec3f(-500, 100, 0), osg::Vec3f(500, 120, 400)) });
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            run(data, 2, forward(100));

            EXPECT_LE(data.mPosition.y(), 100 - halfDepth() + 0.05f);
            EXPECT_GE(data.mPosition.y(), 100 - halfDepth() - 1.f);
            EXPECT_NEAR(data.mPosition.x(), 0, 0.01f);
            EXPECT_TRUE(data.mIsOnGround);
            EXPECT_LT(lastStepLength(), 0.01f);
        }

        TEST_P(MovementSolverTest, actorSlidesAlongAWallItMeetsAtAnAngle)
        {
            addScene({ ground(), Box{ osg::Vec3f(600, 10, 200), osg::Vec3f(0, 150, 200), aboutZ(45) } });
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            run(data, 3, forward(100));

            // The wall runs to the front and the right
            EXPECT_GT(data.mPosition.x(), 40);
            EXPECT_GT(data.mPosition.y(), 100);
            EXPECT_TRUE(data.mIsOnGround);
        }

        TEST_P(MovementSolverTest, actorComesToRestInACornerNarrowerThanItself)
        {
            // Two walls that meet 200 units ahead, 25 degrees to either side of the way there
            const osg::Vec3f apex(0, 200, 200);
            const osg::Quat left = aboutZ(155);
            const osg::Quat right = aboutZ(205);
            addScene({ ground(), Box{ osg::Vec3f(10, 300, 200), apex + left * osg::Vec3f(0, 300, 0), left },
                Box{ osg::Vec3f(10, 300, 200), apex + right * osg::Vec3f(0, 300, 0), right } });
            ActorFrameData data = start(osg::Vec3f(0, -100, 1));
            settle(data);
            run(data, 5, forward(100));

            EXPECT_LT(data.mPosition.y(), 200);
            EXPECT_GT(data.mPosition.y(), 50);
            EXPECT_NEAR(data.mPosition.x(), 0, 5.f);
            EXPECT_LT(lastStepLength(), 0.5f);
        }

        TEST_P(MovementSolverTest, actorClimbsStairs)
        {
            // Five steps, each 20 units high and 30 deep, then a landing
            std::vector<Box> boxes{ ground() };
            for (int i = 0; i < 5; ++i)
                boxes.push_back(boxBetween(osg::Vec3f(-200, 100 + 30.f * i, 0), osg::Vec3f(200, 800, 20.f * (i + 1))));
            addScene(boxes);
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            run(data, 5, forward(100));

            EXPECT_GE(data.mPosition.z(), 100);
            EXPECT_LE(data.mPosition.z(), 100 + sRestHeight);
            EXPECT_GT(data.mPosition.y(), 300);
            EXPECT_TRUE(data.mIsOnGround);
            EXPECT_FALSE(data.mIsOnSlope);
        }

        TEST_P(MovementSolverTest, actorWalksDownStairsWithoutLeavingTheGround)
        {
            std::vector<Box> boxes{ ground() };
            for (int i = 0; i < 5; ++i)
                boxes.push_back(boxBetween(osg::Vec3f(-200, -800, 0), osg::Vec3f(200, 100 - 30.f * i, 20.f * (i + 1))));
            addScene(boxes);
            ActorFrameData data = start(osg::Vec3f(0, -200, 101));
            settle(data);
            const std::size_t settled = mTrace.size();
            run(data, 5, forward(100));

            EXPECT_LE(data.mPosition.z(), sRestHeight);
            EXPECT_GT(data.mPosition.y(), 150);
            for (std::size_t i = settled; i < mTrace.size(); ++i)
                EXPECT_TRUE(mTrace[i].mOnGround) << "step " << i - settled;
        }

        TEST_P(MovementSolverTest, actorDoesNotClimbAStepThatIsTooHigh)
        {
            // Actors step up by 34 units at most
            addScene({ ground(), boxBetween(osg::Vec3f(-500, 100, 0), osg::Vec3f(500, 800, 50)) });
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            run(data, 3, forward(100));

            EXPECT_LE(data.mPosition.y(), 100 - halfDepth() + 0.05f);
            EXPECT_LE(data.mPosition.z(), sRestHeight);
        }

        TEST_P(MovementSolverTest, actorWalksUpAGentleSlope)
        {
            // The slope starts 100 units ahead and rises by 30 degrees
            const osg::Quat tilt = aboutX(30);
            addScene({ ground(),
                Box{ osg::Vec3f(300, 400, 10), osg::Vec3f(0, 100, 0) + tilt * osg::Vec3f(0, 400, -10), tilt } });
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            run(data, 3, forward(100));

            EXPECT_GT(data.mPosition.z(), 50);
            EXPECT_GT(data.mPosition.y(), 180);
            EXPECT_TRUE(data.mIsOnGround);
            EXPECT_FALSE(data.mIsOnSlope);
        }

        TEST_P(MovementSolverTest, actorDoesNotWalkUpASteepSlope)
        {
            // Slopes of more than 46 degrees cannot be walked on
            const osg::Quat tilt = aboutX(60);
            addScene({ ground(),
                Box{ osg::Vec3f(300, 400, 10), osg::Vec3f(0, 100, 0) + tilt * osg::Vec3f(0, 400, -10), tilt } });
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            run(data, 3, forward(100));

            EXPECT_LT(data.mPosition.z(), 40);
            EXPECT_LT(data.mPosition.y(), 140);
        }

        TEST_P(MovementSolverTest, actorStepsDownASmallDropWithoutFalling)
        {
            // A platform 30 units high that ends 100 units ahead
            addScene({ ground(), boxBetween(osg::Vec3f(-400, -400, 0), osg::Vec3f(400, 100, 30)) });
            ActorFrameData data = start(osg::Vec3f(0, 0, 31));
            settle(data);
            const std::size_t settled = mTrace.size();
            run(data, 3, forward(100));

            EXPECT_LE(data.mPosition.z(), sRestHeight);
            EXPECT_GT(data.mPosition.y(), 200);
            for (std::size_t i = settled; i < mTrace.size(); ++i)
                EXPECT_TRUE(mTrace[i].mOnGround) << "step " << i - settled;
        }

        TEST_P(MovementSolverTest, actorFallsFromAHighLedgeAndLands)
        {
            addScene({ ground(), boxBetween(osg::Vec3f(-400, -400, 0), osg::Vec3f(400, 100, 200)) });
            ActorFrameData data = start(osg::Vec3f(0, 0, 201));
            settle(data);
            const std::size_t settled = mTrace.size();
            run(data, 4, forward(100));

            EXPECT_LE(data.mPosition.z(), sRestHeight);
            EXPECT_GT(data.mPosition.y(), 200);
            EXPECT_TRUE(data.mIsOnGround);
            bool wasInTheAir = false;
            for (std::size_t i = settled; i < mTrace.size(); ++i)
                wasInTheAir = wasInTheAir || !mTrace[i].mOnGround;
            EXPECT_TRUE(wasInTheAir);
        }

        TEST_P(MovementSolverTest, actorJumpsAndComesDownAgain)
        {
            addScene({ ground() });
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            const std::size_t settled = mTrace.size();
            // The jump is one step of upward movement; after that the actor only steers
            run(data, sStep, osg::Vec3f(0, 100, 400));
            run(data, 3, forward(100));

            float highest = 0;
            for (std::size_t i = settled; i < mTrace.size(); ++i)
                highest = std::max(highest, mTrace[i].mPosition.z());
            EXPECT_GT(highest, 60);
            EXPECT_LE(data.mPosition.z(), sRestHeight);
            EXPECT_TRUE(data.mIsOnGround);
            EXPECT_GT(data.mPosition.y(), 200);
        }

        TEST_P(MovementSolverTest, actorStuckInAWallIsMovedOutOfIt)
        {
            addScene({ ground(), boxBetween(osg::Vec3f(-500, 100, 0), osg::Vec3f(500, 400, 400)) });
            // Six units into the wall
            ActorFrameData data = start(osg::Vec3f(0, 106 - halfDepth(), 1));
            run(data, 2, forward(100));

            EXPECT_LE(data.mPosition.y(), 100 - halfDepth() + 0.05f);
            EXPECT_GE(data.mPosition.y(), 100 - halfDepth() - 12.f);
        }

        TEST_P(MovementSolverTest, actorStopsAtAnotherActor)
        {
            addScene({ ground() });
            ASSERT_NE(addActor(*mOtherRef, osg::Vec3f(0, 150, 1)), nullptr);
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            run(data, 3, forward(100));

            EXPECT_LE(data.mPosition.y(), 150 - 2 * halfDepth() + 0.05f);
            EXPECT_GE(data.mPosition.y(), 150 - 2 * halfDepth() - 2.f);
            EXPECT_LE(data.mPosition.z(), sRestHeight);
        }

        TEST_P(MovementSolverTest, actorDroppedOnAnotherActorStaysOnTopOfIt)
        {
            addScene({ ground() });
            ASSERT_NE(addActor(*mOtherRef, osg::Vec3f(0, 0, 1)), nullptr);
            ActorFrameData data = start(osg::Vec3f(0, 0, 300));
            run(data, 2, osg::Vec3f());

            // The other actor is 128 units tall
            EXPECT_GE(data.mPosition.z(), 128);
            EXPECT_LE(data.mPosition.z(), 132);
            EXPECT_FALSE(data.mIsOnGround);
        }

        TEST_P(MovementSolverTest, actorInWaterNeitherSinksNorRises)
        {
            addScene({ ground() });
            ActorFrameData data = start(osg::Vec3f(0, 0, 500), inWater(1000, 900));
            run(data, 1, osg::Vec3f());

            EXPECT_EQ(data.mPosition, osg::Vec3f(0, 0, 500));
            EXPECT_EQ(data.mInertia, osg::Vec3f());
        }

        TEST_P(MovementSolverTest, swimmingActorMovesWhereItLooks)
        {
            addScene({ ground() });
            ActorFrameData data = start(osg::Vec3f(0, 0, 500), inWater(1000, 900));
            // Looking up by 30 degrees
            data.mRotation = osg::Vec2f(-osg::PIf / 6, 0);
            run(data, 1, forward(100));

            EXPECT_NEAR(data.mPosition.y(), 100 * std::cos(osg::PIf / 6), 1.f);
            EXPECT_NEAR(data.mPosition.z(), 500 + 100 * std::sin(osg::PIf / 6), 1.f);
        }

        TEST_P(MovementSolverTest, swimmingActorDoesNotLeaveTheWaterUpwards)
        {
            addScene({ ground() });
            ActorFrameData data = start(osg::Vec3f(0, 0, 850), inWater(1000, 900));
            data.mRotation = osg::Vec2f(-osg::PIf / 3, 0);
            run(data, 3, forward(100));

            EXPECT_LE(data.mPosition.z(), 900 + 2.f);
            EXPECT_GE(data.mPosition.z(), 900 - 3.f);
            // It still moves along the surface
            EXPECT_GT(data.mPosition.y(), 100);
        }

        TEST_P(MovementSolverTest, swimmingActorStopsAtAWall)
        {
            addScene({ ground(), boxBetween(osg::Vec3f(-500, 100, 0), osg::Vec3f(500, 120, 1200)) });
            ActorFrameData data = start(osg::Vec3f(0, 0, 500), inWater(1000, 900));
            run(data, 2, forward(100));

            EXPECT_LE(data.mPosition.y(), 100 - halfDepth() + 0.05f);
            EXPECT_GE(data.mPosition.y(), 100 - halfDepth() - 1.f);
            EXPECT_NEAR(data.mPosition.z(), 500, 1.f);
        }

        TEST_P(MovementSolverTest, lifelessActorInWaterFloatsUp)
        {
            addScene({ ground() });
            ActorFrameParams params = inWater(1000, 900);
            params.mInert = true;
            ActorFrameData data = start(osg::Vec3f(0, 0, 500), params);
            // The game asks for this by an upward movement
            run(data, 1, osg::Vec3f(0, 0, 1));

            EXPECT_NEAR(data.mPosition.z(), 525, 0.5f);
            EXPECT_NEAR(data.mPosition.y(), 0, 0.01f);
        }

        TEST_P(MovementSolverTest, flyingActorStaysInTheAirAndMovesWhereItLooks)
        {
            addScene({ ground() });
            ActorFrameParams params = onLand();
            params.mFlying = true;
            ActorFrameData data = start(osg::Vec3f(0, 0, 300), params);
            run(data, 1, osg::Vec3f());
            EXPECT_EQ(data.mPosition, osg::Vec3f(0, 0, 300));

            data.mRotation = osg::Vec2f(-osg::PIf / 6, 0);
            run(data, 1, forward(100));
            EXPECT_NEAR(data.mPosition.y(), 100 * std::cos(osg::PIf / 6), 1.f);
            EXPECT_NEAR(data.mPosition.z(), 300 + 100 * std::sin(osg::PIf / 6), 1.f);
        }

        TEST_P(MovementSolverTest, flyingActorStopsAtAWall)
        {
            addScene({ ground(), boxBetween(osg::Vec3f(-500, 100, 0), osg::Vec3f(500, 120, 1200)) });
            ActorFrameParams params = onLand();
            params.mFlying = true;
            ActorFrameData data = start(osg::Vec3f(0, 0, 300), params);
            run(data, 2, forward(100));

            EXPECT_LE(data.mPosition.y(), 100 - halfDepth() + 0.05f);
            EXPECT_GE(data.mPosition.y(), 100 - halfDepth() - 1.f);
        }

        TEST_P(MovementSolverTest, stormSlowsAnActorThatWalksAgainstIt)
        {
            addScene({ ground() });
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            const WorldFrameData storm(true, osg::Vec3f(0, -1, 0), 0.25f);
            data.mMovement = forward(100);
            for (int i = 0; i < 60; ++i)
                step(data, storm);

            EXPECT_NEAR(data.mPosition.y(), 75, 1.f);
        }

        TEST_P(MovementSolverTest, actorWalkingIntoAnObjectTellsItsScripts)
        {
            addScene({ ground() });
            const MWWorld::Ptr wall = object(osg::Vec3f(0, 100, 0));
            mPhysics->addObject(wall, sWallMesh, {});
            ASSERT_NE(mPhysics->getObject(wall), nullptr);
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            EXPECT_FALSE(mPhysics->isObjectCollidingWith(wall, ScriptedCollisionType_Actor));
            run(data, 2, forward(100));

            EXPECT_LE(data.mPosition.y(), 100 - halfDepth() + 0.05f);
            EXPECT_GE(data.mPosition.y(), 100 - halfDepth() - 1.f);
            EXPECT_TRUE(mPhysics->isObjectCollidingWith(wall, ScriptedCollisionType_Actor));
            EXPECT_FALSE(mPhysics->isObjectCollidingWith(wall, ScriptedCollisionType_Player));
        }

        TEST_P(MovementSolverTest, playerWalkingIntoAnObjectTellsItsScriptsThatItWasThePlayer)
        {
            addScene({ ground() });
            const MWWorld::Ptr wall = object(osg::Vec3f(0, 100, 0));
            mPhysics->addObject(wall, sWallMesh, {});
            ASSERT_NE(mPhysics->getObject(wall), nullptr);
            ActorFrameParams params = onLand();
            params.mIsPlayer = true;
            ActorFrameData data = start(osg::Vec3f(0, 0, 1), params);
            settle(data);
            run(data, 2, forward(100));

            EXPECT_TRUE(mPhysics->isObjectCollidingWith(wall, ScriptedCollisionType_Player));
            EXPECT_FALSE(mPhysics->isObjectCollidingWith(wall, ScriptedCollisionType_Actor));
        }

        TEST_P(MovementSolverTest, actorWalkingIntoAMovableItemPushesIt)
        {
            addScene({ ground() });
            const MWWorld::Ptr itemPtr = object(osg::Vec3f(0, 100, 1));
            mPhysics->addDynamicObject(itemPtr, sItemMesh, {}, 5.f);
            const DynamicObject* const item = mPhysics->getDynamicObject(itemPtr);
            ASSERT_NE(item, nullptr);
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            EXPECT_EQ(item->getLinearVelocity(), osg::Vec3f());
            // The item is not simulated in this test, so it stays where it is and only gains speed
            run(data, 2, forward(100));

            EXPECT_GT(item->getLinearVelocity().y(), 50);
            EXPECT_LE(item->getLinearVelocity().y(), 100.5f);
            EXPECT_NEAR(item->getLinearVelocity().x(), 0, 1.f);
            EXPECT_LE(data.mPosition.y(), 90 - halfDepth() + 0.5f);
        }

        TEST_P(MovementSolverTest, actorWithWaterWalkingStandsAndWalksOnWater)
        {
            mPhysics->enableWater(0);
            ActorFrameParams params = inWater(0, -100);
            params.mCollisionMask = Layers::WATER;
            ActorFrameData data = start(osg::Vec3f(0, 0, 40), params);
            run(data, 1, osg::Vec3f());

            EXPECT_TRUE(data.mIsOnGround);
            EXPECT_TRUE(data.mWalkingOnWater);
            EXPECT_GE(data.mPosition.z(), 0);
            EXPECT_LE(data.mPosition.z(), sRestHeight);

            run(data, 1, forward(100));
            EXPECT_NEAR(data.mPosition.y(), 100, 1.f);
            EXPECT_TRUE(data.mWalkingOnWater);
            EXPECT_LE(data.mPosition.z(), sRestHeight);
        }

        TEST_P(MovementSolverTest, actorWithoutWaterWalkingSinksIntoWater)
        {
            mPhysics->enableWater(0);
            addScene({ boxBetween(osg::Vec3f(-2000, -2000, -700), osg::Vec3f(2000, 2000, -600)) });
            ActorFrameData data = start(osg::Vec3f(0, 0, 40), inWater(0, -100));
            run(data, 1, osg::Vec3f());

            // It falls until it swims, and there it stays
            EXPECT_FALSE(data.mWalkingOnWater);
            EXPECT_LT(data.mPosition.z(), -100);
            EXPECT_GT(data.mPosition.z(), -200);
            EXPECT_EQ(data.mInertia, osg::Vec3f());
        }

        TEST_P(MovementSolverTest, swimmingActorClimbsAStepUnderWater)
        {
            // Water up to 150 units; the step is 30 high
            addScene({ ground(), boxBetween(osg::Vec3f(-500, 100, 0), osg::Vec3f(500, 800, 30)) });
            ActorFrameData data = start(osg::Vec3f(0, 0, 10), inWater(150, 100));
            run(data, 3, forward(100));

            EXPECT_GT(data.mPosition.y(), 200);
            EXPECT_GT(data.mPosition.z(), 30);
        }

        TEST_P(MovementSolverTest, waterCreatureDoesNotClimbAStepThatWouldLiftItOutOfTheWater)
        {
            // On the step, the top of the creature would be 8 units above the water
            addScene({ ground(), boxBetween(osg::Vec3f(-500, 100, 0), osg::Vec3f(500, 800, 30)) });
            ActorFrameParams params = inWater(150, 100);
            params.mIsAquatic = true;
            ActorFrameData data = start(osg::Vec3f(0, 0, 10), params);
            run(data, 3, forward(100));

            EXPECT_LE(data.mPosition.y(), 100 - halfDepth() + 0.05f);
            EXPECT_NEAR(data.mPosition.z(), 10, 0.5f);
        }

        TEST_P(MovementSolverTest, solverOnlyNotesTheObjectAnActorWalkedInto)
        {
            addScene({ ground() });
            const MWWorld::Ptr wall = object(osg::Vec3f(0, 100, 0));
            mPhysics->addObject(wall, sWallMesh, {});
            ASSERT_NE(mPhysics->getObject(wall), nullptr);
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            data.mMovement = forward(100);
            for (int i = 0; i < 120; ++i)
                stepWithoutContacts(data, mCalm);

            EXPECT_FALSE(mPhysics->isObjectCollidingWith(wall, ScriptedCollisionType_Actor));
            ASSERT_FALSE(data.mScriptedCollisions.empty());
            EXPECT_EQ(data.mScriptedCollisions.front(), mPhysics->getObject(wall)->getPhysicsBody());
            EXPECT_TRUE(data.mPushes.empty());

            MovementSolver::applyContacts(data, mPhysics->getJoltSystem());
            EXPECT_TRUE(mPhysics->isObjectCollidingWith(wall, ScriptedCollisionType_Actor));
            EXPECT_TRUE(data.mScriptedCollisions.empty());
        }

        TEST_P(MovementSolverTest, solverOnlyNotesTheItemAnActorPushed)
        {
            addScene({ ground() });
            const MWWorld::Ptr itemPtr = object(osg::Vec3f(0, 100, 1));
            mPhysics->addDynamicObject(itemPtr, sItemMesh, {}, 5.f);
            const DynamicObject* const item = mPhysics->getDynamicObject(itemPtr);
            ASSERT_NE(item, nullptr);
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            data.mMovement = forward(100);
            for (int i = 0; i < 120; ++i)
                stepWithoutContacts(data, mCalm);

            EXPECT_EQ(item->getLinearVelocity(), osg::Vec3f());
            ASSERT_FALSE(data.mPushes.empty());
            EXPECT_EQ(data.mPushes.front().mBody, item->getPhysicsBody());
            EXPECT_NEAR(data.mPushes.front().mVelocity.y(), 100, 0.01f);
            EXPECT_TRUE(data.mScriptedCollisions.empty());

            MovementSolver::applyContacts(data, mPhysics->getJoltSystem());
            EXPECT_GT(item->getLinearVelocity().y(), 50);
            EXPECT_TRUE(data.mPushes.empty());
        }

        TEST_P(MovementSolverTest, actorThatMovesFreelyHasNothingNoted)
        {
            addScene({ ground() });
            ActorFrameData data = start(osg::Vec3f(0, 0, 1));
            settle(data);
            data.mMovement = forward(100);
            for (int i = 0; i < 60; ++i)
                stepWithoutContacts(data, mCalm);

            EXPECT_TRUE(data.mPushes.empty());
            EXPECT_TRUE(data.mScriptedCollisions.empty());
        }

        TEST(ActorStanceTest, convertsBetweenTheFeetAndTheMiddleOfTheShape)
        {
            const ActorStance stance(64);
            EXPECT_EQ(stance.halfHeight(), 64);
            EXPECT_EQ(stance.centreOffset(), osg::Vec3f(0, 0, 64));
            EXPECT_EQ(stance.centreFromFeet(10), 74);
            EXPECT_EQ(stance.feetFromCentre(74), 10);
            EXPECT_EQ(stance.topFromCentre(74), 138);
            // A point 30 units up, for an actor whose feet are at 10
            EXPECT_EQ(stance.heightAboveFeet(30, 74), 20);
        }

        TEST_P(MovementSolverTest, actorReportsTheHeightOfItsShape)
        {
            const Actor* const actor = addActor(*mRef, osg::Vec3f(0, 0, 1));
            ASSERT_NE(actor, nullptr);
            // Every test actor is 128 units tall
            EXPECT_EQ(actor->getStance().halfHeight(), 64);
        }

        TEST_P(MovementSolverTest, unstuckPassLeavesTheBodyOfTheActorAlone)
        {
            addScene({ ground(), boxBetween(osg::Vec3f(-500, 100, 0), osg::Vec3f(500, 400, 400)) });
            // Six units into the wall
            ActorFrameData data = start(osg::Vec3f(0, 106 - halfDepth(), 1));
            JPH::BodyInterface& bodies = mPhysics->getJoltSystem()->GetBodyInterface();
            bodies.DeactivateBody(data.mPhysicsBody);
            ASSERT_FALSE(bodies.IsActive(data.mPhysicsBody));
            const osg::Vec3f bodyPosition = Misc::Convert::toOsg(bodies.GetPosition(data.mPhysicsBody));
            const osg::Vec3f stuckAt = data.mPosition;
            data.mMovement = forward(100);
            MovementSolver::unstuck(data, mPhysics->getJoltSystem());

            // The pass found a way out of the wall
            EXPECT_LT(data.mPosition.y(), stuckAt.y());
            // and neither woke nor moved the body to do so
            EXPECT_FALSE(bodies.IsActive(data.mPhysicsBody));
            EXPECT_EQ(Misc::Convert::toOsg(bodies.GetPosition(data.mPhysicsBody)), bodyPosition);
        }

        INSTANTIATE_TEST_SUITE_P(Shapes, MovementSolverTest,
            testing::Values(ShapeCase{ "Box", DetourNavigator::CollisionShapeType::Aabb, false, 16.f },
                ShapeCase{ "Cylinder", DetourNavigator::CollisionShapeType::Cylinder, false, 16.f },
                ShapeCase{ "Capsule", DetourNavigator::CollisionShapeType::Capsule, false, 16.f },
                ShapeCase{ "LongBox", DetourNavigator::CollisionShapeType::Aabb, true, 32.f }),
            [](const testing::TestParamInfo<ShapeCase>& shape) { return std::string(shape.param.mName); });
    }
}

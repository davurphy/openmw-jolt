#include "apps/openmw/mwbase/environment.hpp"
#include "apps/openmw/mwmechanics/creaturestats.hpp"
#include "apps/openmw/mwphysics/actor.hpp"
#include "apps/openmw/mwphysics/physicssystem.hpp"
#include "apps/openmw/mwworld/esmstore.hpp"
#include "apps/openmw/mwworld/livecellref.hpp"
#include "apps/openmw/mwworld/registeredclass.hpp"
#include "apps/openmw/mwworld/worldimp.hpp"

#include <components/esm3/loadacti.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/settings/values.hpp>
#include <components/testing/util.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <optional>

namespace MWPhysics
{
    namespace
    {
        constexpr VFS::Path::NormalizedView sMesh("actor.osgt");

        // An actor with nothing but the statistics that physics asks for. The game's own actor classes need loaded
        // game data. It uses the record type of activators, which no test gives to their own class.
        class TestActorClass final : public MWWorld::RegisteredClass<TestActorClass>
        {
            friend MWWorld::RegisteredClass<TestActorClass>;

            TestActorClass()
                : MWWorld::RegisteredClass<TestActorClass>(ESM::Activator::sRecordId)
            {
            }

        public:
            static inline MWMechanics::CreatureStats* sStats = nullptr;

            std::string_view getName(const MWWorld::ConstPtr& /*ptr*/) const override { return {}; }

            bool isActor() const override { return true; }

            MWMechanics::CreatureStats& getCreatureStats(const MWWorld::Ptr& /*ptr*/) const override { return *sStats; }
        };

        struct MWPhysicsActorTest : testing::Test
        {
            MWBase::Environment mEnvironment;
            MWWorld::World mWorld{ nullptr, -1, {}, {} };
            MWWorld::ESMStore mStore;
            std::optional<MWMechanics::CreatureStats> mStats;
            ESM::Activator mBase;
            std::unique_ptr<MWWorld::LiveCellRef<ESM::Activator>> mRef;
            // A collision-only triangle gives the actor a box of 20 by 20 by 60 units.
            TestingOpenMW::VFSTestFile mFile{ R"(#Ascii Scene
#Version 161
#Generator OpenMW 1.0
osg::Geode {
    UniqueID 1
    Name "Collision"
    NodeMask 0
    Drawables 1 { osg::Geometry {
        UniqueID 2
        PrimitiveSetList 1 { osg::DrawArrays { UniqueID 3 Mode TRIANGLES First 0 Count 3 } }
        VertexArray TRUE { osg::Vec3Array { UniqueID 4 Binding BIND_PER_VERTEX vector 3 { -10 -10 0 10 -10 0 0 10 60 } } }
    } }
}
)" };
            std::unique_ptr<VFS::Manager> mVFS;
            std::unique_ptr<Resource::ResourceSystem> mResources;
            std::unique_ptr<PhysicsSystem> mPhysics;
            const osg::Vec3f mPlace{ 1000, 2000, 300 };

            void SetUp() override
            {
                mEnvironment.setWorld(mWorld);
                mEnvironment.setESMStore(mStore);
                mStats.emplace();
                TestActorClass::sStats = &*mStats;
                TestActorClass::registerSelf();
                mBase.blank();
                ESM::CellRef cellRef;
                cellRef.blank();
                mRef = std::make_unique<MWWorld::LiveCellRef<ESM::Activator>>(cellRef, &mBase);
                mVFS = TestingOpenMW::createTestVFS({ { sMesh, &mFile } });
                mResources = std::make_unique<Resource::ResourceSystem>(mVFS.get(), 1.0, nullptr);
                mPhysics = std::make_unique<PhysicsSystem>(mResources.get(), nullptr, GetNodeTransformRelativeToBase{});
            }

            void TearDown() override
            {
                Settings::game().mActorCollisionShapeType.set(DetourNavigator::CollisionShapeType::Aabb);
                mPhysics.reset();
                TestActorClass::sStats = nullptr;
            }

            void place(const osg::Vec3f& place)
            {
                ESM::Position position{};
                for (int i = 0; i < 3; ++i)
                    position.pos[i] = place[i];
                mRef->mData.setPosition(position);
            }

            // A ray across the actor, at a height above its feet and at a distance to the side of its middle
            bool rayHitsActor(float height, float side)
            {
                const osg::Vec3f at = mPlace + osg::Vec3f(0, side, height);
                return mPhysics->castRay(at - osg::Vec3f(100, 0, 0), at + osg::Vec3f(100, 0, 0), {}, {}, Layers::ACTOR)
                    .mHit;
            }

            Actor* addActor()
            {
                place(mPlace);
                const MWWorld::Ptr ptr(mRef.get());
                mPhysics->addActor(ptr, sMesh);
                return mPhysics->getActor(ptr);
            }
        };

        TEST_F(MWPhysicsActorTest, newActorIsDrawnWhereItWasPlaced)
        {
            Actor* const actor = addActor();
            ASSERT_NE(actor, nullptr);
            EXPECT_EQ(actor->getSimulationPosition(), mPlace);
        }

        TEST_F(MWPhysicsActorTest, actorIsDrawnBetweenTwoPhysicsSteps)
        {
            Actor* const actor = addActor();
            ASSERT_NE(actor, nullptr);
            // The first result after an actor has been placed is not used
            actor->setSimulationPosition(mPlace);

            // A physics step moves the actor, and the frame is drawn a quarter of a step later
            const osg::Vec3f afterStep = mPlace + osg::Vec3f(8, 0, 0);
            const osg::Vec3f drawn = mPlace + osg::Vec3f(2, 0, 0);
            actor->setPosition(afterStep);
            actor->setSimulationPosition(drawn);

            EXPECT_EQ(osg::Vec3f(actor->getPosition()), afterStep);
            EXPECT_EQ(osg::Vec3f(actor->getPreviousPosition()), mPlace);
            EXPECT_EQ(actor->getSimulationPosition(), drawn);
        }

        TEST_F(MWPhysicsActorTest, actorMovedByScriptIsDrawnAtItsNewPlaceAtOnce)
        {
            Actor* const actor = addActor();
            ASSERT_NE(actor, nullptr);
            actor->setSimulationPosition(mPlace);

            const osg::Vec3f newPlace(-500, 40, 10);
            place(newPlace);
            actor->updatePosition();
            EXPECT_EQ(actor->getSimulationPosition(), newPlace);

            // A result worked out before the move must not bring the actor back
            actor->setSimulationPosition(mPlace);
            EXPECT_EQ(actor->getSimulationPosition(), newPlace);
        }

        TEST_F(MWPhysicsActorTest, boxActorHasCorners)
        {
            Settings::game().mActorCollisionShapeType.set(DetourNavigator::CollisionShapeType::Aabb);
            Actor* const actor = addActor();
            ASSERT_NE(actor, nullptr);
            EXPECT_EQ(actor->getCollisionShapeType(), DetourNavigator::CollisionShapeType::Aabb);
            EXPECT_TRUE(rayHitsActor(30, 0));
            EXPECT_TRUE(rayHitsActor(58, 8));
            EXPECT_TRUE(rayHitsActor(2, 8));
        }

        TEST_F(MWPhysicsActorTest, capsuleActorIsRoundAtBothEnds)
        {
            Settings::game().mActorCollisionShapeType.set(DetourNavigator::CollisionShapeType::Capsule);
            Actor* const actor = addActor();
            ASSERT_NE(actor, nullptr);
            EXPECT_EQ(actor->getCollisionShapeType(), DetourNavigator::CollisionShapeType::Capsule);
            // As tall and as wide as the box of 20 by 20 by 60 units
            EXPECT_TRUE(rayHitsActor(30, 0));
            EXPECT_TRUE(rayHitsActor(30, 9.5f));
            EXPECT_TRUE(rayHitsActor(59, 0));
            EXPECT_TRUE(rayHitsActor(1, 0));
            EXPECT_FALSE(rayHitsActor(30, 10.5f));
            EXPECT_FALSE(rayHitsActor(61, 0));
            // Where the box has its corners
            EXPECT_FALSE(rayHitsActor(58, 8));
            EXPECT_FALSE(rayHitsActor(2, 8));
        }

        TEST_F(MWPhysicsActorTest, shiftedActorIsDrawnShiftedToo)
        {
            Actor* const actor = addActor();
            ASSERT_NE(actor, nullptr);
            actor->setSimulationPosition(mPlace);

            const osg::Vec3f offset(0, 0, 25);
            actor->adjustPosition(offset);
            actor->setPosition(mPlace);
            EXPECT_EQ(actor->getSimulationPosition(), mPlace + offset);
        }
    }
}

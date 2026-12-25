#include "apps/openmw/mwbase/environment.hpp"
#include "apps/openmw/mwclass/creature.hpp"
#include "apps/openmw/mwclass/static.hpp"
#include "apps/openmw/mwphysics/contactcollectioncallback.hpp"
#include "apps/openmw/mwphysics/dynamicobject.hpp"
#include "apps/openmw/mwphysics/physicssystem.hpp"
#include "apps/openmw/mwphysics/projectile.hpp"
#include "apps/openmw/mwphysics/ragdollwrapper.hpp"
#include "apps/openmw/mwworld/livecellref.hpp"
#include "apps/openmw/mwworld/worldimp.hpp"

#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/misc/framestats.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/settings/values.hpp>
#include <components/testing/util.hpp>

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <osg/MatrixTransform>

#include <gtest/gtest.h>

#include <array>
#include <vector>

namespace MWPhysics
{
    namespace
    {
        struct NoFrameStats : Misc::FrameStats
        {
            bool collectStats(const std::string&) const override { return false; }
            void setAttribute(unsigned int, const std::string&, double) override {}
        };

        constexpr VFS::Path::NormalizedView sMesh("item.osgt");

        struct MWPhysicsCollisionTest : testing::Test
        {
            MWBase::Environment mEnvironment;
            MWWorld::World mWorld{ nullptr, -1, {}, {} };
            ESM::Static mItemBase;
            ESM::Creature mCreatureBase;
            std::unique_ptr<MWWorld::LiveCellRef<ESM::Static>> mItemRef;
            std::unique_ptr<MWWorld::LiveCellRef<ESM::Creature>> mCreatureRef;
            // A collision-only triangle keeps the test independent of rendering and game data.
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
        VertexArray TRUE { osg::Vec3Array { UniqueID 4 Binding BIND_PER_VERTEX vector 3 { -3 -3 0 3 -3 0 0 3 0 } } }
    } }
}
)" };
            std::unique_ptr<VFS::Manager> mVFS;
            std::unique_ptr<Resource::ResourceSystem> mResources;
            std::unique_ptr<PhysicsSystem> mPhysics;
            unsigned mFrame = 0;
            const std::vector<float> mHeights = std::vector<float>(65 * 65, 0.f);

            void SetUp() override
            {
                mEnvironment.setWorld(mWorld);
                MWClass::Static::registerSelf();
                MWClass::Creature::registerSelf();
                mItemBase.blank();
                mCreatureBase.blank();
                ESM::CellRef cellRef;
                cellRef.blank();
                mItemRef = std::make_unique<MWWorld::LiveCellRef<ESM::Static>>(cellRef, &mItemBase);
                mCreatureRef = std::make_unique<MWWorld::LiveCellRef<ESM::Creature>>(cellRef, &mCreatureBase);
                mVFS = TestingOpenMW::createTestVFS({ { sMesh, &mFile } });
                mResources = std::make_unique<Resource::ResourceSystem>(mVFS.get(), 1.0, nullptr);
                mPhysics = std::make_unique<PhysicsSystem>(mResources.get(), nullptr, GetNodeTransformRelativeToBase{});
            }

            void step(int frames)
            {
                NoFrameStats stats;
                for (int i = 0; i < frames; ++i)
                    mPhysics->stepSimulation(1.f / 60.f, true, {}, ++mFrame, stats);
            }

            // Terrain at height 0
            void addFloor() { mPhysics->addHeightField(mHeights.data(), 0, 0, 8192, 65, -1, 1, nullptr); }

            // It lies still until something touches it
            DynamicObject* addItem(const osg::Vec3f& place)
            {
                ESM::Position position{};
                for (int i = 0; i < 3; ++i)
                    position.pos[i] = place[i];
                mItemRef->mData.setPosition(position);
                const MWWorld::Ptr item(mItemRef.get());
                mPhysics->remove(item);
                mPhysics->addDynamicObject(item, sMesh, {}, 1);
                DynamicObject* const object = mPhysics->getDynamicObject(item);
                if (object != nullptr)
                    object->putToRest({ place, osg::Quat() });
                return object;
            }

            static osg::ref_ptr<SceneUtil::Skeleton> makeSkeleton()
            {
                osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
                osg::ref_ptr<osg::MatrixTransform> bone
                    = new osg::MatrixTransform(osg::Matrix::translate(osg::Vec3f(500, 500, 20)));
                bone->setName("Bip01 Pelvis");
                skeleton->addChild(bone);
                return skeleton;
            }
        };

        JPH::Ref<JPH::Shape> makeQuad(const std::array<JPH::Float3, 4>& vertices)
        {
            JPH::MeshShapeSettings settings;
            for (const JPH::Float3& vertex : vertices)
                settings.mTriangleVertices.push_back(vertex);
            settings.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));
            settings.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 2, 3));
            return settings.Create().Get();
        }

        TEST_F(MWPhysicsCollisionTest, stuckActorIsPushedOutOfEverything)
        {
            // 9 units into a wall and 3 units into the floor
            const auto wall = makeQuad({ { { 0, -200, -200 }, { 0, 200, -200 }, { 0, 200, 200 }, { 0, -200, 200 } } });
            const auto floor = makeQuad({ { { -200, -200, 0 }, { 200, -200, 0 }, { 200, 200, 0 }, { -200, 200, 0 } } });
            const JPH::RMat44 position = JPH::RMat44::sTranslation(JPH::RVec3(21, 10, 57));
            const JPH::Ref<JPH::Shape> actor = new JPH::BoxShape(JPH::Vec3(30, 30, 60));

            for (const auto& order : { std::array{ wall, floor }, std::array{ floor, wall } })
            {
                ContactCollectionCallback callback{ osg::Vec3f() };
                JPH::CollideShapeSettings settings;
                settings.mActiveEdgeMode = JPH::EActiveEdgeMode::CollideWithAll;
                for (const auto& shape : order)
                    JPH::TransformedShape(JPH::RVec3::sZero(), JPH::Quat::sIdentity(), shape, JPH::BodyID())
                        .CollideShape(actor, JPH::Vec3::sOne(), position, settings, JPH::RVec3::sZero(), callback);
                EXPECT_NEAR(callback.mMaxX, 9, 0.1);
                EXPECT_NEAR(callback.mMaxZ, 3, 0.1);
                EXPECT_GE(callback.mContactSum.GetX(), 8.9);
                EXPECT_GE(callback.mContactSum.GetZ(), 2.9);
            }
        }

        TEST_F(MWPhysicsCollisionTest, objectRestsOnSleepingRagdollAndFallsWhenItIsRemoved)
        {
            Settings::physics().mEnableRagdoll.set(true);
            addFloor();
            const MWWorld::Ptr creature(mCreatureRef.get());
            ASSERT_TRUE(mPhysics->activateRagdoll(creature, makeSkeleton()));
            const RagdollWrapper* const ragdoll = mPhysics->getRagdoll(creature);
            step(600);
            ASSERT_TRUE(ragdoll->isAtRest());

            DynamicObject* const object = addItem(ragdoll->getBodyPosition(0) + osg::Vec3f(0, 0, 40));
            ASSERT_NE(object, nullptr);
            object->activate();
            step(600);
            EXPECT_GT(object->getSimulationPosition().z(), 3);
            EXPECT_FALSE(object->isActive());

            mPhysics->removeRagdoll(creature);
            step(120);
            EXPECT_LT(object->getSimulationPosition().z(), 1);
            Settings::physics().mEnableRagdoll.set(false);
        }

        // Stands for a wall at height 0
        constexpr auto sWall
            = [](const osg::Vec3f& from, const osg::Vec3f& to, const auto&) { return (from.z() > 0) != (to.z() > 0); };

        TEST_F(MWPhysicsCollisionTest, objectCannotBeGrabbedOrHitThroughWall)
        {
            const osg::Vec3f up(0, 0, 1);
            const DynamicObject* object = addItem(osg::Vec3f(500, 500, 10));
            ASSERT_NE(object, nullptr);
            const osg::Vec3f center = object->getCenterPosition();

            mPhysics->applyMeleeHitToDynamicObjects(center - up * 50, up, 100, 1, sWall);
            EXPECT_FALSE(object->isActive());
            EXPECT_FALSE(mPhysics->grabObject(center - up * 50, up, 100, sWall));
            EXPECT_FALSE(mPhysics->isGrabbingObject());
            EXPECT_TRUE(mPhysics->grabObject(center + up * 50, -up, 100, sWall));
            mPhysics->releaseGrabbedObject();

            // The middle of an object can be a little inside the ground on which it lies
            for (const float height : { 10.f, -0.5f })
            {
                object = addItem(osg::Vec3f(500, 500, height));
                mPhysics->applyMeleeHitToDynamicObjects(center + up * 50, -up, 100, 1, sWall);
                EXPECT_TRUE(object->isActive()) << height;
            }
        }

        TEST_F(MWPhysicsCollisionTest, ragdollCannotBeGrabbedThroughWall)
        {
            Settings::physics().mEnableRagdoll.set(true);
            const MWWorld::Ptr creature(mCreatureRef.get());
            ASSERT_TRUE(mPhysics->activateRagdoll(creature, makeSkeleton()));
            const osg::Vec3f body = mPhysics->getRagdoll(creature)->getBodyPosition(0);
            const osg::Vec3f up(0, 0, 1);
            EXPECT_FALSE(mPhysics->grabRagdoll(body - up * 50, up, 100, sWall));
            EXPECT_TRUE(mPhysics->grabRagdoll(body + up * 50, -up, 100, sWall));
            mPhysics->releaseGrabbedRagdoll();
            Settings::physics().mEnableRagdoll.set(false);
        }

        TEST_F(MWPhysicsCollisionTest, projectileDoesNotNudgeObjectBehindTheGround)
        {
            addFloor();
            const DynamicObject* const object = addItem(osg::Vec3f(500, 500, -10));
            ASSERT_NE(object, nullptr);
            const int id = mPhysics->addProjectile({}, osg::Vec3f(500, 500, 20), sMesh, false);
            Projectile* const projectile = mPhysics->getProjectile(id);
            projectile->setVelocity(osg::Vec3f(0, 0, -3000));
            step(3);
            EXPECT_FALSE(projectile->isActive()); // it hit the ground
            EXPECT_FALSE(object->isActive());
        }
    }
}

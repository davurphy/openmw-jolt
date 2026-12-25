#include "apps/openmw/mwbase/environment.hpp"
#include "apps/openmw/mwclass/static.hpp"
#include "apps/openmw/mwphysics/dynamicobject.hpp"
#include "apps/openmw/mwphysics/physicssystem.hpp"
#include "apps/openmw/mwphysics/projectile.hpp"
#include "apps/openmw/mwworld/livecellref.hpp"
#include "apps/openmw/mwworld/worldimp.hpp"

#include <components/esm3/loadstat.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/framestats.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/testing/util.hpp>

#include <gtest/gtest.h>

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
        constexpr float sMass = 2.f;
        constexpr auto sNoObstacle = [](const auto&, const auto&, const auto&) { return false; };
        constexpr float sFrameDuration = 1.f / 60.f;

        struct MWPhysicsDynamicObjectTest : testing::Test
        {
            MWBase::Environment mEnvironment;
            MWWorld::World mWorld{ nullptr, -1, {}, {} };
            ESM::Static mBase;
            std::unique_ptr<MWWorld::LiveCellRef<ESM::Static>> mRef;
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
        VertexArray TRUE { osg::Vec3Array { UniqueID 4 Binding BIND_PER_VERTEX vector 3 { 0 0 0 10 0 0 0 10 10 } } }
    } }
}
)" };
            std::unique_ptr<VFS::Manager> mVFS;
            std::unique_ptr<Resource::ResourceSystem> mResources;
            std::unique_ptr<PhysicsSystem> mPhysics;
            DynamicObject* mObject = nullptr;
            unsigned mFrame = 0;

            void SetUp() override
            {
                mEnvironment.setWorld(mWorld);
                MWClass::Static::registerSelf();
                mBase.blank();
                ESM::CellRef cellRef;
                cellRef.blank();
                mRef = std::make_unique<MWWorld::LiveCellRef<ESM::Static>>(cellRef, &mBase);
                mVFS = TestingOpenMW::createTestVFS({ { sMesh, &mFile } });
                mResources = std::make_unique<Resource::ResourceSystem>(mVFS.get(), 1.0, nullptr);
                mPhysics = std::make_unique<PhysicsSystem>(mResources.get(), nullptr, GetNodeTransformRelativeToBase{});
                addObject(sMass);
            }

            void addObject(float mass)
            {
                const MWWorld::Ptr ptr(mRef.get());
                mPhysics->remove(ptr);
                mPhysics->addDynamicObject(ptr, sMesh, {}, mass);
                mObject = mPhysics->getDynamicObject(ptr);
                ASSERT_NE(mObject, nullptr);
            }

            void step(int frames)
            {
                NoFrameStats stats;
                for (int i = 0; i < frames; ++i)
                {
                    // Skip the movement of actors, which needs a loaded cell. Objects are still simulated.
                    mPhysics->stepSimulation(sFrameDuration, true, {}, ++mFrame, stats);
                    mObject->updateRestPlace(sFrameDuration, false);
                }
            }

            void stepInWater(int frames)
            {
                for (int i = 0; i < frames; ++i)
                {
                    mObject->updateBuoyancy(0, Constants::GravityUnits, sFrameDuration);
                    step(1);
                }
            }
        };

        TEST_F(MWPhysicsDynamicObjectTest, resizedObjectKeepsItsMass)
        {
            for (const float scale : { 2.f, 0.5f, 1.f })
            {
                mObject->setScale(scale);
                mObject->setLinearVelocity({});
                mObject->applyImpulse(osg::Vec3f(20, 0, 0));
                EXPECT_NEAR(mObject->getLinearVelocity().x(), 20 / sMass, 0.01) << "scale " << scale;
            }
        }

        TEST_F(MWPhysicsDynamicObjectTest, flyingObjectHasNoRestPlace)
        {
            // It is thrown up, turns around in the air and falls
            mObject->setLinearVelocity(osg::Vec3f(0, 0, 300));
            step(120);
            EXPECT_LT(mObject->getSimulationPosition().z(), 0);
            EXPECT_FALSE(mObject->getRestPlace().has_value());
        }

        TEST_F(MWPhysicsDynamicObjectTest, objectPutToRestStaysThereUntilTouched)
        {
            step(60);
            const osg::Vec3f position(100, 200, 300);
            mObject->putToRest({ position, osg::Quat(0.5, osg::Vec3f(0, 0, 1)) });
            step(60);
            EXPECT_FALSE(mObject->isActive());
            EXPECT_LT((mObject->getSimulationPosition() - position).length(), 0.01);
            ASSERT_TRUE(mObject->getRestPlace().has_value());
            EXPECT_LT((mObject->getRestPlace()->mPosition - position).length(), 0.01);

            mObject->applyImpulse(osg::Vec3f(1, 0, 0));
            step(30);
            EXPECT_LT(mObject->getSimulationPosition().z(), position.z() - 10);
            // Falling from there does not change the place it returns to
            EXPECT_LT((mObject->getRestPlace()->mPosition - position).length(), 0.01);
        }

        TEST_F(MWPhysicsDynamicObjectTest, fallsAsFastAsActors)
        {
            step(120);
            // A little air resistance is expected
            EXPECT_NEAR(mObject->getLinearVelocity().z(), -2 * Constants::GravityUnits, 150);
        }

        TEST_F(MWPhysicsDynamicObjectTest, hitDoesNotLaunchLightObject)
        {
            const osg::Vec3f center = mObject->getCenterPosition();
            for (const float mass : { 0.1f, 2.f, 50.f })
            {
                addObject(mass);
                mPhysics->applyMeleeHitToDynamicObjects(
                    center - osg::Vec3f(20, 0, 0), osg::Vec3f(1, 0, 0), 100, 1, sNoObstacle);
                EXPECT_GT(mObject->getLinearVelocity().length(), 50) << "mass " << mass;
                EXPECT_LT(mObject->getLinearVelocity().length(), 550) << "mass " << mass;
            }
        }

        TEST_F(MWPhysicsDynamicObjectTest, projectileFliesThroughObjectAndNudgesIt)
        {
            const osg::Vec3f center = mObject->getCenterPosition();
            // Fast enough to pass it within one step, and slow enough to touch it in several
            for (const float speed : { 3000.f, 300.f })
            {
                addObject(sMass);
                const int id = mPhysics->addProjectile({}, center - osg::Vec3f(20, 0, 0), sMesh, false);
                Projectile* const projectile = mPhysics->getProjectile(id);
                projectile->setVelocity(osg::Vec3f(speed, 0, 0));
                step(12);
                EXPECT_TRUE(projectile->isActive()) << "speed " << speed;
                EXPECT_NEAR(projectile->getSimulationPosition().x(), center.x() - 20 + speed / 5, speed / 50);
                EXPECT_GT(mObject->getLinearVelocity().x(), 50) << "speed " << speed;
                EXPECT_LT(mObject->getLinearVelocity().x(), 110) << "speed " << speed;
                mPhysics->removeProjectile(id);
            }
        }

        TEST_F(MWPhysicsDynamicObjectTest, lightObjectFloatsAndSettles)
        {
            addObject(0.1f);
            mObject->teleport(osg::Vec3f(0, 0, -100));
            stepInWater(1800);
            EXPECT_NEAR(mObject->getCenterPosition().z(), 0, 10);
            EXPECT_FALSE(mObject->isActive());
        }

        TEST_F(MWPhysicsDynamicObjectTest, heavyObjectSinksSlowly)
        {
            mObject->teleport(osg::Vec3f(0, 0, -100));
            stepInWater(180);
            EXPECT_LT(mObject->getSimulationPosition().z(), -200);
            EXPECT_LT(mObject->getLinearVelocity().z(), -50);
            EXPECT_GT(mObject->getLinearVelocity().z(), -300);
        }

        TEST_F(MWPhysicsDynamicObjectTest, sleepingObjectStaysUnderWater)
        {
            addObject(0.1f);
            mObject->putToRest({ osg::Vec3f(0, 0, -100), osg::Quat() });
            stepInWater(60);
            EXPECT_FALSE(mObject->isActive());
            EXPECT_NEAR(mObject->getSimulationPosition().z(), -100, 0.01);
        }

        TEST_F(MWPhysicsDynamicObjectTest, releasedObjectHasLimitedSpeed)
        {
            const osg::Vec3f center = mObject->getCenterPosition();
            ASSERT_TRUE(mPhysics->grabObject(center - osg::Vec3f(50, 0, 0), osg::Vec3f(1, 0, 0), 100, sNoObstacle));
            mPhysics->updateGrabbedObject(center + osg::Vec3f(0, 300, 0));
            EXPECT_GT(mObject->getLinearVelocity().length(), 1000);
            mPhysics->releaseGrabbedObject();
            EXPECT_NEAR(mObject->getLinearVelocity().length(), 700, 1);
        }

        TEST_F(MWPhysicsDynamicObjectTest, heldObjectHasNoRestPlace)
        {
            for (int i = 0; i < 60; ++i)
            {
                mObject->setLinearVelocity({});
                mObject->updateRestPlace(sFrameDuration, true);
            }
            EXPECT_FALSE(mObject->getRestPlace().has_value());
        }
    }
}

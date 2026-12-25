#include <components/resource/physicsshape.hpp>

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>

#include <gtest/gtest.h>

namespace Resource
{
    namespace
    {
        std::shared_ptr<PhysicsShape> makeShape()
        {
            JPH::MutableCompoundShapeSettings settings;
            settings.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), new JPH::BoxShape(JPH::Vec3(10, 10, 10)));
            auto shape = std::make_shared<PhysicsShape>();
            shape->mCollisionShape = settings.Create().Get();
            return shape;
        }

        JPH::MutableCompoundShape& getCompound(const PhysicsShape& shape)
        {
            return static_cast<JPH::MutableCompoundShape&>(*shape.mCollisionShape);
        }

        TEST(ResourcePhysicsShapeTest, movingPartOfAnimatedInstanceShouldNotAffectOthers)
        {
            const std::shared_ptr<PhysicsShape> source = makeShape();
            source->mAnimatedShapes.emplace(1, 0);
            const auto first = makeInstance(source);
            const auto second = makeInstance(source);

            getCompound(*first).ModifyShape(0, JPH::Vec3(0, 0, 500), JPH::Quat::sIdentity());

            EXPECT_FLOAT_EQ(first->mCollisionShape->GetLocalBounds().GetCenter().GetZ(), 500);
            EXPECT_FLOAT_EQ(second->mCollisionShape->GetLocalBounds().GetCenter().GetZ(), 0);
            EXPECT_FLOAT_EQ(source->mCollisionShape->GetLocalBounds().GetCenter().GetZ(), 0);
            // The part itself, which may be a large mesh, is not copied
            EXPECT_EQ(getCompound(*first).GetSubShape(0).mShape, getCompound(*second).GetSubShape(0).mShape);
        }

        TEST(ResourcePhysicsShapeTest, staticInstancesShouldShareTheShape)
        {
            const std::shared_ptr<PhysicsShape> source = makeShape();
            EXPECT_EQ(makeInstance(source)->mCollisionShape, source->mCollisionShape);
        }
    }
}

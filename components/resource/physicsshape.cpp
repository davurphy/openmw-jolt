#include "physicsshape.hpp"

#include <stdexcept>
#include <string>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>

#include <components/debug/debuglog.hpp>

namespace Resource
{
    PhysicsShape::PhysicsShape(const PhysicsShape& other)
        : mCollisionShape(other.mCollisionShape)
        , mAvoidCollisionShape(other.mAvoidCollisionShape)
        , mCollisionBox(other.mCollisionBox)
        , mAnimatedShapes(other.mAnimatedShapes)
        , mCollisionSwitches(other.mCollisionSwitches)
        , mFileName(other.mFileName)
        , mFileHash(other.mFileHash)
        , mVisualCollisionType(other.mVisualCollisionType)
    {
    }

    std::shared_ptr<PhysicsShapeInstance> makeInstance(std::shared_ptr<const PhysicsShape> source)
    {
        return std::make_shared<PhysicsShapeInstance>(std::move(source));
    }

    PhysicsShapeInstance::PhysicsShapeInstance(std::shared_ptr<const PhysicsShape> source)
        : PhysicsShape(*source)
        , mSource(std::move(source))
    {
        // Animation moves the parts of the shape, so each instance needs its own. The parts themselves stay shared.
        if (isAnimated() && mCollisionShape != nullptr
            && mCollisionShape->GetSubType() == JPH::EShapeSubType::MutableCompound)
            mCollisionShape = static_cast<const JPH::MutableCompoundShape&>(*mCollisionShape).Clone().GetPtr();
    }
}

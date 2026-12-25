#include "dynamicobject.hpp"
#include "collisionshapeconfig.hpp"
#include "joltlayers.hpp"
#include "mtphysics.hpp"
#include "physicssystem.hpp"

#include <algorithm>
#include <cmath>

#include <components/debug/debuglog.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>
#include <components/physicshelpers/collisionobject.hpp>
#include <components/resource/physicsshape.hpp>

// Jolt/Jolt.h must be included before any other Jolt header
#include <Jolt/Jolt.h>

#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>

namespace MWPhysics
{
    // Helper function to create a convex shape from a mesh shape for dynamic objects
    // Jolt's MeshShape cannot collide with other MeshShapes or HeightfieldShapes,
    // so we need to use a convex shape for dynamic objects.
    // The shapeType parameter determines what kind of convex shape to create.
    static JPH::Ref<JPH::Shape> createConvexShapeFromMesh(const JPH::Shape* meshShape, DynamicShapeType shapeType)
    {
        // Get the local bounds of the mesh shape
        JPH::AABox bounds = meshShape->GetLocalBounds();
        JPH::Vec3 halfExtents = bounds.GetExtent();
        // The bounds are relative to the centre of mass. Many models do not have their origin in the middle, so the
        // new shape has to be placed around the middle of the mesh rather than around the origin.
        const JPH::Vec3 center = bounds.GetCenter() + meshShape->GetCenterOfMass();

        // Ensure minimum size to avoid degenerate shapes
        const float minSize = 1.0f;
        halfExtents = JPH::Vec3::sMax(halfExtents, JPH::Vec3::sReplicate(minSize));

        JPH::ShapeSettings::ShapeResult result;
        const float convexRadius = 0.05f;

        switch (shapeType)
        {
            case DynamicShapeType::Sphere:
            {
                // Use the maximum extent as radius for a sphere that contains the object
                float radius = std::max({ halfExtents.GetX(), halfExtents.GetY(), halfExtents.GetZ() });
                JPH::SphereShapeSettings sphereSettings(radius);
                result = sphereSettings.Create();
                break;
            }
            case DynamicShapeType::Capsule:
            {
                // Capsule: use average of X/Y as radius, Z as half-height
                float radius = (halfExtents.GetX() + halfExtents.GetY()) * 0.5f;
                float halfHeight = halfExtents.GetZ();
                // Capsule half-height is the cylinder part only, not including the caps
                float cylinderHalfHeight = std::max(halfHeight - radius, 0.01f);
                JPH::CapsuleShape* capsule = new JPH::CapsuleShape(cylinderHalfHeight, radius);
                // Jolt creates capsules along Y-axis by default, rotate 90 degrees around X to align with Z (vertical
                // in OpenMW)
                JPH::Quat shapeRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), JPH::DegreesToRadians(90.0f));
                return new JPH::RotatedTranslatedShape(center, shapeRotation, capsule);
            }
            case DynamicShapeType::Cylinder:
            {
                // Cylinder: use average of X/Y as radius, Z as half-height
                float radius = (halfExtents.GetX() + halfExtents.GetY()) * 0.5f;
                float halfHeight = halfExtents.GetZ();
                JPH::CylinderShape* cylinder = new JPH::CylinderShape(halfHeight, radius, convexRadius);
                // Jolt creates cylinders along Y-axis by default, rotate 90 degrees around X to align with Z (vertical
                // in OpenMW)
                JPH::Quat shapeRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), JPH::DegreesToRadians(90.0f));
                return new JPH::RotatedTranslatedShape(center, shapeRotation, cylinder);
            }
            case DynamicShapeType::Box:
            default:
            {
                JPH::BoxShapeSettings boxSettings(halfExtents, convexRadius);
                result = boxSettings.Create();
                break;
            }
        }

        if (result.HasError())
        {
            Log(Debug::Warning) << "Failed to create shape for dynamic object: " << result.GetError();
            return nullptr;
        }

        return new JPH::RotatedTranslatedShape(center, JPH::Quat::sIdentity(), result.Get());
    }

    // Does the object float? The volume is that of the simple shape, not of the material, so this is only a rough
    // guess. With this limit bread, buckets, baskets and most bottles and bowls float. Metal, gems, keys and tools
    // sink.
    static bool isLightForItsSize(float mass, float volume)
    {
        constexpr float maxFloatingDensity = 0.0005f;
        return mass < volume * maxFloatingDensity;
    }

    DynamicObject::DynamicObject(const MWWorld::Ptr& ptr, std::shared_ptr<Resource::PhysicsShapeInstance> shapeInstance,
        osg::Quat rotation, float mass, PhysicsTaskScheduler* scheduler, PhysicsSystem* physicsSystem,
        DynamicShapeType shapeType)
        : PtrHolder(ptr, ptr.getRefData().getPosition().asVec3())
        , mShapeInstance(std::move(shapeInstance))
        , mMass(mass)
        , mScale(ptr.getCellRef().getScale(), ptr.getCellRef().getScale(), ptr.getCellRef().getScale())
        , mTaskScheduler(scheduler)
        , mPhysicsSystem(physicsSystem)
        , mStartPlace{ ptr.getRefData().getPosition().asVec3(), rotation }
    {
        // For dynamic objects, we need to use a convex shape instead of a mesh shape.
        // Jolt's MeshShape cannot collide with other MeshShapes or HeightfieldShapes,
        // which means dynamic objects using mesh shapes would pass through terrain and walls.
        JPH::Ref<JPH::Shape> convexShape
            = createConvexShapeFromMesh(mShapeInstance->mCollisionShape.GetPtr(), shapeType);
        if (!convexShape)
        {
            Log(Debug::Error) << "Failed to create convex shape for dynamic object: " << ptr.getCellRef().getRefId();
            return;
        }

        mBasePhysicsShape = convexShape;
        mFloats = isLightForItsSize(mass, convexShape->GetVolume());
        mUsesScaledShape = !(mScale.x() == 1.0f && mScale.y() == 1.0f && mScale.z() == 1.0f);

        JPH::Shape* finalShape = mUsesScaledShape
            ? new JPH::ScaledShape(mBasePhysicsShape.GetPtr(), Misc::Convert::toJolt<JPH::Vec3>(mScale))
            : mBasePhysicsShape.GetPtr();

        // Create as Dynamic body in DYNAMIC_WORLD layer
        JPH::BodyCreationSettings bodyCreationSettings = PhysicsSystemHelpers::makePhysicsBodySettings(
            finalShape, mPosition, rotation, Layers::DYNAMIC_WORLD, JPH::EMotionType::Dynamic);

        // Configure physics properties for realistic behavior
        bodyCreationSettings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        bodyCreationSettings.mMassPropertiesOverride.mMass = mass;

        // Enable gravity (default gravity factor is 1.0)
        bodyCreationSettings.mGravityFactor = 1.0f;

        // Set reasonable damping to prevent infinite rolling/sliding
        bodyCreationSettings.mLinearDamping = 0.1f;
        bodyCreationSettings.mAngularDamping = 0.2f;

        // Jolt's default limit is meant for metres and far too low for falling
        bodyCreationSettings.mMaxLinearVelocity = -Constants::MaxFallSpeed;

        // Set friction and restitution for realistic collisions
        bodyCreationSettings.mFriction = 0.5f;
        bodyCreationSettings.mRestitution = 0.3f;

        // Use LinearCast motion quality for continuous collision detection
        // This prevents objects from tunneling through walls, floors, and terrain
        bodyCreationSettings.mMotionQuality = JPH::EMotionQuality::LinearCast;

        // Allow sleeping when at rest to save performance
        bodyCreationSettings.mAllowSleeping = true;

        mPhysicsBody = mTaskScheduler->createPhysicsBody(bodyCreationSettings);
        if (mPhysicsBody != nullptr)
        {
            mPhysicsBody->SetUserData(reinterpret_cast<uintptr_t>(this));

            // Add to world and activate it
            mTaskScheduler->addCollisionObject(mPhysicsBody, true);
        }
    }

    DynamicObject::~DynamicObject()
    {
        if (mPhysicsBody != nullptr)
        {
            // Clear UserData before destroying to prevent dangling pointer access
            mPhysicsBody->SetUserData(0);
            mTaskScheduler->removeCollisionObject(mPhysicsBody);
            mTaskScheduler->destroyCollisionObject(mPhysicsBody);
        }
    }

    const Resource::PhysicsShapeInstance* DynamicObject::getShapeInstance() const
    {
        return mShapeInstance.get();
    }

    void DynamicObject::setScale(float scale)
    {
        std::unique_lock<std::mutex> lock(mMutex);

        // Body may have been removed during cell unload
        if (mPhysicsBody == nullptr)
            return;

        osg::Vec3f newScale = { scale, scale, scale };
        if (mScale != newScale)
        {
            mScale = newScale;

            // Update the shape
            JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
            JPH::ScaledShape* newShape;
            JPH::ShapeRefC shapeRef = mPhysicsBody->GetShape();

            if (!mUsesScaledShape)
            {
                newShape = new JPH::ScaledShape(shapeRef.GetPtr(), Misc::Convert::toJolt<JPH::Vec3>(mScale));
            }
            else
            {
                const JPH::ScaledShape* bodyShape = static_cast<const JPH::ScaledShape*>(shapeRef.GetPtr());
                const JPH::Shape* innerShape = bodyShape->GetInnerShape();
                newShape = new JPH::ScaledShape(innerShape, Misc::Convert::toJolt<JPH::Vec3>(mScale));
            }

            mUsesScaledShape = true;
            bodyInterface.SetShape(getPhysicsBody(), newShape, false, JPH::EActivation::Activate);

            // Keep the mass. The one Jolt would calculate from the volume is far too high in game units.
            JPH::MassProperties massProperties = newShape->GetMassProperties();
            massProperties.ScaleToMass(mMass);
            JPH::BodyLockWrite lockBody(mTaskScheduler->getBodyLockInterface(), getPhysicsBody());
            if (lockBody.Succeeded())
                lockBody.GetBody().GetMotionProperties()->SetMassProperties(JPH::EAllowedDOFs::All, massProperties);
        }
    }

    osg::Vec3f DynamicObject::getSimulationPosition() const
    {
        if (mPhysicsBody == nullptr)
            return mPosition;
        JPH::BodyLockRead lock(mTaskScheduler->getBodyLockInterface(), getPhysicsBody());
        if (lock.Succeeded())
        {
            const JPH::Body& body = lock.GetBody();
            return Misc::Convert::toOsg(body.GetPosition());
        }
        return mPosition;
    }

    osg::Vec3f DynamicObject::getCenterPosition() const
    {
        if (mPhysicsBody == nullptr)
            return mPosition;
        return Misc::Convert::toOsg(mTaskScheduler->getBodyInterface().GetCenterOfMassPosition(getPhysicsBody()));
    }

    void DynamicObject::teleport(const osg::Vec3f& position)
    {
        if (mPhysicsBody == nullptr)
            return;
        mStillTime = 0.0f;
        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        bodyInterface.SetLinearAndAngularVelocity(getPhysicsBody(), JPH::Vec3::sZero(), JPH::Vec3::sZero());
        bodyInterface.SetPosition(
            getPhysicsBody(), Misc::Convert::toJolt<JPH::RVec3>(position), JPH::EActivation::Activate);
    }

    void DynamicObject::setRotation(const osg::Quat& rotation)
    {
        if (mPhysicsBody == nullptr)
            return;
        mTaskScheduler->getBodyInterface().SetRotation(
            getPhysicsBody(), Misc::Convert::toJolt(rotation), JPH::EActivation::Activate);
    }

    void DynamicObject::updateRestPlace(float dt, bool held)
    {
        // Long enough to leave out the moment at which a thrown object turns around in the air
        constexpr float minStillTime = 0.5f;
        constexpr float maxSpeed = 10.0f;

        if (mPhysicsBody == nullptr)
            return;

        if (held)
        {
            mStillTime = 0.0f;
            return;
        }

        if (!isActive())
        {
            if (mStillTime >= minStillTime)
                return; // nothing has changed
            mStillTime = minStillTime;
        }
        else if (getLinearVelocity().length2() < maxSpeed * maxSpeed)
            mStillTime += dt;
        else
            mStillTime = 0.0f;

        if (mStillTime >= minStillTime)
            mRestPlace = Place{ getSimulationPosition(), getSimulationRotation() };
    }

    void DynamicObject::putToRest(const Place& place)
    {
        if (mPhysicsBody == nullptr)
            return;
        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        bodyInterface.SetLinearAndAngularVelocity(getPhysicsBody(), JPH::Vec3::sZero(), JPH::Vec3::sZero());
        bodyInterface.SetPositionAndRotation(getPhysicsBody(), Misc::Convert::toJolt<JPH::RVec3>(place.mPosition),
            Misc::Convert::toJolt(place.mRotation), JPH::EActivation::DontActivate);
        bodyInterface.DeactivateBody(getPhysicsBody());
        mStillTime = 0.0f;
    }

    osg::Quat DynamicObject::getSimulationRotation() const
    {
        if (mPhysicsBody == nullptr)
            return osg::Quat();
        JPH::BodyLockRead lock(mTaskScheduler->getBodyLockInterface(), getPhysicsBody());
        if (lock.Succeeded())
        {
            const JPH::Body& body = lock.GetBody();
            return Misc::Convert::toOsg(body.GetRotation());
        }
        return osg::Quat();
    }

    void DynamicObject::applyImpulse(const osg::Vec3f& impulse)
    {
        if (mPhysicsBody == nullptr)
            return;

        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        bodyInterface.AddImpulse(getPhysicsBody(), Misc::Convert::toJolt<JPH::Vec3>(impulse));
    }

    void DynamicObject::push(const osg::Vec3f& direction, float speed)
    {
        constexpr float maxImpulse = 500.f;
        const float missingSpeed = speed - getLinearVelocity() * direction;
        if (missingSpeed > 0.f)
            applyImpulse(direction * std::min(missingSpeed * mMass, maxImpulse));
    }

    void DynamicObject::applyForce(const osg::Vec3f& force)
    {
        if (mPhysicsBody == nullptr)
            return;

        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        bodyInterface.AddForce(getPhysicsBody(), Misc::Convert::toJolt<JPH::Vec3>(force));
    }

    void DynamicObject::setLinearVelocity(const osg::Vec3f& velocity)
    {
        if (mPhysicsBody == nullptr)
            return;
        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        bodyInterface.SetLinearVelocity(getPhysicsBody(), Misc::Convert::toJolt<JPH::Vec3>(velocity));
    }

    osg::Vec3f DynamicObject::getLinearVelocity() const
    {
        if (mPhysicsBody == nullptr)
            return osg::Vec3f();
        JPH::BodyLockRead lock(mTaskScheduler->getBodyLockInterface(), getPhysicsBody());
        if (lock.Succeeded())
        {
            const JPH::Body& body = lock.GetBody();
            return Misc::Convert::toOsg(body.GetLinearVelocity());
        }
        return osg::Vec3f();
    }

    void DynamicObject::setAngularVelocity(const osg::Vec3f& velocity)
    {
        if (mPhysicsBody == nullptr)
            return;
        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        bodyInterface.SetAngularVelocity(getPhysicsBody(), Misc::Convert::toJolt<JPH::Vec3>(velocity));
    }

    void DynamicObject::applyRollingResistance(float dt)
    {
        // Jolt has no rolling resistance, so round objects would roll on for ever on ground that is almost flat.
        // With this they only roll on slopes steeper than about 1:25.
        constexpr float maxSlope = 0.04f;
        constexpr float maxVerticalSpeed = 50.0f; // faster than this it is falling, not rolling

        if (mPhysicsBody == nullptr)
            return;
        JPH::BodyLockWrite lock(mTaskScheduler->getBodyLockInterface(), getPhysicsBody());
        if (!lock.Succeeded() || !lock.GetBody().IsActive())
            return;
        JPH::Body& body = lock.GetBody();
        if (std::abs(body.GetLinearVelocity().GetZ()) > maxVerticalSpeed)
            return;

        // This balances the pull of gravity on a rolling cylinder on the steepest slope that should hold it
        const float radius = std::max(body.GetShape()->GetInnerRadius(), 1.0f);
        const float deceleration = 2.0f * Constants::GravityUnits * maxSlope / radius;
        const JPH::Vec3 velocity = body.GetAngularVelocity();
        const float speed = velocity.Length();
        if (speed > 0.0f)
            body.SetAngularVelocity(velocity * std::max(0.0f, 1.0f - deceleration * dt / speed));
    }

    bool DynamicObject::isActive() const
    {
        if (mPhysicsBody == nullptr)
            return false;
        JPH::BodyLockRead lock(mTaskScheduler->getBodyLockInterface(), getPhysicsBody());
        if (lock.Succeeded())
        {
            return lock.GetBody().IsActive();
        }
        return false;
    }

    void DynamicObject::activate()
    {
        if (mPhysicsBody == nullptr)
            return;
        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        bodyInterface.ActivateBody(getPhysicsBody());
    }

    bool DynamicObject::onContactValidate(const JPH::Body& withBody)
    {
        // Allow all collisions for dynamic objects
        return true;
    }

    void DynamicObject::onContactAdded(
        const JPH::Body& withBody, const JPH::ContactManifold& inManifold, JPH::ContactSettings& ioSettings)
    {
        // Nothing to do, Jolt handles the physics response
    }

    void DynamicObject::updateBuoyancy(float waterHeight, float gravity, float dt)
    {
        if (mPhysicsBody == nullptr)
            return;

        // More than 1 rises, less than 1 sinks
        const float buoyancy = mFloats ? 1.2f : 0.5f;
        constexpr float linearDrag = 0.5f;
        constexpr float angularDrag = 0.05f;

        bool wasInWater = false;
        {
            // BodyInterface::ApplyBuoyancyImpulse would wake up everything that lies under water, and keep it awake
            JPH::BodyLockWrite lock(mTaskScheduler->getBodyLockInterface(), getPhysicsBody());
            if (!lock.Succeeded() || !lock.GetBody().IsActive())
                return;
            wasInWater = lock.GetBody().ApplyBuoyancyImpulse(JPH::RVec3(0, 0, waterHeight), JPH::Vec3::sAxisZ(),
                buoyancy, linearDrag, angularDrag, JPH::Vec3::sZero(), JPH::Vec3(0, 0, -gravity), dt);
        }

        mInWater = wasInWater;

        if (mInWater)
        {
            osg::Vec3f position = getCenterPosition();
            mSubmersionDepth = waterHeight - position.z();
        }
        else
        {
            mSubmersionDepth = 0.0f;
        }
    }
}

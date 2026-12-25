#ifndef OPENMW_MWPHYSICS_DYNAMICOBJECT_H
#define OPENMW_MWPHYSICS_DYNAMICOBJECT_H

#include "collisionshapeconfig.hpp"
#include "ptrholder.hpp"

#include <osg/Node>

#include <mutex>
#include <optional>

namespace Resource
{
    class PhysicsShapeInstance;
}

namespace MWPhysics
{
    class PhysicsTaskScheduler;
    class PhysicsSystem;

    // A dynamic physics object that responds to gravity and collisions
    // Used for Oblivion-style item physics (items that can be pushed around)
    class DynamicObject final : public PtrHolder
    {
    public:
        DynamicObject(const MWWorld::Ptr& ptr, std::shared_ptr<Resource::PhysicsShapeInstance> shapeInstance,
            osg::Quat rotation, float mass, PhysicsTaskScheduler* scheduler, PhysicsSystem* physicsSystem,
            DynamicShapeType shapeType = DynamicShapeType::Box);
        ~DynamicObject() override;

        struct Place
        {
            osg::Vec3f mPosition;
            osg::Quat mRotation;
        };

        const Resource::PhysicsShapeInstance* getShapeInstance() const;

        void setScale(float scale);

        // Get the current position of the object's origin (from Jolt)
        osg::Vec3f getSimulationPosition() const override;

        // Get the current position of the middle of the object (from Jolt)
        osg::Vec3f getCenterPosition() const;

        // Move the object from outside the simulation, for example from a script. It stops moving.
        void teleport(const osg::Vec3f& position);
        void setRotation(const osg::Quat& rotation);

        // Remember the current place if the object has been lying still for a while. To be called once per frame.
        void updateRestPlace(float dt, bool held);

        // The last place where the object lay still, if it did since it was added
        const std::optional<Place>& getRestPlace() const { return mRestPlace; }

        // The place where the object was when it was added
        const Place& getStartPlace() const { return mStartPlace; }

        // Move the object to the given place and leave it there until something touches it
        void putToRest(const Place& place);

        // Get the current simulation rotation (from Jolt)
        osg::Quat getSimulationRotation() const;

        // Apply an impulse to the object (for pushing/hitting)
        void applyImpulse(const osg::Vec3f& impulse);

        // Bring the object up to the given speed in a direction. Does nothing if it already moves that fast, so it can
        // be called on every contact. Heavy objects speed up slowly.
        void push(const osg::Vec3f& direction, float speed);

        // Apply a force to the object (continuous push)
        void applyForce(const osg::Vec3f& force);

        // Set linear velocity directly
        void setLinearVelocity(const osg::Vec3f& velocity);

        // Get linear velocity
        osg::Vec3f getLinearVelocity() const;

        // Set angular velocity directly
        void setAngularVelocity(const osg::Vec3f& velocity);

        // Slow down the rolling of an object that lies on something. To be called once per physics step.
        void applyRollingResistance(float dt);

        // Check if the object is currently active (moving)
        bool isActive() const;

        // Wake up the object (make it active for simulation)
        void activate();

        // Contact callbacks
        void onContactAdded(const JPH::Body& withBody, const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings) override;
        bool onContactValidate(const JPH::Body& withBody) override;

        // Get mass
        float getMass() const { return mMass; }

        // Let the object float or sink. To be called once per physics step. Does nothing if it is asleep.
        void updateBuoyancy(float waterHeight, float gravity, float dt);
        bool isInWater() const { return mInWater; }
        float getSubmersionDepth() const { return mSubmersionDepth; }

        // Water zone tracking - indicates object is near enough to water to need buoyancy checks
        bool isInWaterZone() const { return mInWaterZone; }
        void setInWaterZone(bool inZone) { mInWaterZone = inZone; }

    private:
        std::shared_ptr<Resource::PhysicsShapeInstance> mShapeInstance;
        JPH::Ref<JPH::Shape> mBasePhysicsShape;
        float mMass;
        osg::Vec3f mScale;
        bool mUsesScaledShape = false;
        mutable std::mutex mMutex;
        PhysicsTaskScheduler* mTaskScheduler;
        PhysicsSystem* mPhysicsSystem;

        Place mStartPlace;
        std::optional<Place> mRestPlace;
        float mStillTime = 0.0f;

        // Buoyancy state
        bool mFloats = true;
        bool mInWater = false;
        bool mInWaterZone = false; // Under water or close above it, needs buoyancy checks
        float mSubmersionDepth = 0.0f;
    };
}

#endif

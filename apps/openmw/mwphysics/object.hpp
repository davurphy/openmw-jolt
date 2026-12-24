#ifndef OPENMW_MWPHYSICS_OBJECT_H
#define OPENMW_MWPHYSICS_OBJECT_H

#include "ptrholder.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <type_traits>

#include <osg/Matrixf>

namespace Resource
{
    class PhysicsShapeInstance;
}

namespace MWPhysics
{
    class PhysicsTaskScheduler;

    enum ScriptedCollisionType : std::uint8_t
    {
        ScriptedCollisionType_Actor = 1,
        // Note that this isn't 3, colliding with a player doesn't count as colliding with an actor
        ScriptedCollisionType_Player = 2
    };

    using GetNodeTransformRelativeToBase
        = std::function<std::optional<osg::Matrixf>(const MWWorld::Ptr& ptr, int nifRecordIndex)>;

    using IsNodeIntersectionDisabled = std::function<bool(const MWWorld::Ptr& ptr, int nifRecordIndex)>;

    class Object final : public PtrHolder
    {
    public:
        Object(const MWWorld::Ptr& ptr, std::shared_ptr<Resource::PhysicsShapeInstance> shapeInstance,
            osg::Quat rotation, int collisionType, PhysicsTaskScheduler* scheduler);
        ~Object() override;

        const std::shared_ptr<Resource::PhysicsShapeInstance>& getShapeInstance() const;
        void setScale(float scale);
        void setRotation(osg::Quat quat);
        void updatePosition();
        void commitPositionChange();
        osg::Matrixd getTransform() const;
        /// Return solid flag. Not used by the object itself, true by default.
        bool isSolid() const;
        void setSolid(bool solid);
        bool isAnimated() const;
        /// @brief update object shape
        /// @return true if shape changed
        bool animateCollisionShapes(const GetNodeTransformRelativeToBase& getNodeTransform,
            const IsNodeIntersectionDisabled& isNodeIntersectionDisabled);
        bool collidedWith(ScriptedCollisionType type) const;
        void addCollision(ScriptedCollisionType type);

        bool isScaleIdentity() const { return mScale == osg::Vec3f(1.0f, 1.0f, 1.0f); }

    private:
        struct alignas(std::uint64_t) ScriptedCollisionState
        {
            std::uint32_t mFrame = 0;
            std::uint32_t mFlags = 0;
        };
        static_assert(sizeof(ScriptedCollisionState) == sizeof(std::uint64_t));
        static_assert(std::has_unique_object_representations_v<ScriptedCollisionState>);

        std::shared_ptr<Resource::PhysicsShapeInstance> mShapeInstance;
        JPH::Ref<JPH::Shape> mBasePhysicsShape;
        bool mSolid;
        osg::Vec3f mScale;
        osg::Vec3f mPosition;
        osg::Quat mRotation;
        bool mUsesScaledShape = false;
        bool mScaleUpdatePending = false;
        bool mTransformUpdatePending = false;
        mutable std::mutex mPositionMutex;
        PhysicsTaskScheduler* mTaskScheduler;
        std::atomic<ScriptedCollisionState> mScriptedCollisions{ ScriptedCollisionState{} };
    };
}

#endif

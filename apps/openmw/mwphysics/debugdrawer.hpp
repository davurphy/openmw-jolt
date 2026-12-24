#ifndef OPENMW_MWPHYSICS_DEBUGDRAWER_H
#define OPENMW_MWPHYSICS_DEBUGDRAWER_H

#include <functional>
#include <memory>

namespace JPH
{
    class PhysicsSystem;
}

namespace osg
{
    class Vec3f;
}

namespace MWPhysics
{
    /// Draws collision shapes and contacts. Implemented by the renderer to keep physics independent from it.
    class DebugDrawer
    {
    public:
        virtual ~DebugDrawer() = default;

        virtual void setDebugMode(bool enabled) = 0;

        /// Redraw the current state of the physics system.
        virtual void step() = 0;

        virtual void addCollision(const osg::Vec3f& position, const osg::Vec3f& normal) = 0;
    };

    /// Jolt's allocator has to be registered before a drawer is created, so the physics system creates it on its own.
    using DebugDrawerFactory = std::function<std::unique_ptr<DebugDrawer>(JPH::PhysicsSystem& physicsSystem)>;
}

#endif

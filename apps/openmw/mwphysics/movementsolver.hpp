#ifndef OPENMW_MWPHYSICS_MOVEMENTSOLVER_H
#define OPENMW_MWPHYSICS_MOVEMENTSOLVER_H

#include <osg/Vec3f>

#include <components/misc/constants.hpp>

namespace JPH
{
    class PhysicsSystem;
}

namespace MWWorld
{
    class Ptr;
}

namespace MWPhysics
{
    /// Vector projection
    static inline osg::Vec3f project(const osg::Vec3f& u, const osg::Vec3f& v)
    {
        return v * (u * v);
    }

    /// Vector rejection
    static inline osg::Vec3f reject(const osg::Vec3f& direction, const osg::Vec3f& planeNormal)
    {
        return direction - project(direction, planeNormal);
    }

    template <class Vec3>
    static bool isWalkableSlope(const Vec3& normal)
    {
        static const float sMaxSlopeCos = std::cos(osg::DegreesToRadians(Constants::sMaxSlope));
        return (normal.z() > sMaxSlopeCos);
    }

    class Actor;
    struct ActorFrameData;
    struct WorldFrameData;

    class MovementSolver
    {
    public:
        static osg::Vec3f traceDown(const MWWorld::Ptr& ptr, const osg::Vec3f& position, Actor* actor,
            JPH::PhysicsSystem* collisionWorld, float maxHeight);
        /// Works out where the actor is after a step. It changes nothing but \a actor: the items the actor pushed and
        /// the objects it walked into are noted there.
        static void move(ActorFrameData& actor, float time, const JPH::PhysicsSystem* physicsSystem,
            const WorldFrameData& worldData);
        /// Pushes the items and tells the scripts of the objects that move() noted, and clears the notes
        static void applyContacts(ActorFrameData& actor, const JPH::PhysicsSystem* physicsSystem);
        /// Moves \a actor out of what it is stuck in. Like move(), it changes nothing but \a actor.
        static void unstuck(ActorFrameData& actor, const JPH::PhysicsSystem* physicsSystem);
    };
}

#endif

#ifndef OPENMW_MWPHYSICS_STANCE_H
#define OPENMW_MWPHYSICS_STANCE_H

#include <osg/Vec3f>

namespace MWPhysics
{
    /// What the movement solver knows about the size of the shape an actor has at the moment.
    ///
    /// An actor's place in the world is where its feet are, while the solver works with the middle of the shape. For
    /// compatibility with vanilla assets the distance between the two is the vertical half extent of the shape, not
    /// the shape's own translation (Actor::getScaledMeshTranslation). Everything that depends on this is here, so
    /// that an actor with another stance, such as crouching, only needs another one of these.
    class ActorStance
    {
    public:
        explicit ActorStance(float halfHeight)
            : mHalfHeight(halfHeight)
        {
        }

        float halfHeight() const { return mHalfHeight; }

        /// From the actor's feet to the middle of its shape
        osg::Vec3f centreOffset() const { return osg::Vec3f(0.0f, 0.0f, mHalfHeight); }

        float centreFromFeet(float feetZ) const { return feetZ + mHalfHeight; }

        float feetFromCentre(float centreZ) const { return centreZ - mHalfHeight; }

        float topFromCentre(float centreZ) const { return centreZ + mHalfHeight; }

        /// How far a point at height \a z is above the feet of an actor whose middle is at \a centreZ
        float heightAboveFeet(float z, float centreZ) const { return z - centreZ + mHalfHeight; }

    private:
        float mHalfHeight;
    };
}

#endif

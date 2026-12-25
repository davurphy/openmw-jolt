#ifndef OPENMW_MWPHYSICS_CONTACTCOLLECTIONCALLBACK_H
#define OPENMW_MWPHYSICS_CONTACTCOLLECTIONCALLBACK_H

#include <components/misc/convert.hpp>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>

#include <osg/Vec3f>

#include <algorithm>
#include <cmath>

namespace MWPhysics
{
    // Adds up all contacts of an actor to find the way out of everything it is stuck in.
    // This must not update the early out fraction, or Jolt skips every contact shallower than the deepest one so far.
    class ContactCollectionCallback : public JPH::CollideShapeCollector
    {
    public:
        explicit ContactCollectionCallback(const osg::Vec3f& velocity)
            : mVelocity(Misc::Convert::toJolt<JPH::Vec3>(velocity))
        {
        }

        virtual void AddHit(const JPH::CollideShapeResult& inResult) override
        {
            // ignore overlap if we're moving in the same direction as it would push us out (don't change this to
            // >=, that would break detection when not moving)
            JPH::Vec3 worldSpaceNormal = -inResult.mPenetrationAxis.Normalized();
            if (worldSpaceNormal.Dot(mVelocity) > 0.0)
                return;

            auto delta = worldSpaceNormal * inResult.mPenetrationDepth;
            mContactSum += delta;
            mMaxX = std::max(std::abs(delta.GetX()), mMaxX);
            mMaxY = std::max(std::abs(delta.GetY()), mMaxY);
            mMaxZ = std::max(std::abs(delta.GetZ()), mMaxZ);
            if (-inResult.mPenetrationDepth < mDistance)
            {
                mDistance = -inResult.mPenetrationDepth;
                mNormal = worldSpaceNormal;
                mDelta = delta;
            }
        }

        float mMaxX = 0.0;
        float mMaxY = 0.0;
        float mMaxZ = 0.0;
        JPH::Vec3 mContactSum{ 0.0, 0.0, 0.0 };
        JPH::Vec3 mNormal{ 0.0, 0.0, 0.0 }; // points towards "me"
        JPH::Vec3 mDelta{ 0.0, 0.0, 0.0 }; // points towards "me"
        float mDistance = 0.0; // negative or zero

    protected:
        JPH::Vec3 mVelocity;
    };
}

#endif

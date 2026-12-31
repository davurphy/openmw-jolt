#include "movementsolver.hpp"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>

#include <components/debug/debuglog.hpp>
#include <components/misc/convert.hpp>

#include "actor.hpp"
#include "constants.hpp"
#include "contactcollectioncallback.hpp"
#include "dynamicobject.hpp"
#include "joltfilters.hpp"
#include "joltlayers.hpp"
#include "object.hpp"
#include "physicssystem.hpp"
#include "projectile.hpp"
#include "stepper.hpp"
#include "trace.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace MWPhysics
{
    static bool isDynamicObjectLayer(JPH::ObjectLayer layer)
    {
        return layer == Layers::DYNAMIC_WORLD;
    }

    // Push a movable object that an actor walks into, up to the actor's own speed
    static void pushDynamicObject(
        JPH::BodyID hitBodyID, const osg::Vec3f& velocity, const JPH::PhysicsSystem* physicsSystem)
    {
        osg::Vec3f direction(velocity.x(), velocity.y(), 0.f);
        const float speed = direction.normalize();
        if (speed < 1.f)
            return;

        DynamicObject* object = nullptr;
        {
            // The body may have been removed since the trace; the lock fails then
            JPH::BodyLockRead lock(physicsSystem->GetBodyLockInterface(), hitBodyID);
            if (!lock.Succeeded() || !isDynamicObjectLayer(lock.GetBody().GetObjectLayer()))
                return;
            object = Misc::Convert::toPointerFromUserData<DynamicObject>(lock.GetBody().GetUserData());
        }

        // Objects are only destroyed while no simulation is running, so this is safe after the lock is released, which
        // it must be because push() takes the same lock.
        if (object != nullptr)
            object->push(direction, speed);
    }

    namespace
    {
        // The questions the solver asks about how an actor moves. An actor can cross its swim level within a step, so
        // the questions that depend on its height are asked for the height that matters at that point.
        class MovementRules
        {
        public:
            explicit MovementRules(const ActorFrameData& actor)
                : mFlying(actor.mFlying)
                , mSwimLevel(actor.mSwimLevel + actor.mHalfExtentsZ)
            {
            }

            bool isFlying() const { return mFlying; }

            bool inWater(float z) const { return z < mSwimLevel; }

            bool outOfWater(float z) const { return z >= mSwimLevel; }

            // Water or flight carries the actor: it moves where it looks and gravity does not pull it down
            bool isCarried(float z) const { return inWater(z) || mFlying; }

            // The actor is on foot or in the air above the water: slopes, steps and the ground matter to it
            bool walks(float z) const { return !mFlying && outOfWater(z); }

            // Only flying actors may leave the water upwards
            bool wouldSwimOutOfWater(float fromZ, float toZ) const
            {
                return !mFlying && toZ > mSwimLevel && inWater(fromZ);
            }

        private:
            const bool mFlying;
            // For the middle of the actor, which is the height the solver works with
            const float mSwimLevel;
        };

        // What changes while the solver works out one step of one actor
        struct MoveState
        {
            osg::Vec3f mPosition;
            osg::Vec3f mVelocity;
            float mRemainingTime = 0;
            int mNumTimesSlid = 0;
            osg::Vec3f mLastSlideNormal{ 0, 0, 1 };
            osg::Vec3f mLastSlideNormalFallback{ 0, 0, 1 };
            bool mForceGroundTest = false;
        };

        struct Footing
        {
            bool mOnGround = false;
            bool mOnSlope = false;
        };

        // The velocity the actor asks for, turned to where it faces. A jump starts here: it becomes the actor's
        // inertia.
        osg::Vec3f wantedVelocity(ActorFrameData& actor, const MovementRules& rules)
        {
            osg::Vec3f velocity;

            // Dead and paralyzed actors underwater will float to the surface,
            // if the CharacterController tells us to do so
            if (actor.mMovement.z() > 0 && actor.mInert && rules.inWater(actor.mPosition.z()))
            {
                velocity = osg::Vec3f(0, 0, 1) * 25;
            }
            else if (rules.isCarried(actor.mPosition.z()))
            {
                velocity = (osg::Quat(actor.mRotation.x(), osg::Vec3f(-1, 0, 0))
                               * osg::Quat(actor.mRotation.y(), osg::Vec3f(0, 0, -1)))
                    * actor.mMovement;
            }
            else
            {
                velocity = (osg::Quat(actor.mRotation.y(), osg::Vec3f(0, 0, -1))) * actor.mMovement;

                if ((velocity.z() > 0.f && actor.mIsOnGround && !actor.mIsOnSlope)
                    || (velocity.z() > 0.f && velocity.z() + actor.mInertia.z() <= -velocity.z() && actor.mIsOnSlope))
                    actor.mInertia = velocity;
                else if (!actor.mIsOnGround || actor.mIsOnSlope)
                    velocity = velocity + actor.mInertia;
            }

            return velocity;
        }

        void applyStorm(osg::Vec3f& velocity, const WorldFrameData& worldData)
        {
            // Now that we have the effective movement vector, apply wind forces to it
            if (worldData.mIsInStorm && velocity.length() > 0)
            {
                const float angleCos = worldData.mStormDirection * velocity / velocity.length();
                velocity *= 1.f + worldData.mStormWalkMult * angleCos;
            }
        }

        // Tells the scripts of a static object that an actor walked into it
        void recordScriptedCollision(
            JPH::BodyID hitBodyID, const ActorFrameData& actor, const JPH::PhysicsSystem* physicsSystem)
        {
            JPH::BodyLockRead lock(physicsSystem->GetBodyLockInterface(), hitBodyID);
            if (lock.Succeeded())
            {
                const JPH::Body& body = lock.GetBody();
                // Check UserData is non-zero before converting (it's set to 0 when object is being destroyed)
                uintptr_t userData = body.GetUserData();
                if (userData != 0)
                {
                    Object* hitObject = Misc::Convert::toPointerFromUserData<Object>(userData);
                    if (hitObject != nullptr)
                    {
                        hitObject->addCollision(
                            actor.mIsPlayer ? ScriptedCollisionType_Player : ScriptedCollisionType_Actor);
                    }
                }
            }
        }

        // Turns the actor's movement along the surface it ran into. Returns false if the actor is to stop where it
        // is for this step.
        bool slide(MoveState& state, ActorTracer& tracer, const ActorFrameData& actor, const MovementRules& rules,
            const JPH::PhysicsSystem* physicsSystem, bool seenGround, const osg::Vec3f& origVelocity)
        {
            const int collisionMask = actor.mCollisionMask;

            // Can't step up, so slide against what we ran into
            state.mRemainingTime *= (1.0f - tracer.mFraction);

            auto planeNormal = tracer.mPlaneNormal;
            // need to know the unadjusted normal to handle certain types of seams properly
            const auto origPlaneNormal = planeNormal;

            // If we touched the ground this frame, and whatever we ran into is a wall of some sort,
            // pretend that its collision normal is pointing horizontally
            // (fixes snagging on slightly downward-facing walls, and crawling up the bases of very steep walls
            // because of the collision margin)
            if (seenGround && !isWalkableSlope(planeNormal) && planeNormal.z() != 0)
            {
                planeNormal.z() = 0;
                planeNormal.normalize();
            }

            // Move up to what we ran into (with a bit of a collision margin)
            if ((state.mPosition - tracer.mEndPos).length2() > sCollisionMargin * sCollisionMargin)
            {
                auto direction = state.mVelocity;
                direction.normalize();
                state.mPosition = tracer.mEndPos;
                state.mPosition -= direction * sCollisionMargin;
            }

            osg::Vec3f newVelocity
                = (state.mVelocity * planeNormal <= 0.0) ? reject(state.mVelocity, planeNormal) : state.mVelocity;
            bool usedSeamLogic = false;

            // check for the current and previous collision planes forming an acute angle; slide along the seam if
            // they do for this, we want to use the original plane normal, or else certain types of geometry will
            // snag
            if (state.mNumTimesSlid > 0)
            {
                auto dotA = state.mLastSlideNormal * origPlaneNormal;
                auto dotB = state.mLastSlideNormalFallback * origPlaneNormal;
                if (state.mNumTimesSlid <= 1) // ignore fallback normal if this is only the first or second slide
                    dotB = 1.0;
                if (dotA <= 0.0 || dotB <= 0.0)
                {
                    osg::Vec3f bestNormal = state.mLastSlideNormal;
                    // use previous-to-previous collision plane if it's acute with current plane but actual previous
                    // plane isn't
                    if (dotB < dotA)
                    {
                        bestNormal = state.mLastSlideNormalFallback;
                        state.mLastSlideNormal = state.mLastSlideNormalFallback;
                    }

                    auto constraintVector = bestNormal ^ origPlaneNormal; // cross product
                    if (constraintVector.length2() > 0) // only if it's not zero length
                    {
                        constraintVector.normalize();
                        newVelocity = project(state.mVelocity, constraintVector);

                        // version of surface rejection for acute crevices/seams
                        auto averageNormal = bestNormal + origPlaneNormal;
                        averageNormal.normalize();
                        tracer.doTrace(actor.mPhysicsBody, state.mPosition,
                            state.mPosition + averageNormal * (sCollisionMargin * 2.0), physicsSystem, collisionMask);
                        state.mPosition = (state.mPosition + tracer.mEndPos) / 2.0;

                        usedSeamLogic = true;
                    }
                }
            }
            // otherwise just keep the normal vector rejection

            // move away from the collision plane slightly, if possible
            // this reduces getting stuck in some concave geometry, like the gaps above the railings in some
            // ald'ruhn buildings this is different from the normal collision margin, because the normal collision
            // margin is along the movement path, but this is along the collision normal
            if (!usedSeamLogic)
            {
                tracer.doTrace(actor.mPhysicsBody, state.mPosition,
                    state.mPosition + planeNormal * (sCollisionMargin * 2.0), physicsSystem, collisionMask);
                state.mPosition = (state.mPosition + tracer.mEndPos) / 2.0;
            }

            // short circuit if we went backwards, but only if it was mostly horizontal and we're on the ground
            if (seenGround && newVelocity * origVelocity <= 0.0f)
            {
                auto perpendicular = newVelocity ^ origVelocity;
                if (perpendicular.length2() > 0.0f)
                {
                    perpendicular.normalize();
                    if (std::abs(perpendicular.z()) > 0.7071f)
                        return false;
                }
            }

            // Do not allow sliding up steep slopes if there is gravity.
            // The purpose of this is to prevent air control from letting you slide up tall, unwalkable slopes.
            // For that purpose, it is not necessary to do it when trying to slide along acute seams/crevices (i.e.
            // usedSeamLogic) and doing so would actually break air control in some situations where vanilla allows
            // air control. Vanilla actually allows you to slide up slopes as long as you're in the "walking"
            // animation, which can be true even in the air, so allowing this for seams isn't a compatibility break.
            if (rules.walks(state.mPosition.z()) && !isWalkableSlope(planeNormal) && !usedSeamLogic)
                newVelocity.z() = std::min(newVelocity.z(), state.mVelocity.z());

            state.mNumTimesSlid += 1;
            state.mLastSlideNormalFallback = state.mLastSlideNormal;
            state.mLastSlideNormal = origPlaneNormal;
            state.mVelocity = newVelocity;

            return true;
        }

        // Moves the actor for the time of the step: straight on until it hits something, then up a step or along
        // the surface, for as long as there is time left
        void advance(MoveState& state, ActorTracer& tracer, ActorFrameData& actor, const MovementRules& rules,
            const JPH::PhysicsSystem* physicsSystem)
        {
            const int collisionMask = actor.mCollisionMask;
            Stepper stepper(physicsSystem, actor.mPhysicsBody);
            const osg::Vec3f origVelocity = state.mVelocity;

            for (int iterations = 0; iterations < sMaxIterations && state.mRemainingTime > 0.0001f; ++iterations)
            {
                osg::Vec3f nextpos = state.mPosition + state.mVelocity * state.mRemainingTime;
                bool underwater = rules.inWater(state.mPosition.z());

                // If not able to fly, don't allow to swim up into the air
                if (rules.wouldSwimOutOfWater(state.mPosition.z(), nextpos.z()))
                {
                    const osg::Vec3f down(0, 0, -1);
                    state.mVelocity = reject(state.mVelocity, down);
                    // NOTE: remainingTime is unchanged before the loop continues
                    continue; // velocity updated, calculate nextpos again
                }

                if ((state.mPosition - nextpos).length2() > 0.0001)
                {
                    // trace to where character would go if there were no obstructions
                    tracer.doTrace(
                        actor.mPhysicsBody, state.mPosition, nextpos, physicsSystem, collisionMask, actor.mIsOnGround);

                    // check for obstructions
                    if (tracer.mFraction >= 1.0f)
                    {
                        state.mPosition = tracer.mEndPos; // ok to move, so set newPosition
                        break;
                    }
                }
                else
                {
                    // The current position and next position are nearly the same, so just exit.
                    // Since we aren't performing any collision detection, we want to reject the next
                    // position, so that we don't slowly move inside another object.
                    break;
                }

                bool seenGround = !rules.isFlying() && !underwater
                    && ((actor.mIsOnGround && !actor.mIsOnSlope) || isWalkableSlope(tracer.mPlaneNormal));

                // We hit something. Check if we can step up.
                float hitHeight = tracer.mHitPoint.z() - tracer.mEndPos.z() + actor.mHalfExtentsZ;
                osg::Vec3f oldPosition = state.mPosition;
                bool usedStepLogic = false;

                // Dynamic objects are pushed when we collide with them
                if (!tracer.mHitBodyID.IsInvalid() && isDynamicObjectLayer(tracer.mHitObjectLayer))
                    actor.mPushes.push_back(ActorPush{ tracer.mHitBodyID, state.mVelocity });

                // Check if we hit an actor (use layer since we only have BodyID now)
                bool hitActor = (tracer.mHitObjectLayer == Layers::ACTOR);
                if (!hitActor)
                {
                    if (hitHeight < Constants::sStepSizeUp)
                    {
                        // Try to step up onto it.
                        // NOTE: this modifies newPosition and velocity on its own if successful
                        usedStepLogic = stepper.step(state.mPosition, state.mVelocity, state.mRemainingTime, seenGround,
                            iterations == 0, collisionMask);
                    }

                    // For static objects, we need to record script collisions
                    if (tracer.mHitObjectLayer != Layers::WATER && tracer.mHitObjectLayer != Layers::DYNAMIC_WORLD)
                        actor.mScriptedCollisions.push_back(tracer.mHitBodyID);
                }
                if (usedStepLogic)
                {
                    if (actor.mIsAquatic && state.mPosition.z() + actor.mHalfExtentsZ > actor.mWaterlevel)
                        state.mPosition = oldPosition;
                    else if (rules.walks(actor.mPosition.z()))
                        state.mForceGroundTest = true;
                }
                else
                {
                    if (!slide(state, tracer, actor, rules, physicsSystem, seenGround, origVelocity))
                        break;
                }
            }
        }

        // Looks for ground under the actor and puts the actor on it
        Footing findFooting(MoveState& state, ActorTracer& tracer, ActorFrameData& actor, const MovementRules& rules,
            const JPH::PhysicsSystem* physicsSystem)
        {
            const int collisionMask = actor.mCollisionMask;

            bool isOnGround = false;
            bool isOnSlope = false;
            if (state.mForceGroundTest || (actor.mInertia.z() <= 0.f && rules.outOfWater(state.mPosition.z())))
            {
                auto dropDistance = 2 * sGroundOffset + (actor.mIsOnGround ? sStepSizeDown : 0);
                osg::Vec3f to = state.mPosition - osg::Vec3f(0, 0, dropDistance);
                tracer.doTrace(
                    actor.mPhysicsBody, state.mPosition, to, physicsSystem, collisionMask, actor.mIsOnGround);
                if (tracer.mFraction < 1.0f)
                {
                    // Check if we hit an actor using the layer
                    bool groundIsActor = (tracer.mHitObjectLayer == Layers::ACTOR);
                    if (!groundIsActor)
                    {
                        isOnGround = true;
                        isOnSlope = !isWalkableSlope(tracer.mPlaneNormal);
                        if (!actor.mFlying)
                            actor.mStandingOn = tracer.mHitBodyID;

                        if (tracer.mHitObjectLayer == Layers::WATER)
                            actor.mWalkingOnWater = true;
                        if (!actor.mFlying && !isOnSlope)
                        {
                            if (tracer.mFraction * dropDistance > sGroundOffset)
                                state.mPosition.z() = tracer.mEndPos.z() + sGroundOffset;
                            else
                            {
                                state.mPosition.z() = tracer.mEndPos.z();
                                tracer.doTrace(actor.mPhysicsBody, state.mPosition,
                                    state.mPosition + osg::Vec3f(0, 0, 2 * sGroundOffset), physicsSystem,
                                    collisionMask);
                                state.mPosition = (state.mPosition + tracer.mEndPos) / 2.0;
                            }
                        }
                    }
                    else
                    {
                        // Vanilla allows actors to float on top of other actors. Do not push them off.
                        if (!actor.mFlying && isWalkableSlope(tracer.mPlaneNormal)
                            && tracer.mEndPos.z() + sGroundOffset <= state.mPosition.z())
                            state.mPosition.z() = tracer.mEndPos.z() + sGroundOffset;

                        isOnGround = false;
                    }
                }
                // forcibly treat stuck actors as if they're on flat ground because buggy collisions when inside of
                // things can/will break ground detection
                if (actor.mStuckFrames > 0)
                {
                    isOnGround = true;
                    isOnSlope = false;
                }
            }

            return Footing{ isOnGround, isOnSlope };
        }

        // An actor that neither stands nor is carried by water or flight falls
        void updateInertia(
            ActorFrameData& actor, const MovementRules& rules, const Footing& footing, float z, float time)
        {
            if ((footing.mOnGround && !footing.mOnSlope) || rules.isCarried(z))
                actor.mInertia = osg::Vec3f(0.f, 0.f, 0.f);
            else
            {
                actor.mInertia.z() -= time * Constants::GravityUnits;
                if (actor.mInertia.z() < 0)
                    actor.mInertia.z() *= actor.mSlowFall;
                actor.mInertia.z() = std::max(actor.mInertia.z(), Constants::MaxFallSpeed);
                if (actor.mSlowFall < 1.f)
                {
                    actor.mInertia.x() *= actor.mSlowFall;
                    actor.mInertia.y() *= actor.mSlowFall;
                }
            }
        }
    }

    osg::Vec3f MovementSolver::traceDown(const MWWorld::Ptr& ptr, const osg::Vec3f& position, Actor* actor,
        JPH::PhysicsSystem* physicsSystem, float maxHeight)
    {
        osg::Vec3f offset = actor->getCollisionObjectPosition() - ptr.getRefData().getPosition().asVec3();

        ActorTracer tracer;
        tracer.findGround(actor, position + offset, position + offset - osg::Vec3f(0, 0, maxHeight), physicsSystem);
        if (tracer.mFraction >= 1.0f)
        {
            actor->setOnGround(false);
            return position;
        }

        actor->setOnGround(true);

        // Check if we actually found a valid spawn point (use an infinitely thin ray this time).
        // Required for some broken door destinations in Morrowind.esm, where the spawn point
        // intersects with other geometry if the actor's base is taken into account
        JPH::RVec3 rayOrigin = Misc::Convert::toJolt<JPH::RVec3>(position);
        JPH::RRayCast ray(rayOrigin, JPH::Vec3(0.0f, 0.0f, -maxHeight));

        const std::uint32_t broadPhaseMask = 1u << static_cast<std::uint32_t>(BroadPhaseLayers::WORLD.GetValue());
        MaskedBroadPhaseLayerFilter broadphaseLayerFilter(broadPhaseMask);
        MaskedObjectLayerFilter objectLayerFilter(Layers::WORLD | Layers::HEIGHTMAP);

        // Cast ray and return closest hit.
        JPH::RayCastResult hit;
        const bool rayHit
            = physicsSystem->GetNarrowPhaseQuery().CastRay(ray, hit, broadphaseLayerFilter, objectLayerFilter);
        if (rayHit)
        {
            JPH::RVec3 hitPointWorld = ray.GetPointOnRay(hit.mFraction);
            if (((Misc::Convert::toOsg(hitPointWorld) - tracer.mEndPos + offset).length2() > 35 * 35
                    || !isWalkableSlope(tracer.mPlaneNormal)))
            {
                JPH::BodyLockRead lock(physicsSystem->GetBodyLockInterface(), hit.mBodyID);
                if (lock.Succeeded())
                {
                    const JPH::Body& hitBody = lock.GetBody();
                    const JPH::Vec3 normal = hitBody.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, hitPointWorld);
                    actor->setOnSlope(!isWalkableSlope(Misc::Convert::toOsg(normal)));
                    return Misc::Convert::toOsg(hitPointWorld) + osg::Vec3f(0.f, 0.f, sGroundOffset);
                }
            }
        }

        actor->setOnSlope(!isWalkableSlope(tracer.mPlaneNormal));

        return tracer.mEndPos - offset + osg::Vec3f(0.f, 0.f, sGroundOffset);
    }

    void MovementSolver::move(
        ActorFrameData& actor, float time, const JPH::PhysicsSystem* physicsSystem, const WorldFrameData& worldData)
    {
        // Reset per-frame data
        actor.mWalkingOnWater = false;
        actor.mPushes.clear();
        actor.mScriptedCollisions.clear();
        // Anything to collide with?
        if (actor.mSkipCollisionDetection)
        {
            actor.mPosition += (osg::Quat(actor.mRotation.x(), osg::Vec3f(-1, 0, 0))
                                   * osg::Quat(actor.mRotation.y(), osg::Vec3f(0, 0, -1)))
                * actor.mMovement * time;
            return;
        }

        // Adjust for collision mesh offset relative to actor's "location"
        // (doTrace doesn't take local/interior collision shape translation into account, so we have to do it on our
        // own) for compatibility with vanilla assets, we have to derive this from the vertical half extent instead of
        // from internal hull translation if not for this hack, the "correct" collision hull position would be
        // physicActor->getScaledMeshTranslation()
        actor.mPosition.z() += actor.mHalfExtentsZ; // vanilla-accurate

        const MovementRules rules(actor);
        ActorTracer tracer;

        MoveState state;
        state.mVelocity = wantedVelocity(actor, rules);
        applyStorm(state.mVelocity, worldData);
        state.mPosition = actor.mPosition;
        state.mRemainingTime = time;
        advance(state, tracer, actor, rules, physicsSystem);

        const Footing footing = findFooting(state, tracer, actor, rules, physicsSystem);
        updateInertia(actor, rules, footing, state.mPosition.z(), time);

        actor.mIsOnGround = footing.mOnGround;
        actor.mIsOnSlope = footing.mOnSlope;

        actor.mPosition = state.mPosition;
        // remove what was added earlier in compensating for doTrace not taking interior transformation into account
        actor.mPosition.z() -= actor.mHalfExtentsZ; // vanilla-accurate
    }

    void MovementSolver::applyContacts(ActorFrameData& actor, const JPH::PhysicsSystem* physicsSystem)
    {
        for (const ActorPush& push : actor.mPushes)
            pushDynamicObject(push.mBody, push.mVelocity, physicsSystem);
        for (const JPH::BodyID body : actor.mScriptedCollisions)
            recordScriptedCollision(body, actor, physicsSystem);
        actor.mPushes.clear();
        actor.mScriptedCollisions.clear();
    }

    JPH::Vec3 addMarginToDelta(JPH::Vec3 delta)
    {
        if (delta.LengthSq() == 0.0)
            return delta;
        return delta + delta.Normalized() * sCollisionMargin;
    }

    void MovementSolver::unstuck(ActorFrameData& actor, JPH::PhysicsSystem* physicsSystem)
    {
        if (actor.mSkipCollisionDetection) // noclipping/tcl
            return;

        if (actor.mMovement.length2() == 0) // no AI nor player attempted to move, current position is assumed correct
            return;

        auto tempPosition = actor.mPosition;

        if (actor.mStuckFrames >= 10)
        {
            if ((actor.mLastStuckPosition - actor.mPosition).length2() < 100)
                return;
            else
            {
                actor.mStuckFrames = 0;
                actor.mLastStuckPosition = { 0, 0, 0 };
            }
        }

        // use vanilla-accurate collision hull position hack (do same hitbox offset hack as movement solver)
        // if vanilla compatibility didn't matter, the "correct" collision hull position would be
        // physicActor->getScaledMeshTranslation()
        const auto verticalHalfExtent = osg::Vec3f(0.0f, 0.0f, actor.mHalfExtentsZ);

        // use a 3d approximation of the movement vector to better judge player intent
        auto velocity = (osg::Quat(actor.mRotation.x(), osg::Vec3f(-1, 0, 0))
                            * osg::Quat(actor.mRotation.y(), osg::Vec3f(0, 0, -1)))
            * actor.mMovement;
        // try to pop outside of the world before doing anything else if we're inside of it
        if (!actor.mIsOnGround || actor.mIsOnSlope)
            velocity += actor.mInertia;

        // because of the internal collision box offset hack, and the fact that we're moving the collision box manually,
        // we need to replicate part of the collision box's transform process from scratch
        osg::Vec3f refPosition = tempPosition + verticalHalfExtent;
        osg::Vec3f goodPosition = refPosition;

        JPH::BodyLockRead lock(physicsSystem->GetBodyLockInterface(), actor.mPhysicsBody);
        if (lock.Succeeded())
        {
            const JPH::Body& actorBody = lock.GetBody();
            const JPH::ShapeRefC shape = actorBody.GetShape();
            const JPH::RMat44& trans = actorBody.GetWorldTransform();

            JPH::RMat44 oldTransformJolt(trans);
            JPH::RMat44 newTransformJolt(oldTransformJolt);
            const JPH::Vec3 scale = JPH::Vec3::sReplicate(1.0f);

            // Create a mask from the actor, excluding projectiles.
            // Keep actor collisions enabled here so overlap recovery can separate stacked actors.
            int collisionMask = actor.mCollisionMask;
            collisionMask = collisionMask & ~Layers::PROJECTILE;

            // Filter out layers
            JPH::DefaultBroadPhaseLayerFilter broadphaseLayerFilter
                = physicsSystem->GetDefaultBroadPhaseLayerFilter(Layers::ACTOR);
            MaskedObjectLayerFilter objectLayerFilter(collisionMask);
            lock.ReleaseLock();

            JPH::BodyInterface& bodyInterface = physicsSystem->GetBodyInterface();

            auto gatherContacts = [&](JPH::Vec3 newOffset) -> ContactCollectionCallback {
                goodPosition = refPosition + Misc::Convert::toOsg(addMarginToDelta(newOffset));
                newTransformJolt.SetTranslation(Misc::Convert::toJolt<JPH::RVec3>(goodPosition));
                bodyInterface.SetPosition(
                    actor.mPhysicsBody, newTransformJolt.GetTranslation(), JPH::EActivation::Activate);

                // Collide with all edges, dont collect face data and ignore backfaces
                JPH::CollideShapeSettings settings;
                settings.mActiveEdgeMode = JPH::EActiveEdgeMode::CollideWithAll;
                settings.mBackFaceMode = JPH::EBackFaceMode::IgnoreBackFaces;
                settings.mCollectFacesMode = JPH::ECollectFacesMode::NoFaces;

                // Ignore actors own body
                JPH::IgnoreSingleBodyFilter bodyFilter(actor.mPhysicsBody);

                // Query against actor shape
                ContactCollectionCallback ioCollector(velocity);
                physicsSystem->GetNarrowPhaseQuery().CollideShape(shape, scale, newTransformJolt, settings,
                    JPH::RVec3::sZero(), ioCollector, broadphaseLayerFilter, objectLayerFilter, bodyFilter);
                return ioCollector;
            };

            // check whether we're inside the world with our collision box with manually-derived offset
            auto contactCallback = gatherContacts({ 0.0, 0.0, 0.0 });
            if (contactCallback.mDistance < -sAllowedPenetration)
            {
                ++actor.mStuckFrames;
                actor.mLastStuckPosition = actor.mPosition;
                // we are; try moving it out of the world
                auto positionDelta = contactCallback.mContactSum;
                // limit rejection delta to the largest known individual rejections
                if (std::abs(positionDelta.GetX()) > contactCallback.mMaxX)
                    positionDelta *= contactCallback.mMaxX / std::abs(positionDelta.GetX());
                if (std::abs(positionDelta.GetY()) > contactCallback.mMaxY)
                    positionDelta *= contactCallback.mMaxY / std::abs(positionDelta.GetY());
                if (std::abs(positionDelta.GetZ()) > contactCallback.mMaxZ)
                    positionDelta *= contactCallback.mMaxZ / std::abs(positionDelta.GetZ());

                auto contactCallback2 = gatherContacts(positionDelta);
                // successfully moved further out from contact (does not have to be in open space, just less inside of
                // things)
                if (contactCallback2.mDistance > contactCallback.mDistance)
                    tempPosition = goodPosition - verticalHalfExtent;
                // try again but only upwards (fixes some bad coc floors)
                else
                {
                    // upwards-only offset
                    auto contactCallback3 = gatherContacts({ 0.0, 0.0, std::abs(positionDelta.GetZ()) });
                    // success
                    if (contactCallback3.mDistance > contactCallback.mDistance)
                        tempPosition = goodPosition - verticalHalfExtent;
                    else
                    // try again but fixed distance up
                    {
                        auto contactCallback4 = gatherContacts({ 0.0, 0.0, 10.0 });
                        // success
                        if (contactCallback4.mDistance > contactCallback.mDistance)
                            tempPosition = goodPosition - verticalHalfExtent;
                    }
                }
            }
            else
            {
                actor.mStuckFrames = 0;
                actor.mLastStuckPosition = { 0, 0, 0 };
            }

            bodyInterface.SetPosition(
                actor.mPhysicsBody, oldTransformJolt.GetTranslation(), JPH::EActivation::Activate);
            actor.mPosition = tempPosition;
        }
        else
        {
            assert(false);
        }
    }
}

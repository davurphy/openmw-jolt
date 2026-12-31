#ifndef OPENMW_MWPHYSICS_PHYSICSSYSTEM_H
#define OPENMW_MWPHYSICS_PHYSICSSYSTEM_H

#include <algorithm>
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <unordered_map>
#include <variant>
#include <vector>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>

#include <osg/BoundingBox>
#include <osg/Quat>

#include <components/misc/framestats.hpp>
#include <components/vfs/pathutil.hpp>

#include "../mwworld/ptr.hpp"

#include "debugdrawer.hpp"
#include "joltlisteners.hpp"
#include "object.hpp"
#include "raycasting.hpp"
#include "stance.hpp"

namespace JPH
{
    class JobSystem;
    class TempAllocatorImpl;
    class PhysicsSystem;
    class BodyInterface;
    class BodyLockInterfaceLocking;
}

namespace Resource
{
    class PhysicsShapeManager;
    class ResourceSystem;
}

namespace ESMTerrain
{
    class LandObject;
}

namespace SceneUtil
{
    class Skeleton;
}

namespace MWPhysics
{
    class CollisionShapeConfig;
    class MWWater;
    class HeightField;
    class DynamicObject;
    class Actor;
    class RagdollWrapper;
    class PhysicsTaskScheduler;
    class Projectile;

    using ActorMap = std::unordered_map<const MWWorld::LiveCellRefBase*, std::shared_ptr<Actor>>;

    struct ContactPoint
    {
        MWWorld::Ptr mObject;
        osg::Vec3f mPoint;
        osg::Vec3f mNormal;
    };

    struct LOSRequest
    {
        std::array<std::weak_ptr<Actor>, 2> mActors;
        std::array<const Actor*, 2> mRawActors;
        bool mResult = false;
        bool mStale = false;
        int mAge = 0;
    };

    /// What the movement solver needs to know about an actor, for code that has no game world to ask (tests)
    struct ActorFrameParams
    {
        JPH::BodyID mPhysicsBody;
        JPH::ObjectLayer mCollisionMask = 0;
        ActorStance mStance{ 0.f };
        float mWaterlevel = 0.f;
        float mSwimLevel = 0.f;
        float mSlowFall = 1.f;
        bool mIsOnGround = false;
        bool mIsOnSlope = false;
        bool mInert = false;
        bool mFlying = false;
        bool mIsAquatic = false;
        bool mWaterCollision = false;
        bool mSkipCollisionDetection = false;
        bool mIsPlayer = false;
    };

    /// A movable item that an actor walked into, and the velocity the actor had at that moment
    struct ActorPush
    {
        JPH::BodyID mBody;
        osg::Vec3f mVelocity;
    };

    struct ActorFrameData
    {
        ActorFrameData(Actor& actor, bool inert, bool waterCollision, float slowFall, float waterlevel, bool isPlayer);
        explicit ActorFrameData(const ActorFrameParams& params);
        osg::Vec3f mPosition;
        osg::Vec3f mInertia;
        bool mIsOnGround;
        bool mIsOnSlope;
        bool mWalkingOnWater;
        const bool mInert;
        JPH::BodyID mStandingOn;
        JPH::BodyID mPhysicsBody;
        const float mSwimLevel;
        const float mSlowFall;
        osg::Vec2f mRotation;
        osg::Vec3f mMovement;
        osg::Vec3f mLastStuckPosition;
        const float mWaterlevel;
        const ActorStance mStance;
        float mOldHeight;
        unsigned int mStuckFrames;
        const bool mFlying;
        const bool mWasOnGround;
        const bool mIsAquatic;
        const bool mWaterCollision;
        const bool mSkipCollisionDetection;
        const bool mIsPlayer;
        JPH::ObjectLayer mCollisionMask;
        /// What the actor ran into in the last step, in the order in which it happened. The movement solver only notes
        /// it here; MovementSolver::applyContacts acts on it.
        std::vector<ActorPush> mPushes;
        std::vector<JPH::BodyID> mScriptedCollisions;
    };

    struct WorldFrameData
    {
        WorldFrameData();
        WorldFrameData(bool isInStorm, const osg::Vec3f& stormDirection, float stormWalkMult);
        bool mIsInStorm;
        osg::Vec3f mStormDirection;
        /// The game setting fStromWalkMult while there is a storm
        float mStormWalkMult;
    };

    template <class Ptr, class FrameData>
    class SimulationImpl
    {
    public:
        explicit SimulationImpl(const std::weak_ptr<Ptr>& ptr, FrameData&& data)
            : mPtr(ptr)
            , mData(data)
        {
        }

        std::optional<std::pair<std::shared_ptr<Ptr>, std::reference_wrapper<FrameData>>> lock()
        {
            if (auto locked = mPtr.lock())
                return { { std::move(locked), std::ref(mData) } };
            return std::nullopt;
        }

    private:
        std::weak_ptr<Ptr> mPtr;
        FrameData mData;
    };

    using ActorSimulation = SimulationImpl<Actor, ActorFrameData>;
    using Simulation = std::variant<ActorSimulation>;

    class PhysicsSystem : public RayCastingInterface
    {
    public:
        PhysicsSystem(Resource::ResourceSystem* resourceSystem, const DebugDrawerFactory& createDebugDrawer,
            GetNodeTransformRelativeToBase getNodeTransformRelativeToBase,
            IsNodeIntersectionDisabled isNodeIntersectionDisabled = {});
        virtual ~PhysicsSystem();

        Resource::PhysicsShapeManager* getShapeManager();

        void enableWater(float height);
        void setWaterHeight(float height);
        void disableWater();

        void addObject(const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh, osg::Quat rotation,
            int collisionType = Layers::WORLD);
        void addDynamicObject(const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh, osg::Quat rotation, float mass);
        void addActor(const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh);

        int addProjectile(
            const MWWorld::Ptr& caster, const osg::Vec3f& position, VFS::Path::NormalizedView mesh, bool computeRadius);
        void setCaster(int projectileId, const MWWorld::Ptr& caster);
        void removeProjectile(const int projectileId);

        void updatePtr(const MWWorld::Ptr& old, const MWWorld::Ptr& updated);

        Actor* getActor(const MWWorld::Ptr& ptr);
        const Actor* getActor(const MWWorld::ConstPtr& ptr) const;

        const Object* getObject(const MWWorld::ConstPtr& ptr) const;

        DynamicObject* getDynamicObject(const MWWorld::Ptr& ptr);
        const DynamicObject* getDynamicObject(const MWWorld::ConstPtr& ptr) const;

        Projectile* getProjectile(int projectileId) const;

        // Object, DynamicObject, or Actor
        void remove(const MWWorld::Ptr& ptr);

        void updateScale(const MWWorld::Ptr& ptr);
        void updateRotation(const MWWorld::Ptr& ptr, osg::Quat rotate);
        void updatePosition(const MWWorld::Ptr& ptr);

        void addHeightField(const float* heights, int x, int y, int size, int verts, float minH, float maxH,
            std::shared_ptr<const ESMTerrain::LandObject> holdObject);

        void removeHeightField(int x, int y);

        const HeightField* getHeightField(int x, int y) const;

        bool toggleCollisionMode();

        /// Determine new position based on all queued movements, then clear the list.
        void stepSimulation(float dt, bool skipSimulation, Misc::FrameClock::time_point statsEpoch,
            unsigned int frameNumber, Misc::FrameStats& stats);

        /// Apply new positions to actors
        void moveActors();
        /// Apply new positions to dynamic objects (from Jolt simulation). Objects that fell out of the world are put
        /// back.
        void moveDynamicObjects(float dt, const std::function<bool(const osg::Vec3f&)>& isBelowLevel);
        void debugDraw();

        std::vector<MWWorld::Ptr> getCollisions(const MWWorld::ConstPtr& ptr, int collisionGroup,
            int collisionMask) const; ///< get handles this object collides with
        std::vector<ContactPoint> getCollisionsPoints(
            const MWWorld::ConstPtr& ptr, int collisionGroup, int collisionMask) const;
        osg::Vec3f traceDown(const MWWorld::Ptr& ptr, const osg::Vec3f& position, float maxHeight);
        void optimize();

        // Batch operations for efficient bulk body management during cell loading/unloading
        void beginBatchAdd();
        void endBatchAdd();
        void queueBodyRemoval(const MWWorld::Ptr& ptr);
        void queueHeightFieldRemoval(int x, int y);
        void flushBodyRemovals();

        /// @param ignore Optional, a list of Ptr to ignore in the list of results. targets are actors to filter for,
        /// ignoring all other actors.
        RayCastingResult castRay(const osg::Vec3f& from, const osg::Vec3f& to,
            const std::vector<MWWorld::ConstPtr>& ignore = {}, const std::vector<MWWorld::Ptr>& targets = {},
            int mask = CollisionMask_Default, int group = 0xff) const override;
        using RayCastingInterface::castRay;

        RayCastingResult castSphere(const osg::Vec3f& from, const osg::Vec3f& to, float radius,
            int mask = CollisionMask_Default, int group = 0xff) const override;

        /// Return true if actor1 can see actor2.
        bool getLineOfSight(const MWWorld::ConstPtr& actor1, const MWWorld::ConstPtr& actor2) const override;

        bool isOnGround(const MWWorld::Ptr& actor);

        bool canMoveToWaterSurface(const MWWorld::ConstPtr& actor, const float waterlevel);

        /// Get physical half extents (scaled) of the given actor.
        osg::Vec3f getHalfExtents(const MWWorld::ConstPtr& actor) const;

        /// Get physical half extents (not scaled) of the given actor.
        osg::Vec3f getOriginalHalfExtents(const MWWorld::ConstPtr& actor) const;

        /// @see MWPhysics::Actor::getRenderingHalfExtents
        osg::Vec3f getRenderingHalfExtents(const MWWorld::ConstPtr& actor) const;

        /// Get the position of the collision shape for the actor. Use together with getHalfExtents() to get the
        /// collision bounds in world space.
        /// @note The collision shape's origin is in its center, so the position returned can be described as center of
        /// the actor collision box in world space.
        osg::Vec3f getCollisionObjectPosition(const MWWorld::ConstPtr& actor) const;

        /// Get the configured duration of a single physics step in seconds.
        float getPhysicsDt() const { return mPhysicsDt; }

        /// Get bounding box in world space of the given object.
        osg::BoundingBox getBoundingBox(const MWWorld::ConstPtr& object) const;

        /// Queues velocity movement for a Ptr. If a Ptr is already queued, its velocity will
        /// be overwritten. Valid until the next call to stepSimulation
        void queueObjectMovement(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity);

        /// Force a collision-shape animation update for a single object.
        void updateAnimatedCollisionShape(const MWWorld::Ptr& ptr);

        /// Clear the queued movements list without applying.
        /// Also clears all simulation buffers and standing-on references.
        void clearQueuedMovement();

        /// Synchronize any pending physics simulation results.
        /// Call this before removing objects to ensure stale body IDs are not used.
        void syncSimulation();

        /// Return true if \a actor has been standing on \a object in this frame
        /// This will trigger whenever the object is directly below the actor.
        /// It doesn't matter if the actor is stationary or moving.
        bool isActorStandingOn(const MWWorld::Ptr& actor, const MWWorld::ConstPtr& object) const;

        /// Get the handle of all actors standing on \a object in this frame.
        void getActorsStandingOn(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const;

        /// Return true if an object of the given type has collided with this object
        bool isObjectCollidingWith(const MWWorld::ConstPtr& object, ScriptedCollisionType type) const;

        /// Get the handle of all actors colliding with \a object in this frame.
        void getActorsCollidingWith(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const;

        bool toggleDebugRendering();

        void reportCollision(const osg::Vec3f& position, const osg::Vec3f& normal);

        /// Mark the given object as a 'non-solid' object. A non-solid object means that
        /// \a isOnSolidGround will return false for actors standing on that object.
        void markAsNonSolid(const MWWorld::ConstPtr& ptr);

        bool isOnSolidGround(const MWWorld::Ptr& actor) const;

        template <class Function>
        void forEachAnimatedObject(Function&& function) const
        {
            std::for_each(mAnimatedObjects.begin(), mAnimatedObjects.end(), function);
        }

        bool isAreaOccupiedByOtherActor(const osg::Vec3f& position, const float radius,
            std::span<const MWWorld::ConstPtr> ignore, std::vector<MWWorld::Ptr>* occupyingActors) const;

        void reportStats(unsigned int frameNumber, Misc::FrameStats& stats) const;

        inline const JPH::BodyLockInterfaceLocking& getBodyLockInterface() const;

        const JPH::BodyInterface& getBodyInterface() const;

        // Tells whether something stands between a point and the surface of an object. Collision shapes are not good
        // enough for this: many shelves and tables have a simple one that also covers the things that lie in or on
        // them.
        using ObstacleCheck
            = std::function<bool(const osg::Vec3f& from, const osg::Vec3f& to, const MWWorld::Ptr& object)>;

        // Grab a certain object. The point is where it was hit by the ray.
        bool grabObject(const MWWorld::Ptr& object, const osg::Vec3f& rayStart, const osg::Vec3f& hitPoint);

        // Grab/hold functionality for dynamic objects (Oblivion/Skyrim style)
        // Returns true if successfully started grabbing an object
        bool grabObject(
            const osg::Vec3f& rayStart, const osg::Vec3f& rayDir, float maxDistance, const ObstacleCheck& isObstructed);
        // Release the currently held object (with optional throw velocity)
        void releaseGrabbedObject(const osg::Vec3f& throwVelocity = osg::Vec3f());
        // Update the held object's target position (call every frame while holding)
        void updateGrabbedObject(const osg::Vec3f& targetPosition);
        // Check if we're currently holding an object
        bool isGrabbingObject() const { return mGrabbedObject != nullptr || mGrabbedRagdoll != nullptr; }
        // Get the currently grabbed object
        MWWorld::Ptr getGrabbedObject() const;
        // Get grab distance from camera
        float getGrabDistance() const { return mGrabDistance; }

        // Ragdoll grabbing - grab a specific body part of a ragdoll
        // Returns true if successfully started grabbing a ragdoll body
        bool grabRagdoll(
            const osg::Vec3f& rayStart, const osg::Vec3f& rayDir, float maxDistance, const ObstacleCheck& isObstructed);
        // Release the currently grabbed ragdoll body
        void releaseGrabbedRagdoll(const osg::Vec3f& throwVelocity = osg::Vec3f());
        // Update the grabbed ragdoll body's target position
        void updateGrabbedRagdoll(const osg::Vec3f& targetPosition);
        // Check if we're currently grabbing a ragdoll
        bool isGrabbingRagdoll() const { return mGrabbedRagdoll != nullptr; }
        // Get the ptr of the grabbed ragdoll's actor
        MWWorld::Ptr getGrabbedRagdollPtr() const;

        // Apply melee hit impulse to dynamic objects in a cone
        // Used when weapons swing to push nearby objects
        void applyMeleeHitToDynamicObjects(const osg::Vec3f& origin, const osg::Vec3f& direction, float reach,
            float attackStrength, const ObstacleCheck& isObstructed);

        // Push the dynamic objects around actors that are jumping, falling or knocked back. Called each frame.
        // Objects that an actor walks into are pushed by the movement solver.
        void pushDynamicObjectsFromActors();

        // Give a small push to the objects that arrows and spells flew through
        void nudgeObjectsPassedByProjectiles();

        // The point where a line from the outside to the middle of a body meets its surface
        osg::Vec3f getSurfacePoint(const osg::Vec3f& from, const osg::Vec3f& middle, const JPH::BodyID& body) const;

        // Activates ragdoll physics for a dead actor, replacing their kinematic body
        // @param ptr The dead actor
        // @param skeleton The actor's skeleton for bone mapping
        // @param hitImpulse Optional impulse from the killing blow
        // @return false if ragdolls are disabled or the skeleton is not suitable; nothing has changed then
        bool activateRagdoll(
            const MWWorld::Ptr& ptr, SceneUtil::Skeleton* skeleton, const osg::Vec3f& hitImpulse = osg::Vec3f());

        // Remove a ragdoll when the actor is removed from the world
        void removeRagdoll(const MWWorld::ConstPtr& ptr);

        // Get the ragdoll for an actor (nullptr if not ragdolled)
        RagdollWrapper* getRagdoll(const MWWorld::Ptr& ptr);
        const RagdollWrapper* getRagdoll(const MWWorld::ConstPtr& ptr) const;

        // Update all ragdoll bone transforms (call after physics step)
        void updateRagdolls();

        // Check if an actor has an active ragdoll
        bool hasRagdoll(const MWWorld::ConstPtr& ptr) const;

        // Access to Jolt physics system for constraint management
        JPH::PhysicsSystem* getJoltSystem() { return &mPhysicsSystem; }

    private:
        void updateWater();
        std::optional<float> getWaterHeight(const MWWorld::Ptr& ptr) const;
        void updateWaterZone(DynamicObject& object) const;
        void updateDynamicObjectWaterZones();
        void updatePtrHolders();

        void prepareSimulation(bool willSimulate, std::vector<Simulation>& simulations);

        JoltContactListener mContactListener;
        JoltBPLayerInterface mBPLayerInterface;
        JoltObjectVsBroadPhaseLayerFilter mObjectVsBPLayerFilter;
        JoltObjectLayerPairFilter mObjectVsObjectLayerFilter;

        JPH::PhysicsSystem mPhysicsSystem;
        std::unique_ptr<PhysicsTaskScheduler> mTaskScheduler;
        std::unique_ptr<JPH::TempAllocatorImpl> mMemoryAllocator;
        std::unique_ptr<JPH::JobSystem> mPhysicsJobSystem;
        std::unique_ptr<Resource::PhysicsShapeManager> mShapeManager;
        std::unique_ptr<CollisionShapeConfig> mCollisionShapeConfig;
        Resource::ResourceSystem* mResourceSystem;

        using ObjectMap = std::unordered_map<const MWWorld::LiveCellRefBase*, std::shared_ptr<Object>>;
        ObjectMap mObjects;

        using DynamicObjectMap = std::unordered_map<const MWWorld::LiveCellRefBase*, std::shared_ptr<DynamicObject>>;
        DynamicObjectMap mDynamicObjects;

        std::map<Object*, bool> mAnimatedObjects; // stores pointers to elements in mObjects

        ActorMap mActors;

        using ProjectileMap = std::map<int, std::shared_ptr<Projectile>>;
        ProjectileMap mProjectiles;

        using HeightFieldMap = std::map<std::pair<int, int>, std::unique_ptr<HeightField>>;
        HeightFieldMap mHeightFields;

        bool mDebugDrawEnabled;

        float mTimeAccum;

        int mProjectileId;

        float mTimeAccumJolt = 0.0f;
        float mWaterHeight;
        bool mWaterEnabled;

        std::unique_ptr<MWWater> mWaterInstance;

        std::unique_ptr<DebugDrawer> mDebugDrawer;
        GetNodeTransformRelativeToBase mGetNodeTransformRelativeToBase;
        IsNodeIntersectionDisabled mIsNodeIntersectionDisabled;

        float mPhysicsDt;

        std::size_t mSimulationsCounter = 0;
        std::array<std::vector<Simulation>, 2> mSimulations;
        std::vector<std::pair<MWWorld::Ptr, osg::Vec3f>> mActorsPositions;

        PhysicsSystem(const PhysicsSystem&);
        PhysicsSystem& operator=(const PhysicsSystem&);

        // True while the world is told where the simulation moved the dynamic objects
        bool mMovingDynamicObjects = false;

        // Grab/hold state for dynamic objects
        DynamicObject* mGrabbedObject = nullptr;
        float mGrabDistance = 150.0f; // Distance from camera to hold object
        osg::Vec3f mGrabTargetPosition;

        // Grab/hold state for ragdolls
        RagdollWrapper* mGrabbedRagdoll = nullptr;
        int mGrabbedRagdollBodyIndex = -1; // Which body part is being grabbed

        // Batch removal queues
        std::vector<const MWWorld::LiveCellRefBase*> mPendingObjectRemovals;
        std::vector<const MWWorld::LiveCellRefBase*> mPendingDynamicRemovals;
        std::vector<const MWWorld::LiveCellRefBase*> mPendingActorRemovals;
        std::vector<const MWWorld::LiveCellRefBase*> mPendingRagdollRemovals;
        std::vector<std::pair<int, int>> mPendingHeightFieldRemovals;

        // Ragdoll storage for dead actors
        using RagdollMap = std::unordered_map<const MWWorld::LiveCellRefBase*, std::shared_ptr<RagdollWrapper>>;
        RagdollMap mRagdolls;
        static constexpr int sMaxActiveRagdolls = 20; // Performance limit
    };
}

#endif

# Jolt Physics Implementation for OpenMW

This document describes the Jolt Physics integration that replaces the previous Bullet physics engine, and the features built on it: movable items, buoyancy and experimental ragdolls.

## Overview

The implementation is in `apps/openmw/mwphysics/`. Key features:
- Full Jolt Physics integration with proper layer/filter system
- Dynamic objects with realistic physics (items can be pushed, thrown, knocked around)
- Buoyancy system using Jolt's built-in `ApplyBuoyancyImpulse`
- Experimental ragdoll system using `JPH::RagdollSettings`, off by default
- Grabbing and throwing of items and ragdolls by holding the activate key

## Architecture

### Layer System

**Object Layers** (`joltlayers.hpp`):
```
WORLD        (1<<0)  - Static geometry (floors, walls)
DOOR         (1<<1)  - Animated doors
ACTOR        (1<<2)  - NPCs, creatures, player
HEIGHTMAP    (1<<3)  - Terrain
PROJECTILE   (1<<4)  - Arrows, spells
WATER        (1<<5)  - Water bodies (for water-walking detection)
CAMERA_ONLY  (1<<6)  - Camera collision only
VISUAL_ONLY  (1<<7)  - Visual collision only
DYNAMIC_WORLD(1<<8)  - Dynamic objects (items that can be pushed)
DEBRIS       (1<<9)  - Ragdolls and dead actors (collides with static geometry, doors and dynamic objects)
SENSOR       (1<<10) - Trigger volumes (not used yet)
```

**Broad-Phase Layers** (4 total):
- `WORLD` - Static geometry
- `MOVING` - Actors, projectiles, dynamic objects
- `DEBRIS` - Ragdolls and dead actors
- `SENSOR` - Trigger volumes (not used yet)

**Key Design Decision**: `DYNAMIC_WORLD` does NOT collide with `WATER` layer. Instead, buoyancy forces are applied via `ApplyBuoyancyImpulse()`.

### Core Classes

| Class | File | Purpose |
|-------|------|---------|
| `PhysicsSystem` | physicssystem.cpp | Main manager - initialization, object lifecycle, water |
| `PhysicsTaskScheduler` | mtphysics.cpp | Multi-threaded physics stepping, actor updates |
| `MovementSolver` | movementsolver.cpp | Character movement with collision response |
| `Actor` | actor.cpp | Kinematic character bodies |
| `Object` | object.cpp | Static world objects |
| `DynamicObject` | dynamicobject.cpp | Physics-driven items with buoyancy |
| `RagdollWrapper` | ragdollwrapper.cpp | Runtime ragdoll management |
| `RagdollSettingsBuilder` | ragdollbuilder.cpp | Constructs ragdoll from OSG skeleton |
| `RagdollSkeletonMapper` | skeletonmapper.cpp | Moves the bones of the model to where the ragdoll is |
| `CollisionShapeConfig` | collisionshapeconfig.cpp | Reads `collision-shapes.yaml` |

### Filter Classes (`joltfilters.hpp`)

- `MaskedBroadPhaseLayerFilter` - Filter by a mask of broad-phase layers
- `MaskedObjectLayerFilter` - Filter by layer bitmask
- `JoltTargetBodiesFilter` - Include/exclude specific bodies

## Dynamic Objects

Dynamic objects use convex approximations of mesh shapes since Jolt's `MeshShape` cannot collide with other meshes or heightfields.

**Shape Types** (configured in `collision-shapes.yaml`):
- `Box` - Default, the bounding box of the model
- `Sphere` - Maximum extent as radius
- `Capsule` - Average XY as radius, Z as height
- `Cylinder` - Same as capsule but cylindrical

**Physics Properties**:
```cpp
linearDamping = 0.1f;   // Prevents infinite sliding
angularDamping = 0.2f;  // Prevents infinite spinning
friction = 0.5f;
restitution = 0.3f;
motionQuality = LinearCast;  // Continuous collision detection
```

The mass is the weight of the item. `applyRollingResistance` stops round items on ground that is almost flat, which Jolt does
not do by itself. Items added while a cell loads stay asleep until something touches them.

Arrows and spells do not stop at dynamic objects. `Projectile::onContactValidate` rejects the contact, and
`nudgeObjectsPassedByProjectiles` gives the object a small push after the step.

An item that falls below the level is put back where it last lay still (`moveDynamicObjects`).

## Buoyancy System

Buoyancy is applied per-physics-substep (not per-frame) to maintain frame-rate independence:

```cpp
while (mTimeAccumJolt >= mPhysicsDt)
{
    mTimeAccumJolt -= mPhysicsDt;
    for (auto& [_, dynObj] : mDynamicObjects)
    {
        if (dynObj->isInWaterZone())
            dynObj->updateBuoyancy(waterHeight, gravity, mPhysicsDt);
    }
    mPhysicsSystem.Update(mPhysicsDt, ...);
}
```

**Water Zone Tracking**: Objects have an `mInWaterZone` flag updated once per frame. Only objects under water or less than 500 units above it get buoyancy processing. Objects that are asleep are left alone, so things on the sea bed stay there.

**Buoyancy Parameters**:
```cpp
buoyancy = mFloats ? 1.2f : 0.5f; // more than 1 rises, less than 1 sinks
linearDrag = 0.5f;    // Water resistance
angularDrag = 0.05f;  // Rotational damping
```

An object floats if it weighs less than 0.0005 per cubic unit of its simple shape (`isLightForItsSize`). That is only a rough
guess: an iron ladle floats and some wooden bowls sink.

## Ragdoll System (experimental)

Uses Jolt's built-in `JPH::Ragdoll` with `JPH::RagdollSettings`. At most 20 exist at a time; after that one that is at rest is
removed, or any other if there is none.

### Physics Hierarchy

20 bones with anatomically correct parent relationships (differs from OSG hierarchy). Bones that a skeleton lacks are left out,
together with everything that hangs on them:
```
Pelvis (root)
├── Spine → Spine1 → Spine2
│   ├── Neck → Head
│   ├── L Clavicle → L Upperarm → L Forearm → L Hand
│   └── R Clavicle → R Upperarm → R Forearm → R Hand
├── L Thigh → L Calf → L Foot
└── R Thigh → R Calf → R Foot
```

### Bone Shapes

- **Capsule**: Limbs, spine (most common)
- **Box**: Hands, feet, pelvis
- **Sphere**: Head

### Constraints

Uses `SwingTwistConstraint` for all joints, with these limits:
- Spine: ±9° twist, ~15° swing
- Neck: ±23° twist/swing
- Shoulder: ±34° twist, ~46° swing
- Elbow/Knee: 0-115° twist, ~9° swing. This is a known fault: they turn around the length of the limb and hardly bend. They
  should be hinges.

### Transform Synchronization

`RagdollWrapper::updateBoneTransforms()` calls `RagdollSkeletonMapper::mapRagdollToOsg()` every frame:
1. Get the pose of the ragdoll from Jolt
2. Map it to all bones of the model with `JPH::SkeletonMapper`, which also places the bones that have no body
3. Move Bip01, the parent of the pelvis, so that the pelvis is where its body is
4. Compute the transform of each bone relative to its parent and apply it with `NifOsg::MatrixTransform`

The model is not drawn correctly for actors that are not at normal size, because the mapper does not take the scale into
account.

`OffsetCenterOfMassShape` puts the centre of mass at the joint, because the builder gives the positions of the joints relative
to the origin of the bone and `LocalToBodyCOM` expects them relative to the centre of mass. Jolt does not require this. It
would be better to subtract the centre of mass from the positions: now gravity cannot turn a limb around its joint.

## Thread Safety

- Bodies are accessed through `JPH::BodyInterface` or a `JPH::BodyLockRead/Write`. The exceptions are contact callbacks, where
  Jolt holds the locks, and code that runs while no simulation does
- Contact callbacks run in Jolt's jobs and must not change bodies. Remember what to do and do it after the step
- `PhysicsTaskScheduler` manages simulation mutex
- Batch body removal via `flushBodyRemovals()` to avoid mid-simulation modifications

## Object Grabbing

Holding the activate key for 0.2 seconds grabs the item or ragdoll under the crosshair, a tap activates it as usual
(`ActionManager`). `MWWorld::World` has these functions:

```cpp
grabObject(rayStart, rayDir, maxDistance);   // Start grabbing
updateGrabbedObject(targetPosition);          // Each frame
releaseGrabbedObject(throwVelocity);          // Release, the object keeps its speed
```

`World::isObstructed` stops the player from grabbing or hitting things through walls. It uses what is drawn and not the
collision shapes, because those of many shelves and tables also cover the things that lie on them. Grabbing an item that belongs
to someone else is a theft if it is seen (`MechanicsManager::itemGrabbed`). The Telekinesis effect does not reach further.

## Known Issues

- Ragdolls: the knees and elbows, the size of the actor and the centre of mass, as described above. Few creatures have a skeleton
  that fits the list of bones. A corpse goes back to where the actor died when the game is loaded.
- An item that lies on something that is removed stays in the air until it is touched, unless that was a ragdoll.
- A floating item that is asleep does not notice when the water level changes.

## Performance Considerations

1. **Buoyancy Loop**: Uses water zone tracking to skip objects far above the water
2. **Batch Removal**: Bodies queued and removed in batches via `flushBodyRemovals()`
3. **Job System**: Configurable thread count via `Settings::physics().mAsyncNumThreads`
4. **Sleeping**: Dynamic objects sleep when at rest (`AllowSleeping = true`)

## Initialization

The constructor of `PhysicsSystem` sets up Jolt's global state (allocator, factory, types), and its destructor takes it down:

```cpp
JPH::RegisterDefaultAllocator();
JPH::Factory::sInstance = new JPH::Factory();
JPH::RegisterTypes();
```

Nothing that uses Jolt may be created before or destroyed after it. The command line tools and the tests do the same in `main()`.

## Debug Rendering

Toggle with the console command `ToggleCollisionBoxes` (`tcb`), which calls `PhysicsSystem::toggleDebugRendering()`. Uses
`MWRender::JoltDebugDrawer` for:
- Collision shapes
- Contact points
- Joints of ragdolls and their limits

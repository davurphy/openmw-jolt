# Ragdoll System - Architecture and Future Improvements

## Current Architecture (Post-Refactor)

The ragdoll system uses Jolt's `SkeletonMapper` for the synchronization between
the physics skeleton and the animation skeleton. The mapper gives the place of each bone.
The parent of the pelvis (Bip01) and the transforms of all bones relative to their
parents are calculated by `RagdollSkeletonMapper` itself.

### Key Components

1. **RagdollSettingsBuilder** (`ragdollbuilder.hpp/cpp`)
   - Builds `JPH::RagdollSettings` from an OSG skeleton
   - Defines the physics skeleton hierarchy (20 bones for humanoid biped)
   - Creates collision shapes and joint constraints
   - Pure physics setup - no transform sync logic

2. **RagdollSkeletonMapper** (`skeletonmapper.hpp/cpp`)
   - Wraps Jolt's `SkeletonMapper` for physics-to-animation mapping
   - Builds a mirror animation skeleton from OSG
   - Computes neutral poses at ragdoll creation (bind poses)
   - Moves Bip01 and converts the result to local transforms by hand
   - Does not handle the size of the actor yet
   - Handles unmapped joints through interpolation
   - Locks translations to prevent mesh stretching

3. **RagdollWrapper** (`ragdollwrapper.hpp/cpp`)
   - High-level wrapper managing ragdoll lifecycle
   - Delegates transform sync to `RagdollSkeletonMapper`
   - Provides impulse application, body queries, etc.

### How SkeletonMapper Solves the Rotation Issue

The previous approach had these problems:
- Computed absolute rotations for each bone
- Didn't account for bind pose differences
- Accumulated floating-point errors
- Assumed consistent coordinate frames across NIF, OSG, and Jolt

The new approach:
1. Captures bind poses at ragdoll creation for both skeletons
2. Uses Jolt's `SkeletonMapper::Map()` which computes proper delta rotations
3. Interpolates unmapped joints (fingers, toes, equipment bones) correctly
4. Locks translations to prevent stretching when constraints yield

## Short-term Improvements

- [x] Add debug visualization for physics bodies and constraints (console command `tcb`)
- [ ] Use hinges for knees and elbows. Now they twist up to 115 degrees and bend about 9
- [ ] Handle the size of the actor. Now bodies are drawn wrongly if it is not 1
- [ ] Give the constraints positions relative to the centre of mass, so that it does not have to be at the joint
- [ ] Give the head, hands and feet shapes the right direction. Now they point straight up
- [ ] Keep the place of the corpse when the game is saved
- [ ] Tune joint limits per bone type (profile actual character motion range)
- [ ] Review mass distribution ratios
- [ ] Test with creature skeletons (non-humanoid)
- [ ] Add option for powered ragdoll during hit reactions

## Medium-term Improvements

- [ ] **Data-driven config**: Move ragdoll parameters (mass, limits, shape types) to
      external YAML/JSON files for moddability
- [ ] **Simplified physics skeleton**: Consider fewer physics bones (merge
      spine segments) with mapping back to full skeleton
- [ ] **Partial ragdoll**: Per-bone blend weights (e.g., ragdoll arms while legs animate)
- [ ] **Get-up animations**: Detect when ragdoll comes to rest, blend to get-up animation

## Long-term Improvements

- [ ] **Powered ragdoll**: Use `DriveToPoseUsingMotors()` for hit reactions, stumbling
- [ ] **Ragdoll pooling**: Pre-create settings for common skeletons, instantiate quickly
- [ ] **Cloth simulation**: Add soft-body physics for capes, robes
- [ ] **Dismemberment**: Support for detaching body parts on critical hits

## Physics Skeleton Bones (Humanoid Biped)

```
bip01 pelvis (root)
├── bip01 spine
│   └── bip01 spine1
│       └── bip01 spine2
│           ├── bip01 neck
│           │   └── bip01 head
│           ├── bip01 l clavicle
│           │   └── bip01 l upperarm
│           │       └── bip01 l forearm
│           │           └── bip01 l hand
│           └── bip01 r clavicle
│               └── bip01 r upperarm
│                   └── bip01 r forearm
│                       └── bip01 r hand
├── bip01 l thigh
│   └── bip01 l calf
│       └── bip01 l foot
└── bip01 r thigh
    └── bip01 r calf
        └── bip01 r foot
```

## Technical Notes

### Coordinate Systems
- All positions are in game units with Z up, also in Jolt. Gravity is set to point down Z
- Jolt's own shapes for capsules and cylinders are along Y and have to be rotated
- `osg::Matrix` and `JPH::Mat44` differ in layout. Convert the rotation and translation, not the elements

### Quaternion Conventions
- OSG: `osg::Quat(x, y, z, w)`
- Jolt: `JPH::Quat(x, y, z, w)` - same order, direct conversion works

### Matrix Conversion
NIF to OSG requires transpose due to row/column major difference.
See `components/nif/niftypes.hpp` for the conversion code.

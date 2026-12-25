#ifndef OPENMW_MWPHYSICS_JOLTLAYERS_H
#define OPENMW_MWPHYSICS_JOLTLAYERS_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>

namespace MWPhysics
{
    // Layer that objects can be in, determines which other objects it can collide with
    // JPH::ObjectLayer is either uint16 or uint32 depending on JPH_OBJECT_LAYER_BITS
    namespace Layers
    {
        // Any static mesh (floors, walls, rocks etc)
        static constexpr JPH::ObjectLayer WORLD = 1 << 0;

        // Static geometry doors that animate
        static constexpr JPH::ObjectLayer DOOR = 1 << 1;

        // Any moving actors (player, NPCs, creatures)
        static constexpr JPH::ObjectLayer ACTOR = 1 << 2;

        // Static terrain collider
        static constexpr JPH::ObjectLayer HEIGHTMAP = 1 << 3;

        // A dynamic, moving projectile (magic bolt, arrows, bolts, throwing stars etc)
        static constexpr JPH::ObjectLayer PROJECTILE = 1 << 4;

        // Water body, detection primarily used for water walking
        static constexpr JPH::ObjectLayer WATER = 1 << 5;

        // Only camera collision checks pass for these objects
        static constexpr JPH::ObjectLayer CAMERA_ONLY = 1 << 6;

        // Only visual collision checks pass for these objects
        static constexpr JPH::ObjectLayer VISUAL_ONLY = 1 << 7;

        // Dynamic objects in the world, i.e sweet roll
        static constexpr JPH::ObjectLayer DYNAMIC_WORLD = 1 << 8;

        // Ragdolls, and the bodies of dead actors. Collides with WORLD, HEIGHTMAP, DOOR and DYNAMIC_WORLD.
        static constexpr JPH::ObjectLayer DEBRIS = 1 << 9;

        // For bodies that only report overlaps. Nothing uses this layer yet.
        static constexpr JPH::ObjectLayer SENSOR = 1 << 10;
    }

    enum CollisionMask
    {
        CollisionMask_Default = Layers::WORLD | Layers::HEIGHTMAP | Layers::ACTOR | Layers::DOOR,
        CollisionMask_AnyPhysical
        = Layers::WORLD | Layers::HEIGHTMAP | Layers::ACTOR | Layers::DOOR | Layers::PROJECTILE | Layers::WATER,
    };

    // Broadphase layers
    namespace BroadPhaseLayers
    {
        constexpr static JPH::BroadPhaseLayer WORLD{ 0 };
        constexpr static JPH::BroadPhaseLayer MOVING{ 1 };
        constexpr static JPH::BroadPhaseLayer DEBRIS{ 2 };
        constexpr static JPH::BroadPhaseLayer SENSOR{ 3 };
        constexpr static unsigned int NUM_LAYERS{ 4 };
    }

    // BroadPhaseLayerInterface implementation
    class JoltBPLayerInterface final : public JPH::BroadPhaseLayerInterface
    {
    public:
        JoltBPLayerInterface() {}

        virtual unsigned int GetNumBroadPhaseLayers() const override { return BroadPhaseLayers::NUM_LAYERS; }

        // Converts an object layer into broadphase layer
        virtual JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override
        {
            switch (inLayer)
            {
                case Layers::SENSOR:
                    return BroadPhaseLayers::SENSOR;
                case Layers::DEBRIS:
                    return BroadPhaseLayers::DEBRIS;
                case Layers::ACTOR:
                case Layers::PROJECTILE:
                case Layers::DYNAMIC_WORLD:
                    return BroadPhaseLayers::MOVING;
            }
            return BroadPhaseLayers::WORLD;
        }

        // Jolt's profiler asks for these names, but OpenMW does not show its output
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
        virtual const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override
        {
            switch ((JPH::BroadPhaseLayer::Type)inLayer)
            {
                default:
                    return "INVALID";
            }
        }
#endif
    };

    // This class defines a ObjectVsBroadPhaseLayerFilter::ShouldCollide function that checks if an ObjectLayer collides
    // with objects that reside in a particular BroadPhaseLayer. ObjectLayers can collide with as many BroadPhaseLayers
    // as needed, so it is possible for a collision query to visit multiple broad phase trees.
    class JoltObjectVsBroadPhaseLayerFilter : public JPH::ObjectVsBroadPhaseLayerFilter
    {
    public:
        virtual bool ShouldCollide(JPH::ObjectLayer objectLayer, JPH::BroadPhaseLayer broadPhaseLayer) const override
        {
            switch (objectLayer)
            {
                // Static geometry should collide with moving objects and debris
                case Layers::WORLD:
                case Layers::HEIGHTMAP:
                    return broadPhaseLayer == BroadPhaseLayers::MOVING || broadPhaseLayer == BroadPhaseLayers::DEBRIS;

                // Water should collide with moving objects (for water walking detection, etc.)
                case Layers::WATER:
                    return broadPhaseLayer == BroadPhaseLayers::MOVING;

                // Actors and projectiles should collide with static world, moving objects and sensors
                case Layers::ACTOR:
                case Layers::PROJECTILE:
                    return broadPhaseLayer == BroadPhaseLayers::WORLD || broadPhaseLayer == BroadPhaseLayers::MOVING
                        || broadPhaseLayer == BroadPhaseLayers::SENSOR;

                // Movable objects also collide with debris. Jolt only searches from the active body, so without this
                // they would fall through a ragdoll that is asleep.
                case Layers::DYNAMIC_WORLD:
                    return broadPhaseLayer == BroadPhaseLayers::WORLD || broadPhaseLayer == BroadPhaseLayers::MOVING
                        || broadPhaseLayer == BroadPhaseLayers::SENSOR || broadPhaseLayer == BroadPhaseLayers::DEBRIS;

                // Doors should collide with moving objects and debris
                case Layers::DOOR:
                    return broadPhaseLayer == BroadPhaseLayers::MOVING || broadPhaseLayer == BroadPhaseLayers::DEBRIS;

                // Debris (ragdolls) should collide with static world and moving objects
                case Layers::DEBRIS:
                    return broadPhaseLayer == BroadPhaseLayers::WORLD || broadPhaseLayer == BroadPhaseLayers::MOVING;

                // Sensors should collide with moving objects and other sensors
                case Layers::SENSOR:
                    return broadPhaseLayer == BroadPhaseLayers::MOVING || broadPhaseLayer == BroadPhaseLayers::SENSOR;

                default:
                    return false;
            }
        }
    };

    // This class defines a ObjectLayerPairFilter::ShouldCollide function that checks if an ObjectLayer collides with
    // another ObjectLayer.
    class JoltObjectLayerPairFilter : public JPH::ObjectLayerPairFilter
    {
    public:
        virtual bool ShouldCollide(JPH::ObjectLayer inObject1, JPH::ObjectLayer inObject2) const override
        {
            // This is only a check of layer against layer. The collision masks of actors and objects are checked by
            // body filters and contact validation callbacks.
            switch (inObject1)
            {
                // Static layers should collide with dynamic layers
                case Layers::DOOR:
                case Layers::WORLD:
                case Layers::HEIGHTMAP:
                    return inObject2 == Layers::DYNAMIC_WORLD || inObject2 == Layers::ACTOR
                        || inObject2 == Layers::PROJECTILE || inObject2 == Layers::DEBRIS;

                // Water collides with actors and projectiles, but NOT dynamic objects (they use buoyancy)
                case Layers::WATER:
                    return inObject2 == Layers::ACTOR || inObject2 == Layers::PROJECTILE;

                // Dynamic world objects should NOT collide with water - they use buoyancy forces instead
                case Layers::DYNAMIC_WORLD:
                    return inObject2 == Layers::WORLD || inObject2 == Layers::HEIGHTMAP || inObject2 == Layers::DOOR
                        || inObject2 == Layers::ACTOR || inObject2 == Layers::PROJECTILE
                        || inObject2 == Layers::DYNAMIC_WORLD || inObject2 == Layers::SENSOR
                        || inObject2 == Layers::DEBRIS;

                // Actors and projectiles collide with water (for water walking, projectile stopping)
                case Layers::PROJECTILE:
                case Layers::ACTOR:
                    return inObject2 == Layers::WORLD || inObject2 == Layers::HEIGHTMAP || inObject2 == Layers::DOOR
                        || inObject2 == Layers::WATER || inObject2 == Layers::ACTOR || inObject2 == Layers::PROJECTILE
                        || inObject2 == Layers::DYNAMIC_WORLD || inObject2 == Layers::SENSOR;

                // Sensors should collide with other sensors, actors and projectiles
                case Layers::SENSOR:
                    return inObject2 == Layers::SENSOR || inObject2 == Layers::PROJECTILE || inObject2 == Layers::ACTOR;

                // Debris (ragdolls) should collide with static world, doors and dynamic objects
                case Layers::DEBRIS:
                    return inObject2 == Layers::WORLD || inObject2 == Layers::HEIGHTMAP || inObject2 == Layers::DOOR
                        || inObject2 == Layers::DYNAMIC_WORLD;

                default:
                    return false;
            }
        }
    };
}

#endif

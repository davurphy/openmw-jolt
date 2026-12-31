#ifndef OPENMW_MWPHYSICS_CONSTANTS_H
#define OPENMW_MWPHYSICS_CONSTANTS_H

namespace MWPhysics
{
    static constexpr float sStepSizeDown = 62.0f;

    static constexpr float sMinStep = 10.0f; // hack to skip over tiny unwalkable slopes
    static constexpr float sMinStep2 = 20.0f; // hack to skip over shorter but longer/wider/further unwalkable slopes
    // whether to do the above stairstepping logic hacks to work around bad morrowind assets - disabling causes problems
    // but improves performance
    static constexpr bool sDoExtraStairHacks = true;

    static constexpr float sGroundOffset = 1.0f;

    // Arbitrary number. To prevent infinite loops. They shouldn't happen but it's good to be prepared.
    static constexpr int sMaxIterations = 8;
    // Allows for more precise movement solving without getting stuck or snagging too easily.
    static constexpr float sCollisionMargin = 0.2f;
    // Allow for a small amount of penetration to prevent numerical precision issues from causing the "unstuck"ing code
    // to run unnecessarily Currently set to 0 because having the "unstuck"ing code run whenever possible prevents some
    // glitchy snagging issues
    static constexpr float sAllowedPenetration = 0.0f;

    // Dead and paralysed actors under water rise to the surface at this speed
    static constexpr float sFloatUpSpeed = 25.0f;
    // When sliding would send an actor on the ground back the way it came, its move ends there if it turned about an
    // axis that is closer to upright than to level. This is the cosine of 45 degrees.
    static constexpr float sUprightAxis = 0.7071f;
    // When an actor is put on the ground, the ground a thin ray finds straight below it is taken in place of the
    // ground its shape finds if the two are further apart than this
    static constexpr float sSpawnPointTolerance = 35.0f;
    // After this many steps in a row in which an actor was stuck, the unstuck pass leaves it alone
    static constexpr unsigned int sStuckFramesLimit = 10;
    // ... until the actor is this far from where it was last stuck
    static constexpr float sStuckRetryDistance = 10.0f;
    // The last thing the unstuck pass tries is this far straight up
    static constexpr float sUnstuckLift = 10.0f;
}

#endif

#pragma once

// Test target only. No entry in the production ABI.
struct FixtureStep {unsigned variant,frame,kind;};
struct FixtureReply {
    unsigned count,checks,failed,nonzero,angular;
    struct RowSet {
        unsigned positionMask,velocityMask,changed,direct,omitted;
        int capture,admit;
        float condition,position[2],velocity[2],source[2][3],t[2][3];
    } data[2];
};

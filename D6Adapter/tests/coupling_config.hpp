#pragma once
#include "../examples/tgs_settings.hpp"

// Check that the shared examples continue to build exactly one free shaft
// coordinate. The simulation tests rely on five passive rows per shaft.
namespace coupling_config {
inline d6::Parameters configure(const d6::Session& s,d6::Axis axis,bool driven) {
    const auto p=migrated::shaft(s,axis,driven);
    for (unsigned i=0;i<6;++i) {
        d6::Motion motion;
        CHECK(p.getMotion(d6::Axis(i),motion)==D6_OK);
        CHECK(motion==(d6::Axis(i)==axis?d6::Motion::Free:d6::Motion::Locked));
    }
    if (driven) {
        d6::Drive drive=d6::Drive::Twist;
        D6Drive data;
        CHECK(p.getDrive(drive,data)==D6_OK && data.force_limit==4 && data.output_force);
    }
    return p;
}
}

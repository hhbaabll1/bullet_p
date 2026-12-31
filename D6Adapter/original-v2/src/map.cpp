// Keep the pinned ABI-to-PhysX field mapping private to this translation unit.
#include "prep.cpp"
#include <stdexcept>
physxbridge::D6Drive mapDrive(const D6DescV1& input) {
    auto safe=input;
    for (auto& f:safe.frame) f.q={0,0,0,1};
    physxbridge::D6Drive d;
    if(!convert(safe,d)) throw std::invalid_argument("invalid D6 descriptor flags or frame");
    // The original setter accepts sane, slightly non-unit frames. Let it
    // validate and normalize once instead of imposing the shader's unit test.
    d.frame0=transform(input.frame[0]);
    d.frame1=transform(input.frame[1]);
    return d;
}

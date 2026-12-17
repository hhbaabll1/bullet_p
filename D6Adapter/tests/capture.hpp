#pragma once
#include <d6adapter/joint.hpp>
#include <cstdio>

// Optional test-only capture. No engine headers or pointer values in the file.
inline bool writePair(std::FILE* out, d6::Backend route, const char* group, unsigned id,
               const D6InputV1& input, const D6BatchV1& actual) {
    if (!out) return true;
    char name[64] = {};
    static_assert(sizeof(name)+sizeof(input)+sizeof(actual)==2492, "unexpected D6PAIR01 layout");
    const int n=std::snprintf(name,sizeof(name),"host%u_%s_%s_%03u_f%u",
                              unsigned(sizeof(btScalar)*8),route==d6::Backend::TGS?"TGS":"PGS",
                              group,id,unsigned(input.desc.limits_are_forces));
    return n>0 && unsigned(n)<sizeof(name) &&
          std::fwrite(name,sizeof(name),1,out)==1 &&
          std::fwrite(&input,sizeof(input),1,out)==1 &&
          std::fwrite(&actual,sizeof(actual),1,out)==1;
}

#pragma once
#include <cmath>
#include <cfenv>
#include <limits>
#include <type_traits>
#if defined(__SSE__)
#include <xmmintrin.h>
#endif
namespace d6n {
static_assert(sizeof(float)==4 && sizeof(double)==8 &&
    std::numeric_limits<float>::is_iec559 && std::numeric_limits<double>::is_iec559,
    "D6 requires IEEE binary32 and binary64");
// Reject incompatible modes, never rewrite a caller's floating-point environment.
inline bool environment() noexcept {
#if defined(__SSE__)
    if (_mm_getcsr() & ((1u<<15)|(1u<<6)|(3u<<13))) return false;
#endif
    return std::fegetround()==FE_TONEAREST;
}
// Exact preflight for binary64 -> binary32 in round-to-nearest-even.
// The midpoint below the least subnormal rounds to even zero.
inline bool fitsSource(double x) noexcept {
    return std::isfinite(x) && std::abs(x)<=std::numeric_limits<float>::max() &&
           (x==0 || std::abs(x)>double(std::numeric_limits<float>::denorm_min())*.5);
}
// Caller-supplied values: validate BEFORE a narrowing cast. Keep signed zero,
// permit representable subnormals, reject nonzero-to-zero. No write on error.
template<class T> inline bool input(double value,T& dst,bool exact=false) noexcept {
    if(sizeof(T)==sizeof(float) ? !fitsSource(value) : !std::isfinite(value))return false;
    const T encoded=static_cast<T>(value);
    if((encoded==0 && value!=0) || (exact && double(encoded)!=value))return false;
    dst=encoded;
    return true;
}
// Computed source quantities round once at their existing source boundary.
// IEEE gradual underflow including rounding to zero is part of source arithmetic.
template<class T> inline float source(T x) noexcept {
    return std::isfinite(x) && std::abs(x)<=std::numeric_limits<float>::max()
          ? static_cast<float>(x) : std::numeric_limits<float>::quiet_NaN();
}
template<class T> inline float breakLimit(T x) noexcept {
    return x>=T(std::numeric_limits<float>::max()) ? std::numeric_limits<float>::max() : source(x);
}
template<class T> inline bool step(double x,T& host,float& shader,bool exact=false) noexcept {
    if(!(x>0) || !environment() || !input(x,shader,exact) || !std::isnormal(shader))return false;
    host=sizeof(T)==sizeof(float)?T(shader):T(x);
    return true;
}
}

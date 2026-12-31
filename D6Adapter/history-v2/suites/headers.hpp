#pragma once
// Original test files rely on transitive includes in the MSVC standard library.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#if defined(__linux__)
// The three immediate-mode oracles request 16-byte aligned constraint
// blocks with arbitrary byte counts. aligned_alloc would require rounding.
inline void* _aligned_malloc(std::size_t bytes, std::size_t alignment) noexcept {
    void* block = nullptr;
    return ::posix_memalign(&block, alignment, bytes) == 0 ? block : nullptr;
}
inline void _aligned_free(void* block) noexcept { std::free(block); }
#endif

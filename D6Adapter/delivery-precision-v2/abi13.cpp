// C++17 consumer checks C layout and calls a function table obtained in C.
#include <d6n/host.h>
#include <d6e/host.h>
#include <d6z/host.h>
#include <cstddef>
#include <cstdio>

extern "C" int abi13_run(const char *, const std::size_t *, std::size_t);

extern "C" int abi13_row(const D6JHostV2 *rows)
{
    // Half an ulp at +1. The stored impulse rounds to +1 while the native
    // velocity update still receives the raw increment.
    const unsigned policies = rows->scalar_bytes == 4 ? 1u : 3u;
    for (unsigned p = 1; p <= policies; ++p) {
        D6JInputV2 x{};
        x.version = D6J_ABI_V2;
        x.size = sizeof x;
        x.policy = p;
        x.movable = 1;
        x.scale[0] = x.scale[1] = x.inverse_diagonal = 1;
        x.linear[0][0] = x.linear_factor[0][0] = x.inv_mass[0][0] = 1;
        x.previous = x.upper = 1;
        x.lower = -2;
        x.rhs = p == D6J_SOURCE32 ? 0x1p-24 : 0x1p-53;
        const unsigned modes[] = { D6R_NATIVE, D6R_STORED, D6R_SCALED };
        for (unsigned mode : modes) {
            x.mode = mode;
            D6JResultV2 y{};
            const auto rc = rows->evaluate(&x, sizeof x, &y, sizeof y);
            const double delta = mode == D6R_NATIVE ? x.rhs : 0;
            if (rc != D6_OK || y.raw != x.rhs || y.clamp || y.candidate != 1 ||
                y.stored_delta != 0 || y.applied != delta || y.new_linear[0][0] != delta) {
                std::fprintf(stderr, "D6J C++ call policy=%u mode=%u status=%d\n", p, mode, int(rc));
                return 1;
            }
        }
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
#define L(T, first, last) sizeof(T), alignof(T), offsetof(T, first), offsetof(T, last)
    constexpr std::size_t layout[] = {
        L(D6XApiV2, open, can_unload), L(D6NHostV2, contract, inspect),
        L(D6EHostV2, create, evaluate), L(D6JHostV2, create, read),
        L(D6WHostV2, configure, replay), L(D6HHostV2, step, read),
        L(D6VHostV2, step, read), L(D6ZHostV2, step, read),
        L(D6JInputV2, scale, rhs), L(D6JResultV2, candidate, new_linear)
    };
#undef L
    return abi13_run(argv[1], layout, sizeof layout / sizeof *layout);
}

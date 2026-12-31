#ifndef D6L_HOST_H
#define D6L_HOST_H
#include <d6f/host.h>
#define D6L_EXT_HOST UINT32_C(0x44364c32)
#define D6L_ABI_V2 UINT32_C(0x00020000)
#ifdef __cplusplus
extern "C" {
#endif
typedef struct D6LSampleV2 {
    uint64_t sequence,revision;
    uint32_t backend,broken;
    double dt,force[2][3],torque[2][3],linear_impulse[2][3],angular_impulse[2][3];
    double host_linear_impulse[3],host_angular_impulse[3];
} D6LSampleV2;
typedef struct D6LStatsV2 {
    uint64_t committed,rolled_back,failed;
    uint32_t active,reserved;
} D6LStatsV2;
typedef struct D6LHostV2 {
    uint32_t version,size;
    D6Status (*capacity)(D6XHandle world,D6XHandle joint,uint32_t count);
    /* Oldest first. Null output with capacity 0 queries count. */
    D6Status (*history)(D6XHandle world,D6XHandle joint,D6LSampleV2* out,
                        uint32_t stride,uint32_t capacity,uint32_t* count);
    /* One transaction per physical substep. No recursive stepping. */
    D6Status (*protect)(D6XHandle world,uint32_t enable);
    D6Status (*stats)(D6XHandle world,D6LStatsV2* out,uint32_t bytes);
    /* Versioned sidecar. Restore into the same authored scene configuration. */
    D6Status (*save)(D6XHandle world,const char* path);
    D6Status (*restore)(D6XHandle world,const char* path);
} D6LHostV2;
D6Status d6l_query(uint32_t version,uint32_t bytes,D6LHostV2* out);
#ifdef __cplusplus
}
#endif
#endif

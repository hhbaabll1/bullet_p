#ifndef D6B_HOST_H
#define D6B_HOST_H
#include <d6x/host.h>
#ifdef __cplusplus
extern "C" {
#endif
#define D6B_EXT_HOST UINT32_C(0x44364206)
typedef struct {
    uint32_t version,size;
    uint64_t id,revision;
    D6InputV1 input;
    D6BatchV1 batch;
} D6BSampleV2;
typedef struct {
    uint32_t version,size;
    D6Quat body[2]; /* signed world COM orientations */
} D6BPairV2;
typedef struct {
    uint32_t version,size,sample_bytes,pair_bytes;
    /* Select D6X_PREVIEW or D6X_LAST_BATCH. The latter never rebuilds. */
    D6Status (*sample)(D6XHandle,D6XHandle,uint32_t,D6BSampleV2*,uint32_t);
    /* Opt in to the source setter. Subsequent host.update calls use the
       same sane-input normalization. Extended mode requires set_pair. */
    D6Status (*create_source)(D6XHandle,D6XHandle,const D6XJointV2*,uint32_t,D6XHandle*);
    D6Status (*set_pair)(D6XHandle,D6XHandle,const D6BPairV2*,uint32_t);
    D6Status (*get_pair)(D6XHandle,D6XHandle,D6BPairV2*,uint32_t);
    /* Legacy V2 relative-cover mode only. Use host.control(CLEAR_CONTINUITY)
       to clear either mode. The original host table and size are unchanged. */
    D6Status (*seed_relative)(D6XHandle,D6XHandle,const D6Quat*,uint32_t);
} D6BHostV2;
#ifdef __cplusplus
}
#endif
#endif

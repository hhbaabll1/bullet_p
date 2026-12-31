#ifndef D6LR_HOST_H
#define D6LR_HOST_H
#include <d6l/host.h>
#define D6LR_ABI_V2 UINT32_C(0x00020000)
#ifdef __cplusplus
extern "C" {
#endif
enum { D6LR_OFF=0, D6LR_SUBSTEP=1, D6LR_REQUEST=2 };
/* Match the precision of the linked Host and Dynamics pair.
   Legacy life.protect selects OFF or SUBSTEP. Statistics count physical
   substeps. Only the explicitly selected REQUEST mode rolls back a prefix. */
D6Status d6r_protect(D6XHandle world,uint32_t policy);
typedef struct D6LRHostV2 {
    uint32_t version,size;
    D6Status (*protect)(D6XHandle world,uint32_t policy);
    D6Status (*mode)(D6XHandle world,uint32_t* policy);
    /* Restore a standard life.save sidecar into a reordered, prebuilt model.
       Success restores constraint enumeration in archive order. Body slots stay put.\n       Maps are zero-based, indexed by saved slot, value is current slot. */
    D6Status (*restore_mapped)(D6XHandle world,const char* path,
        const uint32_t* bodies,uint32_t body_count,const uint32_t* constraints,uint32_t constraint_count);
} D6LRHostV2;
D6Status d6lr_query(uint32_t version,uint32_t bytes,D6LRHostV2* out);
#ifdef __cplusplus
}
#endif
#endif

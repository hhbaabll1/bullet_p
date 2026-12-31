#ifndef D6G_HOST_H
#define D6G_HOST_H
#include <d6i/host.h>
/* Feature check for the paired host and Dynamics libraries. Both TGS
 * routes still use D6CHostV2.configure/report/snapshot and D6XHostV2.step.
 * D6T_INTERLEAVED is reserved for SI-driven mode 3A. */
#define D6G_TGS_HISTORY_V2 UINT32_C(0x00020000)
#ifdef __cplusplus
extern "C" {
#endif
uint32_t d6g_tgs_history_version(void);
#ifdef __cplusplus
}
#endif
#endif

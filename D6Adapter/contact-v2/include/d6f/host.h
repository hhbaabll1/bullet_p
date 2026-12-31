#ifndef D6F_HOST_H
#define D6F_HOST_H
#include <d6g/host.h>
/* D6TOptionsV2.flags. Extended cold contacts use NATIVE, CONTACTS and
 * RESTART. Anchor and platform permissions are independent. No row
 * injection in either phase. INTERLEAVED enables the SI side of 3A. */
enum {
    D6T_KINEMATIC_CONTACTS=128,
    D6T_TORSION=256,
    D6T_CONTACT_MOTION=512,
    D6T_ANISOTROPIC=1024,
    D6T_ANISOTROPIC_ROLLING=2048
};
#define D6F_CONTACT_V2 UINT32_C(0x00020000)
#ifdef __cplusplus
extern "C" {
#endif
uint32_t d6f_contact_version(void);
#ifdef __cplusplus
}
#endif
#endif

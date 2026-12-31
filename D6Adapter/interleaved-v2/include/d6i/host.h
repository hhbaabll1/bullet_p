#ifndef D6I_HOST_H
#define D6I_HOST_H
#include <d6m/host.h>
/* D6THostV2.step, together with D6T_NATIVE. In the interleaved world
 * P=0, V=N means N single-stage SI sweeps; the sole total is exposed in
 * velocity_* fields. For paired operation P must match the effective TGS
 * position count. V is independently budgeted. D6T_RESTART replaces D6
 * totals only. TGS and native SI responses survive the stage boundary. */
enum { D6T_INTERLEAVED = 64 };
#endif

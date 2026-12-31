#ifndef D6M_HOST_H
#define D6M_HOST_H
#include <d6t/host.h>
/* Opt in on D6TOptionsV2.flags. Existing ABI, budgets and trace layout.
   Native-only islands keep ordinary SI. CONTACTS requires NATIVE. */
enum { D6T_NATIVE = 16, D6T_CONTACTS = 32 };
#endif

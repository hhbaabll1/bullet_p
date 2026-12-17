// GNU/ELF test build only. The host's internal bridge creates its own
// btSequentialImpulseConstraintSolver subclass. Count the arguments at
// the entry to Bullet's actual converters, forwarding unchanged.
#include "tgs_common.hpp"
using SI=btSequentialImpulseConstraintSolver;
extern "C" {
void actualJoints(SI*,btTypedConstraint**,int,const btContactSolverInfo&) asm("__real_" D6_SI_JOINTS);
void watchJoints(SI*,btTypedConstraint**,int,const btContactSolverInfo&) asm("__wrap_" D6_SI_JOINTS);
void actualContacts(SI*,btPersistentManifold**,int,const btContactSolverInfo&) asm("__real_" D6_SI_CONTACTS);
void watchContacts(SI*,btPersistentManifold**,int,const btContactSolverInfo&) asm("__wrap_" D6_SI_CONTACTS);

void watchJoints(SI* self,btTypedConstraint** list,int n,const btContactSolverInfo& info) {
    ++tgs::si.jointCalls;
    tgs::si.joints+=n;
    actualJoints(self,list,n,info);
}
void watchContacts(SI* self,btPersistentManifold** list,int n,const btContactSolverInfo& info) {
    ++tgs::si.contactCalls;
    tgs::si.contacts+=n;
    actualContacts(self,list,n,info);
}
}

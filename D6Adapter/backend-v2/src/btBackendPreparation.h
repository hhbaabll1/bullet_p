// Optional generic 1D extension for the isolated host. No engine-specific
// descriptor, callback into a foreign solver, or change to btTypedConstraint.
#ifndef BT_BACKEND_PREPARATION_H
#define BT_BACKEND_PREPARATION_H
#include <LinearMath/btVector3.h>
struct btPrepared1D {
    btVector3 arm[2],correction[2],locked[2],spin[2];
    bool ready=false;
    int positionSweeps=0,positionCount=0,velocityCount=0;
    btScalar dt=0,h=0,response=0,initialSpeed=0,kinematicSpeed=0,targetVelocity=0;
    btScalar initialBias=0,biasScale=0,maxBias=0,velocityMultiplier=0;
    btScalar lower=0,upper=0,inverseDiagonal=0,cfm=0,positionRhs=0,velocityRhs=0;
    btScalar lastPositionRhs=0,lastVelocityRhs=0,positionImpulse=0,velocityImpulse=0;
    btPrepared1D() {
        for(int i=0;i<2;++i){arm[i].setZero();correction[i].setZero();locked[i].setZero();spin[i].setZero();}
    }
};
// Link-time guard against accidentally pairing the new binding with a
// previous host archive that cannot interpret projected 1D rows.
unsigned btBackendPreparationVersion();
class btBackendPreparation {
public:
    virtual ~btBackendPreparation() {}
    // Stable object-owned storage for the current solve. Never retain it
    // beyond the owner's current physical substep.
    virtual btPrepared1D* prepared1D(int active)=0;
};
#endif

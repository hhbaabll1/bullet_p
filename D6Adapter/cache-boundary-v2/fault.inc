// Compiled only in the non-installed fault worker. Inject once on row 1,
// after row 0 has passed validation. Keep the shipping type exact.
#ifdef D6OC_SEED_TEST

#include <limits>
struct TestDrive final:btPhysXD6DriveConstraint {
    using btPhysXD6DriveConstraint::btPhysXD6DriveConstraint;
    mutable bool injected=false;
    bool selected(const char* mode)const{
        // The isolated worker has a fixed environment. Use three valid
        // context configurations to select the test in this target only.
        return !std::strcmp(mode,!m_context.restartPgsVelocityFromZero?"capture":
                            m_context.useStoredPgsImpulseDelta?"velocity":"position");
    }
    bool getPgsWarmStartImpulse(int row,bool velocity,btScalar& v)const override {
        if(!btPhysXD6DriveConstraint::getPgsWarmStartImpulse(row,velocity,v))return false;
        if(!injected && row==1 && selected(velocity?"velocity":"position")){
            injected=true;
            v=std::numeric_limits<btScalar>::quiet_NaN();
        }
        return true;
    }
    void finishRow(const btSolverConstraint& r,int i)override{
        btPhysXD6DriveConstraint::finishRow(r,i);
        if(!injected && i==1 && selected("capture")){
            injected=true;
            diagnostics[i].velocityImpulse=std::numeric_limits<float>::quiet_NaN();
        }
    }
};
#endif

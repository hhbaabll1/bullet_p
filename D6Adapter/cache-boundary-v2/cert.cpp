// Compiled into the separate cert-only executable. The upstream test fixture
// supplies dependent rows, the production compactor, PGS and phase observers.
#include "packet.hpp"
#include "fixture.inc"
FixtureReply runFixture(const FixtureStep in){
    static std::unique_ptr<ChangeRectWorld> state;
    static unsigned last=0,next=0;

    if(in.kind==2){
        if(state || in.frame || in.variant)throw std::invalid_argument("expected preflight");
        changeAlgebra();changeRejections();changeBounds();changeProtocol();changeMovingProtocol();changeWorldPolicy();
        FixtureReply result{};
        result.failed=failures;result.checks=checks;result.count=changeAlgebraCases;
        result.nonzero=changeRejects;
        return result;
    }
    const auto k=in.variant;
    if(k>=64 || in.frame>=9 || in.kind>1)throw std::invalid_argument("invalid frame");
    const int count=k&1?2:1,kind=(k>>1)&1;
    if(!in.frame){
        last=k;next=0;
        state.reset(new ChangeRectWorld(count,kind,(k&4)?PreprocessMode::ImprovedSlerp:
            PreprocessMode::HardOrthogonalize,k&8,k&16,k&32?16:1,!in.kind));
    }
    if(!state || last!=k || next!=in.frame)throw std::invalid_argument("invalid frame");
    ++next;
    auto& w=*state;
    frameId=int(in.frame);caseId=100+int(k);
    for(int b=1;b<=count;++b){
        const btVector3 speed((frameId<4?1.f:-.5f)*b,.25f*b,0);
        if(kind){
            btVector3 angular(0,0,0);
            if(frameId){
                const bool first=w.solver.stage[0].rows[0].m_originalContactPoint==w.joints[0].get();
                if(b==1)angular=speed;
                else if(!first)angular=-btVector3(frameId<4?1.f:-.5f,.25f,0);
            }
            w.bodies[b]->setAngularVelocity(angular);
        }else w.bodies[b]->setLinearVelocity(speed);
    }
    // Step 8 repeats the exact layout of step 7 to check direct reuse.
    const int layout=frameId==8?7:frameId;
    for(auto& j:w.joints){
        j->shear=kind?0:layout%3==0?0:layout%3==1?.5f:-.25f;
        j->permute=layout%2!=0;
    }
    const auto start=checks;
    const int nz=changeWorldNonzero,ang=changeWorldAngular;
    // On the strict track enable conversion only after two layout
    // mismatches. Policy change invalidates one more step.
    if(in.kind && frameId==3)w.context.allowPreparedBasisChange=true;
    w.step();changeAuditWorld(w);
    FixtureReply out{};
    out.checks=unsigned(checks-start);out.failed=unsigned(failures);
    out.count=count;out.nonzero=changeWorldNonzero-nz;out.angular=changeWorldAngular-ang;
    for(int i=0;i<count;++i){
        auto& j=*w.joints[i];auto& e=out.data[i];
        if(!j.ready || j.rows.active.count!=2 || j.snapshot.sourceCount!=3)throw std::runtime_error("missing fixture rows");
        e.positionMask=j.report.positionSeedRows;e.velocityMask=j.report.velocitySeedRows;
        e.changed=j.report.candidate.preparedBasisChanged;e.direct=j.report.candidate.preparedRowsReused;
        e.condition=j.report.candidate.preparedBasisCondition;
        e.omitted=j.rows.selection.omittedMask;
        e.capture=int(j.report.capture);e.admit=int(j.report.admission);
        for(int r=0;r<2;r++){
            e.position[r]=j.position[r];e.velocity[r]=j.velocity[r];
            for(int s=0;s<3;++s)e.t[r][s]=j.rows.t.weights[r][s];
        }
        for(int s=0;s<3;++s){
            e.source[0][s]=j.snapshot.entries[s].positionImpulse;
            e.source[1][s]=j.snapshot.entries[s].velocityImpulse;
        }
    }
    return out;
}

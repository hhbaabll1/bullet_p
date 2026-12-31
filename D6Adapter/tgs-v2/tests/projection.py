"""Run the step 8 raw-arm oracle again on the *second* live substep.

Usage: projection.py backend-v2/tests/geometry.cpp BUILD/tgs_projection.cpp
The frozen solver, provider and baseline test are never modified.
"""
from pathlib import Path
import sys

s = Path(sys.argv[1]).read_text()
def replace(a,b,n=1):
    global s
    if s.count(a)!=n: raise ValueError(a)
    s=s.replace(a,b)

replace('#include <d6k/host.h>','#include <d6i/host.h>')
replace('D6KHostV2 backend{};',r'''D6KHostV2 backend{};
D6CHostV2 cache{};
unsigned policy=0,warm=0,declined=0,observe=0,injected=0,geometryRows=0;
double maxDV=0,maxDW=0,maxMap=0;
''')
# For mode 3B, A participates in the native SI phase before any TGS row.
# Observe A there. B is TGS-only and is visible in TGS BEFORE.
replace('    std::vector<Sample> samples;',r'''    std::vector<Sample> samples;
    const btTypedConstraint* point=nullptr;
    bool sawSI=false;
    V firstV=z,firstW=z;
''')
replace('        return &c==owner?',r'''        if(&c==point)return btSolverRowKey(74,uint64_t(i)+1);
        return &c==owner?''')
replace('        Sample s;',r'''        if(e.backend==BT_HOOK_SI){
            if(!sawSI && e.kind==BT_HOOK_BEFORE){
                btSolverRowSample row;
                if(e.iteration || !b.read(0,row) || row.key.owner!=74)return false;
                sawSI=true;firstV=row.velocity[0];firstW=row.spin[0];
            }
            return true;
        }
        Sample s;''')
# Use exactly the same off-centre mixed locks and inertia tensor as step 8.
# Leave the last linear axis free so limit activation cannot alter the basis.
replace('fixed{c,d,','fixed{a,d,')
replace('if(!mixed && (rb==&c||rb==&d))continue;','if(!mixed && rb==&c)continue;')
replace('v.axis[2].motion=D6_LIMITED;v.axis[2].lower=-.25f;v.axis[2].upper=.125f;',
        'v.axis[2].motion=D6_FREE;')
replace('        if(locks==2){v.distance_enabled=1;v.distance=.125f;v.linear_intervals_enabled=0;}','')
replace('        if(mixed){OK(d6::addBulletPGS(sim,point,true));OK(d6::addPhysXTGS(sim,fixed,true));}',
r'''        if(mixed)OK(d6::addBulletPGS(sim,point,true));
        OK(d6::addPhysXTGS(sim,fixed,true));
        D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,policy==1?3u:7u,
            D6_REUSE_ALLOW_SCALED|D6_REUSE_ALLOW_MIXED|D6_REUSE_ALLOW_MOVING};
        if(policy)opt.reuse_flags|=D6_REUSE_ALLOW_MOVING_MIXED;
        OK(cache.configure(w,j,&opt,sizeof opt));
''')
replace('        create();',r'''        create();
        OK(host.step(w,&step,sizeof step));
        D6CSnapshotV2 previous{};
        OK(cache.snapshot(w,j,&previous,sizeof previous));
        CHECK(previous.map.active_count==5 && previous.map.cross_kind_mask);
        V velocity[]={a.getLinearVelocity(),b.getLinearVelocity()};
        V spin[]={a.getAngularVelocity(),b.getAngularVelocity()};
        const btMatrix3x3 inv[]={a.getInvInertiaTensorWorld(),b.getInvInertiaTensorWorld()};
        if(probe && mixed)probe->point=&point;''')
replace('        CHECK(i.prepare_calls==1 && i.completed==1 && i.feedback_valid);',
        '        CHECK(i.prepare_calls==2 && i.completed==2 && i.feedback_valid);')
replace('        if(mixed)CHECK(d.getLinearVelocity().length2()>1e-12);',r'''        CHECK(d.getLinearVelocity().length2()>1e-12);
        if(probe){
            CHECK(probe->sawSI==bool(mixed));
            D6CReportV2 report{};D6CSnapshotV2 snap{};
            OK(cache.report(w,j,&report,sizeof report));
            OK(cache.snapshot(w,j,&snap,sizeof snap));
            CHECK(report.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
            CHECK(report.had_history && report.capture==D6_REUSE_READY);
            CHECK(report.admission==(policy?D6_REUSE_READY:D6_REUSE_UNSUPPORTED_TRANSFORM));
            CHECK(report.position_seed_rows==(policy==2?31u:0u) && !report.velocity_seed_rows);
            CHECK(snap.map.cross_kind_mask && snap.map.active_count==5 && p.active.count==5 && p.source.count==5);
            CHECK(snap.map.phases==(D6P_POSITION|D6P_VELOCITY));
            if(policy){
                CHECK(report.candidate.count==5 && report.candidate.basis_inverted &&
                      report.candidate.moving_basis_predicted && !report.candidate.position_clamped);
            }
            CHECK(probe->samples.size()==10 && probe->samples.front().values.size()==5);
            const auto& first=probe->samples.front().values;
            const auto& mass=p.active.mass_scale;
            const double ls[]={mass.linear0,mass.linear1},as[]={mass.angular0,mass.angular1};
            const double inverseMass[]={a.getInvMass(),b.getInvMass()};
            V dv[]={z,z},dw[]={z,z};
            unsigned nonzero=0,bits=0;
            for(const auto& r:first){
                CHECK(r.source>=0 && r.source<5);
                const unsigned k=unsigned(r.source);
                CHECK(!(bits&(1u<<k)));bits|=1u<<k;
                const double seed=policy==2?report.candidate.position[k]:0;
                CHECK(near(report.seed[k],seed) && near(r.impulse,seed));
                if(std::abs(seed)>1e-6)++nonzero;
                for(int end=0;end<2;++end){
                    dv[end]+=r.linear[end]*btScalar(seed*ls[end]*inverseMass[end]);
                    dw[end]+=(inv[end]*r.angular[end])*btScalar(seed*as[end]);
                }
            }
            CHECK(bits==31 && (policy==2?nonzero>=2:!nonzero));
            injected+=nonzero;
            // The old source-space total must survive a changing mixed basis.
            for(unsigned col=0;col<5;++col){
                const auto& x=p.source.rows[col];
                int old=-1;
                for(int k=0;k<5;++k){
                    const auto& y=previous.plan.source.rows[k];
                    if(x.axis==y.axis && x.kind==y.kind)old=k;
                }
                CHECK(old>=0);
                for(int ph=1;ph<=2;++ph){
                    double raw=0,filter=0,prediction=0;
                    for(unsigned k=0;k<5;++k){
                        const double weight=p.weights[k][col];
                        const auto total=snap.map.active[ph][k];
                        CHECK(near(total,t.map.result.active[ph][k]));
                        raw+=weight*total;
                        if(p.active.rows[k].flags&D6_OUTPUT_FORCE)filter+=weight*total;
                        if(policy)prediction+=weight*(ph==1?report.candidate.position[k]:report.candidate.velocity[k]);
                    }
                    CHECK(near(raw,snap.map.source[ph][col]) && near(filter,snap.map.filtered[ph][col]));
                    if(policy){
                        const double history=previous.map.source[ph][old];
                        maxMap=std::max(maxMap,std::abs(history-prediction));
                        CHECK(near(history,prediction));
                    }
                }
            }
            for(int end=0;end<2;++end){
                const V actualV=(mixed && !end?probe->firstV:first[0].velocity[end])-velocity[end];
                const V actualW=(mixed && !end?probe->firstW:first[0].spin[end])-spin[end];
                CHECK(closeVec(actualV,dv[end]) && closeVec(actualW,dw[end]));
                if(policy==2)CHECK(dv[end].length()>1e-5 && dw[end].length()>1e-5);
                maxDV=std::max(maxDV,double((actualV-dv[end]).length()));
                maxDW=std::max(maxDW,double((actualW-dw[end]).length()));
                std::fprintf(csv,"%u,%u,%u,%u,%d,%d,%u,%u,%u,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n",
                    native,mixed,mode,policy,end,int(report.admission),report.candidate.moving_basis_predicted,
                    report.position_seed_rows,nonzero,double(actualV.length()),double(dv[end].length()),
                    double((actualV-dv[end]).length()),double(actualW.length()),double(dw[end].length()),
                    double((actualW-dw[end]).length()));
            }
            if(!policy)++declined;
            else if(policy==1)++observe;
            else ++warm;
        }''')

# The new step starts from two different transforms. Each Jacobian and
# response must use the initial basis of that endpoint for the current step.
replace('    const auto& basis=initial.getBasis();',
        '    const auto* start=probe.samples.front().pose;')
replace('V e=basis.getColumn(axis);','V e=start[0].getBasis().getColumn(axis);')
replace('    CHECK(shift.length()>.1);','    CHECK(shift.length()>1e-6);')
replace('const auto rotation=pose.getBasis()*basis.transpose();',
        'const auto rotation=pose.getBasis()*start[side].getBasis().transpose();')
replace('initial.getOrigin()', 'start[side].getOrigin()',2)
replace('            double motion=0,err=0;','            double motion=0,err=0,response=0;')
replace('                CHECK(closeVec(ang,sample.angular[side]));',r'''                CHECK(closeVec(ang,sample.angular[side]));
                const auto& mass=p.active.mass_scale;
                const auto basis=start[side].getBasis();
                const V local=basis.transpose()*ang;
                const V inverse=side?V(.5,.25,1./6):V(1,1./3,1./7);
                response+=lin.length2()*(side?.5*mass.linear1:mass.linear0)+
                    local.dot(local*inverse)*(side?mass.angular1:mass.angular0);''')
replace('            CHECK(sample.diagonal>0);','            CHECK(sample.diagonal>0 && near(sample.diagonal*response,1));')
s=s[:s.index('            std::fprintf(csv,"%u,%u,%u,%u,%u,%zu,')]+s[s.index('            ++rows;'):]
replace('            ++rows;','            ++geometryRows;')
replace('native,cpu,mixed,mode,angular_locks,sweep,phase,active,slot,angular_error,rhs_reference,rhs_solver,normalized_rhs_error',
        'native,mixed,mode,policy,end,admission,moving,seed_mask,nonzero,dv,expected_dv,dv_error,dw,expected_dw,dw_error')
s=s[:s.index('    for(native=0;native<2;')]+r'''    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    for(native=0;native<2;++native)for(mixed=0;mixed<2;++mixed)
    for(mode=D6_PRE_ORTHOGONAL;mode<=D6_PRE_IMPROVED_SLERP;++mode){
        locks=7;cpu=0;
        std::vector<double> cold;
        for(policy=0;policy<3;++policy){
            D6KTraceV2 trace{};
            Probe probe;
            const auto recorded=Scene{}.run(trace,nullptr);
            const auto observed=Scene{}.run(trace,&probe);
            CHECK(recorded==observed);
            if(!policy)cold=observed;
            if(policy==1)CHECK(cold==observed);
            verify(trace,probe);
        }
    }
    CHECK(scenes==24 && projected==24 && warm==8 && declined==8 && observe==8);
    CHECK(geometryRows==600 && injected>=16);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(csv) && !std::fclose(csv));
    std::printf("TGS PROJECTION PASS scenes=%u projected=%u warm=%u declined=%u observe=%u rows=%u injected=%u J=%.8g rhs=%.8g dv=%.8g dw=%.8g map=%.8g\n",
        scenes,projected,warm,declined,observe,geometryRows,injected,maxJ,maxBias,maxDV,maxDW,maxMap);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"projection native=%u mix=%u mode=%u policy=%u phase=%u active=%u: %s\n",
                 native,mixed,mode,policy,phaseIndex,rowIndex,e.what());
    return 1;
}
'''
Path(sys.argv[2]).write_text(s)

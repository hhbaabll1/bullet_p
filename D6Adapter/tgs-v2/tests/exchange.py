"""Reuse the Step 13 three-body fixture and its independent momentum oracle."""
from pathlib import Path
import sys
s=Path(sys.argv[1]).read_text()
def change(a,b):
    global s
    if s.count(a)!=1: raise ValueError(a)
    s=s.replace(a,b)
def block(a,b,v):
    i=s.index(a)
    change(s[i:s.index(b,i)],v)
change('D6THostV2 phases{};','D6CHostV2 cache{};')
change('int path,Vs,sign,reverseOrder,removePoint,stride;',
       'int path,Vs,sign,reverseOrder,removePoint,stride,arithmetic,policy;')
change('restarts=0;', 'warm=0;')
# path 0: D6 and Fixed. 1: both plus native. 2: native and D6 only.
change('f.fixed=dt*', 'f.fixed=path==2?0:dt*')
change('e.backend==BT_HOOK_TGS?1008u:removePoint?1u:15u','e.backend==BT_HOOK_TGS?(path==2?1u:1009u):14u')
block('        D6TOptionsV2 o','        return c.rc','        c.rc=host.step(c.w,&s,sizeof s);\n')
change('const int ns=P+Vs,nt=P+Vt;', 'const int ns=removePoint?0:Vs,nt=P+Vt;')
change('f.ns==(removePoint?1:4) && f.nt==6','f.ns==(removePoint?0:3) && f.nt==(path==2?1:7)')
block('            if(si){lambda[0]', '            NEAR(r.lambda[i]', '''            if(si)lambda[1]=r.lambda[1];
            else {lambda[0]=r.lambda[0];lambda[2]=r.lambda[2];}
            update();
        }
        for(int i=0;i<3;++i){
            if(si!=(i==1) || (i==2 && path==2))continue;
''')
change('    read(BT_HOOK_SI,BT_HOOK_PREPARED,-1,0);read(BT_HOOK_TGS,BT_HOOK_PREPARED,-1,0);',
'''    if(ns)read(BT_HOOK_SI,BT_HOOK_PREPARED,-1,0);
    read(BT_HOOK_TGS,BT_HOOK_PREPARED,-1,0);
    // This saturated motor produces exactly the force cap on every substep.
    // The very first SI BEFORE must already see the TGS velocity change.
    if(frame && policy==7){lambda[0]=-sign*8*dt;update();++warm;}
''')
block('        if(it==P && path==2)','        for(int backend:', '')
change(';read(BT_HOOK_SI,BT_HOOK_WRITEBACK,0,0);',';\n    if(ns)read(BT_HOOK_SI,BT_HOOK_WRITEBACK,0,0);')
change('        CHECK(std::abs(f.fixed)>1e-6);','''        if(path==2)NEAR(f.endV[2],base[2]);else CHECK(std::abs(f.fixed)>1e-6);''')
change('sim.setTgsNativeFloatArithmetic(false);','sim.setTgsNativeFloatArithmetic(arithmetic);')
change('si.m_numIterations=P+Vs;', 'si.m_numIterations=Vs;')
change('si.m_numIterations==P+Vs','si.m_numIterations==Vs')
change('d.backend=D6X_PGS','d.backend=D6X_TGS')
change('case 2:OK(d6::addPhysXTGS(sim,fixed,true));break;', 'case 2:if(path!=2)OK(d6::addPhysXTGS(sim,fixed,true));break;')
change('    CHECK(owner && sim.getConstraintBackend(owner)==BT_CONSTRAINT_BACKEND_BULLET);',
'''    D6COptionsV2 co{D6C_ABI_V2,sizeof co,unsigned(policy),0};
    OK(cache.configure(w,j,&co,sizeof co));
    CHECK(owner && sim.getConstraintBackend(owner)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);''')
change('    CHECK(sim.getConstraintBackend(&fixed)', '    if(path!=2)CHECK(sim.getConstraintBackend(&fixed)')
change('    sim.removeConstraint(&fixed);if(!removePoint)', '    if(path!=2)sim.removeConstraint(&fixed);\n    if(!removePoint)')
change('        NEAR(st.force[1][0]*dt,motor);','''        NEAR(st.force[1][0]*dt,motor);
        if(policy){
            D6CReportV2 report{};OK(cache.report(w,j,&report,sizeof report));
            CHECK(report.route==unsigned(removePoint?D6X_ROUTE_2:D6X_ROUTE_3B));
            CHECK(report.position_seed_rows==unsigned(policy==7 && frame+stride>1));
            CHECK(!report.velocity_seed_rows);
        }''')
change('    OK(api.extension(session,D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases));',
       '    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));')
change('world,path,si_velocity,','world,variant,si_budget,native_float,policy,')
change('"%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,', '"%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,')
change('worlds,path,Vs,sign,reverseOrder,removePoint,stride,frame,backend,it,phase,',
       'worlds,path,Vs,arithmetic,policy,sign,reverseOrder,removePoint,stride,frame,backend,it,phase,')
block('    for(path=0;', '    OK(api.release(session))', '''    for(arithmetic=0;arithmetic<2;++arithmetic)for(path=0;path<3;++path)for(int budget:{1,6,8}){
        Vs=budget;removePoint=path==0;
        for(reverseOrder=0;reverseOrder<2;++reverseOrder){
            std::vector<double> forward;
            for(int direction:{1,-1}){
                sign=direction;std::vector<double> plain;
                for(int flags:{0,3,7}){
                    policy=flags;stride=1;const auto singles=run();stride=N;const auto batch=run();
                    CHECK(singles.size()==24 && batch==singles);
                    if(!policy)plain=singles;
                    if(policy==3)CHECK(plain==singles);
                    if(direction==1)forward.insert(forward.end(),singles.begin(),singles.end());
                    else for(size_t i=0;i<singles.size();++i)
                        NEAR(-singles[i],forward[(policy==7?48:policy==3?24:0)+i]);
                }
            }
        }
    }
    CHECK(worlds==432 && steps==1296 && scans==12096 && overlap==3744 && warm==288);
''')
change('EXCHANGE PASS worlds=%u substeps=%u sweeps=%u overlap=%u restarts=%u','TGS EXCHANGE PASS worlds=%u substeps=%u sweeps=%u overlap=%u warm=%u')
change('worlds,steps,scans,overlap,restarts','worlds,steps,scans,overlap,warm')
Path(sys.argv[2]).write_text(s)

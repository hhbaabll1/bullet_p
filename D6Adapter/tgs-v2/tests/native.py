"""Run the five real SI joint fixtures with the motor on the TGS side."""
from pathlib import Path
import sys
s=Path(sys.argv[1]).read_text()
def change(a,b):
    global s
    if s.count(a)!=1:raise ValueError(a)
    s=s.replace(a,b)
change('D6THostV2 phases{};', 'D6CHostV2 cache{};')
change('D6T_EXT_HOST,D6T_ABI_V2,sizeof phases,&phases','D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache')
change('    f.d.desc.axis[0].motion=D6_FREE;', '''    f.d.backend=D6X_TGS;
    f.d.desc.limits_are_forces=1;
    f.d.desc.axis[0].motion=D6_FREE;''')
change('drive={0,128,1024,0,1}','drive={0,128,16,0,1}')
change('D6 drive delivers (4*sign - v_A) impulse','D6 motor saturates at sign*16*dt impulse')
change(s[s.index('    b.applyCentralForce'):s.index('    D6XJointInfoV2 status')],'''    const unsigned flags=path==0?0u:path==1?3u:7u;
    D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,flags,0};
    OK(cache.configure(f.w,f.j,&opt,sizeof opt));
    for(int frame=0;frame<2;++frame){
        // Native SI keeps its positional correction on the next step.
        const auto correction=sim.getSolverInfo().m_erp*(b.getCenterOfMassPosition().y()-
            f.body.getCenterOfMassPosition().y())/step.dt;
        const auto baseA=f.body.getLinearVelocity().y();
        const auto baseB=b.getLinearVelocity().y();
        const auto baseC=c.getLinearVelocity().y();
        b.applyCentralForce(btVector3(0,load/step.dt,0));
        OK(h.step(f.w,&step,sizeof step));
        CHECK(sim.getInterleavedIterationCount()==64 && sim.getTgsPreparedRowCount()==7);
        if(flags){
            D6CReportV2 report{};OK(cache.report(f.w,f.j,&report,sizeof report));
            CHECK(report.route==D6X_ROUTE_3B && report.position_seed_rows==unsigned(path==2 && frame));
        }
''')
change('status.prepare_calls==1 && status.backend==D6X_PGS','status.prepare_calls==unsigned(frame+1) && status.backend==D6X_TGS')
change('const double expected=(4*direction+load)/4;', 'const double expected=(baseA+baseB+baseC+16*direction*step.dt+load+correction)/3;')
change('near(vb,expected);', 'near(vb,expected-correction);')
change('near(drive,4*direction-va);near(native,vb-load);near(migrated,vc);','near(drive,16*direction*step.dt);near(native,vb-baseB-load);near(migrated,vc-baseC);')
change('near(va+vb+vc,drive+load);','near(va+vb+vc,baseA+baseB+baseC+drive+load);\n    }')
change('native,path,reverse,','native,policy,frame,reverse,')
change('"%s,%d,%d,%d,%.12g','"%s,%d,%d,%d,%d,%.12g')
change('pgs::names[kind],path,order,','pgs::names[kind],flags,frame,order,')
change('for(double load:{0.,-.5})','for(double load:{0.,-.03125})')
change('CROSS NATIVE PASS','TGS NATIVE PASS')
change('cross native world','tgs native world')
Path(sys.argv[2]).write_text(s)

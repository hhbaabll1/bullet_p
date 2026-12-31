"""Partition non-SI time in a diagnostic subclass, retaining the original solver."""
import os,sys,shlex,csv,statistics as st,subprocess as sp,random
from pathlib import Path
from generate import once
J,O=[Path(os.environ[x]) for x in ('J','O')]
D=J/'profile';E=O/'profile'
t=(D/'probe.cpp').read_text()
t=once(t,'using World=btPhysXTgsDynamicsWorld;',r'''
long long worldTimes[3];
struct Timer {
    int id;Clock::time_point start;
    Timer(int n):id(n),start(Clock::now()){}
    ~Timer(){worldTimes[id]+=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-start).count();}
};
struct World final:btPhysXTgsDynamicsWorld {
    using Base=btPhysXTgsDynamicsWorld;
    using Base::Base;
    int stepSimulation(btScalar t,int n,btScalar f) override{
        Timer z(0);return Base::stepSimulation(t,n,f);
    }
    void internalSingleStepSimulation(btScalar t) override{
        Timer z(1);Base::internalSingleStepSimulation(t);
    }
    void solveConstraints(btContactSolverInfo& m) override{
        Timer z(2);Base::solveConstraints(m);
    }
};''')
t=once(t,'if(frame==Warm){calls','if(frame==Warm){for(auto& n:worldTimes)n=0;calls')
t=once(t,'std::printf(",%llu,%llu,%llu,%llu,%llu', 'std::printf(",%lld,%lld,%lld",worldTimes[0],worldTimes[1],worldTimes[2]);\n    std::printf(",%llu,%llu,%llu,%llu,%llu')
(D/'world.cpp').write_text(t)
for p in ('float','double'):
    lines=(E/(p+'.commands')).read_text().splitlines()
    out=[]
    for cmd in lines:
        args=shlex.split(cmd)
        if '-c' in args and str(D/'probe.cpp') not in args:continue
        args=[s.replace('/probe.cpp','/world.cpp').replace('/fixture.o','/world.o') for s in args]
        if '-c' not in args:args[-1]+='-world'
        out.append(shlex.join(args));sp.run(args,check=True)
    (E/(p+'.world.commands')).write_text('\n'.join(out)+'\n')
order=['stock','previous','dispatch','scalar'];rng=random.Random(2123)
with (E/'distribution.csv').open('w') as f,(E/'world.csv').open('w') as g:
    raw=csv.writer(f);report=csv.writer(g)
    hdr='forces_and_timer_ns world_outer_ns substep_outside_solver_ns island_and_dispatch_ns si_ns frame_ns'.split()
    raw.writerow(['precision','mode','block','slot','sample','hash',*hdr])
    report.writerow(['precision','mode',*hdr])
    for p in ('float','double'):
        sig=None;obs={k:[] for k in order}
        for b in range(10):
            rng.shuffle(order)
            for j,name in enumerate(order+order[::-1]):
                level={'scalar':3,'dispatch':0}.get(name,-1)
                exe=D/p/((name if level<0 else 'pick')+'-world')
                lines=sp.check_output(['taskset','-c','2',exe,str(level),'1','0','17'],text=True).splitlines()
                assert len(lines)==17
                samples=[]
                for r in csv.reader(lines):
                    if not sig:sig=r[1:11]
                    assert r[1:11]==sig
                    v=list(map(int,r[12:]))
                    assert len(v)==40 and v[38]>0 and v[39]==(v[38] if level>0 else 0)
                    frame=sum(v[:32]);step,sub,solve=v[32:35];si=sum(v[35:38])
                    vals=[x/32 for x in (frame-step,step-sub,sub-solve,solve-si,si,frame)]
                    assert min(vals)>=0
                    samples.append(vals)
                    raw.writerow([p,name,b,j,r[0],r[1],*vals])
                obs[name].append([st.median(c) for c in zip(*samples)])
        for name in ('stock','previous','dispatch','scalar'):
            row=[p,name,*[round(st.median(v),2) for v in zip(*obs[name])]]
            report.writerow(row);print(*row,flush=True)

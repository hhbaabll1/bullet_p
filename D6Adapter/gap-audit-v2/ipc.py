"""Private, paired stage counters using the original PHYSX_BRIDGE_PROFILE_PREP macro."""
from pathlib import Path
import os, subprocess as sp, json, csv, shlex, shutil, filecmp, hashlib
from concurrent.futures import ThreadPoolExecutor
A,W,R,L,I=[Path(os.environ[k]) for k in ('A','W','R','L','I')]
for mode in ('scalar','simd'):
    lib=L/mode/'install/lib'
    w=W/'ipc2'/mode
    r=R/'ipc2'/mode
    w.mkdir(parents=True,exist_ok=True)
    r.mkdir(parents=True,exist_ok=True)
    for p in ('libD6Original.so.2','libD6Prep.so.1.0.0'):
        shutil.copyfile(lib/p,w/p)
    def run(cmd,**kw):
        sp.run(cmd,check=True,cwd=w,**kw)
    def compile_src(task):
        i,c=task
        cmd=shlex.split(c['command'])
        assert cmd[-2]=='-c' and cmd[-4]=='-o' and Path(cmd[-1]).is_file()
        run(cmd[:-4]+['-DPHYSX_BRIDGE_PROFILE_PREP','-c',cmd[-1],'-o',f'stage{i}.o'])
        return f'stage{i}.o'
    link=shlex.split((L/mode/'CMakeFiles/engine.dir/link.txt').read_text())
    prep=next(Path(s) for s in link if s.endswith('/libPhysXPrepBridge.a'))
    srcdir=prep.parent/'CMakeFiles/PhysXPrepBridge.dir'
    flags=shlex.split(' '.join(s.split(' = ',1)[1] for s in (srcdir/'flags.make').read_text().splitlines() if s.startswith('CXX_') and ' = ' in s))
    source_dir=Path(next(t[2:] for t in flags if t.endswith('/PhysX D6')))
    src=[{'command':shlex.join(['/usr/bin/c++',*flags,'-o',p,'-c',str(source_dir/Path(p).name[:-2])])} for p in shlex.split((srcdir/'link.txt').read_text()) if p.endswith('.cpp.o')]
    assert len(src)==33
    (r/'bridge.json').write_text(json.dumps(src,indent=1))
    with ThreadPoolExecutor(4) as pool:
        objs=list(pool.map(compile_src,enumerate(src)))
    run(['ar','rcs','stage.a',*objs])
    c=next(e for e in json.loads((L/mode/'compile_commands.json').read_text()) if 'engine.dir/src/worker.cpp.o' in e['command'])
    cmd=shlex.split(c['command'])
    worker=Path(c['file'])
    x=worker.read_text()
    step='s.requested=world.stepSimulation(d.dt,d.max_substeps,d.fixed_dt);'
    assert x.count(step)==1
    extra=r'''
            physxbridge::profile::reset();
            s.requested=world.stepSimulation(d.dt,d.max_substeps,d.fixed_dt);
            {
                auto stats=physxbridge::profile::snapshot();
                auto sink=std::fopen("PROFILE_FILE","a");
                if (!sink) std::abort();
                for(int k=0;k<physxbridge::profile::StageCount;++k) {
                    auto val=stats.stages[k];
                    std::fprintf(sink,"%s,%llu,%llu,%llu\n",physxbridge::profile::name(k),
                        (unsigned long long)val.calls,(unsigned long long)val.inclusiveNs,
                        (unsigned long long)val.exclusiveNs);
                }
                if(std::fclose(sink))std::abort();
            }
    '''
    stages=r/'stages.csv'
    stages.write_text('stage,calls,inclusive_ns,exclusive_ns\n')
    (w/'worker.cpp').write_text('#include <cstdio>\n#include <cstdlib>\n#include "PhysXPrepProfile.h"\n'+x.replace(step,extra.replace('PROFILE_FILE',str(stages))))
    run(cmd[:-4]+['-I'+str(worker.parent),'-DPHYSX_BRIDGE_PROFILE_PREP','-c','worker.cpp','-o','worker.o'])
    args=[]
    for flag in link:
        if flag.startswith(('-Wl,-Map,','-Wl,--dependency-file')):continue
        if flag.endswith('/worker.cpp.o'):flag='worker.o'
        elif flag.endswith('.o'):flag=str(L/mode/flag)
        elif flag==str(prep):flag='stage.a'
        args.append(flag)
    assert args[args.index('-o')+1]=='d6-original-fp32'
    run(args)
    env=dict(os.environ,LD_LIBRARY_PATH=str(w))
    result={}
    for s,files in [('test',['cases','domain','zero_width','rows']),('extra',['compact','cover','elastic','multi'])]:
        target=R/'worker22/orig'/('extra' if s=='extra' else '')/mode
        cli=[W/'worker22/orig'/(s+'-'+mode),w/'libD6Prep.so.1.0.0']
        if s=='test':cli.append(I/'lib/libD6Build.so.2')
        with open(r/(s+'.log'),'w') as f:
            run(cli,env=env,stdout=f,stderr=sp.STDOUT)
        for n in files:
            p=n+'.csv'
            assert filecmp.cmp(w/p,target/p,shallow=False),p
            result[p]=hashlib.sha256((w/p).read_bytes()).hexdigest()
    run(['c++','-std=c++17','-O2','-ffp-contract=off','-I'+str(A/'cache-boundary-v2'),'-I'+str(lib.parent/'include'),str(A/'gap-audit-v2/edge/admission.cpp'),'-L'+str(lib),'-lD6Original','-ldl','-o','cache'])
    for tag,source in [('off',lib),('on',w)]:
        run([w/'cache',source/'libD6Prep.so.1.0.0',*[r/(tag+'-'+f+'.csv') for f in ['views','masks','rollback']]],env=dict(os.environ,LD_LIBRARY_PATH=str(source)))
    for f in ('masks','rollback','views'):
        assert (r/('off-'+f+'.csv')).read_bytes()==(r/('on-'+f+'.csv')).read_bytes()==(R/('cross2/edge/'+f+'_'+mode+'.csv')).read_bytes()
    for tag,source in [('off',lib),('on',w)]:
        run([L/mode/'oc_paired',source/'libD6Original.so.2',source/'libD6Prep.so.1.0.0',r/(tag+'-paired.csv')],env=dict(os.environ,LD_LIBRARY_PATH=str(source)))
    assert (r/'on-paired.csv').read_bytes()==(r/'off-paired.csv').read_bytes()
    counts={}
    with stages.open() as f:
        for n,row in enumerate(csv.DictReader(f),1):
            assert int(row['inclusive_ns'])>=int(row['exclusive_ns'])>=0
            k=row['stage']
            counts[k]=counts.get(k,0)+int(row['calls'])
    assert len(counts)==21 and counts['rows'] and n%21==0 and n//21>=5037
    print(mode, n//21,counts,flush=True)
    (r/'summary.json').write_text(json.dumps(dict(bridge_units=len(src),steps=n//21,stages=counts,signature=result),indent=2))

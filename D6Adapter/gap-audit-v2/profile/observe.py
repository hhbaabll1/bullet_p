"""Same executable for driver, passive hooks and detailed row observation. No performance thresholds."""
from pathlib import Path
import os,sys,json,subprocess as sp,csv,statistics as st,hashlib,math
assert __debug__
a,j,w,r,z,i,old=[Path(os.environ[k]).resolve() for k in 'A J W R Z I OLD'.split()]
w=w/'profile';r=r/'profile';z=z/'profile'
src=a/'host-cost-pgs-v2/fixture.cpp'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
assert sha(src)=='927e754c3ca11088961b7b2c9240660d29e58aae62783ce50f573c8175d390e1'
t=src.read_text()
def replace(x,y):
    global t
    assert t.count(x)==1,x
    t=t.replace(x,y)
t='#include <map>\n#include <vector>\n#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>\n'+t
replace('struct Rig{','#include "watch.inc"\nstruct Rig{')
replace('    Stats stats;',r'''    Stats stats;
    Watch watch;
    std::vector<D6KTraceV2> details(N);
    H handles[N];D6CHostV2 cache{};
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    const D6COptionsV2 options{D6C_ABI_V2,sizeof options,D6C_SNAPSHOT|D6C_CACHE,0};
    for(int n=0;n<N;++n){
        auto& q=rigs[n];handles[n]=q.j;
        const int idx=n*(1+int(native)+int(migrated));
        watch.names[w.getConstraint(idx)]=n+1;
        if(native)watch.names[&q.point]=N+n+1;
        if(migrated)watch.names[&q.fixed]=2*N+n+1;
        if(treatment==2)OK(cache.configure(world,q.j,&options,sizeof options));
    }''')
begin=t.index('        int result=0;')
end=t.index('        ns[frame]=',begin)
t=t[:begin]+r'''        int result=0;
        watch.reset();
        ns_t preview=0;
        if(treatment==2){
            auto open=tickNs();
            for(H id:handles){
                D6BatchV1 raw{};OK(host.rows(world,id,D6X_PREVIEW,&raw,sizeof raw,D6PREP_MAX_ROWS));
                REQUIRE(raw.count==1);
            }
            preview=tickNs()-open;
        }
        Call drive{world,&step,D6_OK};
        const auto t0=tickNs();
        if(treatment==2){
            OK(prepared.step(world,&step,sizeof step,handles,N,details.data(),sizeof(D6KTraceV2),N));
        }else if(treatment==1){
            const int done=btRunWithSolverHooks(w,watch,Call::advance,&drive);
            OK(drive.code);REQUIRE(done==1);
        }else{REQUIRE(Call::advance(&drive)==1);}
        const auto t1=tickNs();
        watch.emit(sample,frame,t0,t1,preview);
        if(treatment==2)for(int n=0;n<N;++n){
            D6CReportV2 q{};OK(cache.report(world,handles[n],&q,sizeof q));
            REQUIRE(!q.position_seed_rows && !q.velocity_seed_rows && !q.nonzero_seed_rows);
            REQUIRE(q.route==unsigned(route) && q.active_count==1);
            if(!sample){
                detailRow(frame,n,details[n]);
                std::fprintf(eventsOut,"%d,%d,%d,%d,%d,%u,%u,%u\n",frame,n+1,int(q.had_history),int(q.admission),
                    int(q.capture),q.position_seed_rows,q.velocity_seed_rows,q.nonzero_seed_rows);
            }
        }
''' + t[end:]
replace('    REQUIRE(argc==5);',r'''    REQUIRE(argc==9 && std::stoi(argv[3])==1);
    treatment=std::stoi(argv[5]);
    framesOut=std::fopen(argv[6],"w");rowsOut=std::fopen(argv[7],"w");eventsOut=std::fopen(argv[8],"w");
    REQUIRE(framesOut && rowsOut && eventsOut);''')
replace('    return 0;\n} catch','    REQUIRE(!std::fclose(framesOut) && !std::fclose(rowsOut) && !std::fclose(eventsOut));\n    return 0;\n} catch')
cpp=w/'profile.cpp';cpp.write_text(t)
plugin=i/'lib/libD6Build.so.2';ref=old/'official/points.csv'
refs={(x['precision'],x['route']):x for x in csv.DictReader(ref.open()) if x['arm']=='next' and x['mode']=='advanced'}
assert len(refs)==8
inputs={f:sha(f) for f in [src,ref,plugin,cpp,z/'watch.inc',Path(__file__)]}
log=(r/'commands.jsonl').open('w')
def run(args):
    args=list(map(str,args))
    print(json.dumps(args),file=log,flush=True)
    return sp.check_output(args,text=True)
for p in ['float','double']:
    opt=['-DBT_USE_DOUBLE_PRECISION','-DD6_HOST_BYTES=8'] if p=='double' else ['-DD6_HOST_BYTES=4']
    libs=[i/f'lib/libD6BuildHost_{p}.a',i/f'host/lib/{p}/libBulletDynamics.a',i/f'host/lib/{p}/libBulletCollision.a',j/f'deps/build/native-complex-20261215/{p}/src/LinearMath/libLinearMath.a']
    inputs.update({f:sha(f) for f in libs})
    run(['c++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off','-Werror=format',*opt,'-pthread','-DCLIENT','-I',z,'-isystem',i/'include','-isystem',i/'host/include','-isystem',j/'deps/src',cpp,*libs,'-ldl','-o',w/('profile-'+p)])
    inputs[w/('profile-'+p)]=sha(w/('profile-'+p))
(r/'inputs.sha256').write_text(''.join(v+'  '+str(k)+'\n' for k,v in inputs.items()))
frame='sample frame step_ns preview_ns until_first_prepared_ns si_sweeps_ns tgs_sweeps_ns after_last_writeback_ns batch_callbacks_ns other_ns'.split()
sample='frame id final was_single single_rhs single_diag was_position pos_rhs pos_diag was_velocity vel_rhs vel_diag'.split()
row=('frame id backend revision completed phases slot position_count velocity_count rows response initial_speed position_rhs velocity_rhs inverse_diagonal cfm lower upper position_impulse velocity_impulse final_total single_rhs single_diag pos_rhs pos_diag vel_rhs vel_diag').split()
event='frame backend group kind phase iteration interleaved rows enter_ns leave_ns'.split()
cache='frame id had_history admission capture position_seeds velocity_seeds nonzero_seeds'.split()
metrics='checksum peak_x gap peak_v point_impulse fixed_impulse d6_impulse si_published tgs_rows overlap'.split()
def read(path,fields):
    data=[]
    for v in csv.reader(path.open()):
        assert len(v)==len(fields),(path,v)
        data.append(dict(zip(fields,v)))
    return data
def save(name,items):
    with (r/name).open('w',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=list(items[0]));wr.writeheader();wr.writerows(items)
samples=5
measure=[];phases=[];diagnostics=[];events=[];caches=[];sigs=[]
for p in ['float','double']:
    for rid,route in enumerate(['1','2','3A','3B'],1):
        refrow=refs[p,route];key=dict(precision=p,route=route)
        by_id={}
        for code,mode in enumerate(['off','hooks','detail']):
            stem=p+'-'+route+'-'+mode
            files=[w/(stem+'-'+f+'.csv') for f in ['frames','rows','events']]
            out=run([w/('profile-'+p),plugin,rid,1,samples,code,*files])
            observations=list(csv.reader(out.splitlines()))
            assert len(observations)==samples
            for v in observations:
                q=dict(zip(metrics,v[1:11]))
                assert q['checksum']==refrow['checksum'] and all(float(q[k])==float(refrow[k]) for k in metrics[1:]),(stem,q,refrow)
                sigs.append(dict(**key,mode=mode,sample=v[0],**q))
            frames=read(files[0],frame)
            assert len(frames)==40*samples
            measure.extend(dict(**key,mode=mode,**x) for x in frames)
            active=[x for x in frames if int(x['frame'])>=8]
            assert len(active)==32*samples
            ns={k:st.median(int(x[k]) for x in active) for k in frame[2:]}
            if code==0:unobserved=ns['step_ns']
            phases.append(dict(**key,mode=mode,**ns,vs_off_pct=round((ns['step_ns']/unobserved-1)*100,4)))
            if code==1:
                journal=read(files[2],event)
                assert all(int(x['leave_ns'])>=int(x['enter_ns']) for x in journal)
                events.extend(dict(**key,**x) for x in journal)
                for name,test in [('si_sweeps_ns',rid!=2),('tgs_sweeps_ns',rid!=1)]:
                    assert all((int(x[name])>0)==test for x in frames),(stem,name)
                by_id={(x['frame'],x['id']):x for x in read(files[1],sample)}
                assert len(by_id)==320
            if code==2:
                reports=read(files[2],cache)
                assert len(reports)==320
                caches.extend(dict(**key,**x) for x in reports)
                detail=read(files[1],row)
                assert len(detail)==320
                for d in detail:
                    o=by_id.pop((d['frame'],d['id']))
                    assert all(math.isfinite(float(v)) for v in d.values())
                    assert float(o['final'])==float(d['final_total']),(stem,d,o)
                    checked=0
                    for cat in ('single','pos','vel'):
                        if int(o['was_'+dict(single='single',pos='position',vel='velocity')[cat]]):
                            for item in (cat+'_rhs',cat+'_diag'):
                                assert float(o[item])==float(d[item]),(stem,item,o,d)
                            checked+=1
                    assert checked>=1
                    diagnostics.append(dict(**key,**d,hook_final=o['final'],phases_compared=checked))
                assert not by_id
            print(stem,'MATCH',ns['step_ns'],flush=True)
for name,items in [('timings',measure),('phases',phases),('events',events),('rows',diagnostics),('cache',caches),('signatures',sigs)]:save(name+'.csv',items)
assert all(sha(f)==h for f,h in inputs.items())
info=dict(routes=4,precisions=2,variants=3,samples=samples,frames=len(measure),events=len(events),diagnostic_rows=len(diagnostics),
          cache_records=len(caches),matching_signatures=len(sigs),expired_batch_checks=40*samples*8,
          scope='Advanced, one external lock row per joint. PREVIEW isolated, event windows are inclusive host intervals. Not the upstream PHYSX_BRIDGE_PROFILE_PREP instrumentation.')
(r/'summary.json').write_text(json.dumps(info,indent=2)+'\n')
print(info,flush=True)

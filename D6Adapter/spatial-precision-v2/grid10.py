"""Re-run the pinned D6 grid with opt-in cache precision and verify solver seeds."""
import subprocess as sp,json,sys,csv
from pathlib import Path
if not __debug__:raise RuntimeError('validation requires assertions')
a=Path('/home/ai/wangky/physics/D6Adapter')
w,r=map(lambda z:Path(z).resolve(),sys.argv[1:3])
flavour=sys.argv[3]
assert flavour in ('default','relative64','grid32')
previous_dir=a/'results/d6-fp64-step09-20261220-01'
folder=r/flavour
folder.mkdir()
e=a/'response-v2'
sp.run(['sha256sum','-c','--quiet','SOURCE.sha256'],cwd=e,check=True)
probe=r"""
    audit=r'''
                    D6VTraceV2 cut{};
                    SUCCESS(a.precise.read(w,id,&cut,sizeof cut));
                    REQUIRE_FP(cut.paired.phase.count==6 && cut.paired.phase.completed==x.completed);
                    D6WTraceV2 exact{};
                    SUCCESS(a.warm.read(w,id,&exact,sizeof exact));
                    REQUIRE_FP(exact.count==6 && exact.admission==p.admission && exact.capture==p.capture);
                    unsigned ps=0,vs=0,lp=0,lv=0;
                    for(int k=0;k<6;++k){
                        const auto& j=x.rows[k];
                        REQUIRE_FP(exact.active[1][k]==j.position_total && exact.active[2][k]==j.velocity_total);
                        if(p.position_seed_rows&(1u<<k)){
                            REQUIRE_FP(j.position_initial==exact.seed[0][k] && p.seed[k]==j.position_initial);
                            ++ps;lp+=j.position_initial!=double(float(j.position_initial));
                        }else REQUIRE_FP(j.position_initial==0);
                        if(p.velocity_seed_rows&(1u<<k)){
                            REQUIRE_FP(j.velocity_initial==exact.seed[1][k]);
                            ++vs;lv+=j.velocity_initial!=double(float(j.velocity_initial));
                        }else REQUIRE_FP(j.velocity_initial==(z.mode==3?0:j.position_total));
                    }
                    static FILE* output=std::fopen(std::getenv("D6W_LOG"),"a");
                    REQUIRE_FP(output && std::fprintf(output,"%d,%d,%u,%u,%u,%u,%u,%u,%u\n",
                      z.mode,int(p.admission),ps,vs,lp,lv,exact.basis_inverted,exact.prepared_basis_changed,exact.moving_basis_predicted)>0);
                    if(int(p.admission)==D6_REUSE_READY)++r.ready;
                    r.p+=ps;r.v+=vs;
                    for(int i=0;i<6;++i){
                        if(p.position_seed_rows&(1u<<i))r.nz+=exact.seed[0][i]!=0;
                        if(p.velocity_seed_rows&(1u<<i))r.nz+=exact.seed[1][i]!=0;
                    }
'''
    for key,value in [
        ('#include <d6j/host.h>','#include <d6v/host.h>\n#include <cstdlib>'),
        ('D6CHostV2 cache{};','D6CHostV2 cache{};\n    D6WHostV2 warm{}; D6VHostV2 precise{};'),
        ('SUCCESS(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));',
         'SUCCESS(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));\n            SUCCESS(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm)); SUCCESS(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof precise,&precise));'),
        ('a.phases.step(','a.precise.step('),
        ('a.cache.configure(w,id,&c,sizeof c)','a.warm.configure(w,id,&c,sizeof c)'),
        ('                    count(p,r);',audit)]:
        assert src.count(key)==1,key
        src=src.replace(key,value)
"""
if flavour!='default':
    probe=probe.replace('d6v/host.h','d6z/host.h').replace('D6VHostV2 precise{};', 'D6VHostV2 precise{};D6ZHostV2 spatial{};')
    probe=probe.replace('sizeof precise,&precise));','sizeof precise,&precise)); SUCCESS(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));')
    probe=probe.replace("('a.phases.step(','a.precise.step('),", "('a.phases.step(w,&opt,sizeof opt,&tick,sizeof tick)','a.spatial.step(w,&opt,sizeof opt,&tick,sizeof tick,D6Z_"+flavour.upper()+")'),")
for name in (['source32'] if flavour=='default' else [])+['mixed64','host64']:
    x=(e/'fp5matrix.py').read_text()
    for key,new in [('d6e/host.h','d6j/host.h'),('D6EHostV2','D6JHostV2'),('D6E_EXT_HOST','D6J_EXT_HOST'),
                    ('D6E_NATIVE','D6J_'+name.upper()),('    return src\n',probe+'\n    return src\n'),
                    ("    original = source.read_text()", "    env['D6W_LOG']=str(dest/'observations.csv')\n    original = source.read_text()")]:
        assert key in x,key
        x=x.replace(key,new)
    x=x.replace("mode='D6E_NATIVE'", "mode='D6V_"+name.upper()+"'")
    temp=w/(flavour+'-'+name+'.py')
    temp.write_text(x)
    dest=folder/(name+'-grid')
    rc=sp.run([sys.executable,'-B',temp,w/'final/install',dest]).returncode
    assert rc in (0,1),rc
    (dest/'grid.rc').write_text(str(rc)+'\n')
    current=json.loads((dest/'summary.json').read_text())
    assert rc==int(not current['accepted'])
    o=list(csv.reader((dest/'observations.csv').open()))
    sums=[sum(int(x[i]) for x in o) for i in range(2,9)]
    counts=dict(zip(['position','velocity','low_position','low_velocity','square','rectangular','moving'],sums))
    counts.update(joint_frames=len(o))
    assert all(counts[k]>0 for k in ['position','velocity','square','moving'])
    assert (sums[2]==0 and sums[3]==0)==(name=='source32')
    previous=previous_dir/(name+'-grid')
    def trials(d):return list(csv.DictReader((d/'trials.csv').open()))
    old,new=trials(previous),trials(dest)
    assert len(new)==len(old)==98
    for i,j in zip(old,new):assert i['index']==j['index'] and i['original_sha']==j['original_sha']
    counts['changed']=sum(i['native_sha']!=j['native_sha'] for i,j in zip(old,new))
    counts['physical_status_changed']=sum(i['physical']!=j['physical'] for i,j in zip(old,new))
    (dest/'seeds.json').write_text(json.dumps(counts,indent=2)+'\n')
    assert not current['seed_mismatch_indices']
    if flavour=='default':assert not counts['changed']
    print(flavour,name,counts['changed'],current['grid_passed'],current['maxima'],flush=True)

"""Diagnostic-only copies and independent component traces. See README.md."""
from collections import Counter
from pathlib import Path
import csv, difflib, gzip, hashlib, json, math, shlex, subprocess
from diagnose import S, assertions, check, count, save, write_csv, roster


def build_copy(R, W, target, tag, transform):
    # Build-only copies inherit the exact original test compilation and linking recipes.
    cmds = json.loads((W/'compile_commands.json').read_text())
    unit = next(x for x in roster if x['target']==target)
    item, = [x for x in cmds if Path(x['file']).name==unit['source']]
    original = Path(item['file'])
    check(hashlib.sha256(original.read_bytes()).hexdigest()==unit['sha'], 'source pin mismatch')
    original_text = original.read_text()
    new_text = transform(original_text)
    patch = difflib.unified_diff(original_text.splitlines(True),new_text.splitlines(True),
                                 fromfile=original.name,tofile=tag+'.cpp')
    (R/(tag+'.patch')).write_text(''.join(patch))
    src = W/(tag+'.cpp')
    src.write_text(new_text)
    cmd = shlex.split(item['command'])
    cmd[cmd.index(str(original))] = str(src)
    obj = cmd[cmd.index('-o')+1]
    new_obj = str(W/(tag+'.o'))
    cmd[cmd.index('-o')+1] = new_obj
    recipe = W/'CMakeFiles'/(target+'.dir')/'link.txt'
    ld = shlex.split(recipe.read_text())
    ld[ld.index(obj)] = new_obj
    exe = W/tag
    ld[ld.index('-o')+1] = str(exe)
    with (R/(tag+'.build.log')).open('w') as log:
        for argv in [cmd, ld]:
            print(shlex.join(argv),file=log,flush=True)
            subprocess.run(argv,cwd=W,stdout=log,stderr=subprocess.STDOUT,check=True)
    return exe


def fields_copy(text):
    marker = '            lateRowNear(productionPrepared.rows[productionIndex],physical,'
    main = 'int main(int argc,char** argv){'
    check(text.count(marker)==text.count(main)==1, 'late preparation insertion')
    return text.split(main)[0].replace(marker,(S/'fields.cpp.in').read_text()+marker)+(S/'scan.cpp.in').read_text()


def near_copy(text):
    # Each regular case compares motion/velocity/position axes, then four quaternion words.
    marker='if(difference>2e-5)++exceed;'
    check(text.count(marker)==1, 'strict near insertion')
    return text.replace(marker, r'''
    static int last=-1,component=0;
    if(last!=caseId){last=caseId;component=0;}
    const char* family=(&exceed==&strictMotionExceedances)?"motion":
        (&exceed==&strictFinalExceedances)?"velocity":(component<9?"position":"quaternion");
    std::printf("detail,%d,%s,%d,%.17g,%.17g,%.17g,%d\n",caseId,family,
        component<9?component/3:component-9,actual,expected,difference,int(difference>2e-5));
    ++component;
    '''+marker)


def run_detail(exe, args, R, name, failures_allowed=False):
    repeat=[]
    for rep in [1,2]:
        p = subprocess.run([str(exe),*args],stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=240)
        checks,failures=assertions(p.stderr.decode())
        rec=dict(exit=p.returncode,checks=checks,failures=failures,
                 stdout_sha256=hashlib.sha256(p.stdout).hexdigest(),stderr_sha256=hashlib.sha256(p.stderr).hexdigest())
        repeat.append(rec)
        if rep==1:
            (R/(name+'.err')).write_bytes(p.stderr)
            with gzip.open(R/(name+'.out.gz'),'wb') as f:
                f.write(p.stdout)
        save(R/(name+'.runs.json'),repeat)
        check(checks>0 and failures>=0 and p.returncode==int(failures>0) and
              (not failures or failures_allowed), (name,rec))
    check(repeat[0]==repeat[1],name+' non-deterministic diagnostic')
    return p.stdout.decode().splitlines(),repeat[0]


def prepare(R,W):
    exe=build_copy(R,W,'TestPhysXPGSLatePreparation','prep_scan',fields_copy)
    fields, stops, result = [], [], {}
    for key,args in [('native',['--native']), ('stored',['--stored-delta'])]:
        lines,stat=run_detail(exe,args,R,'prepared-'+key,True)
        rows=list(csv.reader(lines))
        meta, = [r for r in rows if r[0]=='audit']
        summary=dict(zip(['cases','frames','shader_rows','packed_rows','common_row_bit_diffs',
                          'production_row_bit_diffs','twin_mismatches'],map(int,meta[1:])))
        check(summary['cases']==128 and summary['twin_mismatches']==0 and
              summary['packed_rows']==summary['shader_rows']>0,summary)
        part=[]
        for row in rows:
            if row[0]=='field':
                _,case,frame,joint,index,packed,source,kind,axis,actual,reference,common,error,limit=row
                check(abs(float(actual)-float(reference))==float(error)>float(limit) and
                      float(limit)==2e-5*abs(float(reference))+1e-32,row)
                fields.append(dict(mode=key,case=case,frame=frame,joint=joint,prepared=index,packed=packed,
                                   source=source,field=kind,axis=axis,actual=actual,sdk=reference,
                                   common=common,error=error,bound=limit))
            elif row[0]=='terminal':
                _,i,f,e,strict=row
                part.append(dict(mode=key,case=int(i),frame=int(f),max_velocity_error=float(e),strict=int(strict)))
        check([x['case'] for x in part]==list(range(128)) and
              sum(x['frame']+1 for x in part)==summary['frames'], 'unexpected packing stops')
        stops.extend(part)
        result[key]={**stat,**summary}
    write_csv(R/'prepared-stops.csv',stops)
    if fields:
        write_csv(R/'prepared-failures.csv',fields)
    expected={(m,c,'65','1',r,a,'0') for m in ('native','stored') for c in ('70','78')
              for r in ('2','3') for a in ('linear0','linear1')}
    actual={(x['mode'],x['case'],x['frame'],x['joint'],x['prepared'],x['field'],x['axis']) for x in fields}
    result.update(field_failures=len(fields),exact_historical_field_set=(actual==expected and len(fields)==16))
    save(R/'prepared.json',result)
    return result,stops


def near_detail(R,W,data):
    exe=build_copy(R,W,'TestPhysXPGSNearSingular','near_scan',near_copy)
    lines,_=run_detail(exe,[],R,'near')
    control=(R/'raw/PhysXPGSNearSingular.out').read_text().splitlines()
    check([x for x in lines if not x.startswith('detail,')]==control,'near control differs')
    rows=[]
    for x in lines:
        if not x.startswith('detail,'):
            continue
        _,case,family,axis,actual,reference,error,strict=x.split(',')
        diff=abs(float(actual)-float(reference))
        check(math.isfinite(diff) and diff==float(error) and int(strict)==int(diff>2e-5),x)
        rows.append(dict(case=int(case),kind=family,axis=int(axis),actual=actual,sdk=reference,
                         error=error,strict=int(strict)))
    check(len(rows)==data['solves']*13 and
          set(Counter(x['case'] for x in rows).values())=={13},'near component count')
    bad=[r for r in rows if r['strict']]
    counts=Counter(r['kind'] for r in bad)
    check((counts['motion'],counts['velocity'],counts['position']+counts['quaternion'])==
          (data['motion'],data['velocity'],data['pose']), 'near strict total')
    data['first_strict']=next(iter(bad),None)
    data['first_nonzero']=next((r for r in rows if float(r['error'])>0),None)
    data['strict_by_component']=dict(counts)
    write_csv(R/'near-components.csv',rows)
    # Repeat first failing case through the original --case filter too.
    if bad:
        n=bad[0]['case']
        p=subprocess.run([str(W/'TestPhysXPGSNearSingular'),'--case='+str(n)],capture_output=True)
        (R/'near-selected.out').write_bytes(p.stdout)
        (R/'near-selected.err').write_bytes(p.stderr)
        check(p.returncode==0 and sum(count(p.stdout.decode(),'near_singular_strict_'+k+'_exceedances')
              for k in ['motion','final_velocity','pose'])==sum(x['case']==n for x in bad),'selected near replay')


def trajectories(R,W,mode,data,stops):
    states,drifts,results=[],[],[]
    first_diff=None
    for i in range(128):
        args=[str(W/'TestPhysXPGSStoredImpulseOracle'),'--trajectory','--case='+str(i),'--trace']
        if mode=='native':
            args.append('--native')
        p=subprocess.run(args,capture_output=True,timeout=60)
        checks,failures=assertions(p.stderr.decode())
        check(p.returncode==0 and checks>0 and failures==0,(args,p.returncode,p.stderr[:250]))
        if i in (70,78):
            with gzip.open(R/('trace-%s-%d.out.gz'%(mode,i)),'wb') as f:
                f.write(p.stdout)
            (R/('trace-%s-%d.err'%(mode,i))).write_bytes(p.stderr)
        text=p.stdout.decode()
        pre_s,pre_d=len(states),len(drifts)
        sc=dc=0
        peak=0.0
        first_bad=first_velocity=None
        frames=set()
        for row in csv.reader(text.splitlines()):
            if row[0]=='stored_impulse_trace_state':
                _,case,frame,body,kind,axis,a,au,b,bu,delta,bad=row
                sc+=1
                err=abs(float(a)-float(b))
                check(math.isfinite(err) and err==abs(float(delta)) and int(bad)==int(err>2e-5) and int(case)==i,row)
                peak=max(peak,err)
                frames.add(int(frame))
                if bad=='1' or (first_diff is None and err):
                    detail=dict(mode=mode,case=i,frame=int(frame),body=int(body),field=kind,axis=int(axis),
                                actual=a,actual_uint32=au,sdk=b,sdk_uint32=bu,signed_error=delta)
                    if first_diff is None:
                        first_diff=detail
                    if bad=='1':
                        states.append(detail)
                        if first_bad is None:
                            first_bad=int(frame)
                        if first_velocity is None and kind in ('linear_velocity','angular_velocity'):
                            first_velocity=int(frame)
            elif row[0]=='stored_impulse_trace_reconstruction':
                _,case,frame,phase,body,component,a,bits,b,scale,bound,diff,measured,bad=row
                dc+=1
                err=abs(float(a)-float(b))
                lim=4e-6*float(scale)+1e-32
                check(math.isfinite(err) and err==float(diff) and lim==float(bound) and
                      int(bad)==int(err>lim) and int(case)==i,row)
                if bad=='1':
                    drifts.append(dict(mode=mode,case=i,frame=int(frame),phase=int(phase),body=int(body),
                                       component=int(component),actual=a,reference=b,scale=scale,limit=bound,
                                       error=diff,local_bound=measured))
        bodies=1+(i>=64)
        check(frames==set(range(240)) and sc==240*bodies*13 and dc==240*bodies*12,(mode,i,sc,dc))
        check(count(text,'coupled_limits_continuous_sdk_differences')==len(states)-pre_s and
              count(text,'coupled_limits_drift_differences')==len(drifts)-pre_d,(mode,i,'exceedances'))
        stop=stops[i]
        results.append(dict(mode=mode,case=i,checks=checks,exit=p.returncode,states=sc,reconstruction=dc,
                            strict_states=len(states)-pre_s,strict_reconstruction=len(drifts)-pre_d,
                            first_strict=first_bad,first_strict_velocity=first_velocity,peak_state_error=peak,
                            prepared_stop=stop['frame'],stop_matched=(first_velocity==(stop['frame'] if stop['strict'] else None)),
                            stdout_sha256=hashlib.sha256(p.stdout).hexdigest()))
    write_csv(R/(mode+'-traces.csv'),results)
    if states:
        write_csv(R/(mode+'-strict.csv'),states)
    if drifts:
        write_csv(R/(mode+'-reconstruction.csv'),drifts)
    data.update(first_strict=next(iter(states),None),first_nonzero=first_diff,
                first_reconstruction=next(iter(drifts),None),
                trajectory_reconstruction=len(drifts),trajectory_state_differences=len(states),
                matched_preparation_stops=sum(x['stop_matched'] for x in results))
    check(len(states)==data['continuous'],(mode,'continuous mismatch',len(states),data['continuous']))
    check(len(drifts)<=data['reconstruction'],(mode,'reconstruction mismatch'))


def diagnose(R,W,data):
    print('Auditing prepared rows each frame',flush=True)
    data['prepared'],stops=prepare(R,W)
    save(R/'summary.json',data)
    print('Auditing near-singular components',flush=True)
    near_detail(R,W,data['strict_near'])
    save(R/'summary.json',data)
    for mode in ['native','stored']:
        print('Replaying 128 '+mode+' trajectories',flush=True)
        trajectories(R,W,mode,data['strict_'+mode],[x for x in stops if x['mode']==mode])
        save(R/'summary.json',data)
    data['strict_passed']=data['continuous_and_near_passed'] and all(
        data['prepared'][k]['failures']==0 and data['strict_'+k]['matched_preparation_stops']==128
        for k in ['native','stored'])


if __name__=='__main__':
    import sys
    print(prepare(Path(sys.argv[1]).resolve(),Path(sys.argv[2]).resolve())[0])

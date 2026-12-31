"""Run unmodified application binaries with named frozen inputs. Never merge different solver profiles."""
import threading
import argparse,csv,hashlib,json,os,shlex,shutil,subprocess,sys,time
from pathlib import Path
ap=argparse.ArgumentParser()
for k in ('root','apps','out','registry','standalone'):ap.add_argument('--'+k,type=Path,required=True)
ap.add_argument('--wine',type=Path)
ap.add_argument('--windows',action='store_true')
ap.add_argument('--skip-registered',action='store_true')
args=ap.parse_args()
R=args.root.resolve()
O=args.out.resolve();O.mkdir(parents=True,exist_ok=False)
inputs=R/'portable';model=inputs/'model';oracle=R/'bench/oracle';contact=R/'bench/contact'
params=inputs/'1910_m6.json';home=inputs/'home.csv'
cmds=[]
def native(p):
    if not isinstance(p,Path):return str(p)
    return 'Z:'+str(p.resolve()).replace('/','\\') if args.wine else str(p.resolve())
def feed(cmd,directory,source):
    # A target after the fall guard is illegal. Wait for the actual state.
    p=subprocess.Popen(cmd,cwd=directory,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    stream=bytearray()
    timer=threading.Timer(120,p.kill);timer.start()
    sent=0;end=0
    try:
        def state():
            nonlocal end
            while True:
                line=p.stdout.readline()
                if not line:return False
                stream.extend(line)
                if line.startswith(b'state,'):
                    fields=line.strip().split(b',')
                    end=int(fields[1])
                    return int(fields[-1])==0
        ready=state()
        for line in source.read_bytes().splitlines():
            if not ready or line==b'quit':break
            p.stdin.write(line+b'\n');p.stdin.flush()
            if line.startswith(b'target,'):
                sent+=1
                ready=state()
        if p.poll() is None:
            try:p.stdin.write(b'quit\n');p.stdin.flush()
            except BrokenPipeError:pass
        tail,_=p.communicate(timeout=15)
        stream.extend(tail)
        (directory/'progress.json').write_text(json.dumps(dict(submitted=sent,last_step=end,guard=b'guard=1' in stream)))
        return bytes(stream),p.returncode
    finally:
        timer.cancel()
        if p.poll() is None:p.kill();p.wait()
def run(group,name,exe,argv,out,expect=0,stdin=None,reg=False):
    out.mkdir(exist_ok=True,parents=True)
    if args.wine or args.windows:exe+='.exe'
    f=args.apps/exe
    if not f.exists() or (reg and 'MicroDuck' not in exe):
        f=args.standalone/exe
        if not f.is_file(): f=args.standalone/'examples/rendered'/exe
    f=f.resolve()
    c=([str(args.wine)] if args.wine else [])+[str(f),*map(native,argv)]
    start=time.monotonic()
    try:
        if group=='walk':log,rc=feed(c,out,stdin)
        else:
            result=subprocess.run(c,input=(stdin.read_bytes() if stdin else b''),stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=180,cwd=out)
            log=result.stdout+result.stderr;rc=result.returncode
            if group=='recovery':
                (out/'runtime.stdout.log').write_bytes(result.stdout)
                (out/'runtime.stderr.log').write_bytes(result.stderr)
    except (subprocess.TimeoutExpired,OSError) as e:
        log=str(e).encode();rc=-900
    elapsed=time.monotonic()-start
    (out/(name+'.log')).write_bytes(log)
    ok=rc==expect
    if expect==3:ok=ok and log.count(b'solver_groups=0')==2
    if name.startswith('MicroDuckFullModel'):ok=ok and b'pose_cases=15/15' in log
    if name.startswith('MicroDuckRuntime'):ok=ok and b'compared_named_joint_samples=14014' in log
    if 'Demo-headless' in name:ok=ok and b'steps=1536' in log and b'renderer=headless' in log
    if not ok: print('CHECK',group,name,rc,log[-160:],flush=True)
    record=dict(group=group,name=name,rc=rc,expected=expect,ok=ok,seconds=round(elapsed,4),
        exe_sha256=hashlib.sha256(f.read_bytes()).hexdigest() if f.is_file() else '',command=c,stdin=str(stdin or ''),folder=out.relative_to(O).as_posix())
    cmds.append(record)
    with (O/'calls.jsonl').open('a',encoding='utf-8') as fp:print(json.dumps(record),file=fp)
if not args.skip_registered:
    for row in csv.DictReader(args.registry.open(encoding='utf-8-sig',newline='')):
        if row['group']!='stage2' and 'standalone' not in row['selection']:continue
        a=shlex.split(row['invocation'])
        run('registered',row['name'],a[0],[model if t=='${MICRODUCK_STAGE2_DATA_DIR}' else t for t in a[1:]],O/'registered',reg=True)
    assert len(cmds)==46,len(cmds)
for b in ['bullet','d6']:
    m=['--backend',b,'--model-dir',model]
    for mode in ('passive','replay','servo'):
        p=O/'bench'
        run('bench',b+'-'+mode,'MicroDuckHd1910Bench',m+['--params',params,'--oracle-dir',oracle,'--output',p,'--mode',mode],p)
    p=O/'full'
    run('full',b,'FullHd1910Runtime',m+['--params',params,'--initial',home,'--output',p,'--targets',inputs/'targets.csv'],p)
    p=O/'contact'
    for stage in ('hinge','foot','stand'):
        name=b+'-'+stage
        if stage=='hinge':run('contact',name,'ContactHingeStage',['--backend',b,'--output',p/(name+'.csv')],p)
        else:run('contact',name,'MicroDuckContactStages',m[:2]+['--stage',stage]+m[2:]+['--data-dir',contact,'--home',home,'--output',p/(name+'.csv')],p)
    for profile in ['pgs','reference' if b=='d6' else 'mjcf-dantzig']:
        name=b+'-'+profile
        p=O/'walk'/name
        v=m+['--params',params,'--initial',home,'--foot-data',contact,'--armature',inputs/'armature.csv','--output',p,'--contact-activation','nonpositive']
        if b=='d6':v+=['--d6-contact-solve',profile]
        elif profile!='pgs':v+=['--bullet-contact-profile',profile]
        run('walk',name,'MicroDuckWalkingCandidate',v,p,stdin=inputs/'commands.csv')
    recovery=R/'bench/recovery-controlled'
    for strategy in ['passive','baseline','active']:
        for pose in (['prone','supine'] if strategy=='passive' else ['home','prone','supine']):
            name='-'.join((b,strategy,pose));p=O/'recovery'/name
            v=m+['--params',params,'--initial',home,'--foot-data',contact,'--armature',recovery/'armature.csv','--output',p]
            if strategy=='passive':
                v+=['--recovery-dir',recovery,'--recovery-pose',pose,'--recovery-steps',40]
                src=None
            else:
                v+=['--active-recovery-dir',recovery,'--active-recovery-pose',pose]
                if strategy=='baseline':v+=['--backend-baseline','1']
                else:
                    v+=['--contact-activation','nonpositive']
                    if b=='bullet':v+=['--bullet-contact-profile','mjcf-dantzig']
                src=inputs/('controlled-'+pose+'.csv')
            run('recovery',name,'MicroDuckWalkingCandidate',v,p,stdin=src)
p=O/'contact'
run('guard','d6-guard','ContactHingeStage',['--backend','d6-guard','--output',p/'guard.csv'],p,expect=3)
print(O.name,'matched exits and required tokens',sum(x['ok'] for x in cmds),'/',len(cmds))
if not all(r['ok'] for r in cmds):sys.exit(1)

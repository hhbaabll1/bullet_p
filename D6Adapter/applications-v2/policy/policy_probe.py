"""Step 20 isolated controller. Never supplies a fake original manifest. CPU ONNX only."""
import argparse, ast, csv, hashlib, json, re, sys, subprocess
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import onnxruntime as ort
HERE=Path(__file__).resolve().parent
def check(cond,msg):
    if not cond: raise ValueError(msg)
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def table(p, cols, data):
    with p.open('w', encoding='utf-8', newline='') as out:
        w=csv.writer(out, lineterminator='\n')
        w.writerow(cols); w.writerows(data)
def source_home(names):
    p=HERE/'microduck_constants.py'
    check(digest(p)=='ee5d68840ddd5835a755c6c28be31e3ee66125b2518477e567ca5f77dd5657e6','HOME source hash')
    calls=[x.value for x in ast.parse(p.read_text('utf-8')).body if isinstance(x,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='HOME_FRAME' for t in x.targets)]
    check(len(calls)==1 and isinstance(calls[0],ast.Call),'HOME declaration')
    args={kw.arg:ast.literal_eval(kw.value) for kw in calls[0].keywords}
    def get(field,name):
        selected=[v for pat,v in args[field].items() if re.fullmatch(pat,name)]
        check(len(selected)==1,name)
        return selected[0]
    check(all(get('joint_vel',n)==0 for n in names),'HOME velocities')
    return np.asarray([get('joint_pos',n) for n in names],np.float32)
def quat(q):
    q=np.asarray(q,np.float64)
    check(q.shape==(4,) and abs(np.linalg.norm(q)-1)<1e-4,'unit quaternion')
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def num(v):return format(float(v),'.9g')
class PublicSnapshot:
    # Independent policy adapter for this single publicly distributed checkpoint.
    # The original policy loaders still require the original HD1910 manifest.
    def __init__(self,robot):
        xml=robot/'microduck/robot_walk.xml'
        self.params=robot/'hd1910/1910_m6.json'
        check(digest(xml)=='80fc4424ed71e430ec4919110dfdb5c714dc1c4e1138e1832a16865cf31eb8c8','robot hash')
        check(digest(self.params)=='ef2d51adfb1cc0831b9b02ca19aa9176fceecdf725148d084378d7d9a64afceb','servo hash')
        root=ET.parse(xml).getroot()
        trunk=root.find('worldbody/body[@name="trunk_base"]')
        self.imu=quat(trunk.find('site[@name="imu"]').get('quat').split())
        self.q0=np.asarray(trunk.get('quat').split(),np.float64)
        path=HERE/'policy.onnx'
        info=json.loads((HERE/'release.json').read_text(encoding='utf-8'))
        self.sha=digest(path)
        check(self.sha==info['onnx_sha256']=='40f7af33cc67218a9b5dc8c8daa4dc0c52260dfcbb76d8a71f66335cd254dec2','alternate checkpoint identity')
        check(info['policy_frequency_hz']==50 and info['physics_frequency_hz']==200,'timing')
        opt=ort.SessionOptions();opt.intra_op_num_threads=1
        self.session=ort.InferenceSession(str(path),opt,providers=['CPUExecutionProvider'])
        check([(v.name,v.type,v.shape) for v in self.session.get_inputs()+self.session.get_outputs()]==[
            ('obs','tensor(float)',[1,61]),('actions','tensor(float)',[1,14])],'onnx contract')
        meta=self.session.get_modelmeta().custom_metadata_map
        check(meta['observation_names']=='base_ang_vel,projected_gravity,joint_pos,joint_vel,actions,command,head_command,body_command','observation order')
        check(meta['command_names']=='twist,head_pose,body_pose','command order')
        check(meta['observation_normalization']=='included in ONNX graph','normalization')
        self.names=meta['joint_names'].split(',')
        check(len(set(self.names))==14 and self.names==[v.get('joint') for v in root.findall('actuator/*')],'actuator order')
        check(self.names==[v.get('name') for v in root.findall('worldbody//joint')],'XML tree order')
        self.home=source_home(self.names)
        check(np.max(np.abs(self.home-np.asarray(meta['default_joint_pos'].split(','),np.float32)))<=.0005,'HOME')
        check(np.float32(meta['action_scale'])==1,'gain')
        self.prev=np.zeros(14,np.float32)
    def infer(self,q,dq,orientation,omega,twist):
        q=np.asarray(q,np.float32);dq=np.asarray(dq,np.float32)
        R=quat(orientation)
        gyro=self.imu.T@(R.T@np.asarray(omega,np.float64))
        gravity=R.T@np.array([0,0,-1])
        obs=np.r_[gyro,gravity,q-self.home,dq,self.prev,twist,np.zeros(10)].astype(np.float32)
        check(obs.shape==(61,) and np.isfinite(obs).all() and np.array_equal(obs[34:48],self.prev),'observation')
        action=self.session.run(['actions'],{'obs':obs[None]})[0][0]
        check(action.shape==(14,) and np.isfinite(action).all(),'action')
        self.prev=action.copy()
        return obs,action,self.home+action
def schedule(tick):
    if tick<100:return 'stand',(0.,0.,0.)
    if tick<150:return 'start',(.15*(tick-99)/50,0.,0.)
    if tick<350:return 'straight',(.15,0.,0.)
    if tick<550:return 'turn',(.10,0.,.60)
    if tick<750:return 'stop',(0.,0.,0.)
    raise ValueError('schedule exhausted')
def prepare(args,po):
    out=args.output;out.mkdir(parents=True,exist_ok=False)
    home=out/'home.csv'
    with home.open('w', newline='', encoding='utf-8') as stream:
        w=csv.writer(stream);w.writerow(('joint','angle_rad'))
        w.writerows((n,num(a)) for n,a in zip(po.names,po.home))
    sys.path.insert(0,str(args.source.resolve()))
    import CompareFullHd1910 as compare
    compare.record(home,out/'targets.csv')
    table(out/'schedule.csv',['tick','phase','command_vx_m_s','command_vy_m_s','command_wz_rad_s'],
          ((i,schedule(i)[0],*schedule(i)[1]) for i in range(750)))
    cmds=[];obs=[];targets=[];actions=[]
    for i in range(args.ticks):
        phase,twist=schedule(i)
        o,a,t=po.infer(po.home,np.zeros(14),po.q0,np.zeros(3),twist)
        obs.append(o);targets.append(t);actions.append(a)
        cmds.append(['target',phase,*map(num,twist),*map(num,t)])
    table(out/'commands.csv',cmds[0],cmds[1:]+[['quit']])
    np.savez(out/'home-observations.npz',obs=obs,action=actions,target=targets)
    summary=dict(checkpoint='public snapshot iteration 2000',original_final=False,onnx_sha256=po.sha,
                 source='https://github.com/qiaosiyi/microduck_rl_hd1910/tree/hd1910/models/hd1910-walking-iter-2000',
                 joint_names=po.names,joint_order='XML active joint order; closed loop uses reported runtime names',
                 commands_csv='open-loop fixed HOME input, zero velocity, previous output fed back, terminal quit',
                 command_ticks=len(cmds),targets_csv='CompareFullHd1910.record, independent of policy, 240 physics steps',
                 observation_shape=[1,61],action_shape=[1,14],max_abs_action=float(np.max(np.abs(actions))),ort=ort.__version__)
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n','utf-8')
    print(json.dumps(summary))
def rollout(a,po):
    import threading
    out=a.output.resolve()
    w=a.mode=='walk'
    check(a.runtime and a.backend and a.model_dir,'runtime/backend/model-dir')
    home=HERE/'prepared/home.csv'
    with home.open(encoding='utf-8') as f:
        read=list(csv.DictReader(f))
    check([r['joint'] for r in read]==po.names and np.array_equal(np.asarray([r['angle_rad'] for r in read],np.float32),po.home),'HOME mismatch')
    cmd=[str(a.runtime.resolve(strict=True)),'--backend',a.backend,'--model-dir',str(a.model_dir.resolve(strict=True)),
         '--params',str(po.params.resolve(strict=True)),'--initial',str(home.resolve(strict=True)),'--output',str(out)]
    if w:
        if a.profile is None:a.profile='reference' if a.backend=='d6' else 'pgs'
        check(a.foot_data and a.armature,'foot-data and armature')
        check(a.profile=='pgs' or (a.backend,a.profile) in [('bullet','mjcf-dantzig'),('d6','reference')],'profile')
        cmd.extend(['--foot-data',str(a.foot_data.resolve(strict=True)),'--armature',str(a.armature.resolve(strict=True)),
                    '--contact-activation','nonpositive'])
        if a.backend=='d6':cmd.extend(['--d6-contact-solve',a.profile])
        elif a.profile=='mjcf-dantzig':cmd.extend(['--bullet-contact-profile',a.profile])
    else:check(a.profile is None,'profile only for walk')
    out.mkdir(parents=True,exist_ok=False)
    summary=dict(original_final=False,checkpoint='public snapshot iteration 2000',onnx_sha256=po.sha,ort=ort.__version__,
                 cmd=cmd,backend=a.backend,mode=a.mode,profile=a.profile,requested_ticks=a.ticks,actual_steps=0,guard=False,
                 route_verified=False,completed=False,exit_code=None,submitted=0)
    obs=[];actions=[];targets=[];joints=[];phases=[];hands=[]
    with (out/'stderr.log').open('w',encoding='utf-8') as err,(out/'stdout.log').open('w',encoding='utf-8') as log,(out/'commands.csv').open('w',encoding='utf-8',newline='') as sent:
        p=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,encoding='utf-8',bufsize=1)
        def expire():
            if p.poll() is None:p.kill()
        timer=threading.Timer(160.,expire);timer.daemon=True;timer.start()
        def read_record(tag):
            line=p.stdout.readline()
            log.write(line);log.flush()
            parts=line.strip().split(',')
            check(parts[0]==tag,'missing '+tag+' record, inspect stderr.log')
            return parts[1:]
        def send(row):
            line=','.join(row)+'\n'
            sent.write(line);sent.flush();p.stdin.write(line);p.stdin.flush()
        try:
            names=read_record('joints')
            check(len(names)==14 and set(names)==set(po.names),'runtime joint order')
            summary['runtime_names']=names
            inbound=[names.index(n) for n in po.names]
            outbound=[po.names.index(n) for n in names]
            for tick in range(a.ticks+1):
                state=read_record('state')
                check(len(state)==(37 if w else 29),'state width')
                stepi=int(state[0]);guard=int(state[-1]) if w else 0
                check(guard in (0,1) and (stepi==tick*4 or (guard and (tick-1)*4<stepi<tick*4)),'steps or guard')
                summary['actual_steps']=stepi;summary['guard']=bool(guard)
                q=np.asarray(state[1:15],np.float32)[inbound];dq=np.asarray(state[15:29],np.float32)[inbound]
                orient=np.asarray(state[29:33],np.float64) if w else po.q0
                omega=np.asarray(state[33:36],np.float64) if w else np.zeros(3)
                check(np.isfinite(np.r_[q,dq,orient,omega]).all(),'state nonfinite')
                if tick==0:check(max(abs(q-po.home))<2e-5 and max(abs(dq))<1e-6 and not guard,'HOME reset')
                joints.append(np.r_[stepi,q,dq,orient,omega,guard])
                if guard or tick==a.ticks:break
                phase,twist=schedule(tick) if w else ('fixed',(.12,0.,0.))
                o,act,t=po.infer(q,dq,orient,omega,twist)
                obs.append(o);actions.append(act);targets.append(t);phases.append(phase);hands.append(twist)
                row=['target',phase,*map(num,twist)] if w else ['target']
                send([*row,*map(num,t[outbound])]);summary['submitted']+=1
            send(['quit'])
            tail,_=p.communicate(timeout=20)
            log.write(tail);log.flush()
            check(p.returncode==0,'runtime exit '+str(p.returncode))
            if w:
                trace='TwoPhaseWorld' if a.backend=='d6' else 'btDiscreteDynamicsWorld'
                check('trace='+trace+'::solveConstraints' in tail and 'measured_substeps='+str(stepi)+' ' in tail,'walk route')
                check('contact_activation=nonpositive' in tail,'contact activation')
                if a.backend=='d6':
                    check('native_contact_groups=0' in tail and 'd6_contact_solve='+a.profile in tail,'D6 route')
                elif a.profile=='mjcf-dantzig':
                    check('bullet_contact_profile=mjcf-dantzig' in tail and 'native_pgs_fallbacks=0' in tail,'Dantzig route')
            else:
                trace='TwoPhaseWorld' if a.backend=='d6' else 'btDiscreteDynamicsWorld'
                check(trace+'::internalSingleStepSimulation' in tail and 'full_drive backend='+a.backend+' substeps='+str(stepi)+' ' in tail,'fixed route')
                if a.backend=='d6':check('fallback=0' in tail,'D6 fallback')
            summary['route_verified']=True
            summary['completed']=not guard and stepi==a.ticks*4
        except Exception as ex:
            summary['error']=str(ex)
        finally:
            timer.cancel()
            if p.poll() is None:p.kill();p.wait()
            summary['exit_code']=p.returncode
            np.savez(out/'closed.npz',joint_names=po.names,states=joints,phase=phases,command=hands,obs=obs,action=actions,target=targets)
            (out/'closed.json').write_text(json.dumps(summary,indent=2)+'\n','utf-8')
            print(json.dumps({k:v for k,v in summary.items() if k not in ('cmd','runtime_names')}))
    if not summary['completed']:raise SystemExit(2 if summary['guard'] and summary['route_verified'] else 1)
def parse():
    p=argparse.ArgumentParser()
    p.add_argument('mode',choices=['prepare','fixed','walk'])
    p.add_argument('--source',type=Path,help='original D6 examples/microduck directory for prepare')
    p.add_argument('--robot',type=Path,required=True,help='root with microduck and hd1910')
    p.add_argument('--output',type=Path,required=True,help='new directory')
    p.add_argument('--ticks',type=int)
    p.add_argument('--runtime',type=Path)
    p.add_argument('--model-dir',type=Path)
    p.add_argument('--armature',type=Path)
    p.add_argument('--foot-data',type=Path)
    p.add_argument('--backend',choices=['bullet','d6'])
    p.add_argument('--profile',choices=['pgs','mjcf-dantzig','reference'])
    a=p.parse_args()
    if a.ticks is None:a.ticks=30 if a.mode=='fixed' else 50
    check(1<=a.ticks<=750,'invalid policy tick count')
    return a
if __name__=='__main__':
    args=parse()
    controller=PublicSnapshot(args.robot)
    if args.mode=='prepare':prepare(args,controller)
    else:rollout(args,controller)

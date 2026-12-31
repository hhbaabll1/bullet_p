"""Offline replay of the public (iter-2000) CPU controller. No MuJoCo import."""
import argparse,csv,json,hashlib
from pathlib import Path
import numpy as np
from policy_probe import HERE, PublicSnapshot, check, digest, schedule, num
def rows(path):
    with path.open('r',encoding='utf-8-sig',newline='') as f: return list(csv.reader(f))
def verify_snapshot(robot):
    lines=(HERE/'SHA256SUMS').read_text('utf-8').splitlines()
    provided={k:v for v,k in (ln.split() for ln in lines)}
    for f in ['policy.onnx','release.json','source_hashes.json','LICENSE','verification.json','README.md']:
        check(provided[f]==digest(HERE/f),f)
    source=json.loads((HERE/'source_hashes.json').read_text('utf-8'))
    for k,path in [('microduck/robot_walk.xml',robot/'microduck/robot_walk.xml'),('microduck_constants.py',HERE/'microduck_constants.py')]:
        check(source['src/mjlab_microduck/robot/'+k]==digest(path),k)
    po=PublicSnapshot(robot)
    for f,count in [('home',14),('targets',240*14),('schedule',750)]:
        check(len(rows(HERE/'prepared'/(f+'.csv')))==count+1,f)
    cmd=rows(HERE/'prepared/commands.csv')
    check(len(cmd)==51 and cmd[-1]==['quit'],'50 open loop commands')
    with np.load(HERE/'prepared/home-observations.npz',allow_pickle=False) as xx:
        for i,row in enumerate(cmd[:-1]):
            phase,twist=schedule(i)
            obs,a,t=po.infer(po.home,np.zeros(14),po.q0,np.zeros(3),twist)
            check(np.array_equal(obs,xx['obs'][i]),'open observation')
            for key,val in [('action',a),('target',t)]:check(np.max(abs(val-xx[key][i]))<=5e-5,key)
            check(row[:5]==['target',phase,*map(num,twist)],'command header')
            check(np.array_equal(np.asarray(row[5:],np.float32),xx['target'][i]),'wire')
    print('PUBLIC_SNAPSHOT_PASS home=14 schedule=750 fixed_targets=3360 open_commands=50')
def rotate_inverse(q,v):
    q=np.asarray(q,np.float64);q/=np.linalg.norm(q)
    xyz=q[1:]
    return v+2*np.cross(xyz,np.cross(xyz,v)-q[0]*v)
def replay(robot,d):
    po=PublicSnapshot(robot)
    c=json.loads((d/'closed.json').read_text('utf-8'))
    check(c['original_final'] is False and c['onnx_sha256']==po.sha,'model identity')
    check(c['route_verified'] and c['exit_code']==0 and not c.get('error'),'route')
    walk=c['mode']=='walk';n=c['submitted']
    order=[po.names.index(s) for s in c['runtime_names']]
    cmd=rows(d/'commands.csv')
    check(len(cmd)==n+1 and cmd[-1]==['quit'],'wire termination')
    with np.load(d/'closed.npz',allow_pickle=False) as xx:
        states=xx['states']
        check(states.shape==(n+1,37) and np.isfinite(states).all(),'state history')
        check(states[-1,0]==c['actual_steps'] and states[0,0]==0,'steps')
        check(np.array_equal(states[:-1,0],np.arange(n)*4),'cadence')
        check(not states[:-1,-1].any() and bool(states[-1,-1])==bool(c['guard']),'early stop')
        if c['guard']:check(walk and not c['completed'] and (n-1)*4<states[-1,0]<=n*4,'guard')
        else:check(c['completed'] and n==c['requested_ticks'] and states[-1,0]==4*n,'completion')
        history=np.zeros(14,np.float32);maxima=[0.,0.,0.]
        for i,s in enumerate(states[:-1]):
            phase,twist=schedule(i) if walk else ('fixed',(.12,0.,0.))
            check(xx['phase'][i]==phase and np.array_equal(xx['command'][i],twist),'schedule')
            gyro=rotate_inverse(s[29:33].copy(),s[33:36])
            gravity=rotate_inverse(s[29:33].copy(),np.asarray([0.,0.,-1.]))
            obs=np.r_[gyro,gravity,s[1:15].astype(np.float32)-po.home,s[15:29],history,twist,np.zeros(10)].astype(np.float32)
            # Check raw pre-processing independently of the online controller.
            maxima[0]=max(maxima[0],float(np.max(abs(obs-xx['obs'][i]))))
            check(np.allclose(obs,xx['obs'][i],rtol=0,atol=2e-6),'obs')
            act=po.session.run(['actions'],{'obs':xx['obs'][i:i+1]})[0][0]
            history=xx['action'][i]
            for k,a,b in [(1,act,history),(2,po.home+act,xx['target'][i])]:
                maxima[k]=max(maxima[k],float(np.max(abs(a-b))))
                check(np.allclose(a,b,rtol=0,atol=5e-5),'action and target')
            prefix=['target',phase,*map(num,twist)] if walk else ['target']
            check(cmd[i][:len(prefix)]==prefix,'wire prefix')
            check(np.array_equal(np.asarray(cmd[i][len(prefix):],np.float32),xx['target'][i,order]),'wire target')
    print(json.dumps(dict(folder=d.name,backend=c['backend'],mode=c['mode'],profile=c['profile'],
          ticks=n,steps=c['actual_steps'],guard=c['guard'],complete=c['completed'],
          max_abs_obs_action_target=maxima,offline_replay=True)))
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--robot',type=Path,required=True)
    p.add_argument('closed',nargs='*',type=Path)
    args=p.parse_args()
    verify_snapshot(args.robot)
    for d in args.closed:replay(args.robot,d)

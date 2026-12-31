"""Isolated exit/transition checks on pinned upstream definitions.
No model or viewer launch here. Only call infer on the timeout boundary, which
must not fetch an ONNX session. Inputs represent control events, not a robot.
"""
import ast, csv, hashlib, io, json, math, sys
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
import numpy as np

def check(ok,label):
    if not ok:raise AssertionError(label)

def denied(fn):
    try:fn()
    except ValueError:return
    raise AssertionError('rejection expected')

def source(file,names,sha):
    text=(base/file).read_text('utf-8')
    check(hashlib.sha256(text.encode()).hexdigest()==sha,file+' hash')
    body=[]
    for node in ast.parse(text,filename=file).body:
        name=node.name if isinstance(node,(ast.FunctionDef,ast.ClassDef)) else None
        if isinstance(node,ast.Assign) and isinstance(node.targets[0],ast.Name):name=node.targets[0].id
        if name in names:body.append(node)
    check(len(body)==len(names),file+' definitions')
    exec(compile(ast.Module(body=body,type_ignores=[]),file,'exec'),globals())
if __name__=='__main__':
    base=Path(sys.argv[1]).resolve(strict=True)
    source('Hd1910Policy.py',{'require','vector','quaternion_matrix','named_order','PHYSICS_DT','SUBSTEPS_PER_TICK'},
        '07de20184b74f61c6b703ab2781974e587fdb5cdc776ee798350c6bda9186a2c')
    source('WalkingRecoveryPolicy.py',{'WALK','RECOVERY','RECOVERY_TIMEOUT','RECOVERY_TIMEOUT_S','CONTROL_DT',
        'ORIGINAL_WALK_START','ORIGINAL_PUSHES','RecoveryTransition','RecoveryInference','_ImuDelay','WalkingRecoveryPolicy'},
        '6458e15c2986f477b93a7eaa0dd9940b79e04b6ee3efb30ebc09c0ef98aa5a34')
    source('WalkingInteractivePolicy.py',{'ViewerPolicy','runtime_command'},
        'a4769d232522a97a1f78ba281050ab8356f57e285c37aaf067acc27902cced13')
    class State(WalkingRecoveryPolicy):
        def __init__(self,strict=True):
            self.names=['axis_'+str(i) for i in range(14)]
            self._sessions={} # no inference allowed
            self.home=np.zeros(14,np.float32)
            self.stop_on_recovery_timeout=strict
            self._timeout_ticks=math.ceil(RECOVERY_TIMEOUT_S/CONTROL_DT)
            self.transitions=[]
            rng=np.random.default_rng(42)
            self._gyro_delay=_ImuDelay(rng)
            self._gravity_delay=_ImuDelay(rng)
            self.reset()
    check(RECOVERY_TIMEOUT_S==8 and CONTROL_DT==.02 and State()._timeout_ticks==400,'timeout')
    stable=(19.999,.09501,1.499)
    for trigger in ((55.0001,.12,0),(0,.07499,0)):
        s=State()
        for _ in range(5):check(s._select_mode(*trigger) is None,'fall early')
        check(s._select_mode(55,.075,0) is None and s.bad_ticks==0,'fall boundary')
        for _ in range(5):check(s._select_mode(*trigger) is None,'nonconsecutive')
        check(s._select_mode(*trigger).reason=='fall' and s.mode==RECOVERY,'fall')
        for _ in range(39):check(s._select_mode(*stable) is None,'early walk')
        check(s._select_mode(*stable).reason=='stable' and s.mode==WALK,'walk')
    for boundary in [(20,.1,0),(0,.095,0),(0,.1,1.5)]:
        s=State()
        s.request_recovery()
        check(s._select_mode(90,.05,2).reason=='manual','manual')
        for _ in range(29):check(s._select_mode(*stable) is None,'stable count')
        check(s._select_mode(*boundary) is None and s.stable_ticks==0,'stability boundary')
        for _ in range(29):check(s._select_mode(*stable) is None,'stability streak')
        check(s._select_mode(*stable).reason=='stable' and s.mode==WALK,'stable streak')
    s=State()
    s.reset(RECOVERY)
    s._recovery_actions=399
    check(s._select_mode(90,.05,2) is None,'399')
    s._recovery_actions=400;s.recovery_ticks=400;s.stable_ticks=29
    check(s._select_mode(*stable).reason=='stable','prefer stability at exact timeout')
    s=State(False);s.reset(RECOVERY)
    for i in range(900):
        s._recovery_actions=i
        check(s._select_mode(90,.05,2) is None and s.mode==RECOVERY,'warning must continue')
    for _ in range(29):check(s._select_mode(*stable) is None,'long recovery')
    check(s._select_mode(*stable).reason=='stable','late recovery')
    s=State()
    log=io.StringIO();stream=io.StringIO()
    viewer=ViewerPolicy(s,csv.writer(log),lambda:0.,recovery_pose='prone')
    viewer.handshake(['joints',*reversed(s.names)])
    denied(lambda:viewer.handshake(['joints',*s.names]))
    viewer.reset(['viewer-reset','0'])
    check(s.mode==RECOVERY,'prone reset')
    stream.seek(0)
    viewer.push(['viewer-push','0','0','.7'],stream)
    kind,x,y=stream.getvalue().strip().split(',')
    check(kind=='push' and .35<=math.hypot(float(x),float(y))<=.7,'push bounds')
    denied(lambda:viewer.push(['viewer-push','0','0','.099'],stream))
    denied(lambda:viewer.push(['viewer-push','0','1','.7'],stream))
    s._recovery_actions=400;s.recovery_ticks=400;s.tick=400;viewer.next_steps=1600
    fields=['viewer-policy','0','1600','0.15','0','0',*(['0']*28),'1','0','0','0','0','0','0','.05']
    reply=io.StringIO()
    viewer.respond(fields,0.,reply)
    check(reply.getvalue()=='timeout\n' and s.timed_out and s.tick==400,'strict timeout')
    check(viewer.responses==0 and viewer.next_steps==1600 and s.transitions[-1].reason=='timeout','no extra step')
    denied(s.request_recovery)
    denied(lambda:viewer.respond(fields,0.,reply))
    viewer.reset(['viewer-reset','1'])
    check(s.mode==RECOVERY and not s.timed_out and s.tick==viewer.next_steps==0 and s._recovery_actions==0,'reset timeout')
    denied(lambda:viewer.reset(['viewer-reset','3']))
    denied(lambda:viewer.respond(fields,0.,reply))
    s1,s2=State(),State()
    lagged=0
    for d,e in [(s1._gyro_delay,s2._gyro_delay),(s1._gravity_delay,s2._gravity_delay)]:
        for i in range(512):
            sample,lag=d.sample(i)
            check((sample,lag)==e.sample(i) and lag in (0,1) and sample==i-lag,'lag replay')
            lagged+=lag
        d.reset();e.reset();check(d.sample(42)==e.sample(42)==(42,0),'reset delay')
    check(0<lagged<1024,'mixed lag')
    # runtime_command resolves paths only. Use the source directory as a path fixture.
    args=SimpleNamespace(runtime=base,backend='d6',model_dir=base,foot_data=base,initial=base,armature=base,
        params=base,assets=base,active_recovery_dir=base,active_recovery_pose='home',replay_original_pushes=False,
        recovery_timeout_warning=True,d6_residual_warnings=True,bullet_contact_profile=None,backend_baseline=False)
    flags=runtime_command(args,base)
    check(flags[flags.index('--recovery-timeout-warning-steps')+1]=='1600','8s threshold')
    check(flags[flags.index('--d6-residual-policy')+1]=='warn' and '--manual-push-controls' in flags,'manual controls')
    args.replay_original_pushes=True;denied(lambda:runtime_command(args,base))
    args.replay_original_pushes=False;args.backend_baseline=True;denied(lambda:runtime_command(args,base))
    args.backend_baseline=False;args.recovery_timeout_warning=False;args.d6_residual_warnings=False
    flags=runtime_command(args,base)
    check('--recovery-timeout-warning-steps' not in flags and '--d6-residual-policy' not in flags,'strict flags')
    print(json.dumps(dict(result='PASS',scope='original state and protocol methods with controlled counters',
        fall_limits=2,stable_limits=3,strict_ticks=400,warning_steps=1600,nonstop_ticks=900,
        imu_samples=1024,delayed_samples=lagged,timeout_reply='timeout',onnx_calls=0,window_opened=False)))

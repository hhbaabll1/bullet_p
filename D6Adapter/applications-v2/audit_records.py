"""Replay captured observations on Windows or Linux. Use a prepared copy of policy/."""
import json,subprocess,sys
from pathlib import Path
policy,robot,root=[Path(x).resolve() for x in sys.argv[1:]]
dirs=sorted(f.parent for p in [root/'closed20',root/'win-rollout'] for f in p.rglob('closed.json'))
assert __debug__ and len(dirs)==18
out=subprocess.run([sys.executable,'-B',str(policy/'audit_policy.py'),'--robot',str(robot),*map(str,dirs)],check=True,capture_output=False,stdout=subprocess.PIPE,text=True)
d=[json.loads(s) for s in out.stdout.splitlines() if s.startswith('{')]
assert len(d)==18 and all(t['offline_replay'] for t in d)
for r,p in zip(d,dirs):
    print(p.relative_to(root),r['steps'],r['max_abs_obs_action_target'])
assert sum(t['ticks'] for t in d)==540 and sum(t['steps'] for t in d)==2148
print('PASS same-input inference replay, 540 ticks, 18 cases. Max errors',*[max(t['max_abs_obs_action_target'][i] for t in d) for i in range(3)])

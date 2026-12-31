"""Free-root walking rotor data for the public checkpoint replay.
Uses the WalkingBaseline.py formula with XML joint armature set before
compilation. No external policy imports or simulated delay controller here.
"""
import argparse, csv, hashlib, json
from pathlib import Path
import numpy as np
import mujoco as mj
p=argparse.ArgumentParser()
p.add_argument('--robot',type=Path,required=True,help='root with microduck and hd1910')
p.add_argument('--home',type=Path,required=True,help='HOME CSV with joint names')
p.add_argument('--output',type=Path,required=True,help='new armature CSV path')
a=p.parse_args()
src=a.robot/'microduck/scene_walk.xml'
params=a.robot/'hd1910/1910_m6.json'
if hashlib.sha256(params.read_bytes()).hexdigest()!='ef2d51adfb1cc0831b9b02ca19aa9176fceecdf725148d084378d7d9a64afceb':
    raise ValueError('servo hash')
cfg=json.loads(params.read_text('utf-8'))
with a.home.open('r',encoding='utf-8-sig',newline='') as stream:
    names=[row['joint'] for row in csv.DictReader(stream)]
if len(set(names))!=14 or len(names)!=14: raise ValueError('HOME')
spec=mj.MjSpec.from_file(str(src.resolve()))
spec.option.timestep=.005
spec.option.integrator=mj.mjtIntegrator.mjINT_IMPLICITFAST
spec.option.solver=mj.mjtSolver.mjSOL_NEWTON
spec.option.iterations=10
spec.option.ls_iterations=20
spec.option.noslip_iterations=0
for j in spec.joints:
    if j.name in names:j.armature=cfg['armature']
scene=spec.compile()
if (scene.nbody,scene.nq,scene.nv)!=(16,21,20):raise ValueError('free root')
idx=[int(scene.joint(n).dofadr[0]) for n in names]
rotor=scene.dof_armature[idx]
fr=scene.dof_invweight0[idx]*((1-.99)/.99)
if not (np.allclose(rotor,cfg['armature']) and np.isfinite(fr).all() and (fr>0).all()):
    raise ValueError('armature and regularization')
with a.output.open('x', encoding='utf-8', newline='') as out:
    w=csv.writer(out, lineterminator='\n')
    w.writerow(['joint','armature_kg_m2','friction_regularization'])
    w.writerows(zip(names,rotor,fr))
print('armature OK',mj.__version__,float(rotor[0]),float(fr.min()),float(fr.max()))

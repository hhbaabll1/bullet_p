#!/usr/bin/env python3
"""Record source/data hashes and validate the measured rotation convention."""
from pathlib import Path
import hashlib,json,subprocess,platform
import numpy as np
from scipy.spatial.transform import Rotation
root=Path(__file__).resolve().parent
up=root/'upstream'
def git(*args):return subprocess.check_output(['git','-C',str(up),*args],text=True).strip()
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
files=[p for p in up.rglob('*') if p.is_file() and '.git' not in p.parts and (p.suffix=='.tsv' or '_PyBullet_' in p.name or p.suffix in ('.py','.urdf','.STL'))]
files += [root/'historical/kinova_description/urdf/m1n6s300.urdf',root/'historical/Rotations.py',root/'historical/kinova_pb.py']
engine=root.parent.parent
record={
 'upstream_commit':git('rev-parse','HEAD'),
 'historical_commit':git('rev-parse','HEAD^'),
 'data_introduction_commit':git('rev-parse','e41c635'),
 'data_unchanged_since_introduction':not git('diff','e41c635','HEAD','--','Data/Simulation/Experiment1','Data/Simulation/Experiment2','Data/Simulation/Experiment3'),
 'engine_source':str(engine),'platform':platform.platform(),
 'engine_cmake_version':'3.27','engine_bt_scalar_header_version':326,
 'engine_sources_sha256':{str(p.relative_to(engine)):sha(p) for p in [engine/'CMakeLists.txt',engine/'data/plane.urdf',engine/'src/LinearMath/btScalar.h',engine/'src/BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.cpp',engine/'src/BulletDynamics/Featherstone/btMultiBodyConstraintSolver.cpp',engine/'examples/SharedMemory/PhysicsServerCommandProcessor.cpp']},
 'reference_sha256':{str(p.relative_to(root)):sha(p) for p in sorted(files)},
 'code_sha256':{p.name:sha(p) for p in [root/'test_kinova.cpp',root/'build.sh',root/'run_all.sh',root/'evaluate.py',root/'plot_results.py',root/'provenance.py',root/'write_report.py',root/'requirements-analysis.txt']},
 'rotation_convention_check':{}
}
for experiment,prefix in [(1,'Single'),(2,'Double'),(3,'CubeExp')]:
    errors=[];wrong=[]
    for i in range(1,21):
        a=np.genfromtxt(up/f'Data/MotionCapture/Experiment{experiment}/{prefix}{i:04d}_6D.tsv',delimiter='\t')
        for src in (19,36):
            raw=a[:,src+7:src+16].reshape(-1,3,3)
            # Upper-case is intrinsic XYZ, matching QTM's Roll/Pitch/Yaw.
            expected=Rotation.from_euler('XYZ',a[:,src+3:src+6],degrees=True)
            errors.extend((Rotation.from_matrix(raw.transpose(0,2,1)).inv()*expected).magnitude())
            wrong.extend((Rotation.from_matrix(raw).inv()*expected).magnitude())
    if max(errors)>1e-4:raise ValueError(f'QTM rotation convention mismatch in {prefix}')
    record['rotation_convention_check'][prefix]={
      'transpose_vs_intrinsic_XYZ_euler_median_rad':float(np.median(errors)),
      'transpose_vs_intrinsic_XYZ_euler_max_rad':float(np.max(errors)),
      'untransposed_vs_intrinsic_XYZ_euler_median_rad':float(np.median(wrong)),
      'note':'Rounded QTM rotation matrix is transposed to active-column convention; raw wrist marker axes remain different from URDF COM axes.'}
(root/'results/provenance.json').write_text(json.dumps(record,indent=2)+'\n')
print('Wrote reference, code and engine-source provenance.')

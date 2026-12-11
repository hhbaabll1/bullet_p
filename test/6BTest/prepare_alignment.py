#!/usr/bin/env python3
"""Prepare an explicitly estimated initialization protocol, not measured joints.

Uses only the first wrist/cube pose and the initial motion-onset window. No
physics engine, archived trajectory fitting, or full-trajectory optimization.
"""
from pathlib import Path
import json, hashlib, xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares
from scipy.ndimage import median_filter
from scipy.spatial.transform import Rotation as R
from evaluate import real_states

ROOT=Path(__file__).resolve().parent
URDF=ROOT/'upstream/Software/kinova_description/urdf/m1n6s300.urdf'
OUT=ROOT/'alignment_protocol'
OUT.mkdir(exist_ok=True)
tree=ET.parse(URDF).getroot()
def vec(text):return np.array([float(x) for x in text.split()])
def origin(node):
    t=np.eye(4)
    if node is not None:
        t[:3,3]=vec(node.get('xyz','0 0 0'))
        t[:3,:3]=R.from_euler('xyz',vec(node.get('rpy','0 0 0'))).as_matrix()
    return t
chain=[]
for name in ['connect_root_and_world','m1n6s300_joint_base']+[f'm1n6s300_joint_{i}' for i in range(1,6)]:
    j=tree.find(f"joint[@name='{name}']")
    chain.append((origin(j.find('origin')),j.get('type'),vec(j.find('axis').get('xyz')) if j.find('axis') is not None else np.zeros(3)))
inertial=origin(tree.find("link[@name='m1n6s300_link_5']/inertial/origin"))
def fk(q):
    t=np.eye(4);t[2,3]=.055;k=0
    for fixed,kind,axis in chain:
        t=t@fixed
        if kind!='fixed':
            rot=np.eye(4);rot[:3,:3]=R.from_rotvec(axis*q[k]).as_matrix();t=t@rot;k+=1
    return t@inertial

neutral=fk(np.zeros(5))
# Estimate a fixed tracker mount from stationary prefixes of OTHER repeats,
# assuming the documented nominal zero robot pose. This conditional calibration
# does not identify the true mounting transform independently of joint offsets.
all_trials={}
for repeat in range(1,21):
    source=ROOT/f'upstream/Data/MotionCapture/Experiment3/CubeExp{repeat:04d}_6D.tsv'
    all_trials[repeat]=real_states(source)
def estimate_mount(held_out):
    samples=np.vstack([s[t<=.25,:7] for i,(t,s) in all_trials.items() if i!=held_out])
    tracker=np.eye(4);tracker[:3,3]=np.median(samples[:,:3],axis=0)
    tracker[:3,:3]=R.from_quat(samples[:,3:7]).mean().as_matrix()
    return np.linalg.inv(neutral)@tracker
world=np.eye(4) # QTM data already have the robot-base coordinate calibration.
settings={
 'protocol':'estimated_initialization_v1','measurement_link_api_index':6,
 'measurement_link_name':'m1n6s300_link_5','tracking_point':'fixed tracker transform from link COM, applied to every sample',
 'world_from_mocap':world.tolist(),
 'frame_source':'leave-one-repeat-out stationary-prefix [0,.25] s calibration with nominal zero-joint prior; not measured hardware extrinsics',
 'calibration_confounding':'constant joint-zero offsets and tracker mounting transform are not separately identifiable from a stationary prefix',
 'hardware_extrinsics_verified':False,'measured_joint_log_available':False,'measured_control_timestamps_available':False,
 'initial_joint_velocity_policy':'zero, stationary-before-motion assumption; not measured joint velocities',
 'joint6_policy':'zero nominal prior; link5 tracking cannot observe joint6',
 'ik_prior_sigma_rad':.1,'ik_orientation_sigma_rad':.02,'ik_position_sigma_m':1e-4,
 'onset_policy':{'baseline_window_s':[0,.25],'median_filter_samples':11,'displacement_threshold_m':.008,'persistent_samples':10,'search_end_s':3},
 'control_policy':'hold zero joint velocity until inferred first motion onset; then original targets at delay+[0,8,14] s',
 'fit_data_policy':'other-repeat stationary prefixes for mount; own first pose for IK; own first <=3 s for first-motion detection; no later trajectory fitting',
 'urdf_sha256':hashlib.sha256(URDF.read_bytes()).hexdigest(),
 'neutral_fk_position_m':neutral[:3,3].tolist(),'neutral_fk_quaternion_xyzw':R.from_matrix(neutral[:3,:3]).as_quat().tolist(),
 'strict_physical_alignment_verified':False,
}
(OUT/'settings.json').write_text(json.dumps(settings,indent=2)+'\n')
limits=np.array([[-2*np.pi,2*np.pi],[-2.35,2.35],[-2.86,2.86],[-2*np.pi,2*np.pi],[-2*np.pi,2*np.pi]])
records=[]
for repeat in range(1,21):
    source=ROOT/f'upstream/Data/MotionCapture/Experiment3/CubeExp{repeat:04d}_6D.tsv'
    mount=estimate_mount(repeat)
    time,state=all_trials[repeat];p=state[0,:3];target_rotation=R.from_quat(state[0,3:7])
    def residual(q):
        pose=fk(q)@mount
        # The unknown mount must not cause large, cancelling joint rotations.
        # A declared near-neutral prior resolves the underdetermined position IK.
        return np.r_[(pose[:3,3]-p)/1e-4,(target_rotation.inv()*R.from_matrix(pose[:3,:3])).as_rotvec()/.02,q/.1]
    fit=least_squares(residual,np.zeros(5),bounds=(limits[:,0],limits[:,1]),xtol=1e-13,ftol=1e-13,gtol=1e-13,max_nfev=1000)
    q=fit.x
    # Retain the simultaneous pose fit. An exact position-only projection would
    # hide the pose inconsistency by producing a much larger orientation error.
    pose=fk(q)@mount;position_error=np.linalg.norm(pose[:3,3]-p)
    angle_error=(target_rotation.inv()*R.from_matrix(pose[:3,:3])).magnitude()
    if position_error>1e-3:raise ValueError(f'Initial wrist position exceeds 1 mm tolerance for repeat {repeat}: {position_error}')
    jac=np.column_stack([((fk(q+np.eye(5)[j]*1e-6)@mount)[:3,3]-(fk(q-np.eye(5)[j]*1e-6)@mount)[:3,3])/(2e-6) for j in range(5)])
    initial_time=time[time<=3.]
    smooth=median_filter(state[time<=3.,:3],size=(11,1),mode='nearest')
    baseline=np.median(smooth[initial_time<=.25],axis=0)
    moved=np.linalg.norm(smooth-baseline,axis=1)>.008
    delay=None
    for index,t in enumerate(initial_time):
        if .25<=t and index+10<=len(moved) and np.all(moved[index:index+10]):delay=float(t);break
    if delay is None:raise ValueError(f'No persistent first motion detected for repeat {repeat}')
    delay=round(delay/.01)*.01
    initial_q=np.r_[q,0.]
    pose_columns=[]
    current_rotation=R.from_matrix(pose[:3,:3])
    for j in range(5):
        plus=fk(q+np.eye(5)[j]*1e-6)@mount;minus=fk(q-np.eye(5)[j]*1e-6)@mount
        position=(plus[:3,3]-minus[:3,3])/(2e-6)
        orientation=((current_rotation.inv()*R.from_matrix(plus[:3,:3])).as_rotvec()-(current_rotation.inv()*R.from_matrix(minus[:3,:3])).as_rotvec())/(2e-6)
        pose_columns.append(np.r_[position,orientation])
    full_jacobian=np.column_stack(pose_columns+[np.zeros(6)])
    cube=state[0,7:14]
    corners=np.array([[x,y,z] for x in (-.0375,.0375) for y in (-.0375,.0375) for z in (-.0375,.0375)])
    min_z=float((R.from_quat(cube[3:]).apply(corners)+cube[:3])[:,2].min())
    audit={
      'repeat':repeat,'source':str(source),'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
      'com_from_tracker':mount.tolist(),'calibration_repeats':[i for i in range(1,21) if i!=repeat],
      'initial_q_rad':initial_q.tolist(),'initial_qd_rad_s':[0.]*6,'joint_state_source':'inverse kinematics estimate with nominal prior, NOT encoder ground truth',
      'position_jacobian_rank':int(np.linalg.matrix_rank(jac,tol=1e-7)),'wrist_position_ik_error_m':float(position_error),
      'six_joint_tracking_pose_jacobian_rank':int(np.linalg.matrix_rank(full_jacobian,tol=1e-7)),
      'joint6_tracking_jacobian_column_norm':float(np.linalg.norm(full_jacobian[:,-1])),
      'wrist_orientation_residual_rad':float(angle_error),'joint6_observable':False,
      'cube_initial_xyz_xyzw':cube.tolist(),'cube_initial_lowest_corner_z_m':min_z,
      'inferred_motion_onset_s':delay,'command_start_s':delay,'command_start_is_measured':False,
      'command_events_s':[delay,delay+8,delay+14],
      'raw_time0_wrist_xyz_xyzw':state[0,:7].tolist(),
      'predicted_initial_tracker_xyz_xyzw':np.r_[pose[:3,3],R.from_matrix(pose[:3,:3]).as_quat()].tolist(),
      'strict_physical_alignment_verified':False,
    }
    stem=f'repeat_{repeat:02d}'
    (OUT/(stem+'.json')).write_text(json.dumps(audit,indent=2)+'\n')
    with (OUT/(stem+'.txt')).open('w') as f:
        rows=[[delay],initial_q,np.zeros(6),cube,np.r_[mount[:3,3],R.from_matrix(mount[:3,:3]).as_quat()],state[0,:7],np.r_[pose[:3,3],R.from_matrix(pose[:3,:3]).as_quat()]]
        for row in rows:f.write(' '.join(f'{v:.17g}' for v in row)+'\n')
    records.append(audit)
(OUT/'summary.json').write_text(json.dumps(records,indent=2)+'\n')
print('neutral FK:',neutral[:3,3],R.from_matrix(neutral[:3,:3]).as_quat())
for r in records:print(r['repeat'],r['inferred_motion_onset_s'],r['wrist_position_ik_error_m'],r['wrist_orientation_residual_rad'],r['initial_q_rad'])

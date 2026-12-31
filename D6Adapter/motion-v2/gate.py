"""Read-only gate unless --emit is specified. Raw SDK controls stay visible."""
import sys,hashlib,json,csv,io
from pathlib import Path
from xml.etree import ElementTree as ET
import subprocess as sp
S=Path(__file__).resolve().parent
A=S.parent
R=Path(sys.argv[1]).resolve()
H=A/'results/d6-external-v2-step19-20261219-0319'
assert R.parent==A/'results' and R.name.startswith('d6-motion-step15-')
if not __debug__:raise SystemExit('Python assertions required')
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def contains(path,*words):
    text=(R/path).read_text()
    for word in words:assert word in text,(path,word)
def check(path,file):
    sp.run(['sha256sum','--quiet','-c',file],cwd=path,check=True)
def ctest(path,n):
    root=ET.parse(R/path).getroot()
    assert len(root.findall('testcase'))==n==int(root.attrib['tests'])
    assert all(int(root.attrib[k])==0 for k in ('disabled','skipped','failures'))
    assert not root.findall('.//failure') and not root.findall('.//error')
check(S,'SOURCE.sha256')
check(A/'build/step01-20261215-122702-3tByYx/linux_all',''+str(S/'simd.sha256'))
check(R/'oracle','inputs.sha256')
check(R/'package','archive.sha256')
contains('before.log','D6 MATCH metadata','bullet_p MATCH metadata','PAIRED MATCH','ADAPTER RETAINED PASS --full')
contains('after.log','D6 MATCH metadata','bullet_p MATCH metadata','ADAPTER RETAINED PASS --quick')
contains('prev.log','C02 D6U + host four + guarded SDK PASS')
for profile in ['tree','public2']:
    contains('four.log',profile+' FOUR PASS pairs=917 negatives=605',
             profile+' frames 77e864144a15225621a78898387609dc15ec90219e0d0828b176b09999f7dc77 MATCH',
             profile+' events d860a29983690a7fdf4ca6c62f770d0a384c0729f93512bff0bb035eb48e5e25 MATCH')
for mode,kernel in [('scalar03','scalar'),('simd02','sse4-fma3')]:
    for label,n in [('native',0),('stored',30720)]:
        contains(mode+'/native55.log',f'D6O_DIRECT mode={label} cases=128 frames=30720 body_samples=46080 fields=1566720 different=0 max_abs=0 kernel={kernel} stored_groups={n}','D6O_DIRECT PASS')
    contains(mode+'/nearoriginal.log','NEAR_D6O PASS cases=896 regular=448 tiny=320 zero=128 rejected=448 retries=448 solves=1344 exact_fields=127232')
ctest('simd/tests.xml',6)
ctest('package/consumer.xml',3)
contains('extra/d6u.log','D6U ORIGINAL PASS checks=8926')
contains('extra/loads.log','PASS checks=16682 submissions=176')
contains('package.log','RELOCATION PASS','C11 D6Y PASS frames=240 retry=1')
for k in ['sdk','checked-sdk']:
    for t in ['ImmediateState-trajectory','VelocityOrigin-trajectory','NearSingular']:
        base=k+'-PhysXPGS'+t
        for suffix in ('.out','.err'):
            f=base+suffix
            assert sha(H/'sse-probe'/f)==sha(R/'control01'/f)
        if t.startswith('Immediate'):
            contains('control01/'+base+'--states.err','checks=32514 failures=0')
            contains('control01/'+base+'.err','checks=645763 failures=1')
        elif t.startswith('Velocity'):
            contains('control01/'+base+'--early.err','checks=224578 failures=0')
            contains('control01/'+base+'.err','checks=1459523 failures=1')
        else:
            contains('control01/'+base+'.out','strict_motion_exceedances,128','strict_final_velocity_exceedances,0','strict_pose_exceedances,896')
for kind,fields,rec in [('native',924,120),('stored-delta',846,0)]:
    contains('oracle/'+kind+'.out',f'coupled_limits_drift_differences,{rec}\n',f'coupled_limits_continuous_sdk_differences,{fields}\n')
for mode in ['qual01','san03']:
    contains(mode+'/continuous.log','D6Y mode=0 cases=128 frames=30720 fields=599040 different=0 exceed=0/0/0/0 peaks=0/0/0/0',
        'D6Y mode=1 cases=128 frames=30720 fields=599040 different=200684 exceed=196/26/0/0',
        'Immediate phase-matched mode=0 samples=46080 different=0','Immediate phase-matched mode=1 samples=46080 different=0','D6Y CONTINUOUS PASS')
    z=(R/mode/'continuous.log').read_text()
    assert z.count('packed=3317760 unequal=0 maxCoeff=0 recon=552960 over=0')==2
    contains(mode+'/nearstrict.log','NEAR_D6Y PASS cases=896 regular=448 tiny=320 zero=128 preserved=448 retries=448 sdk_solves=896 motion=0 final=0 pose=0 coefficients=0')
    assert (R/mode/'nearstrict.log').read_text().count('unequal_motion=0 unequal_final=0 unequal_pose=0 unequal_coefficients=0')==2
    contains(mode+'/replay.log','HISTORICAL stored=0 fields=64 original_reproduced=64 aligned_exact=64 over=0',
        'HISTORICAL stored=1 fields=56 original_reproduced=56 aligned_exact=56 over=0')
    assert (R/mode/'replay.log').read_text().count('replay,')==120
    contains(mode+'/exports.build','d6y_query@@D6Y_2.0')
contains('san03/motion.cmd','-fsanitize=address,undefined')
contains('san03/continuous.cmd','-fno-sanitize=vptr')
prior=A/'results/d6-fp64-step13-20261221-01/review/acceptance.csv'
old=[r for r in csv.reader(prior.read_text(encoding='utf-8-sig').splitlines()) if r[0] in ['S04','S05','H02','H03'] and r[2]=='原版外部入口']
assert len(old)==4 and all(r[5]=='有差异' for r in old)
buf=io.StringIO()
w=csv.writer(buf).writerow
w(['编号','入口','原有判定','本次同语义结果','单列差异或范围','证据'])
for code,scope,info in [('S04','位置快照和积分','默认续算与 SDK 场景 599040 个状态字段数值相等，四路按原矩阵复验'),('S05','速度来源和重启','重启与默认续算不同，196 线性和 26 角速度分量超差'),
                        ('H02','连续轨迹与重建','原版 Native 对 SDK 924/120，Stored 846/0'),
                        ('H03','近奇异和准备字段','原版对 SDK 运动128、速度0、位姿896，历史120字段在对齐路径全部消除')]:
    w([code,scope,'原版外部入口有差异','D6O 与同构建原版一致，D6Y 与对应 SDK 语义一致',info,'scalar03、simd02、qual01、san03'])
summary=dict(scope=['S04','S05','H02','H03'],matched='PASS',strict_raw_vs_sdk='DIFFERENCE',
  previous=sha(prior),source=sha(S/'SOURCE.sha256'),
  original_per_build_per_kernel=dict(frames=30720,fields=1566720,different=0),
  original_near_per_build=dict(cases=896,regular=448,tiny=320,contradictory=128,retries=448,different=0),
  aligned_default_scene=dict(frames=30720,states=599040,different=0),
  aligned_per_mode=dict(packed_fields=3317760,different=0,reconstructions=552960,over=0,same_phase_bodies=46080),
  aligned_near=dict(cases=896,regular=448,rejected=448,retries=448,over=0),
  historical_fields=dict(replayed=120,exact=120),
  restart_vs_default_scene=dict(linear=196,angular=26,position=0,quaternion=0),
  raw_native_vs_default_scene=dict(continuous=924,reconstruction=120),
  raw_stored_vs_default_scene=dict(continuous=846,reconstruction=0),
  raw_near_sdk_exceedances=[128,0,896],
  raw_trajectory_assertions_per_flavor=2,host_four_per_profile=[917,605],
  package_sha256=sha(R/'package/D6Motion-linux-x86_64-step15.tar.gz'))
for name,data in [('gate.json',(json.dumps(summary,indent=2)+'\n').encode()),('matrix.csv',buf.getvalue().encode('utf-8-sig'))]:
    file=R/name
    if '--emit' in sys.argv and not file.exists():
        with file.open('xb') as f:f.write(data)
    assert file.read_bytes()==data
if (R/'SHA256SUMS').is_file():check(R,'SHA256SUMS')
print('S04 S05 H02 H03 matched external paths PASS. Raw TwoPhasePGS vs SDK DIFFERENCE.')
if '--strict' in sys.argv:sys.exit(3)

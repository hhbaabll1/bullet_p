#!/usr/bin/env python3
"""Audit actual compile inputs, link maps, exports and isolated application runs."""
import hashlib,json,os,re,shutil,subprocess,sys
from pathlib import Path
from xml.etree import ElementTree as ET

if not __debug__:raise SystemExit("Use ordinary python3, without -O")
A=Path(__file__).resolve().parents[1]
R=(A/'results'/sys.argv[1]).resolve()
W=(A/'build'/sys.argv[1]).resolve()
assert R.parent==A/'results' and W.parent==A/'build' and R.name.startswith('step13-')
F=A/'results/step01-20261215-122702-3tByYx'
P=A.parent
so=W/'install/prep/lib/libD6Prep.so.1.0.0'
cmake=Path(sys.argv[2])/'cmake'
dest=R/'audit'
dest.mkdir(exist_ok=True)
def sha(path):
    with path.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def run(*args,where=dest,fail=False):
    env=os.environ.copy()
    for name in ['LD_LIBRARY_PATH','LD_PRELOAD','LD_AUDIT']:env.pop(name,None)
    out=subprocess.run(args,cwd=where,env=env,capture_output=True,text=True)
    assert bool(out.returncode)==fail,(args,out.returncode,out.stderr[-1000:])
    return out.stdout+out.stderr
def elf(path,tag):
    info=run('readelf','-d',path)
    (dest/(tag+'.dynamic')).write_text(info)
    assert not any(x in info for x in ('NODELETE','RPATH','RUNPATH'))
    return re.findall(r'\(NEEDED\).*?\[(.*?)\]',info)
def loads(path):
    return [s[5:] for s in path.read_text().splitlines() if s.startswith('LOAD ')]
def symbol_list(p):return run('nm','-C','--defined-only',p)
def cmds(p):return json.loads((p/'compile_commands.json').read_text())
def log(msg): print(msg,flush=True)
def controlled(app,m,case):
    folder=dest/(m+'-'+case)
    folder.mkdir(exist_ok=True)
    prog=folder/app.name
    shutil.copy2(app,prog)
    assert not list(folder.glob('*.so*'))
    if app.name=='host_only':
        return run(prog,where=folder)
    msg=run(prog,folder/'absent.so',fail=True,where=folder)
    assert 'D6 load failed' in msg and 'builtin' not in msg
    (dest/(m+'-missing.log')).write_text(msg)
    return run(prog,so,where=folder)

out={}
for tag,n in [('prep',4),('float',55),('double',55),('off-float',1),('off-double',1),('combined',57),('sanitize',57)]:
    tests=list(ET.parse(R/tag/'results.xml').iter('testcase'))
    assert len(tests)==n and all(t.get('status')=='run' for t in tests),tag
    assert not re.search('runtime error:|ERROR: (AddressSanitizer|LeakSanitizer)',(R/tag/'test.log').read_text())
    if n>1:
        assert 'REUSE PASS square=1 compact=1 basis_change=1 clamps=2 single_stage=1 rejected=26' in (R/tag/'test.log').read_text()
    if n>=12:
        assert {'complex_contacts','platform_ccd','rolling','articulation','articulation_example','endurance','equal_cost'}<={t.get('name') for t in tests}
        assert {'response','public_rows','coupling','failures'}<={t.get('name') for t in tests}
        transcript=(R/tag/'test.log').read_text()
        assert {'lifecycle','checkpoint','runtime_checkpoint','restore_Gear','restore_Rack','checkpoint_write','checkpoint_read'}<={t.get('name') for t in tests}
        for text in ('lifecycle PASS configurations=4 scenarios=20 break_events=8',
                     'checkpoint PASS configurations=4 archives=20 replay=160',
                     'runtime_checkpoint PASS backends=2 archives=4 sleep=2 retained=2 replay=32',
                     'checkpoint_write backend=PGS completed=4 history=4 vx=0.5',
                     'checkpoint_read backend=TGS completed=8 history=8 coldFeedback=0 vx=1'):
            assert transcript.count(text)==1,(tag,text)
        assert transcript.count('rollback=1 native=1 PASS')==transcript.count('rollback=1 native=0 PASS')==4
        for marker in ('PURE PASS routes=4 stale=0 capacity=stable','EQUAL PASS routes=6 budgets=6 frames=40',
                       'CONTACTS PASS configurations=8 steps=832 interleaved_steps=416 normal=832 patch=1664 torsion=48 fallback=0',
                       'SURFACE PASS D6=PGS,TGS','ROLLING PASS cases=80','ARTICULATION PASS coexist=4 link_pairs=6',
                       'LINK PASS P2P=3 extended=1 PCM=1 PATCH=2 fallback=0',
                       'ENDURANCE PASS groups=3 repeats=2 steps_per_run=10240 physical_steps=61440',
                       'WARM PASS registrations=2 signed_rows=2 native=P2P mixed=TGS one_sweep=2 steps=42',
                       'LIMITS PASS scaled=1 springs=8 dt=1 teleport=1 restore=1',
                       'POLICY PASS registrations=2 backends=2 modes=4 steps=32 sort=4 hard=4 slerp=4 switches=16 cross_kind_rejected=2',
                       'ADVANCED PASS steps=4 vx=0.500 seeded=1'):
            assert transcript.count(marker)==1,(tag,marker)
        pgs_scenes=['Point2Point','Hinge','Slider','Fixed','Generic6Dof','ContactFriction']
        assert {'pgs_'+name for name in pgs_scenes+['example']}<={t.get('name') for t in tests}
        tgs_scenes=['Distance','Fixed','Revolute','Prismatic','Spherical','BuiltinD6','Gear','RackAndPinion','ContactFriction']
        assert {'tgs_'+name for name in tgs_scenes+['example','negative','replay']}<={t.get('name') for t in tests}
        assert transcript.count('control mode=')==3 and transcript.count('physx_tgs ')==9
        assert transcript.count('tgs_pass ')==72
        assert {'three_example','three_observed_A','three_observed_B','three_replay_A','three_replay_B'}<={t.get('name') for t in tests}
        assert transcript.count('three_way phase=')==3 and transcript.count('three_pass ')==64
        for code in range(32):
            assert transcript.count(f'three_pass {code} steps=138 switches=6 ')==2
        for scene in tgs_scenes:
            for registration in ('connector','referenced'):
                for arithmetic in ('host','native'):
                    assert transcript.count(f'tgs_pass {scene} {registration} {arithmetic} steps=')==2
        for scene in pgs_scenes:
            for registration in ('connector','referenced'):
                nsteps=134 if scene=='Generic6Dof' else 133
                assert transcript.count(f'pgs_pass {scene} {registration} trials={nsteps-127} observed={nsteps} stock={nsteps}')==1
        assert transcript.count("abi_calls backend=")==6 and transcript.count("faults=5 recovered=5")==6
        for backend in ('PGS','TGS'):
            expected=f'public_rows backend={backend} pairs=6 rows_per_route=49 kinds=0x1fff flags=0x7f'
            assert transcript.count(expected)==1,(tag,backend)
        assert transcript.count("coupling=Gear backend=")==4 and transcript.count("coupling=RackAndPinion backend=")==4
        assert "offset response scenarios=56 steps=280" in transcript
    out[tag]=n
    for c in cmds(W/tag):
        name=Path(c['file']).name; cmd=c['command']
        if name in ('direct.cpp','row_equivalence.cpp','prep.cpp','policy.cpp','reuse.cpp') or name.startswith('PhysX'):
            assert 'bullet_p/src' not in cmd and '-DBT_USE_DOUBLE_PRECISION' not in cmd
        else:
            assert '/physx/include' not in cmd and 'PhysX D6' not in cmd
        if tag.startswith('off-'):assert name=='mixed.cpp' and 'D6_WITH_ADAPTER' not in cmd
        if name in ('loader.cpp','adapter.cpp','mixed.cpp','lifetime.cpp','parameters.cpp','joint.cpp','ownership.cpp','frames.cpp','joint_rows.cpp',
                    'world.cpp','response.cpp','public_rows.cpp','coupling.cpp','failures.cpp','native_pgs.cpp','pgs.cpp','tgs.cpp','tgs_pairs.cpp','tgs_watch.cpp','three.cpp','three_watch.cpp','lifecycle.cpp','checkpoint.cpp','runtime_checkpoint.cpp','restore_coupling.cpp','warm.cpp','si.cpp','advanced.cpp','limits_policy.cpp','policy_host.cpp','complex_contacts.cpp','platform_ccd.cpp','rolling.cpp','articulation.cpp','endurance.cpp','equal_cost.cpp'):
            assert ('-DBT_USE_DOUBLE_PRECISION' in cmd)==(tag in ('double','off-double','sanitize'))
    log(f'{tag}: {n} tests passed, compile inputs isolated')
real=elf(so,'provider')
assert all(re.fullmatch(r'(libstdc\+\+|libgcc_s|libm|libc|ld-linux-x86-64)\.so\..+',x) for x in real),real
assert not re.search(r'\bUNIQUE\b',run('readelf','-Ws',so))
exports=run('nm','-D','--defined-only',so)
(dest/'exports.txt').write_text(exports)
assert sorted(x.split()[-1] for x in exports.splitlines() if ' A ' not in x)==['d6policy_query@@D6POLICY_1.0','d6prep_query@@D6PREP_1.0','d6pure_query@@D6PURE_1.0']
expected=['Joint','Hard','Limit','Linear3','D6Lock','D6Limit','D6Drive']
items=loads(W/'prep/D6Prep.map')
assert not any('Bullet' in x or 'libPhysX' in x for x in items)
original=A/'build'/F.name/'d6/bridge/libPhysXPrepBridge.a'
oracle_map=W/'prep/row_equivalence.map'
oracle_loads=loads(oracle_map)
assert [x for x in oracle_loads if 'libPhysXPrepBridge' in x]==[str(original)]
assert not any('libD6Adapter' in x or 'libD6Prep' in x or 'Prep.cpp.o' in x for x in oracle_loads)
assert str(original)+'(PhysXD6DrivePrep.cpp.o)' in oracle_map.read_text()
assert 'reference=standalone_archive' in (R/'prep/test.log').read_text()
assert all('reference=original_sources' in (R/tag/'test.log').read_text() for tag in ('combined','sanitize'))
assert sha(original)=='6445905d141c5700d0ed83da3689293415836c734ab13ce1c4d2b73a05765a39'
(dest/'oracle.loads').write_text('\n'.join(oracle_loads)+'\n')
log('PASS row_equivalence linked to the original standalone archive, no adapter or plugin at link time')
assert sorted(Path(x).name for x in items if 'D6Prep.dir/' in x)==sorted(['prep.cpp.o','policy.cpp.o','reuse.cpp.o']+['PhysX'+x+'Prep.cpp.o' for x in expected]+['PhysX'+x+'.cpp.o' for x in ["Preprocess","ZeroRows","RowResponse","SpringAssembly","ImpulseSnapshot","ImpulseReuse","MixedImpulseBasis","PreparedImpulseBasis","PreparedImpulseReuse"]])
assert not any(x in symbol_list(so) for x in ('btSequentialImpulse','btPhysXTwoPhase','PxCreatePhysics'))
(dest/'provider.loads').write_text('\n'.join(items)+'\n')
log('D6Prep: seven Prep + nine policy units, exports d6prep_query, d6policy_query and d6pure_query, NEEDED '+str(real))
for m in ('float','double'):
    host=W/m;off=W/('off-'+m)
    libs=P/'bullet_p/build/native-complex-20261215'/m/'src'
    active=host/'d6_example'
    binary=host/'host_only'
    assert not (off/'libD6Adapter.a').exists() and not (host/'libD6Prep.so').exists()
    syms=symbol_list(host/'libD6Adapter.a')
    assert ('d6::fp'+('64' if m=='double' else '32')+'::BulletAdapter::prepare') in syms
    assert ('d6::fp'+('64' if m=='double' else '32')+'::Joint::create') in syms
    assert (W/'install'/m/'include/d6adapter/joint.hpp').is_file()
    assert (W/'install'/m/'include/d6adapter/world.hpp').is_file()
    assert (W/'install'/m/'include/d6adapter/checkpoint.hpp').is_file()
    for token in ('::Checkpoint::restore(','::Joint::rebind(','::Joint::history('): assert token in syms
    assert '::Joint::createArticulation(' in syms
    assert '::Joint::createReferenced(' in syms and '::World::stepSimulation(' in syms
    assert '::addBulletPGS(' in syms and 'observe::Probe' not in syms
    assert '::addPhysXTGS(' in syms and '__wrap__ZN35btSequentialImpulseConstraintSolver' not in syms
    assert 'd6test_' not in syms
    for name in ('response','public_rows','coupling','failures','native_pgs','pgs_example','tgs_pairs','tgs_observed','tgs_example','three_observed','three_replay','three_example','checkpoint','runtime_checkpoint','lifecycle','restore_coupling','checkpoint_example','advanced_example','warm','policy_host','limits_policy','complex_contacts','platform_ccd','rolling','articulation','articulation_example','endurance','equal_cost'):
        linked=loads(host/(name+'.map'))
        assert linked.count('libD6Adapter.a')==1
        assert not any('libD6Prep' in x or 'libPhysX' in x or 'libcounted' in x or 'Prep.cpp.o' in x for x in linked)
    assert 'physxbridge::' not in syms and 'physx::' not in syms
    for exe,label in [(active,'active'),(binary,'host'),(off/'host_only','disabled')]:
        items=loads(exe.with_suffix('.map'))
        (dest/f'{m}-{label}.loads').write_text('\n'.join(items)+'\n')
        archives=[Path(x).resolve() for x in items if 'Bullet' in x or 'libLinearMath' in x]
        assert archives==[libs/l/('lib'+l+'.a') for l in ('BulletDynamics','BulletCollision','LinearMath')],archives
        assert not any('libPhysX' in x or 'libD6Prep' in x or 'TwoPhase' in x or 'Prep.cpp.o' in x for x in items)
        assert items.count('libD6Adapter.a')==int(label=='active')
        assert not any(re.search('D6|Bullet|PhysX',x) for x in elf(exe,m+'-'+label))
        syms=symbol_list(exe)
        assert syms.count(' T btSequentialImpulseConstraintSolver::solveGroup(')==1
        assert all(x not in syms for x in ('physxbridge::','btPhysXTwoPhase','PxCreatePhysics'))
    # Both the observer and the stock run use the original SI implementation.
    for exe in ('native_pgs','pgs_example'):
        syms=symbol_list(host/exe)
        assert ('observe::Probe::solveSingleIteration(' in syms)==(exe=='native_pgs')
        assert syms.count(' T btSequentialImpulseConstraintSolver::solveGroup(')==1
        for name in ('btPoint2PointConstraint','btHingeConstraint','btSliderConstraint',
                     'btFixedConstraint','btGeneric6DofConstraint'):
            assert name+'::'+name+'(' in syms, (exe,name)
        archives=[Path(x).resolve() for x in loads(host/(exe+'.map')) if 'Bullet' in x or 'libLinearMath' in x]
        assert archives==[libs/l/('lib'+l+'.a') for l in ('BulletDynamics','BulletCollision','LinearMath')]
    example=run(host/'pgs_example',so)
    assert example.count('native_pgs ')==6
    (dest/(m+'-pgs.log')).write_text(example)
    assert 'native_pgs ' not in run(host/'pgs_example',dest/'absent.so',fail=True)
    log(f'{m}: 6 native Bullet pairings, original SI archive and independent stock replay passed')
    for exe in ('tgs_observed','tgs_pairs','tgs_example'):
        syms=symbol_list(host/exe)
        for method in ('13convertJoints','15convertContacts'):
            sym=' T __wrap__ZN35btSequentialImpulseConstraintSolver'+method
            assert syms.count(sym)==int(exe=='tgs_observed'),(exe,method)
        assert syms.count(' T btSequentialImpulseConstraintSolver::solveGroup(')==1
        assert 'btPhysXTgsDynamicsWorld::' in syms
        archives=[Path(x).resolve() for x in loads(host/(exe+'.map')) if 'Bullet' in x or 'libLinearMath' in x]
        assert archives==[libs/l/('lib'+l+'.a') for l in ('BulletDynamics','BulletCollision','LinearMath')]
    example=run(host/'tgs_example',so)
    assert example.count('physx_tgs ')==9
    (dest/(m+'-tgs.log')).write_text(example)
    assert 'physx_tgs ' not in run(host/'tgs_example',dest/'absent.so',fail=True)
    log(f'{m}: 9 migrated TGS pairings, test-only SI observation and stock binaries verified')
    for exe in ('three_observed','three_replay','three_example'):
        syms=symbol_list(host/exe)
        assert syms.count(' T __wrap__ZN35btSequentialImpulseConstraintSolver20solveSingleIteration')==int(exe=='three_observed')
        assert syms.count(' T btSequentialImpulseConstraintSolver::solveSingleIteration(')==1
        assert 'btPhysXTgsDynamicsWorld::' in syms and '::Joint::setBackend(' in syms
        archives=[Path(x).resolve() for x in loads(host/(exe+'.map')) if 'Bullet' in x or 'libLinearMath' in x]
        assert archives==[libs/l/('lib'+l+'.a') for l in ('BulletDynamics','BulletCollision','LinearMath')]
    three=run(host/'three_example',so)
    assert re.findall(r'three_way phase=\d d6=(\w+)',three)==['PGS','TGS','PGS']
    (dest/(m+'-three.log')).write_text(three)
    assert 'three_way ' not in run(host/'three_example',dest/'absent.so',fail=True)
    log(f'{m}: both three-party routes, SI sweep observation isolated, A/B/A example passed')
    sample=dest/(m+'-state.d6')
    example=run(host/'checkpoint_example',so,'write',sample)+run(host/'checkpoint_example',so,'read',sample)
    assert 'history=4 vx=0.5' in example and 'history=8 coldFeedback=0 vx=1' in example
    (dest/(m+'-checkpoint.log')).write_text(example)
    log(f'{m}: lifecycle library and independent save/restore passed')
    for name in ['policy.h','advanced.h','reuse.h']:
        assert (W/'install'/m/'include/d6adapter'/name).is_file()
    demo=run(host/'articulation_example',so)
    assert 'LINK PASS P2P=3 extended=1 PCM=1 PATCH=2 fallback=0' in demo
    (dest/(m+'-articulation.log')).write_text(demo)
    demo=run(host/'advanced_example',so)
    assert 'ADVANCED PASS steps=4 vx=0.500 seeded=1' in demo
    (dest/(m+'-advanced.log')).write_text(demo)
    before=controlled(off/'host_only',m,'off')
    after=controlled(binary,m,'on')
    actual=controlled(active,m,'active')
    baseline=(F/'probe'/(m+'.log')).read_text()
    assert actual==baseline,(m,'baseline drift')
    assert before==after==''.join(line for line in baseline.splitlines(True) if line.startswith('builtin '))
    (dest/(m+'.log')).write_text(actual)
    (dest/(m+'-builtin.log')).write_text(before)
    log(f'{m}: host-only ON/OFF identical, missing plugin rejected, 4 routes x 512 steps match prior logs')
    # Verify an ABI-incompatible static host adapter cannot be linked by hand.
    obj=host/'CMakeFiles/d6_example.dir/examples/mixed.cpp.o'
    opposite=W/('float' if m=='double' else 'double')/'libD6Adapter.a'
    bad=run('c++',obj,opposite,*(libs/k/('lib'+k+'.a') for k in ['BulletDynamics','BulletCollision','LinearMath']),
            '-ldl','-pthread','-o',dest/('wrong-'+m),fail=True)
    assert 'Joint::create' in bad and 'undefined reference' in bad
    (dest/(m+'-mismatch.log')).write_text(bad)
# Prefix rejection uses a disposable fake dependency path, never an original checkout.
msg=run(cmake,'-S',A,'-B',W/'reject-precision','-DD6_BUILD_PREP=OFF','-DD6_PRECISION=double',
        '-DBULLET_P_BUILD='+str(P/'bullet_p/build/native-complex-20261215/float'),fail=True)
assert 'D6_PRECISION and host CMakeCache disagree' in msg
msg=run(cmake,'--install',W/'prep','--prefix',W/'absent-bullet/subdir',fail=True)
assert 'Refusing to install under read-only root' in msg and not (W/'absent-bullet/subdir').exists()
summary=dict(cases=out,total=sum(out.values()),provider_sha256=sha(so),
             ABI='0x00010000',revision='c5565bdba89be4ca04ba24e51b066f710b6dd704',
             negative_precision='rejected',original_cases_matched=8)
(dest/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
log('PASS incompatible precision, wrong archive and protected prefix rejected')
log('PASS '+str(sum(out.values()))+' CTest invocations, provider SHA256 '+sha(so))


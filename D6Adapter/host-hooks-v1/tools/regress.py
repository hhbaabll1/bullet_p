"""Relink frozen V1 test objects against the replacement archive, in an empty folder."""
import sys,shlex,subprocess as sp
from pathlib import Path
p,lib,w,out=map(Path,sys.argv[1:])
dst=w/'v1'
dst.mkdir()
so=lib/'install/prep/lib/libD6Prep.so.1.0.0'
built={}
passed=0
for line in (p/'CTestTestfile.cmake').read_text().splitlines():
    if not line.startswith('add_test('):continue
    name,exe,*args=shlex.split(line[9:-1])
    target=Path(exe)
    assert target.parent==p and target.is_file()
    new=dst/target.name
    if new not in built:
        inputs=shlex.split((p/'CMakeFiles'/(new.name+'.dir')/'link.txt').read_text())
        assert inputs[0] in ('/usr/bin/c++','/usr/bin/cc')
        cmd=[inputs[0],'-O3','-DNDEBUG','-o',str(new)]
        changed=0
        for s in inputs[1:]:
            # A few pre-existing diagnostic executables use link-time probes.
            # Keep them strictly in this compatibility replay.
            if s in ('-ldl','-pthread') or s.startswith('-Wl,--wrap=_ZN35btSequentialImpulseConstraintSolver'):cmd.append(s)
            elif s.endswith(('.o','.a')):
                file=(p/s).resolve(strict=True)
                if file.name=='libBulletDynamics.a':
                    changed+=1
                    file=w/file.name
                cmd.append(str(file))
            else:
                assert s in ('-o',new.name,'-O3','-DNDEBUG') or s.startswith(('-Wl,-Map,','-Wl,--dependency-file=')),s
        assert changed==int(target.name not in ('c_contract','reuse'))
        built[new]=changed
        print('LINK',shlex.join(cmd),flush=True)
        sp.run(cmd,check=True,cwd=dst)
    cmd=[str(new)]
    for a in args:
        path=Path(a)
        if path.is_absolute() and path.suffix!='.so' and path!=so:
            assert path.parent==p and path.name in {'phase-Gear','phase-Rack','checkpoint-data','runtime-data','limits','example.d6'}
            a=str(dst/path.name)
        cmd.append(a)
    print('RUN',name,shlex.join(cmd),flush=True)
    sp.run(cmd,cwd=dst,check=True,timeout=150)
    passed+=1
assert passed==55
print('PASS V1 tests=%d executables=%d replacement_host=%d'%(passed,len(built),sum(built.values())))

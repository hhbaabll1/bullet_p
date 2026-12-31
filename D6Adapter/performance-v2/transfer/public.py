"""Separate consumer profile for small, fixed ABI copies. No changes to the world target."""
from pathlib import Path
import json,shlex,subprocess as sp,sys,shutil

T,M,W=map(lambda s:Path(s).resolve(),sys.argv[1:4])
W.mkdir()
O=W/'new'
O.mkdir()
commands=json.loads((T/'compile_commands.json').read_text())
def run(cmd,cwd):
    print(shlex.join(list(map(str,cmd))),flush=True)
    sp.run(cmd,cwd=cwd,check=True)
for p in ['float','double']:
    d=W/p
    d.mkdir()
    lib=T/'install/lib'/('libD6BuildHost_'+p+'.a')
    archive=d/lib.name
    shutil.copyfile(lib,archive)
    files=sp.check_output(['ar','t',archive],text=True).splitlines()
    changed=[]
    for x in commands:
        if not x['file'].endswith(('/v1/src/adapter.cpp','/v2/src/core.cpp','/v1/src/loader.cpp')):continue
        argv=shlex.split(x['command'])
        idx=argv.index('-o')+1
        if 'host_'+p+'.dir/' not in argv[idx]:continue
        file=d/Path(argv[idx]).name
        assert files.count(file.name)==1
        argv[idx]=str(file)
        if file.name in ('adapter.cpp.o','core.cpp.o'):
            src=Path(x['file'])
            text=src.read_text()
            if file.name=='adapter.cpp.o':
                key='const D6Status rc=ProviderAccess::write(s,in,next,capacity);'
                new='const D6Status rc=privateOutput?ProviderAccess::write(s,in,next,capacity):s.prepare(in,next,capacity);'
            else:
                key='if(auto rc=d6::ProviderAccess::write(s,*x,b,cap))return rc;'
                new='if(auto rc=s.prepare(*x,b,cap))return rc;'
            assert text.count(key)==1
            unit=d/src.name
            unit.write_text(text.replace(key,new))
            argv[argv.index(x['file'])]=str(unit)
            argv.extend(['-iquote',str(src.parent)])
        run(argv+sys.argv[4:],x['directory'])
        changed.append(file)
    assert len(changed)==3
    run(['ar','rs',archive,*changed],d)
    assert sp.check_output(['ar','t',archive],text=True).splitlines()==files
    exe='prep_'+p
    cmd=shlex.split((M/'new/CMakeFiles'/ (exe+'.dir')/'link.txt').read_text())
    cmd=[x if not x.endswith(lib.name) else str(archive) for x in cmd if not x.startswith('-Wl,--dependency-file=')]
    cmd[cmd.index('-o')+1]=str(O/exe)
    assert str(archive) in cmd
    run(cmd,M/'new')
    # Identical client object on the Step 19 default library.
    (W/'base').mkdir(exist_ok=True)
    shutil.copyfile(M/'base'/exe,W/'base'/exe)
    (W/'base'/exe).chmod(0o700)
    for v in ('base','new'):shutil.copyfile(M/(v+'.provider'),W/(v+'.provider'))

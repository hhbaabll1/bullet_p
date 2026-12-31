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

    files=sp.check_output(['ar','t',lib],text=True).splitlines()
    changed=[]
    for x in commands:
        if not x['file'].endswith(('/v1/src/adapter.cpp','/v2/src/core.cpp','/v1/src/loader.cpp')):continue
        argv=shlex.split(x['command'])
        idx=argv.index('-o')+1
        if 'host_'+p+'.dir/' not in argv[idx]:continue
        file=d/Path(argv[idx]).name
        assert files.count(file.name)==1
        argv[idx]=str(file)
        run(argv+['-UD6X_WITH_HOST']+sys.argv[4:],x['directory'])
        changed.append(file)
    assert len(changed)==3
    run(['ar','rcs',archive,*changed],d)
    assert len(sp.check_output(['ar','t',archive],text=True).splitlines())==3
    exe='prep_'+p
    cmd=shlex.split((M/'new/CMakeFiles'/ (exe+'.dir')/'link.txt').read_text())
    cmd=[x if not x.endswith(lib.name) else str(archive) for x in cmd if not x.startswith('-Wl,--dependency-file=')]
    cmd[cmd.index('-o')+1]=str(O/exe)
    assert str(archive) in cmd
    # Same probe, use the world-independent query and no host-world extension.
    src=Path(__file__).resolve().parent.parent/'measure/measure.cpp'
    unit=d/'measure.cpp'
    unit.write_text(src.read_text().replace('d6x_host_query(', 'd6x_query('))
    client=next(x for x in json.loads((M/'new/compile_commands.json').read_text()) if exe+'.dir' in x['command'])
    args=shlex.split(client['command'])
    args[args.index('-o')+1]=str(d/'probe.o')
    args[args.index(client['file'])]=str(unit)
    run(args,M/'new')
    cmd=[str(d/'probe.o') if x.endswith('measure.cpp.o') else x for x in cmd]
    run(cmd,M/'new')
    # Identical client object on the Step 19 default library.
    (W/'base').mkdir(exist_ok=True)
    shutil.copyfile(M/'base'/exe,W/'base'/exe)
    (W/'base'/exe).chmod(0o700)
    for v in ('base','new'):shutil.copyfile(M/(v+'.provider'),W/(v+'.provider'))

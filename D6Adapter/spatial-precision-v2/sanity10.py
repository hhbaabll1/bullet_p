"""Build additional clients against the actual ASan/UBSan host libraries."""
import shlex,json,sys,subprocess as sp,os,concurrent.futures as cf
from pathlib import Path
if not __debug__:raise RuntimeError('assertions required')
w,r=map(Path,sys.argv[1:3]);s=Path(__file__).parent
tag=sys.argv[3] if len(sys.argv)>3 else 'sanity'
out=r/tag;out.mkdir();wd=w/tag;wd.mkdir()
env=dict(os.environ,ASAN_OPTIONS='detect_leaks=1:halt_on_error=1',UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1')
targets=[('fp10state','float'),('fp10state','double'),('fp10shared','double'),('fp10reference','double'),('fp10geometry','double')]
def build(args):
    name,p=args
    for flavour in ['final','checked']:
        tree=w/flavour
        stem='fp9state_'+p
        key=flavour+'-'+name+'_'+p
        cc=json.loads((tree/'compile_commands.json').read_text())
        recipe,=[v for v in cc if ('CMakeFiles/'+stem+'.dir/') in v['command']]
        cmd=shlex.split(recipe['command'])
        cmd[cmd.index(recipe['file'])]=str(s/(name+'.cpp'))
        obj=cmd[cmd.index('-o')+1];cmd[cmd.index('-o')+1]=str(wd/(key+'.o'))
        link=shlex.split((tree/('CMakeFiles/'+stem+'.dir/link.txt')).read_text())
        link=[z for z in link if not z.startswith('-Wl,--dependency-file')]
        link[link.index(obj)]=str(wd/(key+'.o'))
        link[link.index('-o')+1]=str(wd/key)
        plugin=tree/'mapping/base/libD6Build.so.2.0.0'
        run=[str(wd/key),str(plugin),str(out/(key+'.csv'))]
        if name=='fp10state':run.append(str(wd/(key+'.archive')))
        (out/(key+'.json')).write_text(json.dumps([cmd,link,run],indent=2))
        for line in (cmd,link,run):sp.run(line,cwd=tree,env=env,check=True)
    def data(prefix):return (out/(prefix+'-'+name+'_'+p+'.csv')).read_bytes()
    assert data('final')==data('checked')
    print('MATCH',name,p,flush=True)
with cf.ThreadPoolExecutor(4) as pool:list(pool.map(build,targets))

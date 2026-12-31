"""Run the original row oracle, isolated host registry and archive checks. No writes in project directories."""
from pathlib import Path
import tempfile, zipfile, io, sys, os, re, time, json, shutil, hashlib, csv, tarfile, resource
import subprocess as sp,xml.etree.ElementTree as ET
base=Path.cwd()
A=base/'D6Adapter'
a='step01-20261215-122702-3tByYx'
b='step13-20261215-094250Z-verified'
W=A/'build'/b
O=A/'results'/a
Z=A/'results'/b
buf=io.BytesIO()
z=zipfile.ZipFile(buf,'w',zipfile.ZIP_DEFLATED,compresslevel=5)
def obj(k,v):z.writestr(k,json.dumps(v,indent=1,sort_keys=True,ensure_ascii=False)+'\n')
def digest(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
info={'start':time.strftime('%FT%T%z')}
resource.setrlimit(resource.RLIMIT_CORE,(0,0))
with tempfile.TemporaryDirectory(prefix='d6-host-',dir='/dev/shm') as tmp:
    d=Path(tmp);os.environ.update(HOME=tmp,TMPDIR=tmp,PYTHONDONTWRITEBYTECODE='1',LC_ALL='C.UTF-8',OMP_NUM_THREADS='1')
    (d/'tools').mkdir()
    script=d/'tools/check_rows.py'
    shutil.copyfile(A/'tools/check_rows.py',script)
    (d/'results'/b).mkdir(parents=True)
    fake=d/'build'/b;fake.mkdir(parents=True)
    for v in ('float','double','install','prep'):(fake/v).symlink_to(W/v,target_is_directory=True)
    proc=sp.run([sys.executable,'-B',str(script),b],cwd=d,stdout=sp.PIPE,stderr=sp.STDOUT,timeout=180)
    z.writestr('rows.log',proc.stdout)
    info['row_check']=proc.returncode
    for p in (d/'results'/b/'rows').glob('*'):
        if p.suffix in ('.log','.json'):z.write(p,'rows/'+p.name)
    info['row_summary_matches']=(d/'results'/b/'rows/summary.json').is_file() and digest(d/'results'/b/'rows/summary.json')==digest(Z/'rows/summary.json')
    ctest=Path('/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest')
    for precision in ('float','double'):
        dest=d/precision;dest.mkdir()
        reg=json.loads((O/'clean'/precision/'registry.json').read_text())['tests']
        table={r['test']:r for r in csv.DictReader((O/'host'/(precision+'.tsv')).open(),delimiter='\t')}
        assert len(reg)==len(table)==1996
        defs=[];exes={};names={}
        for t in reg:
            name=t['name'];exe,*args=t['command']
            assert name in table and re.fullmatch(r'[A-Za-z0-9_+./-]+',name),name
            p=Path(exe)
            assert p.is_relative_to(A/'build'/a/('host-'+precision)) and p.is_file(),p
            assert all(not k.startswith('/') and '..' not in k and not set('"\n$\\;').intersection(k) for k in args)
            if exe not in exes:exes[exe]=digest(p)
            defs.append('add_test('+name+' '+' '.join('"'+arg+'"' for arg in t['command'])+')')
            names[name]=t['command']
        obj(precision+'/test-commands.json',names)
        obj(precision+'/binaries.json',exes)
        (dest/'CTestTestfile.cmake').write_text('\n'.join(defs)+'\n')
        r=sp.run([ctest,'--test-dir',str(dest),'-j','4','--timeout','90','--no-tests=error','--output-on-failure','--output-junit',str(dest/'report.xml')],cwd=dest,stdout=sp.PIPE,stderr=sp.STDOUT,timeout=600)
        z.writestr(precision+'/log.txt',r.stdout)
        z.write(dest/'report.xml',precision+'/report.xml')
        vals={c.get('name'):c.get('status') for c in ET.parse(dest/'report.xml').iter('testcase')}
        assert set(vals)==set(table)
        current=[n for n in sorted(vals) if vals[n]!='run']
        drift=[n for n in sorted(vals) if vals[n]!=table[n]['fresh']]
        focus=[n for n in vals if table[n]['D6_scope']=='1']
        info[precision]={'exit':r.returncode,'all':len(vals),'failures':current,'passed':len(vals)-len(current),'D6_scope':len(focus),'D6_passed':sum(vals[n]=='run' for n in focus),'drift':drift}
        z.writestr(precision+'/tests.tsv','name\tD6_scope\tprevious\tcurrent\n'+''.join(n+'\t'+table[n]['D6_scope']+'\t'+table[n]['fresh']+'\t'+vals[n]+'\n' for n in sorted(vals)))
        assert all(digest(Path(k))==v for k,v in exes.items())
    info['ctest_version']=sp.check_output([ctest,'--version']).decode().splitlines()[0]
info['end']=time.strftime('%FT%T%z')
obj('summary.json',info)
z.close();sys.stdout.buffer.write(buf.getvalue())

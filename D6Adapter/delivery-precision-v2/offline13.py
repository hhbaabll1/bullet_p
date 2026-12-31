"""Offline verification. Exit 3 only when --strict is requested and known gates remain open."""
from pathlib import Path
import sys,hashlib,json,tarfile,tempfile,subprocess as sp,shutil,csv,xml.etree.ElementTree as ET,posixpath
if not __debug__:raise RuntimeError('assertions required')
r=Path(sys.argv[1]).resolve()
def digest(b):return hashlib.sha256(b).hexdigest()
def sha(p):return digest(p.read_bytes())
def read(n):return (r/n).read_text(encoding='utf-8-sig')
def obj(n):return json.loads(read(n))
def rows(n):
    with (r/n).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def decode(s):
    lines=s.splitlines();keys={}
    for x in lines:
        h,key=x.split('  ',1)
        assert len(h)==64 and not Path(key).is_absolute() and '..' not in Path(key).parts and key not in keys
        keys[key]=h
    return keys
manifest=decode(read('SHA256SUMS' if (r/'SHA256SUMS').exists() else 'bundle.sha256'))
for k,h in manifest.items():assert not (r/k).is_symlink() and sha(r/k)==h,k
gate=obj('gate.json')
assert read('before.git')==read('after.git') and len(read('before.git').splitlines())==6
for k in gate['jobs']:assert read(k+'.rc').strip()=='0',k
assert read('numeric.rc').strip()=='1'
def checktar(n,root):
    actual={};links={};payload={}
    with tarfile.open(r/n,'r|gz') as tf:
        for x in tf:
            if x.isdir():continue
            assert x.name.startswith(root+'/') and '..' not in x.name.split('/')
            k=x.name[len(root)+1:]
            assert k not in actual and k not in links
            if x.issym():
                assert not x.linkname.startswith('/')
                dest=posixpath.normpath(posixpath.join(posixpath.dirname(k),x.linkname))
                assert not dest.startswith('../')
                links[k]=x.linkname
            else:
                assert x.isfile()
                b=tf.extractfile(x).read();actual[k]=digest(b)
                if k in ('SHA256SUMS','LINKS.json'):payload[k]=b
                if k.startswith('delivery-precision-v2/'):
                    assert actual[k]==manifest[k],k
    if root=='sdk':
        actual.pop('SHA256SUMS')
        assert actual==decode(payload['SHA256SUMS'].decode()) and links==json.loads(payload['LINKS.json'])
        assert len(links)==6 and len(actual)==1281
    else:assert not links and actual==decode(read('source.sha256'))
    print(root,len(actual),'files,',len(links),'links')
checktar('D6Adapter-FP64-SDK-Linux-x86_64.tar.gz','sdk')
checktar('D6Adapter-FP64-source.tar.gz','D6Adapter')
for n,count in gate['tests'].items():
    t=ET.parse(r/n).getroot();xs=t.findall('.//testcase')
    assert int(t.get('tests'))==count==len(xs)==len({x.get('name') for x in xs})
    assert not any(t.findall('.//'+tag) for tag in ('failure','error','skipped'))
    if count==102:
        assert {'fp13_four','abi13_float','abi13_double'}<={x.get('name') for x in xs}
for k in ('sources.csv','calls.csv'):assert sha(r/'origins'/k)==sha(r/'alternate'/k)
assert (r/'clean/compare.csv').read_bytes()==(r/'baseline/compare.csv').read_bytes()
for k in ('loads','loads-san'):assert 'PASS checks=16682 submissions=176' in read(k+'/test.log')
for n in ['frames','events']:
    assert {v[n] for v in rows('analysis/replicas.csv')}=={sha(r/'four'/(n+'.csv'))}
    assert len(read('four/'+n+'.csv').splitlines())==1+{'frames':11184,'events':215712}[n]
obs=rows('isolate/first.csv')
assert len(obs)==12 and len(rows('isolate/rows.csv'))==216
assert sum(v['relative']=='1' for v in obs)==4
for v in obs:
    assert int(v['first_frame_different'])==(0 if v['relative']=='1' else 2)
    assert float(v['first_error_delta'])==0
    assert (float(v['peak_error_delta'])==0)==(v['relative']=='1')
m=obj('measurement.json')
for k,x in m['grid'].items():
    compat=k.startswith('grid32-') or k=='default-source32'
    assert (x['passed'],x['passed_pressure'])==((96,2) if compat else (56,1))
    assert m['summary'][k]['original']['within_original']==(192 if compat else 96)
sp.run([sys.executable,'-B',r/'perf12/performance-precision-v2/offline12.py',r/'perf12'],check=True)
v=obj('review/summary.json')
with tempfile.TemporaryDirectory() as tmp:
    tmp=Path(tmp)
    for k,h in v['sha256'].items():
        assert h==manifest[k],k
        (tmp/k).parent.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(r/k,tmp/k)
    sp.run([sys.executable,'-B',r/'delivery-precision-v2/matrix13.py',tmp],check=True)
    for n in ('acceptance','integration','additional','changes'):
        assert sha(r/'review'/(n+'.csv'))==sha(tmp/'review'/(n+'.csv')),n
    assert json.loads((tmp/'review/summary.json').read_text(encoding='utf8'))==v
assert v['verdicts']==gate['matrix'] and v['translation']=={'passed':240,'total':552}
assert not v['strict_passed'] and not gate['strict_passed'] and gate['delivery_verified']
print('PASS verified',len(manifest),'files. Strict numerical and functional acceptance remains OPEN.')
if '--strict' in sys.argv and not gate['strict_passed']:sys.exit(3)

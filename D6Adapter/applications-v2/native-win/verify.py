"""Run the native CTest registry as configured and preserve each invocation's outputs."""
from pathlib import Path
import argparse,struct,os,json,csv,hashlib,subprocess,datetime,xml.etree.ElementTree as ET,sys,ctypes
root=Path(__file__).resolve().parent
os.chdir(root)
ctypes.windll.kernel32.SetErrorMode(3)
if not __debug__:raise SystemExit("Python assertions must be enabled")
parser=argparse.ArgumentParser()
parser.add_argument('--run',action='store_true',help='Run CTest only on a Windows machine authorized to execute the compiled programs')
parser.add_argument('--build-dir',type=Path,default=root/'build-simd')
opts=parser.parse_args()
d=opts.build_dir.resolve()
o=root/('accept-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+str(os.getpid()))
o.mkdir()
print('output',o,flush=True)
test=root/'tools/cmake/data/bin/ctest.exe'
args=[str(test),'--test-dir',str(d),'-C','Release']
def run(cmd,log):
 with (o/log).open('wb') as f:r=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
 return r.returncode
assert not run([*args,'--show-only=json-v1'],'inventory.json')
reg=json.loads((o/'inventory.json').read_bytes())['tests']
names=[t['name'] for t in reg]
assert len(set(names))==len(reg)
assert len(names)==46 and sorted(t for t in names if t.startswith('MicroDuckLeftHip-'))==['MicroDuckLeftHip-bullet','MicroDuckLeftHip-d6']
assert {t for t in names if t.endswith('Demo-headless')}=={route+scene+'Demo-headless' for route in ('Bullet','Migrated') for scene in ('Chain','Motor','GroundMotor')}
assert sorted(names)==sorted((root/'names.txt').read_text().splitlines()+['MicroDuckFullModel-bullet','MicroDuckFullModel-d6','MicroDuckRuntime-bullet','MicroDuckRuntime-d6'])
required=set('MicroDuckFullModelTest MicroDuckRuntime MicroDuckHd1910Bench FullHd1910Runtime MicroDuckContactStages MicroDuckWalkingCandidate ContactHingeStage MicroDuckLeftHipTest'.split())
binaries=sorted((d/'bin').glob('*.exe'))
missing=sorted(required-{p.stem for p in binaries})
missing_registered=[t['name'] for t in reg if 'command' not in t or not Path(t['command'][0]).is_file()]
with (o/'binaries.csv').open('w',encoding='utf-8',newline='') as f:
 w=csv.writer(f);w.writerow(['executable','bytes','sha256'])
 for file in binaries:
    data=file.read_bytes()
    pe=struct.unpack_from('<I',data,60)[0]
    assert data[:2]==b'MZ' and data[pe:pe+4]==b'PE\0\0' and struct.unpack_from('<H',data,pe+4)[0]==0x8664 and struct.unpack_from('<H',data,pe+24)[0]==0x20b,file
    w.writerow([file.name,file.stat().st_size,hashlib.sha256(file.read_bytes()).hexdigest()])
preflight=dict(stage='inventory',registered=len(names),missing_registered=missing_registered,missing_apps=missing,pe64=len(binaries),ctest_executed=False,sdk=False,interactive=False)
(o/'preflight.json').write_text(json.dumps(preflight,indent=2))
print(preflight)
if not opts.run:sys.exit(0 if not missing and not missing_registered else 2)
assert not missing and not missing_registered
rc=run([*args,'--output-on-failure','--no-tests=error','--output-junit',str(o/'results.xml'),'-j','3'],'ctest.log')
tree=ET.parse(o/'results.xml').getroot()
ran=[x.get('name') for x in tree.findall('testcase') if x.get('status')=='run' and x.find('skipped') is None]
failed=[x.get('name') for x in tree.findall('testcase') if x.find('failure') is not None or x.find('error') is not None]
missing=sorted(set(names)-set(ran))
report=dict(os='Windows',compiler='ziglang 0.13.0 clang x86_64-windows-gnu SSE4.1 FMA',runtime='static',ctest_exit=rc,registered=len(names),ran=len(ran),failed=failed,missing=missing,passes=len(ran)-len(failed),left_hip=[t for t in names if t.startswith('MicroDuckLeftHip-')],rendered=[t for t in names if t.endswith('Demo-headless')],sdk=False,interactive=False)
(o/'report.json').write_text(json.dumps(report,indent=2))
print(report)
assert len(report['left_hip'])==2 and len(report['rendered'])==6 and len(reg)==46
assert not rc and not failed and not missing and sorted(ran)==sorted(names)

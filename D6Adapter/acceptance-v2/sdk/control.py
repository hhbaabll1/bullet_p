"""Sensitivity run with the same SSE kernel set as the StoredImpulse oracle."""
import subprocess as sp,csv,shlex,json,re,sys,hashlib
from pathlib import Path
R,W=map(lambda n:Path(n).resolve(),sys.argv[1:])
D=R/'sse-probe'
D.mkdir()
rows=[]
pick=['PhysXDomains-phases','PhysXPGSParameterNormalization','PhysXPGSImmediateState-trajectory','PhysXPGSVelocityOrigin-trajectory','PhysXPGSNearSingular']
for variant in ['sdk','checked-sdk']:
    w=W/variant
    cmd,=[x for x in json.loads((w/'compile_commands.json').read_text()) if x['file'].endswith('/PGSStoredImpulseOracleTest.cpp')]
    assert ('-DPX_CHECKED=1' in cmd['command'])==(variant=='checked-sdk')
    for name,target,args,unit,sha,*_ in csv.reader(Path(__file__).with_name('roster.tsv').open(),delimiter='\t'):
        if name not in pick:continue
        dest=D/(variant+'-'+name)
        src=Path(cmd['file']).parent/unit
        assert hashlib.sha256(src.read_bytes()).hexdigest()==sha
        exe=w/('cross-'+name)
        cc=shlex.split(cmd['command'])
        ld=shlex.split((w/'CMakeFiles/TestPhysXPGSStoredImpulseOracle.dir/link.txt').read_text())
        idx=cc.index('-o')+1
        ld[ld.index(cc[idx])]=cc[idx]=str(exe)+'.o'
        cc[cc.index(cmd['file'])]=str(src)
        ld[ld.index('-o')+1]=str(exe)
        with open(str(dest)+'.log','w') as f:
            for line in [cc,ld]:
                print(shlex.join(line),file=f,flush=True)
                sp.run(line,cwd=w,stdout=f,stderr=f,check=True)
        test=sp.run([str(exe)]+([] if args=='-' else args.split()),cwd=w,capture_output=True,timeout=210)
        for ext,blob in [('err',test.stderr),('out',test.stdout)]:Path(str(dest)+'.'+ext).write_bytes(blob)
        (checks,fail),=re.findall(r'checks=(\d+) failures=(\d+)',test.stderr.decode())
        assert int(checks)>0 and test.returncode==int(int(fail)>0)
        near='|'.join(re.findall(r'near_singular_strict_\w+_exceedances[=, ]+(\d+)',test.stdout.decode()))
        rows.append([variant,name,test.returncode,checks,fail,near])
        print(rows[-1],flush=True)
assert len(rows)==10
with (D/'results.csv').open('w',newline='') as f:
    a=csv.writer(f)
    a.writerow(['library','case','exit','checks','failures','strict_near'])
    a.writerows(rows)

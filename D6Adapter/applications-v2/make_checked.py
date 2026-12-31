"""Prepare the original Windows vc143 Checked regression script for a separate experiment."""
import hashlib,sys,csv,json
from pathlib import Path
d6,root,job=map(lambda x:Path(x).resolve(),sys.argv[1:])
assert __debug__ and not job.is_relative_to(d6)
origin=d6/'bullet/PhysX D6/Verify-D6Migration.ps1'
seed=origin.read_bytes().replace(b'\r\n',b'\n')
assert hashlib.sha256(seed).hexdigest()=='e247de91a21eda2a0da7d3c52d9d6abe3235f9a21225bebdb3f909458cce5c35'
src=seed.decode('utf-8-sig')
for f in ['model.urdf','reference.tsv']:assert (root/'portable/model'/f).is_file()
rows=list(csv.DictReader((root/'registry191.csv').open(encoding='utf-8-sig')))
roster={k+'-ctest':sorted(r['name'] for r in rows if k in r['selection'].split(',') or (k=='standalone' and r['group']=='stage2'))
        for k in ['standalone','sdk-pgs','shader','response']}
assert list(map(len,roster.values()))==[46,95,5,3],list(map(len,roster.values()))
def replace(a,b):
    global src
    assert src.count(a)==1,a
    src=src.replace(a,b)
def path(q):return "'"+q.as_posix().replace("'","''")+"'"
replace("$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path","$root = "+path(d6))
replace("$bridge = $PSScriptRoot","$bridge = Join-Path $root 'bullet/PhysX D6'")
replace("$PSCommandPath,", "(Join-Path $bridge 'Verify-D6Migration.ps1'),")
for v,suffix in [('StandaloneBuildDirectory','standalone'),('SdkBuildDirectory','sdk')]:
    line=next(x for x in src.splitlines() if x.startswith('if (!$'+v+')'))
    replace(line,"if (!$"+v+") { $"+v+" = "+path(job/suffix)+" }")
replace("if (!$OutputDirectory) {","if (!$OutputDirectory) { $OutputDirectory = "+path(job/'evidence')+" }\nif (!$OutputDirectory) {")
replace("'-DPHYSX_BRIDGE_RENDERED_EXAMPLES=ON'", "'-DPHYSX_BRIDGE_RENDERED_EXAMPLES=ON', '-DMICRODUCK_STAGE2_DATA_DIR="+(root/'portable/model').as_posix().replace("'","''")+"'")
replace("    $junitName =", """    $manifest = Get-Content -Raw -LiteralPath (Join-Path $PSScriptRoot 'names.json') | ConvertFrom-Json
    $expectedSet = @($manifest.$Tag | Sort-Object)
    if (@(Compare-Object -ReferenceObject $expectedSet -DifferenceObject @($names | Sort-Object) -CaseSensitive).Count -ne 0) { throw "Unexpected names in $Tag" }
    $junitName =""")
replace("'standalone-ctest' 40","'standalone-ctest' 46")
replace("['passed_tests'] = 143","['passed_tests'] = 149")
replace("143 functional","149 functional")
replace("40 SDK-free","46 SDK-free")
job.mkdir(parents=True,exist_ok=False)
(job/'names.json').write_text(json.dumps(roster,indent=2),encoding='utf-8')
(job/'Verify-Checked.ps1').write_text(src,encoding='utf-8-sig')
print('Prepared only, 46 standalone + 103 SDK slots. No CTest executed.')

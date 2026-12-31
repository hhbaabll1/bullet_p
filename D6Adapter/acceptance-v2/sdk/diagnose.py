"""Run outside D6 after sdk/run.sh, including after a nonzero CTest exit."""
from pathlib import Path
import argparse, csv, json, math, re, subprocess, sys
import xml.etree.ElementTree as ET

S = Path(__file__).resolve().parent
fields = 'name target args source sha kind origin selected'.split()
roster = list(csv.DictReader((S/'roster.tsv').open(), fieldnames=fields, delimiter='\t'))


def save(f, data):
    f.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n')


def write_csv(f, rows):
    with f.open('w', newline='') as stream:
        out = csv.DictWriter(stream, list(rows[0]))
        out.writeheader()
        out.writerows(rows)


def check(ok, context):
    if not ok:
        raise RuntimeError(context)


def options(R, W):
    base = sorted(x['name'] for x in roster if x['kind'] == 'basic')
    check(len(base) == 36, 'basic expected 36')
    results = []
    for profile, entry, flag in [
            ('standalone-default', True, None), ('standalone-on', True, 'ON'),
            ('module-default', False, None), ('module-off', False, 'OFF')]:
        build = W/'options'/profile
        out = R/'options'/profile
        out.mkdir(parents=True, exist_ok=True)
        cmd = ['cmake', '-S', str(S/'probe'), '-B', str(build),
               '-DSTANDALONE_ENTRY='+('ON' if entry else 'OFF')]
        if flag:
            cmd.append('-DPHYSX_BRIDGE_SDK_TESTS='+flag)
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (out/'configure.log').write_bytes(p.stdout)
        cache = (build/'CMakeCache.txt').read_text()
        (out/'CMakeCache.txt').write_text(cache)
        values = dict(re.findall('^(PHYSX_BRIDGE_\\w+):BOOL=(\\w+)$',cache,re.M))
        enabled = flag if flag else ('OFF' if entry else 'ON')
        names = []
        if not p.returncode:
            raw = subprocess.check_output(['ctest','--test-dir',str(build),'--show-only=json-v1'])
            (out/'registry.json').write_bytes(raw)
            names = sorted(x['name'] for x in json.loads(raw)['tests'])
        expected = (p.returncode != 0 and b'Local checked SDK oracle requires MSVC' in p.stdout
                    if enabled=='ON' else (p.returncode==0 and names==base))
        results.append(dict(profile=profile, argv=cmd, exit=p.returncode, options=values,
                            enabled=enabled, registered=len(names),
                            expected_outcome='reject_non_MSVC' if enabled=='ON' else '36_registered',
                            matches=expected and values.get('PHYSX_BRIDGE_SDK_TESTS')==enabled))
    save(R/'options.json',results)
    return all(x['matches'] for x in results)


def assertions(text):
    hits = re.findall(r'^(?:hard_|limit_|linear3_)?checks=(\d+) failures=(\d+)\s*$', text, re.M)
    return tuple(map(int,hits[0])) if len(hits)==1 else (0,-1)


def registry(R):
    rows = [x for x in roster if x['kind']=='sdk']
    expected = sorted(x['name'] for x in rows)
    check(len(expected)==len(set(expected))==145 and len(set(x['target'] for x in rows))==62,
          'pinned source count')
    cases = ET.parse(R/'results.xml').getroot().findall('testcase')
    programs = json.loads((R/'commands.json').read_text())['tests']
    for lst in [[x.get('name') for x in cases], [x['name'] for x in programs],
                [x['name'] for x in json.loads((R/'registry.json').read_text())['tests']]]:
        check(sorted(lst)==expected, 'SDK registered names differ')
    results = []
    for row in rows:
        name = row['name']
        item = next(x for x in cases if x.get('name') == name)
        cmd = next(x for x in programs if x['name']==name)['command']
        params = [] if row['args']=='-' else row['args'].split()
        check(cmd[-len(params)-2]==name and Path(cmd[-len(params)-1]).name==row['target'] and
              (not params or cmd[-len(params):]==params), ('wrong command',name,cmd))
        status = item.get('status')
        f = R/'raw'/(name+'.err')
        err = f.read_text(errors='replace') if f.exists() else ''
        checks, failures = assertions(err)
        passed = (status=='run' and all(item.find(x) is None for x in ('failure','error','skipped'))
                  and checks>0 and failures==0)
        results.append(dict(case=name,target=row['target'],argument=row['args'],linux_origin=row['origin'],
                            windows_selection=row['selected'],ctest=status,checks=checks,failures=failures,
                            passed=int(passed),first_error=next((l for l in err.splitlines()
                                                               if l.startswith(('FAIL','EXCEPTION','SDK error'))),'')))
    write_csv(R/'cases.csv',results)
    failures = [x['case'] for x in results if not x['passed']]
    rc = int((R/'ctest.exit').read_text())
    check(bool(rc)==bool(failures), 'CTest vs raw assertions')
    return dict(sdk_total=len(results),sdk_passed=len(results)-len(failures),sdk_failed=failures,
                sdk_registry_match=True,ctest_exit=rc, sdk_checks=sum(x['checks'] for x in results))


def extract(text, key):
    values = re.findall('^'+re.escape(key)+r',([^\r\n]+)$', text, re.M)
    check(len(values)==1, ('field',key,len(values)))
    return values[0]


def maximum(text, key):
    value = extract(text,key)
    check(math.isfinite(float(value)) and float(value)>=0, key)
    return value


def count(text, key):
    value = extract(text,key)
    check(value.isdecimal(),key)
    return int(value)


def oracle(raw, native):
    name = 'PhysXPGSStoredImpulseOracle'+('-native' if native else '')
    text = (raw/(name+'.out')).read_text()
    c = 'coupled_limits_'
    s = 'stored_impulse_oracle_'
    data = dict(case=name,mode=extract(text,s+'mode'),kernel=extract(text,s+'native_kernel'),
                group_count=count(text,s+'production_groups'),
                state_hash=extract(text,s+'audited_state_hash'),reference_hash=extract(text,s+'p119_reference_hash'),
                continuous=count(text,c+'continuous_sdk_differences'),
                reconstruction=count(text,c+'drift_differences'),
                maximum_continuous=maximum(text,c+'max_continuous_sdk_difference'),
                maximum_reconstruction=maximum(text,c+'max_drift_difference'),
                first_strict=None,first_reconstruction=None)
    check(data['mode']==('native' if native else 'production-stored-delta'),name)
    data['hash_match'] = data['state_hash']==data['reference_hash']
    check(int(data['hash_match'])==count(text,s+'full_reference_match'), 'hash flag')
    for key, n in [('phase_cases',768),('trajectory_cases',128),('trajectory_frames',30720),('lifecycle_cases',64)]:
        data[key]=count(text,c+key)
        check(data[key]==n, (name, key, data[key]))
    for part,bound in [('continuous','2e-5'),('reconstruction','reconstruction')]:
        status=extract(text,s+part+'_status')
        check(status==('NOT ' if data[part] else '')+'passed at original '+bound+' tolerance', (name,status))
    for component in ['linear_velocity','angular_velocity','position','quaternion']:
        data[component] = extract(text,c+'sdk_'+component)
    return data


def near(raw):
    text = (raw/'PhysXPGSNearSingular.out').read_text()
    data = dict(cases=count(text,'near_singular_cases'),regular=count(text,'near_singular_regular_cases'),
                solves=count(text,'near_singular_sdk_solves'),first_strict=None)
    check(data['solves']>0, 'near singular regular coverage')
    for key,label in [('motion','motion'),('velocity','final_velocity'),('pose','pose')]:
        data[key]=count(text,'near_singular_strict_'+label+'_exceedances')
        data['maximum_'+key]=maximum(text,'near_singular_max_'+label+'_difference')
    clean=all(data[k]==0 for k in ('motion','velocity','pose'))
    check(extract(text,'near_singular_strict_sdk_compatibility')==
          ('' if clean else 'NOT ')+'passed at original 2e-5 tolerance', 'near singular status')
    return data


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('results',type=Path)
    parser.add_argument('build',type=Path)
    parser.add_argument('--summary-only',action='store_true')
    a=parser.parse_args()
    R,W=a.results.resolve(),a.build.resolve()
    data=registry(R)
    data['a14_passed']=options(R,W)
    save(R/'summary.json',data)
    native,stored,regular=oracle(R/'raw',True),oracle(R/'raw',False),near(R/'raw')
    data.update(strict_native=native, strict_stored=stored, strict_near=regular,
                continuous_and_near_passed=not any([native['continuous'],native['reconstruction'],
                                                  stored['continuous'],stored['reconstruction'],
                                                  regular['motion'],regular['velocity'],regular['pose']]),
                strict_passed=False,prepared='not_measured')
    save(R/'summary.json',data)
    if not a.summary_only:
        from traces import diagnose
        diagnose(R,W,data)
    save(R/'diagnostics.json',dict(platform=('Linux x86_64 Checked FP32' if 'PX_CHECKED=1' in (R/'compile_commands.json').read_text() else 'Linux x86_64 Release FP32'),stored=stored,native=native,near=regular,
                                   prepared=data['prepared'],strict_threshold=2e-5,
                                   reconstruction='4e-6 * sum(abs(contributions)) + 1e-32'))
    save(R/'summary.json',data)
    print(json.dumps(data,indent=2))


if __name__=='__main__':
    main()

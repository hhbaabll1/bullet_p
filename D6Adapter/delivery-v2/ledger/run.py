"""Build a read-only, source-pinned evidence ledger or check an existing compact ledger.

No shell commands, network calls, test execution, or writes to the input trees.
Zero exit means the records reconcile. Strict parity has a separate verdict.
"""
from __future__ import annotations
import argparse
import csv
from collections import Counter, defaultdict
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import re
import statistics
import xml.etree.ElementTree as ET
import zipfile


def require(ok, label):
    if not ok:
        raise ValueError(str(label))


def digest(file):
    sha = hashlib.sha256()
    with file.open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''):
            sha.update(b)
    return sha.hexdigest()


def readcsv(file, sep=','):
    with file.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f, delimiter=sep))


def jsonfile(file):
    return json.loads(file.read_text(encoding='utf-8-sig'))


def table(data):
    out = io.StringIO(newline='')
    w = csv.DictWriter(out, fieldnames=list(data[0]), lineterminator='\n')
    w.writeheader()
    w.writerows(data)
    return out.getvalue().encode('utf-8-sig')


def js(data):
    return (json.dumps(data, indent=2, ensure_ascii=False, sort_keys=True, allow_nan=False)+'\n').encode()


def manifest(path):
    hashes = {}
    for line in path.read_text(encoding='utf-8-sig').splitlines():
        m = re.fullmatch(r'([0-9a-f]{64})  (.+)', line)
        require(m, ('bad hash entry', path, line[:24]))
        sha, rel = m.groups()
        rel = rel.removeprefix('./')
        p = PurePosixPath(rel)
        require(not p.is_absolute() and '..' not in p.parts and p.as_posix() == rel
                and ':' not in rel and chr(92) not in rel and rel not in hashes, (path, rel))
        hashes[rel] = sha
    return hashes


def choose(step, files):
    # Keep summaries and falsifiers, not libraries, build trees, or duplicate raw corpora.
    wanted = {f for f in files if f.endswith('.rc') or f.endswith('/results.xml') or
              ('/' not in f and f.endswith(('.csv', '.md', '.sha256')))}
    wanted.update(f for f in files if re.fullmatch(r'[^/]+-v[12]/SOURCE.sha256', f))
    if step == 1:
        wanted.update(f for f in files if f.startswith('plan/') and f.endswith('.csv'))
        wanted.update({'source/audit/additional-checks.tsv', 'source/audit/coverage108.tsv',
                       'source/audit/summary.json', 'confirmed/summary.json', 'perf/equal-cost54.tsv'})
    if step == 2:
        wanted.add('r04/verdict.json')
    if step <= 18:
        wanted.update(f for f in files if f in ('v1-summary.json', 'regression-summary.json', 'before.log', 'after.log'))
    if step == 19:
        wanted.update(f for f in files if f.startswith('features/') and f.endswith(('.csv','.json','.md')))
        wanted.update('''gate.json tree/oracle.log tree/corpus.log numeric/summary.json numeric/comparisons.csv
            numeric/phase-deltas.csv numeric/sync/comparison.csv numeric/sync/summary.json numeric/rows.csv
            evidence/confirmed/summary.json evidence/replay/summary.json boundary/summary.csv
            profile/domain/external.csv history/evidence/domain/external.csv sse-probe/results.csv'''.split())
        for variant in ('sdk', 'checked-sdk'):
            wanted.update(variant+'/'+f for f in ('cases.csv','diagnostics.json','prepared-failures.csv','shared.xml'))
        for p in ('float','double'):
            wanted.update((f'paths/{p}/complex/comparisons.csv', f'paths/{p}/base/summary.json',
                           f'evidence/confirmed/{p}/report.xml'))
    if step == 20:
        wanted.update('''checked/identity-final.log identity.log checked/probe.log audit.log
          host/oracle.log host/corpus.log ipctest/test.log ipctest-san/test.log
          numeric/summary.json numeric/comparisons.csv numeric/phase-deltas.csv
          checked/allocation/summary.json checked/allocation/comparisons.csv
          clean/routes/summary.json clean/routes/points.csv clean/routes/comparisons.csv
          clean/events/summary.json clean/events/points.csv clean/measure/paired.csv clean/same/paired.csv
          clean/pressure/summary.json clean/pressure/trials.csv clean/pressure/pairs.csv
          confirm/paired.csv public2/identity.log public2/compare/paired.csv public2/numeric/summary.json
          fixed/summary.json fixed/trials.csv fixed/paired.csv fixed/oracle.csv
          cost/summary.json cost/best.csv cost/grid.csv cost/fixed.csv cost/validated.csv cost/pairs.csv
          protected/paired.csv protected/launches.csv frozen/check.log frozen/first-step-check.log
          frozen/run1.log frozen/run2.log frozen/run1.csv frozen/run2.csv frozen/sealed.csv
          performance.log assessment.log allocation.log clean/allocation.log'''.split())
        wanted.update(f for f in files if f.startswith('checked/assessment/') and f.endswith(('.csv','.json')))
        wanted.update(f for f in files if f in ('host/install.sha256','batch/install.sha256','public2/install.sha256'))
    require(not wanted.difference(files), ('missing record', step, sorted(wanted.difference(files))))
    return sorted(wanted)


def extract(parent, out, pins):
    for i, pin in enumerate(pins, 1):
        tag = pin['directory']
        d = parent/tag
        key = 'step%02d' % i
        require(d.is_dir() and not d.is_symlink(), tag)
        m = d/'SHA256SUMS'
        require(digest(m) == pin['manifest_sha256'], m)
        files = manifest(m)
        archive = d.with_suffix('.zip')
        if archive.exists():
            require(digest(archive) == pin['archive_sha256'], archive)
            with zipfile.ZipFile(archive) as z:
                members = z.namelist()
                require(len(members) == len(files)+1 and set(members) == set(files)|{'SHA256SUMS'}
                        and z.read('SHA256SUMS') == m.read_bytes(), archive)
        require({f.relative_to(d).as_posix() for f in d.rglob('*') if f.is_file()} == set(files)|{'SHA256SUMS'},
                ('directory entry set changed', d))
        for rel, sha in files.items():
            f = d/rel
            require(f.is_file() and not f.is_symlink() and digest(f) == sha, f)
        for name in files:
            if re.fullmatch(r'[^/]+-v[12]/SOURCE.sha256', name):
                folder = name.split('/')[0]
                for item, sha in manifest(d/name).items():
                    require(files.get(folder+'/'+item) == sha, (tag, folder, item))
        for name in choose(i, files)+['SHA256SUMS']:
            target = out/key/name
            target.parent.mkdir(exist_ok=True, parents=True)
            with target.open('xb') as w:
                w.write((d/name).read_bytes())
        yield dict(step=key, directory=tag, manifest_sha256=pin['manifest_sha256'],
                   archive_sha256=pin['archive_sha256'], archive_verified=int(archive.exists()),
                   files_verified=len(files))


def read_tests(p):
    root = ET.parse(p).getroot()
    cases = root.findall('testcase')
    bad = [c.get('name') for c in cases if c.find('failure') is not None or c.find('error') is not None]
    skipped = [c.get('name') for c in cases if c.find('skipped') is not None]
    require(len(cases) == int(root.get('tests')) and len(bad) == int(root.get('failures'))
            and len(skipped) == int(root.get('skipped',0)), ('inconsistent JUnit', p))
    return len(cases), bad, skipped


def assemble(out, steps):
    files, suites, issues, codes = [], [], [], []
    idx = {}
    def issue(kind, case, status, source, info):
        issues.append(dict(category=kind, case=case, verdict=status, evidence=source, detail=info))
    for i, rec in enumerate(steps,1):
        key = rec['step']
        d = out/key
        m = d/'SHA256SUMS'
        require(digest(m) == rec['manifest_sha256'], m)
        idx[i] = manifest(m)
        require(len(idx[i]) == int(rec['files_verified']), key)
        keep = choose(i, idx[i])
        report = 'REPORT.md' if 'REPORT.md' in keep else 'README.md'
        rec.update(title=(d/report).read_text(encoding='utf-8-sig').splitlines()[0].lstrip('# '),
                   report=f'{key}/{report}', kept=len(keep), baseline_exit='', runs='', nonzero='')
        exits = {}
        results = []
        for name in keep:
            f = d/name
            require(digest(f) == idx[i][name], f)
            rel = key+'/'+name
            files.append(dict(step=key, path=rel, source=rec['directory']+'/'+name,
                              bytes=f.stat().st_size, sha256=idx[i][name]))
            if name.endswith('.rc'):
                n = int(f.read_text().strip())
                exits[name] = n
                codes.append(dict(step=key, path=rel, code=n))
                if n:
                    state = 'nonzero'
                    if i==20 and name in ('performance.rc','assessment.rc','clean/allocation.rc'):
                        state = 'superseded_probe'
                    if i==20 and name in ('alloc.rc','fixed.rc','num.rc','clean/pressure.rc','public2/numeric.rc','transfer/numeric.rc'):
                        state = 'strict_difference'
                    issue('exit', name, state, rel, str(n))
            if name.endswith('.xml'):
                count, bad, skipped = read_tests(f)
                ok = count-len(bad)-len(skipped)
                suites.append(dict(step=key,source=rel,tests=count,passed=ok,failed=len(bad),
                                   skipped=len(skipped),failed_names='|'.join(bad)))
                results.append(f'{name} {ok}/{count}')
                for case in bad:
                    issue('JUnit',case,'failure',rel,'suite '+name)
        rec['baseline_exit'] = ','.join(f'{n}={exits[n]}' for n in ('before.rc','after.rc') if n in exits)
        rec['runs'] = ' | '.join(results)
        rec['nonzero'] = ' | '.join(f'{k}={v}' for k,v in exits.items() if v)
    x,y = out/'step19',out/'step20'
    gate = jsonfile(x/'gate.json')
    require(not gate['passed'] and int((x/'gate.rc').read_text()) == 3, 'strict gate')
    for source in readcsv(x/'features/inputs.csv'):
        require(idx[19][source['path']] == source['sha256'], source['path'])
    require(idx[19]['tree/rows/original.tsv'] == idx[19]['tree/rows/external.tsv'], 'raw row comparison')
    matrix = readcsv(x/'features/acceptance.csv')
    require(len(matrix) == len({(r['编号'],r['目标路由']) for r in matrix}) == 540, 'unique routes')
    statuses = Counter(r['本轮状态'] for r in matrix)
    require(len({r['编号'] for r in matrix}) == 108 and statuses['有差异']==15, 'matrix scope')
    for r in matrix:
        if r['本轮状态']=='有差异':
            issue('capability',r['编号']+' '+r['目标路由'],'difference','step19/features/acceptance.csv',r['偏差与理由'])
    for name in ('integration','additional'):
        content = readcsv(x/f'features/{name}.csv')
        require(len(content)==16, name)
        for r in content:
            if r['本轮结果']!='受测通过':
                issue(name,r['编号'],r['本轮结果'],f'step19/features/{name}.csv',r['边界与差异'])
    inventory = readcsv(x/'registry191.csv')
    names = {r['name']:r for r in inventory}
    require(len(inventory)==len(names)==191,'registry')
    selected = Counter(k for row in inventory for k,v in row.items() if v and k in
                       ('standalone','release','shared_release','checked','shared_checked','Windows','notes'))
    require(selected == dict(standalone=42, release=145, checked=145, shared_release=34, shared_checked=34,
                             Windows=103, notes=4), selected)
    for r in inventory:
        for k in ('Windows','notes'):
            if r[k]:
                issue('registry',r['name'],'not_run','step19/registry191.csv',r[k])
    for v,col in (('sdk','release'),('checked-sdk','checked')):
        cases = readcsv(x/v/'cases.csv')
        require(len(cases)==145 and all(names[r['case']][col]==r['passed'] for r in cases), v)
        require(sorted(r['case'] for r in cases if r['passed']=='0')==sorted(gate[v]['failed']), v)
        for r in cases:
            if r['passed']=='0':
                issue(v,r['case'],'upstream_failure',f'step19/{v}/cases.csv',r['failures']+' assertions '+r['first_error'])
        diag=jsonfile(x/v/'diagnostics.json')
        detail=[('native','continuous'),('native','reconstruction'),('stored','continuous'),('stored','reconstruction'),
                ('near','motion'),('near','velocity'),('near','pose'),('prepared','field_failures')]
        require([diag[a][b] for a,b in detail] == gate[v]['strict'],v+' strict')
        for a,b in detail:
            if diag[a][b]:
                issue(v,a+'/'+b,'strict_difference',f'step19/{v}/diagnostics.json',str(diag[a][b]))
    for precision in ('float','double'):
        src = f'paths/{precision}/complex/comparisons.csv'
        comparisons = readcsv(x/src)
        misses = [[r['scene'],r['pair']] for r in comparisons if r['passed']=='False']
        require(len(comparisons)==36 and sorted(misses)==sorted(gate['host'][precision]['complex']),src)
        for a,b in misses:
            issue('stock_host',precision+'/'+a+'/'+b,'existing_difference','step19/'+src,'without external D6')
    phase = readcsv(x/'numeric/phase-deltas.csv')
    failures = Counter()
    for r in phase:
        outside = float(r['absolute_error'])>float(r['tolerance'])
        require(outside==(r['inside']=='0'), 'RHS flags')
        if outside:
            z = '/'.join(r[k] for k in ('precision','case','field'))
            failures[z]+=1
            issue('RHS',z,'strict_difference','step19/numeric/phase-deltas.csv',
                  'frame {frame}, row {row}, abs {absolute_error}, limit {tolerance}'.format(**r))
    require(len(phase)==5376 and failures==gate['phase_outside'] and sum(failures.values())==53, 'RHS mismatch')
    sync = readcsv(x/'numeric/sync/comparison.csv')
    require(len(sync)==1152 and all(r['sync_pass']=='1' for r in sync), 'synchronized control')
    samples=readcsv(x/'numeric/comparisons.csv')
    require(len(samples)==420,'trajectory')
    for r in samples:
        if r['inside']=='0':
            case='/'.join(r[k] for k in ('precision','case','engine','reference'))
            issue('trajectory',case,r['role'],'step19/numeric/comparisons.csv','first '+r['first_outside'])
    numeric='summary.json rows.csv comparisons.csv phase-deltas.csv double.rows double.csv double.phase.csv double.legacy.csv float.rows float.csv float.phase.csv float.legacy.csv source.csv source.phase.csv sdk.rows sdk.csv'
    for f in numeric.split():
        require(idx[19]['numeric/'+f]==idx[20]['numeric/'+f]==idx[20]['public2/numeric/'+f],f)
    return files,suites,issues,codes,dict(sha256_inputs=len(readcsv(x/'features/inputs.csv')),capability_status=statuses,
                                       names=selected,phase_differences=failures,identical_numeric_files=len(numeric.split()))


def performance(y, issues):
    def issue(kind, case, state, path, detail):
        issues.append(dict(category=kind, case=case, verdict=state, evidence='step20/'+path, detail=detail))
    result=jsonfile(y/'checked/assessment/assessment.json')
    fixed=jsonfile(y/'fixed/summary.json')
    require(not fixed['problems'] and not fixed['plain_observe_drift'],'workload mismatch')
    groups=defaultdict(dict)
    excluded=defaultdict(set)
    for row in readcsv(y/'fixed/trials.csv'):
        run,case,engine=int(row['trial']),int(row['case']),row['engine']
        groups[run,case][engine]=row
        if row['admissible']=='0':
            excluded[engine].add(case)
            if run==1:
                issue('matrix',engine+'/'+str(case),'excluded','fixed/trials.csv',
                      '{topology} {joints} scaled={scaled} {mode} {preprocessing} dx={dx} first={first_off}'.format(**row))
    require(len(groups)==200 and all(len(g)==7 for g in groups.values()),'expected 1,400 matrix records')
    for key,g in groups.items():
        for a,b in [('direct','ipc'),('ipc','batch'),('base_double','new_double'),('base_float','new_float')]:
            require(all(g[a][k]==g[b][k] for k in ('trace_sha','frame_seed_sha','checksum')), (key,a,b))
    for name,registration in fixed['by_engine'].items():
        require(sorted(excluded[name])==registration['outside']==result['fixed']['outside'][name],name)
    expected = set(range(20,24)) | set(range(28,48)) | set(range(80,96))
    require(excluded['base_double']==excluded['new_double']==expected and
            not any(s for n,s in excluded.items() if not n.endswith('_double')),'fixed precision scope')
    require(result['fixed']['frames']==280000 and result['fixed']['matched_groups']==40000, 'full audit recorded')
    trials=[(g['ipc'],g['batch']) for (trial,case),g in groups.items() if trial<=2]
    require(len(trials)==192, 'IPC comparison count')
    gains={k:statistics.median(float(a[k])/float(b[k]) for a,b in trials)
           for k in ('median_sample_us','p95_frame_us')}
    require(gains['median_sample_us']==fixed['paired']['batch']['matrix']['median_ratio'] and
            gains['p95_frame_us']==fixed['paired']['batch']['matrix']['median_p95_ratio'], 'IPC pair mismatch')
    for n,engine in result['pressure_outside']:
        issue('pressure',str(n)+'/'+engine,'excluded','clean/pressure/trials.csv','outside original FP32 tolerance')
    require(result['pressure_outside']==jsonfile(y/'clean/pressure/summary.json')['source_outside'],'pressure')
    require(result['allocations']==jsonfile(y/'checked/allocation/summary.json') and
            not result['allocations']['physical_mismatches'] and result['allocations']['crosscheck_routes'], 'allocation')
    routes=jsonfile(y/'clean/routes/summary.json')
    require(not routes['mismatches'] and routes['decisions']==result['observed'] and routes['frames']==230400,'routes')
    alerts=Counter()
    for r in readcsv(y/'checked/assessment/routes.csv'):
        alert=float(r['ci_low'])>float(r['line'])
        require(alert==bool(int(r['alert'])),r)
        if alert:
            alerts[r['group']+'/'+r['metric']]+=1
            issue('performance','/'.join(r[k] for k in ('group','precision','route','metric')),
                  'review_line','checked/assessment/routes.csv','new/old {new_over_old} lower {ci_low} line {line}'.format(**r))
    require(alerts==result['route_alerts'],'route flags')
    costs=jsonfile(y/'cost/summary.json')
    require(not costs['errors'] and costs['grid']==len(readcsv(y/'cost/grid.csv'))==300 and
            costs['qualified']==sum(int(r['qualified']) for r in readcsv(y/'cost/best.csv'))==100 and
            costs['validation_groups']==sum(r['valid_pairs']=='10' for r in readcsv(y/'cost/validated.csv'))==44,'equal cost')
    paired=readcsv(y/'cost/fixed.csv')
    require(len(paired)==150 and all(z['same_physics']=='1' and z['hash_a']==z['hash_b'] for z in paired),'cost control')
    protected={r['target']:r for r in readcsv(y/'protected/paired.csv')}
    require(int(protected['strict']['si_wins'])==10 and float(protected['strict']['high'])<1 and
            int(protected['loose']['si_wins'])==0 and float(protected['loose']['low'])>1,'SI tradeoff')
    issue('performance','SI/loose','slower','protected/paired.csv','10/10 direct plain faster with loose tolerance')
    for r in readcsv(y/'clean/measure/paired.csv'):
        if r['metric']=='ns_per_pose' and float(r['low'])>1.03:
            issue('performance',r['precision']+'/'+r['mode'],'world_client_only','clean/measure/paired.csv',
                  'world build '+r['ratio']+'; public2 separately measured in confirm/paired.csv')
    require(len(readcsv(y/'confirm/paired.csv'))==18,'public2 confirmation')
    return dict(overlap_free_matrix_pairs=len(trials), ipc_speedup=gains, checked_assessment=result,
                protected=protected, primary_source='step20/checked/assessment/assessment.json')


def verify_or_create(inputs, out, verify):
    pinned=readcsv(Path(__file__).with_name('pins.tsv'),'\t')
    require(len(pinned)==20,'pins')
    if verify:
        steps=readcsv(out/'steps.csv')
        require(len(steps)==20,'steps')
        for p, r in zip(pinned,steps):
            require(all(p[k]==r[k] for k in p),r['step'])
    else:
        out.mkdir(parents=True,exist_ok=False)
        steps=list(extract(inputs,out,pinned))
    require([z['step'] for z in steps] == ['step%02d'%i for i in range(1,21)],'step order')
    files, tests, issues, codes, historical = assemble(out,steps)
    report=dict(archive_records=20, manifest_files=sum(int(z['files_verified']) for z in steps),
                copied_files=len(files), verified_archive_count=sum(int(z['archive_verified']) for z in steps),
                historical=historical, performance=performance(out/'step20',issues),
                evidence_reconciled=True, strict_passed=False,
                note='Recorded checks only. The historical numerical, platform and performance differences remain open.')
    generated={'steps.csv':table(steps),'catalog.csv':table(files),'junit.csv':table(tests),
               'failures.csv':table(issues),'exits.csv':table(codes),'summary.json':js(report)}
    for rel, payload in generated.items():
        if verify:
            require((out/rel).read_bytes()==payload, rel+' recomputation')
        else:
            with (out/rel).open('xb') as f:
                f.write(payload)
    entries=set(generated)|{r['path'] for r in files}|{z['step']+'/SHA256SUMS' for z in steps}
    actual={p.relative_to(out).as_posix() for p in out.rglob('*') if p.is_file()}
    require(actual==entries|({'SHA256SUMS'} if verify else set()), 'unexpected output files')
    seal=''.join(digest(out/n)+'  '+n+'\n' for n in sorted(entries)).encode()
    if verify:
        require((out/'SHA256SUMS').read_bytes()==seal, 'ledger checksum')
    else:
        (out/'SHA256SUMS').write_bytes(seal)
    print('ledger OK',len(steps),'steps',report['manifest_files'],'source entries',
          len(files),'selected records',len(issues),'observations; strict_passed=false')


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path',type=Path,help='outputs parent or --verify evidence folder')
    parser.add_argument('destination',nargs='?',type=Path)
    parser.add_argument('--verify',action='store_true')
    args=parser.parse_args()
    if args.verify==(args.destination is not None):
        parser.error('use OUTPUTS NEW_DIRECTORY or --verify EVIDENCE')
    verify_or_create(args.path,args.path if args.verify else args.destination,args.verify)

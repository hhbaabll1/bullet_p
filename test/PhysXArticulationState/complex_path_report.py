#!/usr/bin/env python3
"""Replay the extended matrix. Exit 3 only for complete, reproducible numerical misses."""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import tempfile

from three_path_report import read_trace, require, run, sha, table

ROUTES = ('mixed', 'full', 'sdk')
PAIRS = (('mixed', 'full'), ('full', 'sdk'), ('mixed', 'sdk'))
# Same limits as compareTrace. Hit tolerances are inclusive, other limits exclusive.
FULL = dict(pos=1e-4, rot=1e-4, speed=.002, spin=.002, normal=.005, joint=.005,
            total=.001, hit=0, accel=.25, residual=.002)
MIXED = dict(pos=.01, rot=.02, vrms=.1, spin=.25, total=.05, hit=3)


def numbers(rows):
    return [{k: float(v) for k, v in row.items() if v and k not in ('scene', 'route')}
            for row in rows]


def first(rows):
    return next(i for i, r in enumerate(rows) if r['wall_n'] > 1.e-6)


def total(rows, name):
    return math.fsum(r[name] for r in rows)


def compare(case, pair, left, right, reported):
    """Recalculate all gates from CSV at full precision, including both impulse streams."""
    probes = [k for k in ('ccd0', 'ccd1') if k+'_x' in left[0]]
    dofs = [k for k in left[0] if k.startswith('q') and k[1:].isdigit()]
    values, at, squares = {}, {}, []
    first_miss = {}
    limits = FULL if pair == 'full_sdk' else MIXED
    link_pos = link_speed = cache_dx = cache_dv = settled_q = settled_qd = 0.
    for i, (a, b) in enumerate(zip(left, right)):
        def distance(key, axes='xyz', sign=1):
            return math.sqrt(sum((a[key+'_'+c]-sign*b[key+'_'+c])**2 for c in axes))

        def diff(key):
            return abs(a[key]-b[key])

        def peak(field, value):
            if field not in values or value > values[field]:
                values[field], at[field] = value, i
            if value >= limits.get(field, math.inf):
                first_miss.setdefault(field, i)

        pos = max(distance(k) for k in ('root', 'tip', 'a', 'b'))
        speed = max(distance(k) for k in ('root_v', 'tip_v', 'va', 'vb'))
        impulse = max(diff('wall_n'), diff('link_n'))
        for k in dofs:
            pos = max(pos, diff(k))
            speed = max(speed, diff('qd'+k[1:]))
        for j, k in enumerate(probes):
            require(a[k+'_hits'] == b[k+'_hits'], case+' CCD count')
            link_pos = max(link_pos, diff(k+'_x'))
            link_speed = max(link_speed, diff(k+'_v'))
            pos = max(pos, diff(k+'_x'))
            speed = max(speed, diff(k+'_v'))
            impulse = max(impulse, diff(k+'_impulse'))
            if len(probes) == 2:
                dx, dv = diff('q'+str(j+1)), diff('qd'+str(j+1))
                if b[k+'_hits']:
                    cache_dx, cache_dv = max(cache_dx, dx), max(cache_dv, dv)
                else:
                    settled_q, settled_qd = max(settled_q, dx), max(settled_qd, dv)
        peak('pos', pos)
        peak('speed', speed)
        squares.append(speed**2)
        peak('rot', max(min(distance(k, 'xyzw', sign) for sign in (1, -1)) for k in ('ra', 'rb')))
        peak('spin', max(distance('wa'), distance('wb')))
        peak('normal', impulse)
        peak('joint', max(diff(k) for k in ('bridge', 'family', 'coupling', 'closure')))
        peak('accel', diff('tip_accel'))
        peak('residual', max(diff('tree_rms'), diff('peer_rms')))
    values.update(hit=abs(first(left)-first(right)), vrms=math.sqrt(math.fsum(squares)/len(left)),
                  total=max(abs(total(left,k)-total(right,k))/(1+total(right,k))
                            for k in ('wall_n','link_n')))
    for field, value in values.items():
        require(math.isclose(value, reported[field], rel_tol=1e-5, abs_tol=1e-9),
                f'{case} {pair} {field} {value} != {reported[field]}')
    misses = [k for k, v in limits.items() if (values[k] > v if k == 'hit' else values[k] >= v)]
    return dict(scene=case, pair=pair, passed=not misses, misses=','.join(misses),
                first_miss=json.dumps(first_miss), peaks=json.dumps(at), **values,
                ccd_pos=link_pos, ccd_speed=link_speed, hit_q=cache_dx, hit_qd=cache_dv,
                other_q=settled_q, other_qd=settled_qd)


def witness(case, name, data):
    def count(k):
        return sum(r.get(k, 0)>0 for r in data)
    hits = [i for i,r in enumerate(data) if r['wall_n']>1e-6]
    require(hits and total(data,'wall_n')>0, case+' wall')
    if name!='sdk':
        require(not count('fallback'), case+' fallback')
        require((count('bullet_joint')+count('bullet_contact')>0)==(name=='mixed'), case+' ownership')
    loaded = [r for r in data if r['wall_n']>1e-6 and r['bridge']>1e-6 and r['link_n']>1e-6]
    if case=='cx_handoff' and name=='mixed':
        for phase in range(10):
            key = 'bullet_contact' if phase%2 else 'bullet_joint'
            require(any(int(r['frame'])//64==phase and r[key] for r in loaded), case+' inactive phase')
    hit_frames = []
    for index in range(2):
        key = 'ccd'+str(index)
        if key+'_hits' in data:
            hit_frames.append([i for i,r in enumerate(data) if r[key+'_hits']])
    if case=='cx_ccd_repeat':
        require(all(r['ccd0_hits']==3 and abs(r['ccd0_impulse']-4224)<.005 for r in data), case)
    if len(hit_frames)==2:
        require(hit_frames==[[1],[1]], case+' missing simultaneous link response')
    if case=='cx_limit_hit':
        r=data[0]
        # 2.125 is link mass plus armature. Bound the motor by its maximum effort.
        lower=2.125*(r['qd0']+1)+r['va_x']+2*(r['vb_x']-.25)+r['wall_n']-(60+r['load'])*r['dt']
        require(lower>.1 and r['wall_n']>.1, case+' simultaneous response')
    return dict(scene=case,route=name,frames=len(data),first_hit=hits[0],wall_frames=len(hits),
                bullet_j_frames=count('bullet_joint') if name!='sdk' else '',
                bullet_c_frames=count('bullet_contact') if name!='sdk' else '',
                fallback=count('fallback') if name!='sdk' else '',
                loaded_chain=len(loaded),wall_impulse=total(data,'wall_n'),link_impulse=total(data,'link_n'),
                closure=total(data,'closure'),loop_gap=max(r['loop_gap'] for r in data),
                last128_gap=max(r['loop_gap'] for r in data[-128:]),
                reused_loaded=sum(r.get('reused',0)>0 and r['wall_n']>1e-6 for r in data) if name!='sdk' else '',
                ccd_hits=sum(int(r.get(k,0)) for r in data for k in ('ccd0_hits','ccd1_hits')),
                precontact_wx=data[min(9,hits[0])]['wb_x'],first_wall_impulse=data[0]['wall_n'])


def invoke(binary, name, trace, log):
    with log.open('x') as out:
        cmd = [str(binary),'three_'+name,str(trace)]
        code = subprocess.run(cmd, stdout=out, stderr=subprocess.STDOUT).returncode
    require(code in (0,1), f'{name} process exit {code}')
    text = log.read_text()
    require(not any(e in text for e in ('runtime error:', 'AddressSanitizer:', 'PhysX error', 'invalid parameter')),
            name+' unexpected diagnostic')
    return code


def analyze(bindir, destination):
    destination.mkdir(parents=True,exist_ok=False)
    cases = (bindir/'complex_path_cases.txt').read_text().splitlines()
    require(cases and len(cases)==len(set(cases)) and all(n.startswith('cx_') and
            n.replace('_','').isalnum() for n in cases),'case list')
    native, project = bindir/'Test_PhysXArticulationStateNative', bindir/'Test_PhysXThreePath'
    routes, comparisons, failures = [], [], []
    manifest, checkpoints = {}, {}
    for case in cases:
        file, log = destination/(case+'.csv'), destination/(case+'.log')
        # Fail on a route, restore or physical invariant error independently of numerical drift.
        run([native,'route_'+case],destination/(case+'.route.log'))
        code = invoke(native,case,file,log)
        rows = read_trace(file,ROUTES,case)
        manifest[case]=sha(file)
        with tempfile.TemporaryDirectory(dir=destination) as tmp:
            tmp=Path(tmp)
            other, plain=tmp/'repeat.csv', tmp/'plain.csv'
            require(invoke(native,case,other,tmp/'repeat.log')==code and sha(other)==sha(file),case+' replay')
            run([project,case,plain],tmp/'plain.log')
            local=read_trace(plain,ROUTES[:2],case)
            require(all(rows[r]==local[r] for r in local),case+' standalone')
            if case in ('cx_restore','cx_patch'):
                def suffix(p):
                    with Path(str(p)+'.resume').open() as stream:
                        return list(csv.DictReader(stream))
                replay=suffix(file)
                restored=ROUTES if case=='cx_restore' else ROUTES[:2]
                expected=[v for r in restored for v in rows[r][len(rows[r])//2:]]
                require(replay==expected and suffix(other)==expected,case+' restored suffix mismatch')
                require(suffix(plain)==[v for v in expected if v['route']!='sdk'],case+' local suffix')
                checkpoints[case]=dict(samples=len(expected),sha256=sha(Path(str(file)+'.resume')))
        inputs=('frame','time','load','torque','dt','position_iters','velocity_iters')
        def signature(path):
            return [tuple(r[k] for k in inputs) for r in rows[path]]
        require(signature('mixed')==signature('full')==signature('sdk'),case+' inputs')
        data={r:numbers(rows[r]) for r in ROUTES}
        for key in ROUTES:
            routes.append(witness(case,key,data[key]))
        scores={}
        for line in log.read_text().splitlines():
            if line.startswith('compare '):
                _, name, key, *items = line.split()
                require(name==case and key not in scores,case+' score')
                scores[key]={field:float(v) for field,v in (i.split('=') for i in items)}
        missed=[]
        for left,right in PAIRS:
            key=left+'_'+right
            score=compare(case,key,data[left],data[right],scores[key])
            comparisons.append(score)
            if not score['passed']:
                missed.append(dict(pair=key,metrics=score['misses']))
        require(code==int(bool(missed)),case+' return code disagrees with raw CSV')
        if missed:
            failures.append(dict(scene=case,misses=missed))
        print(case,code,missed,flush=True)
    table(destination/'routes.csv',routes)
    table(destination/'comparisons.csv',comparisons)
    result=dict(scenes=len(cases),frames_per_route=sum(r['frames'] for r in routes if r['route']=='sdk'),
                repeat=len(manifest),standalone=len(manifest),restart=checkpoints,trace_sha256=manifest,
                gates=dict(strict=FULL,mixed=MIXED),strict_misses=failures,
                passed={k:sum(t['passed'] for t in comparisons if t['pair']==k) for k in scores})
    (destination/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(result['passed'],flush=True)
    return 3 if failures else 0


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    raise SystemExit(analyze(args.build.resolve()/'test'/'PhysXArticulationState',args.output.resolve()))

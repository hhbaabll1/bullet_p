"""Verify Sheet1 row references, route traces and test identities against the saved evidence."""
import csv, hashlib, json, re
from pathlib import Path
import xml.etree.ElementTree as ET
D = Path(__file__).resolve().parent
sheet = json.loads((D / 'workbook-rows.json').read_text(encoding='utf8'))
assert sheet['hash'] == 'f80da85aa82f344ddb27e3836f492bb03ffa83ef11a5809f715ffe24d12d9400'
assert len(sheet['rows']) == 41 and all(len(v) == 3 for v in sheet['rows'])
three = {int(k):v.split() for k,v in {"2":"spherical","3":"fixed","4":"revolute","5":"prismatic","7":"d6","8":"distance","9":"gear","10":"rack","16":"tree_fixed","17":"floating","18":"gear","19":"tree_ball","21":"limit","23":"acceleration","25":"friction","31":"fixed_tendon","32":"spatial_tendon","33":"mimic","38":"impact soft_force soft_accel pair pair_last switch","39":"patch","40":"twist"}.items()}
extra = {k:v.split() for k,v in [[16,"PhysXArticulationState_topology PhysXArticulationTgs_floating_base"],[17,"PhysXArticulationHybrid_internal_rows PhysXArticulationTgs_response"],[18,"PhysXArticulationRotation_revolute_wrap PhysXArticulationRotation_hybrid_rows"],[19,"PhysXArticulationRotation_spherical_position PhysXArticulationRotation_hybrid_contact"],[21,"PhysXArticulationInternal_limits PhysXArticulationHybrid_internal_rows"],[22,"PhysXArticulationAcceptance_angular_limits"],[23,"PhysXArticulationAcceptance_scalar_drives PhysXArticulationHybrid_internal_rows"],[24,"PhysXArticulationAcceptance_spherical_drive"],[25,"PhysXArticulationAcceptance_friction"],[26,"PhysXArticulationAcceptance_velocity_cap PhysXArticulationAcceptance_native_defaults_archive"],[31,"PhysXArticulationCouplings_fixed_tendon PhysXArticulationHybrid_coupled_rows"],[32,"PhysXArticulationCouplings_spatial_tendon PhysXArticulationHybrid_coupled_rows"],[33,"PhysXArticulationAcceptance_soft_mimic PhysXArticulationHybrid_coupled_rows"],[36,"PhysXArticulationAcceptance_tendon_bounds"],[38,"PhysXHardContactTgs_compliant_modes PhysXContactAcceptance_articulation_full PhysXContactAcceptance_articulation_mixed"],[39,"PhysXPatchContactTgs_cache_lifecycle PhysXPatchContactTgs_coulomb PhysXContactHybrid_patch_articulation"],[40,"PhysXPatchContactTgs_torsional_response PhysXPatchContactTgs_torsional_cache"]]}
native = set(three) | set(extra)
assert len(native) == 25
reuse = {6:7, 11:7, 12:7, 13:7, 14:18, 15:7, 20:17, 27:2, 28:3, 29:5, 30:9, 34:33, 35:31}
unsupported = {34,35,37,41}
tests = {}
for sub in ('double', 'float', 'sanitize', 'disabled'):
    cases = [case for path in (D / sub).rglob('*.xml') for case in ET.parse(path).iter('testcase')]
    assert cases and all(all(c.find(tag) is None for tag in ('failure','error','skipped')) for c in cases)
    tests[sub] = {case.get('name') for case in cases}
    assert len(tests[sub]) == len(cases)
    if sub != 'disabled':
        subset = sorted(name for name in tests[sub] if re.match(r'^PhysX(Lifecycle(Native)?_(tree_)?frames_|(Ccd|ShapePairs)(Native)?_.*dom_|(Geometry|Legacy)(Native)?_.*mesh_(touch_)?(top|bottom|table|single)(_(mixed|full))?$|Ccd_face_material$)', name))
        if sub == 'double':
            canonical = subset
            (D/'new-tests.txt').write_text('\n'.join(canonical)+'\n')
        assert subset == canonical
for sub in ('double','float'):
    folder = D / sub / 'traces'
    manifest = json.loads((folder/'summary.json').read_text())['trace_sha256']
    prev = json.loads((D / sub / 'previous-traces.json').read_text())
    assert prev == manifest and len(manifest) == 33
    for scene, digest in manifest.items():
        path = folder / (scene+'.csv')
        assert hashlib.sha256(path.read_bytes()).hexdigest() == digest
        with path.open(newline='') as stream:
            data = list(csv.DictReader(stream))
        group = {k: [row for row in data if row['route'] == k] for k in ('mixed','full','sdk')}
        assert all(len(rs)==(128 if scene=='switch' else 96) for rs in group.values())
        assert all(all(int(row[k]) == 0 for k in ('bullet_joint','bullet_contact','fallback')) for row in group['full'])
        assert any(int(row['bullet_joint']) + int(row['bullet_contact']) > 0 for row in group['mixed'])
        assert all(int(row['fallback']) == 0 for row in group['mixed'])
        assert all('PhysXThreePath'+suffix+'_'+scene in tests[sub] for suffix in ('','Native'))
with (D/'row-evidence.tsv').open('w',encoding='utf-8-sig',newline='') as output:
    w = csv.writer(output, delimiter='\t')
    w.writerow(['Sheet1行','板块','题名','分类','关联源行','同场景对照或相关用例','双精度JUnit证据（非逐配置承诺）'])
    for i in range(2,42):
        parent = reuse.get(i,i)
        status = ('已接入原生' if i in native else '源版无该通用原生项' if i in unsupported else
                  '树关节替代' if i == 14 else '复用或组合' if i >= 20 else 'D6 配置')
        group, title, _ = sheet['rows'][i-1]
        scenes = three.get(parent,[])
        related = list(extra.get(parent,[]))
        if parent < 11:
            for pair in ('world','rigid','same','cross'):
                for mode in ('full','mixed'):
                    related.append('PhysXUnified_'+scenes[0]+'_'+pair+'_'+mode)
        for name in scenes:
            related.extend(['PhysXThreePath_'+name,'PhysXThreePathNative_'+name])
        assert i not in native or related
        assert all(test in tests['double'] for test in related), (i, set(related) - tests['double'])
        w.writerow([i,group,title,status,parent if i in reuse else '', ' '.join(scenes), ' '.join(related)])
print('Sheet1 rows=40 native=25, 64 link combinations. Same 33 traces per precision. New checks per enabled build:',len(canonical))


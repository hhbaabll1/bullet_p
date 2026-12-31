#!/usr/bin/env python3
"""Re-audit the three frozen D6 matrices. Usage: python3 -B matrix13.py RESULTS"""
import csv
import hashlib
import io
import json
import math
import statistics
import sys
import xml.etree.ElementTree as ET
from collections import Counter, defaultdict
from pathlib import Path

root = Path(sys.argv[1])
digests = {}


def check(ok, label):
    if not ok:
        raise ValueError('matrix13: ' + str(label))


def read(path):
    data = (root / path).read_bytes()
    digests[path] = hashlib.sha256(data).hexdigest()
    return data.decode('utf-8-sig')


def rows(path, count):
    data = list(csv.DictReader(io.StringIO(read(path))))
    check(len(data) == count and all(None not in x and None not in x.values() for x in data),
          (path, len(data), count))
    return data


def index(data, columns):
    result = {}
    for row in data:
        key = tuple(row[k] for k in columns.split())
        check(key not in result, ('duplicate', key))
        result[key] = row
    return result


def positive(v):
    return float(v) > 0 and math.isfinite(float(v))


def report_xml(path, minimum):
    xml = ET.fromstring(read(path))
    cases = list(xml.iter('testcase'))
    check(int(xml.get('tests')) == len(cases) >= minimum and
          all(int(xml.get(k, '0')) == 0 for k in ('errors', 'failures', 'disabled', 'skipped')) and
          all(x.get('status', 'run') == 'run' and x.find('failure') is None and
              x.find('error') is None and x.find('skipped') is None for x in cases), path)
    return {x.get('name') for x in cases}


route = {'原版外部入口': 'original', '一': '1', '二': '2', '三 A': '3A', '三 B': '3B'}
tables = {'acceptance': 540, 'integration': 16, 'additional': 16}
main, extra, add = [rows('frozen/' + k + '.csv', n) for k, n in tables.items()]
frozen = json.loads(read('frozen/summary.json'))
gates = rows('frozen/current.csv', 16)
check(len(index(gates, '键')) == 16, 'frozen gates')
check({x['键'] for x in gates if x['本次判据'] == '未通过'} == {'numeric', 'history'}, 'original gaps')
index(main, '编号 目标路由')
check(len({x['编号'] for x in main}) == 108 and {x['目标路由'] for x in main} == route.keys(), 'coverage')
for data, prefix in ((extra, 'X'), (add, 'A')):
    check({x['编号'] for x in data} == {prefix + '%02d' % i for i in range(1, 17)}, prefix)
    check(Counter(x['本轮结果'] for x in data) == frozen[prefix], prefix)
check(Counter(x['本轮状态'] for x in main) == frozen['verdicts'] ==
      {'受测通过': 315, '部分': 141, '有差异': 16, '不适用': 68}, 'frozen verdicts')

# Verify current probes independently from the frozen generator.
xml_paths = ['final/results.xml', 'checked/results.xml']
cases = [report_xml(path, 184) for path in xml_paths]
check(cases[0] == cases[1], 'test set mismatch')
clients = ['baseline/tree.xml', 'baseline/public2.xml']
client_sets = [report_xml(path, 99) for path in clients]
report_xml('history/consumer.xml', 1)
compare = rows('baseline/compare.csv', 16)
index(compare, 'config precision route')
check(all(x['stock'] == x['closed'] == x['loaded'] for x in compare), 'baseline')
origins = ['origins/sources.csv', 'origins/calls.csv']
src = rows(origins[0], 7)
index(src, 'source')
check(all(len(x['source_sha']) == len(x['object_sha']) == 64 for x in src), 'origins: hashes')
calls = rows(origins[1], 98)
index(calls, 'precision route policy blocked')
for x in calls:
    own = 'external' if x['policy'] == '1' else 'builtin'
    wrong = 'builtin' if own == 'external' else 'external'
    check(int(x['rc']) == int(x['blocked'] == own.upper()) and int(x[own]) > 0 and
          int(x[wrong]) == 0, ('provider', x))
check('PASS checks=16682 submissions=176' in read('loads/test.log'), 'loads')
workers = json.loads(read('worker9check/summary.json'))
check(len(workers) == 4 and all(x['fields'] == 8396 and x['outside'] == 0
                                for x in workers.values()), 'worker fields')
fx = json.loads(read('fixtures/results.json'))
scenes = ('transmission exchange native restart seeds joints friction islands routing platform '
          'rollback coupling feedback tgs_native tgs_exchange').split()
check(set(fx) == {f'{s}_{p}' for s in scenes for p in ('mixed64', 'host64')} and
      all(v['rc'] == 0 and 'PASS' in v['output'] for v in fx.values()), 'fixture evidence')

rmap = {x['route']: x for x in rows('analysis/routes.csv', 4)}
for name, expected in zip(('1', '2', '3A', '3B'), (2460, 1932, 4800, 1992)):
    x = rmap[name]
    check(int(x['frames']) == expected and float(x['double_seed_error']) == float(x['seed_error']) == 0
          and int(x['hot']) > 0 and int(x['changed']) > 0
          and (int(x['si']) > 0) == (name != '2') and (int(x['tgs']) > 0) == (name != '1')
          and (int(x['handoffs']) > 0) == name.startswith('3'), ('routing', name))
peer = rows('analysis/remove_peer.csv', 84)
check({x['route'] for x in peer} == {'3A', '3B'} and
      all(float(x['off']) == 0 and abs(float(x['on'])) > 0 for x in peer), 'peer removal')
orders = rows('analysis/registration_order.csv', 4968)
control = rows('controls/orders.csv', 576)
translation = rows('analysis/translation.csv', 10)
index(translation, 'route relative tgs_float')
passed, total = (sum(int(x[k]) for x in translation) for k in ('passed', 'cases'))
check(total == 552 and 0 <= passed <= total, 'translation')

boundary_paths = ['boundary/summary.csv', 'controls/boundary.csv']
for path, policy in zip(boundary_paths, ['host', 'policy']):
    options = rows(path, 72)
    index(options, policy + ' id route native option')
    for x in options:
        positive_control = x['id'] == 'F06' and x['option'] == '3'
        changed = x['observation'] == 'changed' if policy == 'host' else float(x['max_motion_delta']) != 0
        check(changed == positive_control and x['route'] in ('2', '3B') and
              x.get('status', '0') == '0', ('option', x))

outside = {}
phase_paths = []
for label in ('numeric', 'source32', 'mixed64', 'host64'):
    a, b = label + '/phase-deltas.csv', label + '/comparisons.csv'
    phase_paths += [a, b]
    phases = rows(a, 5376)
    check(sum(x['precision'] == 'double' for x in phases) == 2688, a)
    check(all(int(x['inside']) == int(float(x['absolute_error']) <= float(x['tolerance']))
              for x in phases), a)
    outside[label] = Counter(x['field'] for x in phases if x['precision'] == 'double' and x['inside'] == '0')
    check(all(x['inside'] == '1' for x in phases if x['precision'] == 'float'), a)
    accepted = [x for x in rows(b, 420) if x['role'] == 'acceptance']
    check(len(accepted) == 228 and all(x['inside'] == '1' for x in accepted), b)
check(not outside['source32'] and all(outside['numeric'][k] > 0
      for k in ('position_rhs', 'velocity_rhs')), 'phase evidence changed, revisit S04/S05')

# B05: reclassify only if both budgets were measured, admissible, selected by cost,
# reproduced by ten paired blocks and accompanied by frame P95 and peak RSS.
prefix = 'perf12/precision/'
paths = [prefix + k for k in ('grid.csv', 'validated.csv', 'blocks.csv', 'environment.json')]
grid, validated, blocks = [rows(p, n) for p, n in zip(paths, (540, 180, 1800))]
env = json.loads(read(paths[3]))
check(env['smoke'] is False and len(env['cpu']) == 1, 'performance environment')
key = 'world route profile'
index(grid, key + ' k')
chosen = index(validated, key + ' target')
runs = index(blocks, key + ' target block')
groups = defaultdict(list)
thresholds = {'loose': (1e-3, .05), 'strict': (1e-4, .005)}
for x in grid:
    groups[x['world'], x['route'], x['profile']].append(x)
    for target, (dist, vel) in thresholds.items():
        ok = (0 <= float(x['x_m']) <= dist and 0 <= float(x['gap_m']) <= dist and
              0 <= float(x['speed_m_s']) <= vel)
        check(int(x[target]) == int(ok), ('budget flag', x))
profiles = ('default', 'source32', 'mixed64', 'host64')
shared_expected = {('shared', name + '_' + mode, policy)
                   for name in rmap for mode in (('single', 'paired', 'restart')
                                                  if name in ('1', '3A') else ('single',))
                   for policy in (profiles if mode == 'single' else
                                  profiles + ('mixed64_relative64', 'host64_relative64'))}
check({k for k in groups if k[0] == 'shared'} == shared_expected and len(groups) == 90, 'shared grid')
reviewed = Counter()
for group, points in groups.items():
    check(sorted(int(x['k']) for x in points) == [4, 8, 16, 32, 64, 128], group)
    for target in thresholds:
        k = group + (target,)
        best = min((x for x in points if x[target] == '1'), key=lambda x: (float(x['us']), int(x['k'])))
        v = chosen[k]
        check(all(v[field] == best[field] for field in ('hash', 'k', 'x_m', 'gap_m', 'speed_m_s'))
              and all(positive(v[f]) for f in ('us', 'p95_us', 'peak_kib')), ('chosen', k))
        times = []
        for i in range(10):
            pair = runs[k + (str(i),)]
            a, b, t = (float(pair[f]) for f in ('first', 'second', 'us'))
            check(pair['k'] == best['k'] and positive(a) and positive(b)
                  and math.isclose(t, (a + b) / 2, rel_tol=1e-12), ('pair', k, i))
            times.append(t)
        check(math.isclose(statistics.median(times), float(v['us']), rel_tol=1e-12), ('median', k))
        if group[0] == 'shared':
            reviewed[group[1].split('_')[0]] += 1

cross = 'perf12/routes/comparisons.csv'
paired = rows(cross, 72)
same = [x for x in paired if x['group'] == 'B']
check(len(same) == 16 and all(x['matching'] == '1' and x['loose'] == '1' for x in same), cross)
host_cost = [x for x in paired if x['group'] == 'D_all']
check(len(host_cost) == 8, cross)
slower = sum(x['decision'] == 'slower' for x in host_cost)
confirm = 'perf12/confirmation/summary.csv'
ratios = index(rows(confirm, 26), 'route target')
pgs_change = 100 * (float(ratios['pgs', 'strict']['ratio']) - 1)
cost = 'perf12/cost/validated.csv'
costs = rows(cost, 44)
check(all(int(x['valid_pairs']) == 10 for x in costs), cost)
fixed = 'perf12/fixed/cases.csv'
fixed_cases = rows(fixed, 768)
index(fixed_cases, 'engine case')
valid = Counter(x['engine'] for x in fixed_cases if x['admissible'] == '1')
check(valid['direct'] == valid['source32'] == 96 and valid['mixed64'] < 96 and valid['host64'] < 96
      and all(bool(x['ratio_to_direct']) == (x['admissible'] == '1') for x in fixed_cases), fixed)

# Keep every original column, retain the old verdict and give separate scope to
# evidence from this run and from step 12. A supplement is never a blanket pass.
old_state, old_reason = '冻结结果', '冻结理由'
new = '顺序13证据范围'
how = '顺序13判据来源'
where = '顺序13证据路径'
changes = []
audit_modes = defaultdict(Counter)
cost_note = (f'无外部关节的 D_all 对照有 {slower}/8 组确认较慢。'
             f'单类链 pgs 严格档复核耗时变化 {pgs_change:+.2f}%。不推断全路由加速。')
fixed_note = (f'固定预算原版直跑 {valid["direct"]}/96、SOURCE32 {valid["source32"]}/96、'
              f'MIXED64 {valid["mixed64"]}/96、HOST64 {valid["host64"]}/96。'
              '超出原误差限的配置不计入等精度收益。')
frame_note = (f'坐标平移对照合计 {passed}/{total} 通过，分路及精度见 translation.csv。'
              '不外推到任意世界坐标。')
fixture_note = '补测仅限 MIXED64、HOST64 各 15 组中的列名场景，不覆盖其余策略和参数组合。'
worker_note = '独立入口 4 组各 8396 字段，含速度、冲量与反馈。仅覆盖受测轨迹。'
route_paths = ['analysis/routes.csv', 'analysis/translation.csv']
ordering = ['analysis/remove_peer.csv', 'analysis/registration_order.csv', 'controls/orders.csv']
source_note = '核对 7 个源文件及对象摘要记录、98 次入口调用与屏蔽试验，内置和外部的反例分别判断。'
host_note = '安装客户端构建的两套注册测试分别通过 %d、%d 项。' % tuple(map(len, client_sets))
worker = 'worker9check/summary.json'
history_note = '仅复验历史消费程序，未复跑全部历史分支，原版回退差异仍保留。'
fixture_map = {
    'M01': 'transmission', 'M02': 'joints routing', 'M03': 'exchange native restart seeds',
    'M04': 'tgs_exchange tgs_native routing', 'L03': 'feedback', 'L04': 'feedback',
    'L10': 'rollback', 'L11': 'coupling', 'F02': 'friction routing', 'F03': 'platform',
    'F04': 'friction', 'F05': 'platform', 'S09': 'islands', 'S10': 'platform',
    'X04': 'transmission exchange tgs_exchange', 'X07': 'seeds', 'X10': 'restart',
    'X11': 'restart exchange', 'X12': 'exchange tgs_exchange', 'X13': 'rollback islands',
    'X14': 'coupling', 'A12': 'rollback', 'A15': 'feedback'}
tests = {
    'I03': 'numeric_boundary', 'P12': 'fp5oracle', 'P15': 'backend_oracle',
    'P16': 'row_pair', 'P17': 'tgs_projection', 'S06': 'fp8phase', 'S07': 'row_vector',
    'S08': 'row_stored', 'K01': 'cache_matrix', 'K04': 'fp7routes', 'K07': 'cache_matrix',
    'K08': 'fp7basis', 'K11': 'cache_lifecycle', 'L05': 'life_feedback',
    'L06': 'life_recovery', 'L12': 'checkpoint', 'M06': 'tree_endurance',
    'X05': 'tgs_projection', 'X06': 'cross_limits', 'X08': 'tgs_lifecycle',
    'X09': 'cache_lifecycle', 'X10': 'fp8phase', 'X14': 'tree_direct', 'A07': 'cache_matrix',
    'A10': 'backend_guards', 'A11': 'cross_native', 'A16': 'cross_native'}
for test in set(tests.values()):
    check(all({test + '_float', test + '_double'} <= c for c in cases), test)


def review(name, x):
    full = name == 'acceptance'
    state, reason = ('本轮状态', '偏差与理由') if full else ('本轮结果', '边界与差异')
    code, target = x['编号'], x.get('目标路由', '')
    r = route.get(target, '')
    original = r == 'original'
    x[old_state], x[old_reason] = x[state], x[reason]
    refs = ['frozen/' + name + '.csv']
    notes, modes = [], []
    if full:
        x['冻结判据来源'] = x['判据来源']
        x['冻结复测记录'] = x['复测记录']
    else:
        x['冻结证据目录'] = x['证据目录']

    def evidence(note, *files, kind='顺序13实测'):
        notes.append(note)
        modes.append(kind)
        refs.extend(files)

    def scope():
        if x[state] == '不适用':
            return
        if code in ('I01', 'X01'):
            evidence(source_note, *origins)
        if code in ('I02', 'I05', 'X02'):
            evidence(host_note + '两配置、两精度、四路共 16 项关闭及仅加载对照与原宿主签名相同。',
                     *clients, 'baseline/compare.csv')
        if code == 'X03' or (original and code in ('S04', 'S05', 'S06', 'K01', 'L03')):
            evidence(worker_note, worker)
        if code == 'X03':
            evidence('独立批量及串行对照，16682 项检查、176 次提交。', 'loads/test.log')
        if code in ('H05', 'X15'):
            evidence(history_note, 'history/consumer.xml')
        if original:
            return
        if code in tests:
            evidence('两套回归均通过 ' + tests[code] + '_{float,double}。只补充相关用例的结果。', *xml_paths)
        if code in fixture_map:
            evidence(fixture_map[code] + '。' + fixture_note, 'fixtures/results.json')
        if code in ('M01', 'M02', 'M03', 'M04', 'M05', 'K04', 'K11'):
            t = rmap[r]
            evidence(f'{r} 路共 {t["frames"]} 帧，热启动 {t["hot"]}，变更 {t["changed"]}，'
                     f'交接 {t["handoffs"]}。' + frame_note, *route_paths)
        if code == 'X04':
            evidence('同世界四路，含三方移除一侧的 84 项对照及换序观测。' + frame_note,
                     *route_paths, *ordering)
        if code in ('X07', 'X08', 'X09', 'X11', 'X12'):
            evidence('四路记录热启动、变更、交换及写回误差，限对应路由。', 'analysis/routes.csv')
        if code in ('S04', 'S05') and r == '1':
            field = 'position_rhs' if code == 'S04' else 'velocity_rhs'
            counts = '、'.join(f'{k} {v[field]}' for k, v in outside.items())
            evidence(f'双精度 {field} 超差计数为 {counts}。各策略轨迹主判据 228/228。'
                     'SOURCE32 通过不能消除默认双精度差异。', *phase_paths)
        if code in ('F06', 'F07', 'F08') and r in ('2', '3B'):
            evidence('该项切换未产生目标运动变化。两组探针各 72 项，F06 option=3 为阳性对照。',
                     *boundary_paths)
        if code == 'B03':
            if r == '1':
                evidence(fixed_note + '未在同一 96 组叠加原生约束。', fixed, kind='顺序12数据复核')
            else:
                evidence('同世界有配对计时，未为该路补跑完整 96 格。', cross, fixed, kind='顺序12数据复核')
        if code == 'B05':
            evidence(f'{r} 路共享负载实测 {reviewed[r]} 项策略及目标组合。每项扫描 6 档预算，'
                     '按位移和间隙 1 / 0.1 mm、速度 0.05 / 0.005 m/s 选合格最低成本点。'
                     '逐项核对 10 对交替计时、中位耗时、单帧 P95 和峰值内存。' + cost_note,
                     *paths, cross, confirm, cost, kind='顺序12数据复核')
            x[reason] = notes[-1]
            if r in ('3A', '3B'):
                check(x[old_state] == '部分' and '两档' in x[old_reason], 'unexpected B05 baseline')
                x[state] = '受测通过'
                x['正例证据'] = 'perf12/precision/validated.csv world=shared route=' + r + '_*'
        if code == 'X16':
            evidence(fixed_note + cost_note, fixed, cross, confirm, cost, *paths, kind='顺序12数据复核')
            x[reason] = notes[-1]

    scope()
    check(all(path in digests for path in refs), refs)
    if not notes:
        notes = ['沿用冻结表所列适用性及证据。顺序13未逐项复测。']
    origin = ' + '.join(dict.fromkeys(modes))
    if x[state] != x[old_state]:
        origin += '，补足原判据'
    elif origin:
        origin += '，其余沿用冻结判定'
    else:
        origin = '冻结沿用'
    x[how], x[new], x[where] = origin, ' '.join(notes), ' | '.join(dict.fromkeys(refs))
    if full:
        x['判据来源'], x['复测记录'] = origin, x[where]
    else:
        x['证据目录'] = x[where]
    if x[reason] == x[old_reason]:
        x[reason] = '冻结范围：' + x[reason]
    audit_modes[name][origin] += 1
    if x[state] != x[old_state]:
        changes.append({'矩阵': name, '编号': code, '目标路由': target, old_state: x[old_state],
                        '本轮结果': x[state], old_reason: x[old_reason], new: x[new], where: x[where]})


for name, table in zip(tables, (main, extra, add)):
    for row in table:
        review(name, row)
check({(x['编号'], x['目标路由']) for x in changes} == {('B05', '三 A'), ('B05', '三 B')}, 'rerating')
summary = {
    'coverage_rows': len(main), 'capabilities': len(main) // 5,
    'verdicts': Counter(x['本轮状态'] for x in main),
    'routes': {t: Counter(x['本轮状态'] for x in main if x['目标路由'] == t) for t in route},
    'X': Counter(x['本轮结果'] for x in extra), 'A': Counter(x['本轮结果'] for x in add),
    'frozen_verdicts': frozen['verdicts'], 'frozen_failed_current': frozen['failed_current'],
    'audit_modes': audit_modes, 'changed_rows': len(changes), 'strict_passed': False,
    'phase_outside_double': outside, 'translation': {'passed': passed, 'total': total},
    'fixed_admissible': valid, 'shared_targets': reviewed, 'D_all_slower': slower,
    'pgs_strict_change_percent': pgs_change, 'sha256': digests,
    'scope': '两格仅补足共享场景等精度计时。受测通过限表内判据，保留原版、宿主差异及各项边界。'
}
dest = root / 'review'
dest.mkdir(exist_ok=True)
for name, table in zip(list(tables) + ['changes'], (main, extra, add, changes)):
    with (dest / (name + '.csv')).open('w', encoding='utf-8-sig', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(table[0]))
        writer.writeheader()
        writer.writerows(table)
(dest / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n', encoding='utf8')
print('matrix13: audited 540+16+16, changed', len(changes), dict(summary['verdicts']))

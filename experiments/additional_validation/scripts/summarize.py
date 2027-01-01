#!/usr/bin/env python3
"""raw/의 원본에서 test_results.csv, metrics.csv, plots/를 다시 만든다. 새 측정은 하지 않는다.

사용법(저장소 루트에서): python3 experiments/additional_validation/scripts/summarize.py
"""

import csv
import glob
import json
from pathlib import Path
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

BASE = Path(__file__).resolve().parents[1]
RAW = BASE / 'raw'
PRIOR = BASE.parent / 'final_integration_verification/20270101-133938-05a9/raw'
PLOTS = BASE / 'plots'
PLOTS.mkdir(exist_ok=True)
BLUE, ORANGE, AQUA = '#2a78d6', '#eb6834', '#1baf7a'  # 검증한 범주 색(1~3번)
for path in font_manager.findSystemFonts():
    if 'NanumGothic' in path or 'NanumSquare' in path:
        font_manager.fontManager.addfont(path)
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=path).get_name()
        break
plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
                     'grid.alpha': 0.25, 'axes.axisbelow': True, 'figure.dpi': 130})


# 기능: 사전 목록을 CSV로 저장한다.
def dump(name, rows):
    with (BASE / name).open('w', newline='') as stream:
        writer = csv.DictWriter(stream, rows[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


# ------------------------------------------------ 조건별 판정: 같은 ID는 마지막 실행이 유효하다.
results = {}
folders = ['scenarios_run1', 'scenarios_run2', 'scenarios_run3', 'scenarios_run4', 'uicompat', 'uicompat_run2']
for folder in folders:
    for path in sorted(glob.glob(str(RAW / folder / '*.json'))):
        data = json.loads(Path(path).read_text())
        group = data['scenario']
        for check in data['checks']:
            cid = f"{group}:{check['id']}" if group.startswith('ui_') else check['id']
            verdict = {True: 'PASS', False: 'FAIL', None: 'HOLD'}[check['pass']]
            history = results.get(cid, {}).get('history', [])
            results[cid] = {'id': cid, 'scenario': group, 'condition': check['condition'], 'result': verdict,
                            'evidence': str(Path(path).relative_to(BASE)), 'history': history + [verdict]}
dump('test_results.csv', [{**r, 'history': '>'.join(r['history'])} for r in results.values()])
tally = {k: sum(r['result'] == k for r in results.values()) for k in ('PASS', 'FAIL', 'HOLD')}
print('checks', len(results), tally)

# ------------------------------------------------ 시간·자원 지표
metrics = []


# 기능: 지표 한 줄(값, 단위, 조건, 원본)을 추가한다.
def metric(experiment, name, value, unit, source, **cond):
    metrics.append({'experiment': experiment, 'metric': name, 'value': value, 'unit': unit,
                    'condition': ';'.join(f'{k}={v}' for k, v in cond.items()), 'source': source})


# 모든 사건 기록에서 STOP 전송부터 두 로봇 확인까지의 시간을 구한다.
stop_ok, stop_fail = [], []
for path in sorted(glob.glob(str(RAW / '**/*.events.jsonl'), recursive=True)):
    events = [json.loads(line) for line in open(path)]
    sent = {}
    for e in events:
        if e['kind'] == 'nav_send' and e['command'] == 2 and e.get('stop_batch'):
            sent.setdefault(e['stop_batch'], e['t'])
        elif e['kind'] == 'stop_complete' and e['batch'] in sent:
            dt = e['t'] - sent.pop(e['batch'])
            (stop_fail if any(e['replies'].values()) else stop_ok).append(dt)
for label, values in (('stop_confirm_sec', stop_ok), ('stop_failed_decision_sec', stop_fail)):
    if values:
        ordered = sorted(values)
        for stat, value in (('n', len(ordered)), ('median', statistics.median(ordered)),
                            ('p95', ordered[int(0.95 * (len(ordered) - 1))]), ('max', ordered[-1])):
            metric('all_event_logs', f'{label}_{stat}', round(value, 4),
                   'count' if stat == 'n' else 's', 'raw/**/*.events.jsonl')

faults = {}
for cid in ('F1', 'F2', 'F3', 'F3b'):
    data = json.loads(Path(BASE / results[cid]['evidence']).read_text())
    ev = next(c['evidence'] for c in data['checks'] if c['id'] == cid)
    faults[cid] = ev
    for key in ('detect_sec', 'stop_send_sec', 'stop_result_sec', 'signal_return_to_stable_sec'):
        metric('partial_fault', key, ev[key], 's', results[cid]['evidence'], case=cid, stop=ev['stop_result'])
s09 = next(c for c in json.loads(Path(BASE / results['S09-1']['evidence']).read_text())['checks'] if c['id'] == 'S09-1')
for x in s09['evidence']['samples']:
    metric('pose_fault', 'detect_sec', x['detect_sec'], 's', results['S09-1']['evidence'],
           robot=x['robot'], fault=x['fault'])

runs = {}
for name in ('endurance_run1', 'endurance_run2'):
    data = json.loads((RAW / name / 'endurance.json').read_text())
    runs[name] = data
    src = f'raw/{name}/endurance.json'
    summary = data['summary']
    metric(name, 'missions_ok', summary['ok'], 'count', src, total=summary['total'])
    metric(name, 'invariant_violations', len(summary['violations']), 'count', src)
    for mission in data['missions']:
        metric(name, 'mission_duration_sec', mission['duration_sec'], 's', src,
               index=mission['index'], type=mission['type'], ok=mission['ok'])
        if 'restore_to_resume_sec' in mission:
            metric(name, 'restore_to_resume_sec', mission['restore_to_resume_sec'], 's', src,
                   index=mission['index'], monitor='on')
    for topic, v in summary['topics'].items():
        metric(name, 'topic_hz', v['hz'], 'Hz', src, topic=topic)
        metric(name, 'topic_payload_bytes_per_sec', v['bytes_per_sec'], 'B/s', src, topic=topic)

# 30회 실행 중 프로세스별 CPU·RSS
table = list(csv.DictReader(open(RAW / 'endurance_run2/resources.csv')))
names = [k[:-len('_cpu_sec')] for k in table[0] if k.endswith('_cpu_sec')]
span = float(table[-1]['t_sec']) - float(table[0]['t_sec'])
total_cpu = 0.0
for name in names:
    cpu = 100 * (float(table[-1][f'{name}_cpu_sec']) - float(table[0][f'{name}_cpu_sec'])) / span
    total_cpu += cpu
    rss = [float(r[f'{name}_rss_mib']) for r in table]
    src = 'raw/endurance_run2/resources.csv'
    metric('endurance_run2', 'cpu_percent_of_one_core_avg', round(cpu, 2), '%', src, process=name)
    metric('endurance_run2', 'rss_first', rss[0], 'MiB', src, process=name)
    metric('endurance_run2', 'rss_max', max(rss), 'MiB', src, process=name)
metric('endurance_run2', 'cpu_percent_stack_total', round(total_cpu, 2), '%', 'raw/endurance_run2/resources.csv')
metric('endurance_run2', 'rss_stack_max_sum', round(sum(max(float(r[f'{n}_rss_mib']) for r in table) for n in names), 1),
       'MiB', 'raw/endurance_run2/resources.csv')

for row in csv.DictReader(open(RAW / 'p2/overhead.csv')):
    if row['process'] == 'coordinator':
        metric('instrumentation_overhead', 'coordinator_cpu_percent', float(row['cpu_percent']), '%',
               'raw/p2/overhead.csv', trial=row['trial'], plain=row['plain'])
sens = json.loads((RAW / 'p2/sensitivity.json').read_text())
for row in sens['faults']:
    for key in ('detect_sec', 'recover_sec'):
        metric('monitor_sensitivity', key, row[key], 's', 'raw/p2/sensitivity.json',
               limit=row['limit_sec'], fault=row['fault'], trial=row['trial'])
for row in sens['normal']:
    metric('monitor_sensitivity', 'false_critical', row['critical'], 'count', 'raw/p2/sensitivity.json',
           limit=row['limit_sec'], window_sec=row['window_sec'])
shutdown = json.loads((RAW / 'shutdown/shutdown.json').read_text())
for state in ('idle', 'driving', 'paused'):
    cases = [c for c in shutdown if c['state'] == state and c['signal'] != 'launch-group-sigint']
    metric('shutdown', 'node_hung_after_signal', sum(c['hung_10s'] for c in cases), 'count',
           'raw/shutdown/shutdown.json', state=state, total=len(cases))
dump('metrics.csv', metrics)
print('metrics', len(metrics), 'stop_ok', len(stop_ok), 'stop_fail', len(stop_fail))

# ------------------------------------------------ 그래프
# 1) 개선 전(A)과 최종(B, C)의 성공률. 원본은 이전 검증의 v3 채점이다.
abc = {}
for label, path in (('A 개선 전 (main 48e5d2d)', PRIOR / 'v3_scores/final_48e5d2d1_before_v3.csv'),
                    ('B 최종, Monitor 끔', PRIOR / 'b_vs_c/B_v3.csv'),
                    ('C 최종, Monitor 켬', PRIOR / 'b_vs_c/C_v3.csv')):
    rows = list(csv.DictReader(open(path)))
    abc[label] = []
    for key in ('detect_success', 'stop_success', 'recovery_success'):
        judged = [r for r in rows if r[key] in ('True', 'False')]
        abc[label].append((sum(r[key] == 'True' for r in judged), len(judged)))
fig, ax = plt.subplots(figsize=(7.4, 3.8))
for i, ((label, values), color) in enumerate(zip(abc.items(), (ORANGE, BLUE, AQUA))):
    xs = [j + (i - 1) * 0.27 for j in range(3)]
    ax.bar(xs, [100 * a / b for a, b in values], 0.25, color=color, label=label)
    for x, (a, b) in zip(xs, values):
        ax.text(x, 100 * a / b + 2, f'{a}/{b}', ha='center', fontsize=8)
ax.set_xticks(range(3), ['장애 감지', '안전 정지', '복구'])
ax.set_ylim(0, 112)
ax.set_ylabel('성공률 (%)')
ax.set_title('개선 전후 장애 대응 성공률 (FAKE, v3 판정, 장애 5종×3회)', fontsize=10)
ax.legend(frameon=False, fontsize=8, ncol=3, loc='upper center', bbox_to_anchor=(0.5, -0.1))
fig.tight_layout()
fig.savefig(PLOTS / 'abc_success_rate.png')

# 2) Monitor 제한 시간별 감지·복구 시간
fig, axes = plt.subplots(1, 2, figsize=(7.8, 3.4), sharey=True)
for ax, key, title in zip(axes, ('detect_sec', 'recover_sec'), ('장애 주입 → CRITICAL', '신호 복귀 → OK')):
    for fault, color, shift, label in (('pose', BLUE, -0.05, '위치 끊김'), ('camera', ORANGE, 0.05, '카메라 상태 끊김')):
        pts = [(r['limit_sec'] + shift, r[key]) for r in sens['faults'] if r['fault'] == fault]
        ax.scatter(*zip(*pts), color=color, s=34, label=label, edgecolors='white', linewidths=0.8)
    ax.set_xticks([2, 3, 4])
    ax.set_xlabel('Monitor 제한 시간 (s), 3이 현재값')
    ax.set_title(title, fontsize=10)
axes[0].set_ylabel('시간 (s)')
axes[0].set_ylim(0, 4.6)
axes[0].legend(frameon=False, fontsize=8)
fig.tight_layout()
fig.savefig(PLOTS / 'monitor_sensitivity.png')

# 3) 30회 연속 미션의 메모리
fig, ax = plt.subplots(figsize=(7.4, 3.4))
t = [float(r['t_sec']) for r in table]
for name, color, label in (('coordinator', BLUE, '관제'), ('monitor', ORANGE, 'Monitor'),
                           ('fake_nav_robot1', AQUA, '가짜 주행 robot1')):
    y = [float(r[f'{name}_rss_mib']) for r in table]
    ax.plot(t, y, color=color, linewidth=2, label=label)
ax.set_xlabel('경과 시간 (s)')
ax.set_ylabel('RSS (MiB)')
ax.set_ylim(0, 100)
ax.set_title('30회 연속 미션의 프로세스 메모리 (FAKE, Monitor 켬)', fontsize=10)
ax.legend(frameon=False, fontsize=8, ncol=3, loc='lower center')
fig.tight_layout()
fig.savefig(PLOTS / 'endurance_rss.png')

# 4) 장애 주입부터 단계별 시간(부분 장애)
fig, ax = plt.subplots(figsize=(7.4, 3.4))
labels = {'F1': 'robot1 주행 응답 없음', 'F2': 'robot2 주행 응답 없음',
          'F3': 'robot1 비전 응답 없음', 'F3b': 'robot2 비전 응답 없음'}
for row, (cid, ev) in enumerate(faults.items()):
    for key, color, marker, label in (('detect_sec', BLUE, 'o', '감지(STOP 전송 포함)'),
                                      ('stop_result_sec', ORANGE, 's', '정지 확인 또는 실패 판정')):
        ax.scatter(ev[key], row, color=color, marker=marker, s=48, label=label if row == 0 else None, zorder=3)
    ax.text(ev['stop_result_sec'] + 0.4, row, f"{ev['stop_result_sec']:.1f}s {'확인' if ev['stop_result'] == 'STOPPED' else '실패 판정'}",
            va='center', fontsize=8)
ax.set_yticks(range(len(faults)), [labels[k] for k in faults])
ax.invert_yaxis()
ax.set_xlim(0, 24)
ax.set_xlabel('장애 주입부터 (s)')
ax.set_title('부분 장애의 감지와 정지 판정 시간 (FAKE, 각 1회)', fontsize=10)
ax.legend(frameon=False, fontsize=8, loc='upper center', bbox_to_anchor=(0.5, -0.24), ncol=2)
fig.tight_layout()
fig.savefig(PLOTS / 'partial_fault_timing.png')
print('abc', abc)

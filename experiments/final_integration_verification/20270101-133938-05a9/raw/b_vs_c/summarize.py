#!/usr/bin/env python3
"""B/C 조건의 v3 채점 CSV를 읽어 비교표(summary.md)와 지연 시간 그래프(b_vs_c_latency.png)를 만든다."""
import csv  # 채점 결과를 읽는다.
from pathlib import Path  # 경로를 다룬다.
from statistics import mean  # 평균을 계산한다.

import matplotlib  # 그래프를 그린다.
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).parent
SCENARIOS = ['not_found', 'nav_blocked', 'stop_cmd_fail', 'camera_disconnect', 'localization_loss']
FLAGS = ['detect_success', 'stop_success', 'recovery_success']
TIMES = [('fault_to_detect_sec', 'Fault to detection'), ('fault_to_stop_sec', 'Fault to stop'),
         ('total_recover_sec', 'Recovery')]
data = {c: list(csv.DictReader((HERE / f'{c}_v3.csv').open())) for c in 'BC'}


# 기능: 성공 횟수/판정 대상 횟수 문자열을 만든다. NA는 대상에서 뺀다.
def rate(rows, key):
    judged = [r[key] for r in rows if r[key] in ('True', 'False')]
    return f"{judged.count('True')}/{len(judged)}" if judged else 'NA'


# 기능: 숫자 값만 모아 평균과 표본 수를 돌려준다. 값이 없으면 (None, 0)이다.
def avg(rows, key):
    values = [float(r[key]) for r in rows if r[key] not in ('', 'NA', 'None')]
    return (mean(values), len(values)) if values else (None, 0)


lines = ['| 장애 | 지표 | B (Monitor 끔) | C (Monitor 켬) |', '|---|---|---|---|']
for scenario in SCENARIOS + ['전체']:
    picked = {c: [r for r in data[c] if scenario == '전체' or r['scenario'] == scenario] for c in 'BC'}
    for key in FLAGS:
        lines.append(f"| {scenario} | {key} | {rate(picked['B'], key)} | {rate(picked['C'], key)} |")
    for key, _ in TIMES:
        if scenario == '전체':
            continue
        cells = [avg(picked[c], key) for c in 'BC']
        text = ['NA' if v is None else f'{v:.3f}s (n={n})' for v, n in cells]
        lines.append(f'| {scenario} | {key} 평균 | {text[0]} | {text[1]} |')
(HERE / 'summary.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')

fig, axes = plt.subplots(1, 3, figsize=(11, 4), sharey=True, facecolor='#fcfcfb')
shown = SCENARIOS[1:]  # not_found는 지연이 모두 0에 가까워 표에만 남긴다.
for axis, (key, title) in zip(axes, TIMES):
    axis.set_facecolor('#fcfcfb')
    for offset, cond, color, label in ((-0.19, 'B', '#2a78d6', 'B: monitor off'),
                                       (0.19, 'C', '#eb6834', 'C: monitor on')):
        for index, scenario in enumerate(shown):
            value, _ = avg([r for r in data[cond] if r['scenario'] == scenario], key)
            if value is None:
                continue
            axis.barh(index + offset, value, 0.34, color=color, label=label if index == 0 else None)
            axis.text(value + 0.1, index + offset, f'{value:.2f}', va='center', fontsize=8, color='#333')
    axis.set_title(title, fontsize=10)
    axis.set_xlabel('seconds')
    axis.margins(x=0.18)
    axis.spines[['top', 'right']].set_visible(False)
axes[0].set_yticks(range(len(shown)), shown)
axes[0].invert_yaxis()
handles, labels = axes[0].get_legend_handles_labels()
fig.legend(handles, labels, loc='upper center', ncol=2, frameon=False)
fig.text(0.5, 0.01, 'FAKE simulation, mean of 3 trials per fault, not real-robot data', ha='center', fontsize=8)
fig.tight_layout(rect=(0, 0.04, 1, 0.92))
fig.savefig(HERE / 'b_vs_c_latency.png', dpi=150)

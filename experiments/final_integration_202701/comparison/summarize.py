#!/usr/bin/env python3
"""장애 비교 시험(FAKE)의 판정 CSV를 표와 그래프로 정리한다. 수치를 추정하거나 보정하지 않는다.

사용법: summarize.py  (이 폴더의 before_v3.csv, after_v3.csv를 읽어 summary_table.md와 PNG 2개를 만든다)
"""
import csv
from pathlib import Path
import statistics
import sys

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager
import matplotlib.pyplot as plt

HERE = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent
SCENARIOS = [('not_found', '미발견'), ('nav_blocked', '길 막힘'), ('stop_cmd_fail', '정지 명령 실패'),
             ('camera_disconnect', '카메라 끊김'), ('localization_loss', '위치 끊김')]
RESULTS = [('detect_success', '감지'), ('stop_success', '정지'), ('recovery_success', '복구')]
TIMES = [('fault_to_detect_sec', '장애→감지'), ('fault_to_stop_sec', '장애→정지'), ('total_recover_sec', '복구')]
BEFORE, AFTER, INK, MUTED, GRID = '#f47230', '#257de0', '#191919', '#666666', '#e7e7e7'


# 기능: 판정 CSV를 읽는다. 입력: 파일 이름. 출력: 행 목록.
def load(name):
    with open(HERE / name, encoding='utf-8') as f:
        return list(csv.DictReader(f))


# 기능: 성공 수와 시도 수를 센다. 해당 없음(NA)은 시도 수에서 뺀다.
def count(rows, scenario, key):
    values = [r[key] for r in rows if r['scenario'] == scenario and r[key] in ('True', 'False')]
    return values.count('True'), len(values)


# 기능: 측정한 시간만 모은다. 측정값이 없으면 빈 목록이다.
def times(rows, scenario, key):
    return [float(r[key]) for r in rows if r['scenario'] == scenario and r[key] not in ('NA', '')]


def text(values):
    return f'{statistics.median(values):.3f} ({min(values):.3f}~{max(values):.3f}, n={len(values)})' if values else '측정값 없음'


def frame(ax):
    ax.spines[['top', 'right', 'left']].set_visible(False)
    ax.spines['bottom'].set_color(GRID)
    ax.tick_params(colors=MUTED, length=0)
    ax.set_axisbelow(True)


def main():
    names = {f.name for f in font_manager.fontManager.ttflist}
    plt.rcParams['font.family'] = next((n for n in ('Noto Sans CJK KR', 'Noto Sans CJK JP', 'NanumGothic', 'NanumSquareRound') if n in names), 'sans-serif')
    plt.rcParams['axes.unicode_minus'] = False
    before, after = load('before_v3.csv'), load('after_v3.csv')
    sides = ((before, 'orch-main', BEFORE), (after, '최종 후보', AFTER))

    lines = ['| 장애 | 항목 | orch-main | 최종 후보 |', '|---|---|---:|---:|']
    for s, label in SCENARIOS:
        for key, kind in RESULTS:
            b, a = count(before, s, key), count(after, s, key)
            lines.append(f'| {label} | {kind} | ' + ' | '.join(f'{x[0]}/{x[1]}' if x[1] else '해당 없음' for x in (b, a)) + ' |')
    lines += ['', '시간(초)은 중앙값(최소~최대, 측정 수)이다.', '', '| 장애 | 항목 | orch-main | 최종 후보 |', '|---|---|---:|---:|']
    for s, label in SCENARIOS:
        for key, kind in TIMES:
            lines.append(f'| {label} | {kind} | {text(times(before, s, key))} | {text(times(after, s, key))} |')
    (HERE / 'summary_table.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')

    fig, axes = plt.subplots(1, 3, figsize=(11, 4.2), sharey=True)
    for ax, (key, kind) in zip(axes, RESULTS):
        frame(ax)
        for i, (s, _) in enumerate(SCENARIOS):
            for k, (rows, name, color) in enumerate(sides):
                good, n = count(rows, s, key)
                y = i + (-0.19 if k == 0 else 0.19)
                ax.barh(y, good, height=0.32, color=color, label=name if i == 0 else None)
                ax.text(good + 0.08, y, f'{good}/{n}' if n else '해당 없음', va='center', fontsize=9, color=INK)
        ax.set_title(f'{kind} 성공 횟수', fontsize=11, color=INK, loc='left')
        ax.set_xlim(0, 3.9)
        ax.set_xticks([0, 1, 2, 3])
        ax.xaxis.grid(True, color=GRID, linewidth=0.8)
    axes[0].set_yticks(range(len(SCENARIOS)), [x[1] for x in SCENARIOS], color=INK)
    axes[0].invert_yaxis()
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper right', ncol=2, frameon=False, fontsize=10)
    fig.suptitle('장애 대응 성공 횟수 (장애별 3회, FAKE 모의 시험)', x=0.01, ha='left', fontsize=13, color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(HERE / 'success_counts.png', dpi=150)
    plt.close(fig)

    # 정지 명령 실패의 시간은 시험 도구가 재시도할 때까지의 관찰 시간이 지배하므로 그래프에서 뺀다.
    shown = [x for x in SCENARIOS if x[0] in ('nav_blocked', 'camera_disconnect', 'localization_loss')]
    fig, ax = plt.subplots(figsize=(9, 3.4))
    frame(ax)
    marks = (('fault_to_detect_sec', '장애→감지', 'o', AFTER), ('fault_to_stop_sec', '장애→정지', 'D', '#00b894'))
    for i, (s, _) in enumerate(shown):
        for k, (key, name, marker, color) in enumerate(marks):
            values = times(after, s, key)
            y = i + (-0.17 if k == 0 else 0.17)
            ax.scatter(values, [y] * len(values), s=70, marker=marker, color=color, edgecolor='white', linewidth=1.5,
                       label=name if i == 0 else None, zorder=3, clip_on=False)
            if values:
                ax.text(max(values) + 0.08, y, f'중앙값 {statistics.median(values):.2f}초', va='center', fontsize=9, color=INK)
    ax.set_yticks(range(len(shown)), [x[1] for x in shown], color=INK)
    ax.invert_yaxis()
    ax.set_xlim(0, 4)
    ax.set_xlabel('장애 발생 뒤 경과 시간(초)', color=MUTED)
    ax.xaxis.grid(True, color=GRID, linewidth=0.8)
    ax.legend(loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=2, frameon=False, fontsize=10)
    fig.suptitle('최종 후보의 감지·정지 시간 (각 3회, FAKE 모의 시험)', x=0.01, ha='left', fontsize=13, color=INK)
    fig.tight_layout()
    fig.savefig(HERE / 'detect_stop_time.png', dpi=150)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""robot2 실물 통합 검증(20270102-165606-10eb) 궤적·속도·오차 요약 그래프 생성기."""

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

RUN_DIR = Path(__file__).resolve().parent.parent
RAW_DIR = RUN_DIR / 'raw'
OUT_PNG = Path(__file__).resolve().parent / 'robot2_integration_overview.png'

# 주요 기준 좌표(zones.yaml)
WAIT_DESK = (-0.660, -0.583)
ZONE_A_SAFE = (-2.640, 2.930)
ROBOT2_DOCK = (-0.605, -1.140)
CAND_REJECT = (-2.068, 4.066)
CAND_ACCEPT = (-2.210, 2.880)


def main() -> None:
    """원본 CSV/JSON을 읽어 3패널 요약 이미지를 저장한다."""
    rows = []
    with open(RAW_DIR / 'pose_odom_trace.csv', encoding='utf-8') as stream:
        for r in csv.DictReader(stream):
            rows.append((
                float(r['t_s']), float(r['amcl_x_m']), float(r['amcl_y_m']),
                float(r['odom_linear_mps']), float(r['odom_angular_radps']),
            ))
    arr = np.array(rows)
    t_s, xs, ys, vs, ws = arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 3], arr[:, 4]

    events = []
    with open(RAW_DIR / 'events.jsonl', encoding='utf-8') as stream:
        for line in stream:
            events.append(json.loads(line))
    with open(RAW_DIR / 'summary.json', encoding='utf-8') as stream:
        summary = json.load(stream)

    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.8), dpi=160)
    fig.patch.set_facecolor('white')

    # 패널 1: AMCL 궤적 및 주요 목표 지점
    ax = axes[0]
    ax.plot(xs, ys, color='#2b5c8f', linewidth=1.6, alpha=0.9, label='robot2 AMCL path')
    ax.scatter(xs[0], ys[0], s=60, color='#111111', marker='s', zorder=5, label='Start')
    ax.scatter(*WAIT_DESK, s=90, color='#d97706', marker='^', zorder=6, label='wait_desk')
    ax.scatter(*ZONE_A_SAFE, s=90, color='#059669', marker='D', zorder=6, label='zone_a safe')
    ax.scatter(*ROBOT2_DOCK, s=90, color='#7c3aed', marker='o', zorder=6, label='dock_approach')
    ax.scatter(*CAND_REJECT, s=65, color='#dc2626', marker='x', linewidths=2, zorder=6, label='rejected cand')
    ax.scatter(*CAND_ACCEPT, s=75, color='#16a34a', marker='*', zorder=6, label='accepted cand')
    ax.set_title('T1-T4 Trajectory (AMCL, map frame)', fontsize=11, fontweight='bold')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(True, linestyle='--', alpha=0.35)
    ax.legend(fontsize=7.5, loc='upper right')

    # 패널 2: 선속도 시계열 + 주요 명령 시점
    ax = axes[1]
    ax.plot(t_s, vs, color='#1f2937', linewidth=1.1, label='linear vel [m/s]')
    ax.axhline(0.02, color='#9ca3af', linestyle=':', linewidth=0.9, label='stop eps (0.02 m/s)')
    markers = [
        ('srv_submit_t1', 'T1 start', '#2563eb'),
        ('inject_candidate', 'cand', '#dc2626'),
        ('srv_confirm_t2_reject', 'T2 resume', '#0891b2'),
        ('srv_confirm_t3_accept', 'T3 accept', '#16a34a'),
        ('srv_departure_t3', 'T3 depart', '#d97706'),
        ('srv_finish_t3', 'T3 finish', '#7c3aed'),
        ('srv_abort_t4', 'T4 abort', '#b91c1c'),
    ]
    used_labels = set()
    for ev in events:
        for key, lbl, col in markers:
            if ev['kind'] == key:
                show_lbl = lbl if lbl not in used_labels else None
                used_labels.add(lbl)
                ax.axvline(ev['t_s'], color=col, linestyle='--', linewidth=1.0, alpha=0.75, label=show_lbl)
    ax.set_title('Odom Linear Velocity & Event Timeline', fontsize=11, fontweight='bold')
    ax.set_xlabel('time [s]')
    ax.set_ylabel('linear velocity [m/s]')
    ax.grid(True, linestyle='--', alpha=0.35)
    ax.legend(fontsize=7, loc='upper center', bbox_to_anchor=(0.5, -0.18), ncol=4, frameon=True)

    # 패널 3: 목표 지점 도착 오차(m) 및 정지 응답(s)
    ax = axes[2]
    sc = summary['scenarios']
    labels = ['T3\npickup', 'T3\nescort', 'T3\ndock', 'T4\ndock']
    vals = [
        sc['T3']['pickup_err_m'], sc['T3']['escort_err_m'],
        sc['T3']['dock_err_m'], sc['T4']['dock_err_m'],
    ]
    bars = ax.bar(labels, vals, color=['#d97706', '#059669', '#7c3aed', '#4b5563'], width=0.58)
    ax.axhline(0.25, color='#dc2626', linestyle='--', linewidth=1.2, label='NAV-Q01 limit (0.25 m)')
    for bar, v in zip(bars, vals):
        ax.text(bar.get_x() + bar.get_width() / 2.0, v + 0.008, f'{v:.3f} m', ha='center', va='bottom', fontsize=8.5)
    ax.set_ylim(0, 0.30)
    ax.set_title('Goal Errors (TF/AMCL vs Target)', fontsize=11, fontweight='bold')
    ax.set_ylabel('error [m]')
    ax.grid(axis='y', linestyle='--', alpha=0.35)
    ax.legend(fontsize=8, loc='upper right')

    fig.suptitle(
        'Direct-Nav2 Integration Verification (robot2 single, hybrid) — 4/4 Passed | '
        f"pause stop {sc['T1']['pause_stop_s']:.3f}s, abort stop {sc['T4']['abort_stop_s']:.3f}s",
        fontsize=11.5, fontweight='bold', y=1.01,
    )
    plt.tight_layout()
    fig.savefig(OUT_PNG, dpi=160, bbox_inches='tight')
    print(f'SAVED: {OUT_PNG}')


if __name__ == '__main__':
    main()

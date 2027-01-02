#!/usr/bin/env python3
"""robot1·robot2 실물 2대 Direct-Nav2 통합 검증(20270102-170402-975c) 요약 그래프 생성기."""

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

RUN_DIR = Path(__file__).resolve().parent.parent
RAW_DIR = RUN_DIR / 'raw'
OUT_PNG = Path(__file__).resolve().parent / 'dual_integration_overview.png'

WAIT_DESK = (-0.660, -0.583)
ZONE_A_SAFE = (-2.640, 2.930)
DOCK_R1 = (-0.714, -0.026)
DOCK_R2 = (-0.605, -1.140)


def main() -> None:
    """원본 CSV/JSON을 읽어 2x2 요약 이미지를 저장한다."""
    t_s, r1x, r1y, r1v, r2x, r2y, r2v, sep = [], [], [], [], [], [], [], []
    with open(RAW_DIR / 'dual_pose_odom_trace.csv', encoding='utf-8') as stream:
        for r in csv.DictReader(stream):
            if r['r1_x_m'] == '' or r['r2_x_m'] == '' or r['sep_m'] == '':
                continue
            t_s.append(float(r['t_s']))
            r1x.append(float(r['r1_x_m']))
            r1y.append(float(r['r1_y_m']))
            r1v.append(float(r['r1_v_mps']))
            r2x.append(float(r['r2_x_m']))
            r2y.append(float(r['r2_y_m']))
            r2v.append(float(r['r2_v_mps']))
            sep.append(float(r['sep_m']))
    t_s = np.array(t_s)
    r1x, r1y, r1v = np.array(r1x), np.array(r1y), np.array(r1v)
    r2x, r2y, r2v = np.array(r2x), np.array(r2y), np.array(r2v)
    sep = np.array(sep)

    events = [json.loads(line) for line in open(RAW_DIR / 'events.jsonl', encoding='utf-8')]
    summary = json.load(open(RAW_DIR / 'summary.json', encoding='utf-8'))
    sc = summary['scenarios']

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.2), dpi=160)
    fig.patch.set_facecolor('white')

    # 1) 2대 AMCL 궤적
    ax = axes[0, 0]
    ax.plot(r1x, r1y, color='#2563eb', linewidth=1.6, alpha=0.9, label='robot1 (AMCL)')
    ax.plot(r2x, r2y, color='#059669', linewidth=1.6, alpha=0.9, label='robot2 (AMCL)')
    ax.scatter(r1x[0], r1y[0], s=60, color='#1d4ed8', marker='s', zorder=5, label='r1 start')
    ax.scatter(r2x[0], r2y[0], s=60, color='#047857', marker='s', zorder=5, label='r2 start')
    ax.scatter(*WAIT_DESK, s=85, color='#d97706', marker='^', zorder=6, label='wait_desk')
    ax.scatter(*ZONE_A_SAFE, s=85, color='#0f766e', marker='D', zorder=6, label='zone_a safe')
    ax.scatter(*DOCK_R1, s=75, color='#1d4ed8', marker='o', facecolors='none', linewidths=1.8, zorder=6, label='r1 dock')
    ax.scatter(*DOCK_R2, s=75, color='#047857', marker='o', facecolors='none', linewidths=1.8, zorder=6, label='r2 dock')
    ax.set_title('Dual-Robot Trajectories (AMCL, map frame)', fontsize=11, fontweight='bold')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(True, linestyle='--', alpha=0.35)
    ax.legend(fontsize=7.5, loc='upper right', ncol=2)

    # 2) 로봇 간 이격 거리 시계열
    ax = axes[0, 1]
    ax.plot(t_s, sep, color='#334155', linewidth=1.4, label='robot1-robot2 distance [m]')
    ax.axhline(0.60, color='#dc2626', linestyle='--', linewidth=1.2, label='NAV-Q03 limit (0.60 m)')
    min_i = int(np.argmin(sep))
    ax.scatter(t_s[min_i], sep[min_i], color='#dc2626', s=50, zorder=5)
    ax.annotate(
        f'overall min {sep[min_i]:.3f} m\n(t={t_s[min_i]:.1f} s, D3 escort)',
        xy=(t_s[min_i], sep[min_i]),
        xytext=(t_s[min_i] + 10, 0.26),
        arrowprops=dict(arrowstyle='->', color='#dc2626', lw=1.0),
        fontsize=8, color='#991b1b',
    )
    ax.set_ylim(0.15, 3.10)
    ax.set_title('Inter-Robot Separation (D1-D4)', fontsize=11, fontweight='bold')
    ax.set_xlabel('time [s]')
    ax.set_ylabel('distance [m]')
    ax.grid(True, linestyle='--', alpha=0.35)
    ax.legend(fontsize=8, loc='upper right')

    # 3) 두 로봇 선속도 및 순차 복귀 타이밍
    ax = axes[1, 0]
    ax.plot(t_s, r1v, color='#2563eb', linewidth=1.1, alpha=0.9, label='robot1 v [m/s]')
    ax.plot(t_s, r2v, color='#059669', linewidth=1.1, alpha=0.85, label='robot2 v [m/s]')
    ev_marks = [
        ('srv_submit_d2', 'D2 start', '#1d4ed8'),
        ('srv_accept_d3', 'D3 accept', '#16a34a'),
        ('srv_finish_d3', 'D3 return', '#7c3aed'),
        ('srv_abort_d4', 'D4 abort', '#dc2626'),
        ('srv_finish_d4', 'D4 return', '#475569'),
    ]
    for ev in events:
        for key, lbl, col in ev_marks:
            if ev['kind'] == key:
                ax.axvline(ev['t_s'], color=col, linestyle='--', linewidth=1.0, alpha=0.75, label=lbl)
    ax.set_title('Linear Velocity & Sequential Dock Return Timing', fontsize=11, fontweight='bold')
    ax.set_xlabel('time [s]')
    ax.set_ylabel('linear velocity [m/s]')
    ax.grid(True, linestyle='--', alpha=0.35)
    ax.legend(fontsize=7.5, loc='upper center', bbox_to_anchor=(0.5, -0.17), ncol=4)

    # 4) 목표 도착 오차(m)
    ax = axes[1, 1]
    labels = ['D3\nr2 pickup', 'D3\nr2 escort', 'D3\nr2 dock', 'D3\nr1 dock', 'D4\nr1 dock', 'D4\nr2 dock']
    vals = [
        sc['D3']['pickup_err_m'], sc['D3']['escort_err_m'],
        sc['D3']['dock_return']['errors_m']['robot2'], sc['D3']['dock_return']['errors_m']['robot1'],
        sc['D4']['dock_return']['errors_m']['robot1'], sc['D4']['dock_return']['errors_m']['robot2'],
    ]
    colors = ['#d97706', '#059669', '#047857', '#2563eb', '#1d4ed8', '#10b981']
    bars = ax.bar(labels, vals, color=colors, width=0.62)
    ax.axhline(0.25, color='#dc2626', linestyle='--', linewidth=1.2, label='NAV-Q01 limit (0.25 m)')
    for bar, v in zip(bars, vals):
        ax.text(bar.get_x() + bar.get_width() / 2.0, v + 0.007, f'{v:.3f}', ha='center', va='bottom', fontsize=8)
    ax.set_ylim(0, 0.29)
    ax.set_title('Goal Errors (AMCL/TF vs Target, m)', fontsize=11, fontweight='bold')
    ax.set_ylabel('error [m]')
    ax.grid(axis='y', linestyle='--', alpha=0.35)
    ax.legend(fontsize=8, loc='upper right')

    fig.suptitle(
        'Direct-Nav2 Dual-Robot Integration Verification (robot1 + robot2, hybrid) — 4/4 Passed\n'
        f"D2 search min sep {sc['D2']['min_sep_m']:.3f} m | D3 seq: r2->r1 | D4 seq: r1->r2 | "
        f"abort stop r1={sc['D4']['abort_stop_s']['robot1']:.3f}s, r2={sc['D4']['abort_stop_s']['robot2']:.3f}s",
        fontsize=11.5, fontweight='bold', y=1.01,
    )
    plt.tight_layout()
    fig.savefig(OUT_PNG, dpi=160, bbox_inches='tight')
    print(f'SAVED: {OUT_PNG}')


if __name__ == '__main__':
    main()

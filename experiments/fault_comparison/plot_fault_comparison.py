#!/usr/bin/env python3
"""장애 평가 결과(metrics.csv)로부터 시나리오별 비교 그래프를 생성한다."""

from __future__ import annotations

import argparse  # 명령행 인자를 읽는다.
import csv  # metrics.csv를 읽는다.
from pathlib import Path  # 출력 경로를 만든다.
import sys  # 종료 코드를 반환한다.


# 기능: CSV 파일에서 시나리오별 평균 수치를 집계한다.
# 입력: CSV 경로. 출력: {시나리오: {지표: 평균값 또는 None}}.
def load_averages(csv_path: Path) -> dict[str, dict[str, float | None]]:
    grouped: dict[str, list[dict[str, str]]] = {}
    with csv_path.open(encoding='utf-8') as f:
        for row in csv.DictReader(f):
            grouped.setdefault(row['scenario'], []).append(row)

    summary: dict[str, dict[str, float | None]] = {}
    for scenario, rows in grouped.items():
        entry: dict[str, float | None] = {}
        for key in ('mttd_sec', 'mttr_sec', 'stop_confirm_sec', 'new_move_cmds_after_fault'):
            vals = [float(r[key]) for r in rows if r[key] not in ('NA', '', 'None')]
            entry[key] = sum(vals) / len(vals) if vals else None
        entry['recovery_rate'] = (
            100.0 * sum(1 for r in rows if r['recovery_success'].lower() == 'true') / len(rows)
        )
        summary[scenario] = entry
    return summary


# 기능: 시나리오별 지표 막대 그래프를 PNG 파일로 저장한다.
def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='장애 비교 그래프 생성기')
    parser.add_argument('--baseline-csv', required=True, help='베이스라인 metrics.csv 경로')
    parser.add_argument('--improved-csv', help='(선택) 개선 브랜치 metrics.csv 경로')
    parser.add_argument('--output-dir', required=True, help='PNG 그래프 저장 폴더')
    args = parser.parse_args(argv)

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib가 설치되어 있지 않아 그래프를 생성할 수 없습니다.', file=sys.stderr)
        return 1

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    base = load_averages(Path(args.baseline_csv))
    imp = load_averages(Path(args.improved_csv)) if args.improved_csv else None

    scenarios = list(base.keys())
    metrics = [
        ('mttd_sec', 'MTTD (s)', 'mttd_comparison.png'),
        ('mttr_sec', 'MTTR (s)', 'mttr_comparison.png'),
        ('stop_confirm_sec', 'Stop Confirm Time (s)', 'stop_confirm_comparison.png'),
        ('recovery_rate', 'Recovery Success Rate (%)', 'recovery_rate_comparison.png'),
    ]

    for key, ylabel, filename in metrics:
        fig, ax = plt.subplots(figsize=(8, 4))
        x = list(range(len(scenarios)))
        base_vals = [base[s][key] if base[s][key] is not None else 0.0 for s in scenarios]
        if imp is not None:
            width = 0.35
            imp_vals = [imp.get(s, {}).get(key) or 0.0 for s in scenarios]
            ax.bar([i - width / 2 for i in x], base_vals, width, label='Baseline (48e5d2d)')
            ax.bar([i + width / 2 for i in x], imp_vals, width, label='Improved')
            ax.legend()
        else:
            ax.bar(x, base_vals, width=0.5, label='Baseline (48e5d2d)')
            ax.legend()
        ax.set_xticks(x)
        ax.set_xticklabels(scenarios, rotation=20)
        ax.set_ylabel(ylabel)
        ax.set_title(f'Fault Comparison: {ylabel}')
        fig.tight_layout()
        fig.savefig(out_dir / filename, dpi=150)
        plt.close(fig)

    print(f'그래프 저장 완료: {out_dir}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

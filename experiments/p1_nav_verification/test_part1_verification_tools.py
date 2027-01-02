#!/usr/bin/env python3
"""analyze_part1_metrics.py의 통계·판정·그래프·요약표 동작을 검증하는 단위 테스트."""

from __future__ import annotations

import csv
from pathlib import Path

import pytest

import analyze_part1_metrics as mod  # pytest가 테스트 폴더를 import 경로에 넣는다

# 시험 CSV 템플릿 폴더(열 이름 SSOT).
_TEMPLATES = Path(__file__).resolve().parent / "templates"


def _write_csv(path: Path, headers: list[str], rows: list[list[object]]) -> Path:
    """테스트용 CSV 파일을 지정한 헤더와 행 목록으로 저장한다.

    입력: path(출력 경로), headers(열 이름 목록), rows(데이터 행 목록).
    출력: 생성된 CSV Path.
    """
    with path.open("w", encoding="utf-8", newline="") as stream:  # CSV 파일 생성
        writer = csv.writer(stream)
        writer.writerow(headers)  # 헤더
        writer.writerows(rows)  # 데이터
    return path


def _from_dicts(path: Path, template: str, rows: list[dict]) -> Path:
    """dict 행을 템플릿 열 순서의 CSV로 저장한다(없는 값은 빈 칸)."""
    headers = (_TEMPLATES / template).read_text(encoding="utf-8").strip().split(",")  # 템플릿 열
    return _write_csv(path, headers, [[row.get(h, "") for h in headers] for row in rows])


def _q01_rows() -> list[dict]:
    """로봇 2대 × 10지점 × 3회의 정상 도착 행을 만든다."""
    return [
        {"robot_id": robot, "point_id": f"p{point}", "amcl_err_m": 0.10,
         "tape_err_m": 0.10 + 0.01 * rep, "travel_sec": 20.0,
         "arrived": "TRUE", "collision": "false"}
        for robot in ("robot1", "robot2") for point in range(10) for rep in range(3)]


def _q02_rows() -> list[dict]:
    """정상 A 10회 + B 10회 행을 만든다."""
    rows_a = [{"case_type": "a", "outcome": "avoided", "collision": "0"} for _ in range(10)]
    rows_b = [
        {"case_type": "B", "outcome": "STATUS_BLOCKED", "collision": "0",
         "blocked_report_sec": 60.0, "nav2_recovery_count": 6, "node_retry_count": 3}
        for _ in range(10)]
    return rows_a + rows_b


def _q03_rows() -> list[dict]:
    """정상 1차 5회 + 2차 5회 행을 만든다."""
    def _row(version: str, total: float, found: str) -> dict:
        """버전별 한 회차 행을 만든다."""
        return {"mode": "real", "version": version, "found": found,
                "total_coverage_pct": total, "rooms_coverage_pct": 90.0,
                "lobby_coverage_pct": 85.0, "makespan_sec": 200.0,
                "min_robot_sep_m": 0.8, "room_dual_entry_count": 0,
                "infinite_loop_count": 0, "collision": "false"}

    return ([_row("1st", 40.0, "false") for _ in range(5)]
            + [_row("2nd", 90.0, "true") for _ in range(5)])


def _failed(result: dict) -> set[str]:
    """실패한 판정 항목 이름을 모은다."""
    return {c["name"] for c in result["checks"] if not c["passed"]}


def test_nearest_rank_percentile_and_errors() -> None:
    """최근접 순위 백분위수 계산과 빈 목록/범위 밖 예외를 확인한다."""
    values = [float(v) for v in range(30, 0, -1)]  # 역순 30개
    assert mod.nearest_rank_percentile(values, 95) == 29.0  # 29번째 값
    assert mod.nearest_rank_percentile(values, 0) == 1.0  # 최솟값
    assert mod.nearest_rank_percentile(values, 100) == 30.0  # 최댓값
    assert mod.nearest_rank_percentile([7.0], 95) == 7.0  # 단일 값
    for bad_values, pct in (([], 50), ([1.0], -1), ([1.0], 101)):  # 잘못된 입력
        with pytest.raises(ValueError):
            mod.nearest_rank_percentile(bad_values, pct)


def test_wilson_lower_bound() -> None:
    """Wilson score 95% 하한 계산과 경계 입력을 확인한다."""
    assert mod.wilson_lower_bound(30, 30) == pytest.approx(0.8865, abs=1e-3)  # 전부 성공
    assert mod.wilson_lower_bound(0, 10) == pytest.approx(0.0, abs=1e-9)  # 전부 실패
    assert mod.wilson_lower_bound(0, 0) == 0.0  # 시도 없음
    for successes in (-1, 11):  # 범위 밖 성공 횟수
        with pytest.raises(ValueError):
            mod.wilson_lower_bound(successes, 10)


def test_evaluate_nav_q01_pass_and_fail_cases(tmp_path: Path) -> None:
    """NAV-Q01 정상 통과 케이스와 오차·충돌·성공률 미달 FAIL 케이스를 검증한다."""
    template = "nav_q01_goal_accuracy.csv"  # 열 SSOT
    good = mod.evaluate_nav_q01(_from_dicts(tmp_path / "good.csv", template, _q01_rows()))
    assert good["overall_pass"] and not good["warnings"]  # 정상 통과
    assert good["per_robot"]["robot1"]["successes"] == 30  # 로봇별 성공
    assert good["per_point_std"]["p0"] > 0.0  # 지점별 표준편차
    rows = _q01_rows()  # 실패 데이터 원본
    rows[0].update(collision="yes", tape_err_m=0.50)  # 충돌 + 고오차
    rows[1].update(arrived="false", travel_sec="")  # 미도착, 빈 수치
    rows[2].update(arrived="false")  # 로봇 1 성공률 27/30
    bad = mod.evaluate_nav_q01(_from_dicts(tmp_path / "bad.csv", template, rows))
    assert not bad["overall_pass"]
    assert {"collisions", "tape_max_m", "success_rate_robot1"} <= _failed(bad)
    empty = mod.evaluate_nav_q01(_from_dicts(tmp_path / "empty.csv", template, []))
    assert not empty["overall_pass"] and empty["warnings"]  # 빈 CSV 실패


def test_evaluate_nav_q02_case_a_and_b(tmp_path: Path) -> None:
    """NAV-Q02 케이스 A 우회율, 케이스 B 차단 보고율·시간·재시도 한도 및 충돌 즉시 FAIL을 검증한다."""
    template = "nav_q02_path_blocked.csv"  # 열 SSOT
    good = mod.evaluate_nav_q02(_from_dicts(tmp_path / "good.csv", template, _q02_rows()))
    assert good["overall_pass"]  # 경계값 6회/3회 포함 통과
    rows = _q02_rows()  # 실패 데이터 원본
    rows[0]["collision"] = "true"  # 충돌 1건
    rows[10].update(blocked_report_sec=130.0, nav2_recovery_count=7, node_retry_count=4)
    rows[11]["outcome"] = "COMPLETED"  # 차단 상황의 완료 오보고
    bad = mod.evaluate_nav_q02(_from_dicts(tmp_path / "bad.csv", template, rows))
    assert not bad["overall_pass"]
    assert {"collisions", "case_b_blocked_report_rate", "case_b_report_max_sec",
            "nav2_recovery_max", "node_retry_max"} <= _failed(bad)


def test_evaluate_nav_q03_comparison_and_safety(tmp_path: Path) -> None:
    """NAV-Q03 1차 vs 2차 커버리지 개선폭(+40%p)·방 동시 진입·이격·무한 루프 판정을 검증한다."""
    template = "nav_q03_coverage_compare.csv"  # 열 SSOT
    good = mod.evaluate_nav_q03(_from_dicts(tmp_path / "good.csv", template, _q03_rows()))
    assert good["overall_pass"] and not good["warnings"]  # 정상 통과
    assert good["improvement_pp"] == pytest.approx(50.0)  # 90 - 40
    rows = _q03_rows()  # 실패 데이터 원본
    for row in rows[:5]:
        row["total_coverage_pct"] = 60.0  # 개선폭 30%p
    rows[5].update(room_dual_entry_count=1, infinite_loop_count=1,
                   min_robot_sep_m=0.5, mode="sim")  # 안전 위반 + 모드 혼재
    bad = mod.evaluate_nav_q03(_from_dicts(tmp_path / "bad.csv", template, rows))
    assert not bad["overall_pass"]
    assert {"coverage_gain_pp", "v2_room_dual_entry", "v2_infinite_loop",
            "v2_min_robot_sep_m"} <= _failed(bad)
    assert any("sim" in w for w in bad["warnings"])  # 혼재 경고


def test_plots_and_markdown_summary(tmp_path: Path) -> None:
    """3종 평가 결과로 PNG 그래프(크기>0)와 한글 Markdown 요약표가 정상 생성되는지 검증한다."""
    cases = (  # 시험 ID, 템플릿, 정상 행
        ("NAV-Q01", "nav_q01_goal_accuracy.csv", _q01_rows()),
        ("NAV-Q02", "nav_q02_path_blocked.csv", _q02_rows()),
        ("NAV-Q03", "nav_q03_coverage_compare.csv", _q03_rows()),
    )
    out_dir = tmp_path / "out"  # 결과 폴더
    for test_id, template, rows in cases:
        source = _from_dicts(tmp_path / template, template, rows)  # 입력 CSV
        args = ["--test-id", test_id, "--csv", str(source), "--out-dir", str(out_dir)]
        assert mod.main(args) == 0  # 정상 실행
        assert (out_dir / f"{test_id.lower()}.png").stat().st_size > 0  # 그래프 생성
        summary = (out_dir / f"{test_id.lower()}_summary.md").read_text(encoding="utf-8")
        assert "판정 요약" in summary and "**PASS**" in summary  # 한글 요약
    missing = str(tmp_path / "none.csv")  # 없는 파일
    assert mod.main(["--test-id", "NAV-Q01", "--csv", missing, "--out-dir", str(out_dir)]) == 1
    assert mod.main(["--test-id", "BAD", "--csv", missing, "--out-dir", str(out_dir)]) == 1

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
    """로봇 2대 × 10지점 × 3회의 정상 도착 행을 만든다(p1~p3 자리는 v0.2의 계획 지점)."""
    points = {  # 계획한 세 지점과 추가 지점
        robot: ["p0", f"{zone}_wp1", f"{zone}_safe", f"dock_{robot}"]
        + [f"p{number}" for number in range(4, 10)]
        for robot, zone in (("robot1", "zone_a"), ("robot2", "zone_b"))}
    return [
        {"robot_id": robot, "point_id": point, "amcl_err_m": 0.10,
         "tape_err_m": 0.10 + 0.01 * rep, "travel_sec": 20.0,
         "arrived": "TRUE", "collision": "false"}
        for robot in ("robot1", "robot2") for point in points[robot] for rep in range(3)]


def _q02_rows() -> list[dict]:
    """main 래퍼의 정상 A 10회 + B 10회 행을 만든다(B 첫 회차는 도크 복귀 T7b)."""
    rows_a = [{"robot_id": f"robot{i % 2 + 1}", "nav_version": "main", "case_type": "a",
               "outcome": "avoided", "collision": "0"} for i in range(10)]
    rows_b = [
        {"robot_id": f"robot{i % 2 + 1}", "nav_version": "main", "case_type": "B",
         "dock_return": "true" if i == 0 else "false",
         "outcome": "STATUS_BLOCKED", "collision": "0",
         "blocked_report_sec": 60.0, "nav2_recovery_count": 6, "node_retry_count": 3}
        for i in range(10)]
    return rows_a + rows_b


def _q03_row(version: str, total: float, found: str, zone: str = "zone_a") -> dict:
    """Q03의 정상 발견 회차 한 행을 만든다."""
    return {"mode": "real", "version": version, "trial_type": "find", "item_zone": zone,
            "found": found, "total_coverage_pct": total, "rooms_coverage_pct": 90.0,
            "lobby_coverage_pct": 85.0, "makespan_sec": 200.0,
            "min_robot_sep_m": 0.8, "room_dual_entry_count": 0,
            "infinite_loop_count": 0, "deadlock_count": 0, "collision": "false"}


def _q03_real_rows() -> list[dict]:
    """v0.2 실물 계획(방 발견 1회, 로비 발견 1회, 선점 1회)의 정상 행을 만든다."""
    preempt = {"mode": "real", "version": "2nd", "trial_type": "preempt",
               "makespan_sec": 60.0, "min_robot_sep_m": 0.8, "room_dual_entry_count": 0,
               "infinite_loop_count": 0, "deadlock_count": 0, "stop_response_sec": 1.5,
               "collision": "false"}  # 물건을 찾지 않으므로 발견·커버리지는 비운다
    return [_q03_row("2nd", 90.0, "true"), _q03_row("2nd", 90.0, "true", "zone_lobby"), preempt]


def _q03_rows() -> list[dict]:
    """정상 1차 5회 + 2차 발견 5회 + 선점 1회 행을 만든다."""
    return ([_q03_row("1st", 40.0, "false") for _ in range(5)]
            + [_q03_row("2nd", 90.0, "true") for _ in range(3)]
            + _q03_real_rows())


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


def _evaluate(tmp_path: Path, test_id: str, rows: list[dict]) -> dict:
    """행 목록을 템플릿 CSV로 저장하고 해당 시험의 평가 결과를 반환한다."""
    template, evaluate = {
        "NAV-Q01": ("nav_q01_goal_accuracy.csv", mod.evaluate_nav_q01),
        "NAV-Q02": ("nav_q02_path_blocked.csv", mod.evaluate_nav_q02),
        "NAV-Q03": ("nav_q03_coverage_compare.csv", mod.evaluate_nav_q03),
    }[test_id]
    return evaluate(_from_dicts(tmp_path / template, template, rows))


def _q01_plan_rows() -> list[dict]:
    """v0.2 계획의 6회(계획 지점마다 1회)만 남긴다."""
    return [r for r in _q01_rows()[::3] if not r["point_id"].startswith("p")]


def _q02_plan_rows() -> list[dict]:
    """v0.2 계획의 A 3회(robot1 2회)와 B 4회(로봇별 2회)만 남긴다."""
    return _q02_rows()[:3] + _q02_rows()[10:14]


def test_q01_follows_v02_plan(tmp_path: Path) -> None:
    """계획 6회면 통과하고, 이동 시간은 판정하지 않으며, 회차가 빠지면 실패한다."""
    rows = _q01_plan_rows()
    rows[0]["travel_sec"] = 61.0  # 참고 기록
    good = _evaluate(tmp_path, "NAV-Q01", rows)
    assert len(rows) == 6 and good["overall_pass"] and not good["warnings"]
    for short in (rows[:1], rows[:5], rows[:5] + rows[:1]):  # 부족하거나 같은 지점만 반복
        assert _failed(_evaluate(tmp_path, "NAV-Q01", short)) == {"planned_trials_missing"}
    rows[1]["arrived"] = "false"  # 5/6회
    assert "success_rate_total" in _failed(_evaluate(tmp_path, "NAV-Q01", rows))


def test_q02_follows_v02_plan(tmp_path: Path) -> None:
    """계획 7회면 통과하고, 회차·도크 복귀가 빠지거나 버전별 재시도 한도를 넘으면 실패한다."""
    rows = _q02_plan_rows()
    good = _evaluate(tmp_path, "NAV-Q02", rows)
    assert len(rows) == 7 and good["overall_pass"] and not good["warnings"]
    assert _failed(_evaluate(tmp_path, "NAV-Q02", [rows[0], rows[3]])) == {
        "planned_trials_missing"}
    rows[3]["dock_return"] = "false"  # T7b 없음
    assert _failed(_evaluate(tmp_path, "NAV-Q02", rows)) == {"planned_trials_missing"}
    rows = _q02_plan_rows()
    for row in rows:
        row["nav_version"] = "optimized"  # 재시도 3회는 최적화본 한도(2회) 초과
    assert _failed(_evaluate(tmp_path, "NAV-Q02", rows)) == {"node_retry_max_optimized"}
    for row in rows[3:]:
        row["node_retry_count"] = 2
    assert _evaluate(tmp_path, "NAV-Q02", rows)["overall_pass"]
    rows[1].update(outcome="FAILED")  # 부분 차단 2/3회
    assert _failed(_evaluate(tmp_path, "NAV-Q02", rows)) == {"case_a_avoid_rate"}


def test_q03_real_regression_without_first_version(tmp_path: Path) -> None:
    """2차 실물 3회만으로 판정하고 정지 응답·교착·누락 회차를 실패로 처리한다."""
    good = _evaluate(tmp_path, "NAV-Q03", _q03_real_rows())
    assert good["overall_pass"] and not good["warnings"]
    assert good["improvement_pp"] is None and good["v2"]["find_rate"] == 1.0
    for index, key, value, name in (  # 바꿀 행, 열, 값, 실패할 항목
        (2, "stop_response_sec", 3.1, "v2_stop_response_max_sec"),
        (2, "deadlock_count", 1, "v2_deadlock"),
        (1, "found", "false", "v2_find_rate"),
        (1, "item_zone", "zone_b", "planned_trials_missing"),
    ):
        rows = _q03_real_rows()
        rows[index][key] = value
        assert _failed(_evaluate(tmp_path, "NAV-Q03", rows)) == {name}
    assert "planned_trials_missing" in _failed(
        _evaluate(tmp_path, "NAV-Q03", _q03_real_rows()[:2]))  # 선점 회차 없음
    sim = [{**row, "mode": "sim"} for row in _q03_real_rows()]  # 시뮬은 실물 회차가 아니다
    assert _failed(_evaluate(tmp_path, "NAV-Q03", sim)) == {"planned_trials_missing"}


def test_q03_judges_only_documented_coverage(tmp_path: Path) -> None:
    """방 커버리지는 낮아도 기록만 하고, 문서에 있는 전체·로비 기준은 그대로 판정한다."""
    for key, value, failed in (  # 바꿀 커버리지, 값, 실패할 항목
        ("rooms_coverage_pct", 84.0, set()),
        ("total_coverage_pct", 84.0, {"v2_total_coverage_pct"}),
        ("lobby_coverage_pct", 79.0, {"v2_lobby_coverage_pct"}),
    ):
        rows = _q03_real_rows()
        for row in rows[:2]:  # 발견 2회
            row.update(total_coverage_pct=90.0, lobby_coverage_pct=90.0)
            row[key] = value
        result = _evaluate(tmp_path, "NAV-Q03", rows)
        assert _failed(result) == failed and result["v2"][key] == value


def test_q03_rejects_gain_from_mixed_modes(tmp_path: Path) -> None:
    """1차는 sim, 2차는 real이면 개선폭을 계산하지 않고 실패한다."""
    rows = _q03_rows()
    for row in rows[:5]:
        row["mode"] = "sim"
    mixed = _evaluate(tmp_path, "NAV-Q03", rows)
    assert mixed["improvement_pp"] is None
    assert _failed(mixed) == {"mixed_modes", "coverage_gain_pp"}


@pytest.mark.parametrize("test_id, rows, index, keys", [
    ("NAV-Q01", _q01_plan_rows(), 0, ("arrived", "collision", "tape_err_m", "amcl_err_m")),
    ("NAV-Q02", _q02_plan_rows(), 4, (
        "collision", "outcome", "blocked_report_sec", "nav2_recovery_count",
        "node_retry_count", "nav_version", "dock_return", "case_type")),
    ("NAV-Q03", _q03_real_rows(), 0, (
        "mode", "version", "trial_type", "item_zone", "found", "total_coverage_pct",
        "rooms_coverage_pct", "lobby_coverage_pct", "makespan_sec", "min_robot_sep_m",
        "room_dual_entry_count", "infinite_loop_count", "deadlock_count", "collision")),
    ("NAV-Q03", _q03_real_rows(), 2, ("stop_response_sec", "collision", "deadlock_count")),
])
def test_missing_measurement_never_passes(
    tmp_path: Path, test_id: str, rows: list[dict], index: int, keys: tuple,
) -> None:
    """판정에 필요한 칸을 하나라도 비우면 미측정으로 실패하고 경고에 열 이름이 남는다."""
    for key in keys:
        broken = [dict(row) for row in rows]
        broken[index][key] = ""
        result = _evaluate(tmp_path, test_id, broken)
        assert not result["overall_pass"]
        assert "missing_measurements" in _failed(result), key
        assert any(key in warning for warning in result["warnings"])


@pytest.mark.parametrize("value", ["nan", "inf", "-1"])
def test_invalid_number_is_missing(tmp_path: Path, value: str) -> None:
    """nan, 무한대, 음수는 측정값으로 인정하지 않는다."""
    rows = _q02_plan_rows()
    rows[4]["blocked_report_sec"] = value
    assert "missing_measurements" in _failed(_evaluate(tmp_path, "NAV-Q02", rows))


def test_readme_analysis_command_is_runnable(tmp_path: Path) -> None:
    """README의 분석 명령을 실제 경로로 바꿔 main()에 넘기면 세 시험이 모두 실행된다."""
    readme = (Path(mod.__file__).parent / "README.md").read_text(encoding="utf-8")
    joined = readme.replace("\\\n", " ")  # 줄바꿈으로 나눈 명령을 합친다
    lines = [line for line in joined.splitlines() if "analyze_part1_metrics.py --" in
             " ".join(line.split())]  # 분석 명령만 고른다
    assert len(lines) == 3
    rows = {"NAV-Q01": _q01_plan_rows(), "NAV-Q02": _q02_plan_rows(), "NAV-Q03": _q03_real_rows()}
    for line in lines:
        args = line.split()[2:]  # python3와 스크립트 경로를 뺀다
        test_id = args[args.index("--test-id") + 1]
        template = args[args.index("--csv") + 1].strip("<>")  # README의 CSV 이름
        source = _from_dicts(tmp_path / template, template, rows.pop(test_id))
        args[args.index("--csv") + 1] = str(source)
        args[args.index("--out-dir") + 1] = str(tmp_path / "analysis")
        assert mod.main(args) == 0
    assert not rows  # 세 시험을 모두 안내한다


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

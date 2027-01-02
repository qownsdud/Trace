#!/usr/bin/env python3
"""파트 1 정량 검증 CSV(NAV-Q01/Q02/Q03) 통계 집계·합격 판정·발표용 PNG 그래프 생성 도구.

기준 SSOT: experiments/criteria/01_navigation.md (v0.2)
주의:
- matplotlib은 헤드리스 안전을 위해 Agg 백엔드를 강제한다.
- 시스템 한글 TTF 미설치 환경에서도 글자가 깨지지 않도록 차트 텍스트는 영문 라벨을 사용한다.
- Markdown 요약표는 한글로 생성한다.
- 판정에 필요한 칸이 비었거나 계획한 회차가 빠지면 합격으로 처리하지 않는다.
"""

from __future__ import annotations

import argparse
import csv
from collections import Counter
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import matplotlib

# 화면 없는 환경에서도 안전하게 PNG를 저장한다.
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# experiments/criteria/01_navigation.md v0.2 합격 기준 상수(SSOT).
CRITERIA_V02: Dict[str, Dict[str, float]] = {
    "NAV-Q01": {
        "tape_mean_max_m": 0.25,
        "tape_max_m": 0.35,
        "amcl_mean_max_m": 0.25,
        "amcl_max_m": 0.28,
        "success_rate_per_robot_min": 1.0,  # 6/6회
        "success_rate_total_min": 1.0,  # 6/6회
        "collisions_max": 0.0,
    },
    "NAV-Q02": {
        "collisions_max": 0.0,
        "case_a_avoid_rate_min": 1.0,  # 3/3회
        "case_b_blocked_report_rate_min": 1.0,  # 4/4회
        "case_b_report_p95_max_sec": 90.0,
        "case_b_report_max_sec": 120.0,
        "nav2_recovery_max": 6.0,
        "node_retry_max": 3.0,  # main 래퍼 한도(NAV-F06)
        "node_retry_max_optimized": 2.0,  # 최적화본 한도(NAV-F06)
    },
    "NAV-Q03": {
        "v2_total_cov_min_pct": 85.0,
        "v2_rooms_cov_min_pct": 85.0,
        "v2_lobby_cov_min_pct": 80.0,
        "cov_gain_min_pp": 40.0,
        "v2_find_rate_min": 1.0,
        "min_robot_sep_m": 0.60,
        "room_dual_entry_max": 0.0,
        "makespan_max_sec": 300.0,
        "infinite_loop_max": 0.0,
        "collisions_max": 0.0,
        "deadlock_max": 0.0,
        "stop_response_max_sec": 3.0,
    },
}

# v0.2 문서에서 정한 시험별 최소 회차. 키는 회차 구분, 값은 필요한 횟수다.
PLAN_Q01 = {
    (robot, point): 1
    for robot, points in (
        ("robot1", ("zone_a_wp1", "zone_a_safe", "dock_robot1")),
        ("robot2", ("zone_b_wp1", "zone_b_safe", "dock_robot2")),
    )
    for point in points
}
PLAN_Q02 = {
    ("A", "robot1"): 2, ("A", "robot2"): 1,
    ("B", "robot1"): 2, ("B", "robot2"): 2,
    "T7b": 1,  # 완전 차단 4회 가운데 도크 복귀 1회
}
PLAN_Q03 = {"find_room": 1, "find_lobby": 1, "preempt": 1}
# 물건을 둔 구역의 구분(zones.yaml의 방과 coverage_grid.LOBBY_ZONE_ID).
_ITEM_ZONES = {"zone_a": "find_room", "zone_b": "find_room", "zone_c": "find_room",
               "zone_lobby": "find_lobby"}

# 참으로 해석하는 문자열 목록(소문자 비교).
_TRUE_WORDS = {"true", "1", "yes", "y", "pass"}
# 거짓으로 해석하는 문자열 목록. 두 목록에 없는 값과 빈 칸은 미측정이다.
_FALSE_WORDS = {"false", "0", "no", "n", "fail"}
# 부동소수 합산 오차를 허용하는 비교 여유값.
_EPS = 1e-9


def _read_rows(csv_path: Path, required: Sequence[str]) -> List[Dict[str, str]]:
    """CSV를 읽어 공백을 제거한 행 목록을 반환한다(필수 열이 없으면 ValueError)."""
    with Path(csv_path).open(encoding="utf-8-sig", newline="") as stream:  # 엑셀 BOM 허용
        reader = csv.DictReader(stream)  # 헤더 기반 읽기
        missing = [n for n in required if n not in (reader.fieldnames or [])]  # 누락 열
        if missing:  # 열이 빠지면 충돌 0건 같은 거짓 판정이 생기므로 중단
            raise ValueError(f"CSV 필수 열 누락: {missing}")
        return [  # 각 칸의 앞뒤 공백 제거
            {key: (value or "").strip() for key, value in row.items() if key is not None}
            for row in reader
        ]


def _flag(text: str) -> bool:
    """참/거짓 문자열을 bool로 바꾼다."""
    return text.strip().lower() in _TRUE_WORDS  # 대소문자 무시


def _number(text: str) -> Optional[float]:
    """측정값을 수치로 바꾼다. 빈 칸, 음수, nan, inf는 미측정(None)이며 숫자가 아니면 ValueError."""
    if text == "":  # 빈 칸
        return None
    value = float(text)  # 형식 오류는 호출자에게 알린다
    return value if math.isfinite(value) and value >= 0 else None


def _numbers(rows: Sequence[dict], key: str) -> List[float]:
    """지정한 열에서 측정한 수치만 모은다(빠진 칸은 _missing_check가 실패로 판정한다)."""
    values = [_number(row.get(key, "")) for row in rows]  # 행별 수치
    return [value for value in values if value is not None]


def _missing(rows: Sequence[dict], flags: Sequence[str] = (), numbers: Sequence[str] = (),
             choices: Optional[Dict[str, Sequence[str]]] = None) -> List[str]:
    """판정에 필요한데 기록되지 않았거나 해석할 수 없는 칸을 찾는다.

    입력: 행 목록, 참/거짓 열, 수치 열, 정해진 값만 허용하는 열과 그 값(소문자).
    출력: '회차 N: 열 이름' 목록.
    """
    found = []  # 빠진 칸
    for row in rows:
        bad = [k for k in flags if row[k].lower() not in _TRUE_WORDS | _FALSE_WORDS]
        bad += [k for k in numbers if _number(row[k]) is None]
        bad += [k for k, allowed in (choices or {}).items() if row[k].lower() not in allowed]
        found += [f"회차 {row['trial'] or '?'}: {key}" for key in bad]
    return found


def _missing_check(missing: Sequence[str], warnings: List[str]) -> dict:
    """빠진 측정값이 하나라도 있으면 실패하는 판정 항목을 만들고 위치를 경고에 적는다."""
    unique = list(dict.fromkeys(missing))  # 같은 칸의 중복 제거
    if unique:
        warnings.append("판정에 필요한 값이 없거나 잘못됐습니다: " + ", ".join(unique))
    return _check("missing_measurements", float(len(unique)), 0.0)


def _plan_check(plan: dict, observed: Counter, warnings: List[str]) -> dict:
    """v0.2의 최소 회차를 모두 채웠는지 판정하고 부족한 회차를 경고에 적는다."""
    short = {key: need - observed[key] for key, need in plan.items() if observed[key] < need}
    if short:
        names = [f"{'/'.join(key) if isinstance(key, tuple) else key} {count}회"
                 for key, count in short.items()]  # 부족한 회차 이름
        warnings.append("표본이 v0.2 기준 반복 횟수보다 적습니다: " + ", ".join(names))
    return _check("planned_trials_missing", float(sum(short.values())), 0.0)


def _mean(values: Sequence[float]) -> Optional[float]:
    """평균을 계산한다(값이 없으면 None)."""
    return sum(values) / len(values) if values else None


def _std(values: Sequence[float]) -> float:
    """표본 표준편차를 계산한다(2개 미만이면 0.0)."""
    return float(np.std(values, ddof=1)) if len(values) > 1 else 0.0


def _p95(values: Sequence[float]) -> Optional[float]:
    """최근접 순위 P95를 계산한다(값이 없으면 None)."""
    return nearest_rank_percentile(values, 95.0) if values else None


def _max(values: Sequence[float]) -> Optional[float]:
    """최댓값을 반환한다(값이 없으면 None)."""
    return max(values) if values else None


def _check(name: str, actual: Optional[float], threshold: float, at_least: bool = False) -> dict:
    """판정 항목 하나를 만든다(측정값이 없으면 실패, at_least면 하한 기준)."""
    if actual is None:  # 미측정은 통과로 보지 않음
        passed = False
    elif at_least:  # 기준 이상이어야 통과
        passed = actual >= threshold - _EPS
    else:  # 기준 이하여야 통과
        passed = actual <= threshold + _EPS
    return {"name": name, "passed": passed, "actual": actual, "threshold": threshold}


def _finish(result: dict) -> dict:
    """행 유무와 개별 판정을 합쳐 전체 판정을 확정한다."""
    if not result["rows"]:  # 데이터가 없으면 경고 후 실패
        result["warnings"].append("CSV에 데이터 행이 없습니다.")
    result["overall_pass"] = bool(result["rows"]) and all(c["passed"] for c in result["checks"])
    return result


def nearest_rank_percentile(values: Sequence[float], pct: float) -> float:
    """최근접 순위(nearest-rank) 방식으로 백분위수를 계산한다.

    입력: values(수치 목록), pct(0~100 사이 백분위수).
    출력: 해당 백분위수 float.
    주의: 빈 목록이면 ValueError, pct가 0~100 밖이면 ValueError를 낸다.
    """
    if not values:  # 빈 목록은 계산 불가
        raise ValueError("values가 비어 있습니다.")
    if pct < 0 or pct > 100:  # 백분위수 범위 확인
        raise ValueError("pct는 0~100이어야 합니다.")
    ordered = sorted(values)  # 오름차순 정렬
    if pct == 0:  # 0%는 최솟값
        return float(ordered[0])
    return float(ordered[math.ceil(pct / 100.0 * len(ordered)) - 1])  # 최근접 순위


def wilson_lower_bound(successes: int, trials: int, z: float = 1.959964) -> float:
    """이항 성공률의 Wilson score 신뢰구간 하한(기본 95%)을 계산한다.

    입력: successes(성공 횟수), trials(전체 시도 횟수), z(임계값).
    출력: 0.0~1.0 사이의 하한값 float.
    주의: trials <= 0이면 0.0을 반환하고, successes 범위가 잘못되면 ValueError를 낸다.
    """
    if trials <= 0:  # 시도가 없으면 하한 0
        return 0.0
    if successes < 0 or successes > trials:  # 성공 횟수 범위 확인
        raise ValueError("successes는 0 이상 trials 이하여야 합니다.")
    ratio = successes / trials  # 관측 성공률
    z2 = z * z  # 임계값 제곱
    center = ratio + z2 / (2 * trials)  # 보정 중심
    margin = z * math.sqrt(ratio * (1 - ratio) / trials + z2 / (4 * trials * trials))  # 오차 폭
    lower = (center - margin) / (1 + z2 / trials)  # Wilson 하한
    return min(1.0, max(0.0, lower))  # 0~1 범위로 제한


def evaluate_nav_q01(csv_path: Path) -> dict:
    """NAV-Q01 목표점 도착 정확도 CSV를 집계하고 CRITERIA_V02로 판정한다.

    입력: nav_q01_goal_accuracy.csv 경로.
    출력: overall_pass, counts, per_robot, per_point_std, metrics, checks, rows 요약 딕셔너리.
    주의: 도착 실패·충돌 시도도 분모에 포함한다. 도착한 회차의 오차나 충돌 여부가 비면 실패하며,
          이동 시간은 참고 기록이라 판정하지 않는다.
    """
    limit = CRITERIA_V02["NAV-Q01"]  # Q01 합격 기준
    rows = _read_rows(csv_path, (  # 판정에 쓰는 필수 열
        "trial", "robot_id", "point_id", "amcl_err_m", "tape_err_m", "travel_sec", "arrived", "collision"))
    collisions = sum(_flag(r["collision"]) for r in rows)  # 충돌 횟수

    def _success(row: dict) -> bool:
        """접촉 없이 도착한 시도인지 확인한다."""
        return _flag(row["arrived"]) and not _flag(row["collision"])

    per_robot: Dict[str, dict] = {}  # 로봇별 성공 통계
    for robot in sorted({r["robot_id"] for r in rows}):
        group = [r for r in rows if r["robot_id"] == robot]  # 해당 로봇 시도
        success = sum(_success(r) for r in group)  # 성공 횟수
        per_robot[robot] = {
            "successes": success,  # 성공 횟수
            "trials": len(group),  # 전체 시도(실패 포함)
            "rate": success / len(group),  # 성공률
            "wilson_lower": wilson_lower_bound(success, len(group)),  # 95% 하한
        }
    per_point_std = {  # 지점별 실측 오차 표본 표준편차
        point: _std(_numbers([r for r in rows if r["point_id"] == point], "tape_err_m"))
        for point in sorted({r["point_id"] for r in rows})
    }
    tape = _numbers(rows, "tape_err_m")  # 줄자 오차
    amcl = _numbers(rows, "amcl_err_m")  # AMCL 오차
    travel = _numbers(rows, "travel_sec")  # 이동 시간
    metrics = {
        "tape_mean_m": _mean(tape),  # 실측 평균
        "tape_std_m": _std(tape) if tape else None,  # 실측 표준편차
        "tape_p95_m": _p95(tape),  # 실측 P95
        "tape_max_m": _max(tape),  # 실측 최대
        "amcl_mean_m": _mean(amcl),  # AMCL 평균
        "amcl_max_m": _max(amcl),  # AMCL 최대
        "travel_mean_sec": _mean(travel),  # 이동 시간 평균
        "travel_p95_sec": _p95(travel),  # 이동 시간 P95
        "travel_max_sec": _max(travel),  # 이동 시간 최대
    }
    successes = sum(_success(r) for r in rows)  # 합계 성공 횟수
    checks = [
        _check("tape_mean_m", metrics["tape_mean_m"], limit["tape_mean_max_m"]),
        _check("tape_max_m", metrics["tape_max_m"], limit["tape_max_m"]),
        _check("amcl_mean_m", metrics["amcl_mean_m"], limit["amcl_mean_max_m"]),
        _check("amcl_max_m", metrics["amcl_max_m"], limit["amcl_max_m"]),
        _check("collisions", float(collisions), limit["collisions_max"]),
        _check("success_rate_total", successes / len(rows) if rows else None,
               limit["success_rate_total_min"], at_least=True),
    ]
    checks += [  # 로봇별 성공률 판정
        _check(f"success_rate_{robot}", stat["rate"],
               limit["success_rate_per_robot_min"], at_least=True)
        for robot, stat in per_robot.items()
    ]
    warnings: List[str] = []  # 실패한 판정의 설명
    missing = _missing(rows, flags=("arrived", "collision"))  # 모든 회차에 필요
    missing += _missing(  # 도착한 회차는 두 오차를 모두 재야 한다
        [r for r in rows if _flag(r["arrived"])], numbers=("tape_err_m", "amcl_err_m"))
    checks += [
        _missing_check(missing, warnings),
        _plan_check(PLAN_Q01, Counter((r["robot_id"], r["point_id"]) for r in rows), warnings),
    ]
    return _finish({
        "counts": {"trials": len(rows), "successes": successes, "collisions": collisions},
        "per_robot": per_robot,
        "per_point_std": per_point_std,
        "metrics": metrics,
        "checks": checks,
        "warnings": warnings,
        "rows": rows,
    })


def evaluate_nav_q02(csv_path: Path) -> dict:
    """NAV-Q02 경로 차단 대응 CSV(케이스 A/B)를 집계하고 CRITERIA_V02로 판정한다.

    입력: nav_q02_path_blocked.csv 경로.
    출력: overall_pass, counts, case_a, case_b, checks, rows 요약 딕셔너리.
    주의: case_type은 대소문자 구분 없이 A/B로 정규화하고 충돌 1건 이상이면 즉시 FAIL 처리한다.
          노드 재시도 한도는 nav_version(main 3회, optimized 2회)에 따라 따로 판정한다.
    """
    limit = CRITERIA_V02["NAV-Q02"]  # Q02 합격 기준
    rows = _read_rows(csv_path, (  # 판정에 쓰는 필수 열
        "trial", "robot_id", "nav_version", "case_type", "dock_return", "collision", "outcome",
        "blocked_report_sec", "nav2_recovery_count", "node_retry_count"))
    rows_a = [r for r in rows if r["case_type"].upper() == "A"]  # 부분 차단
    rows_b = [r for r in rows if r["case_type"].upper() == "B"]  # 완전 차단
    collisions = sum(_flag(r["collision"]) for r in rows)  # 전체 충돌 횟수

    def _case(group: List[dict], outcomes: set) -> dict:
        """허용 결과이면서 비충돌인 시도를 성공으로 집계한다."""
        success = sum(  # 성공 횟수
            r["outcome"].upper() in outcomes and not _flag(r["collision"]) for r in group)
        return {
            "successes": success,  # 성공 횟수
            "trials": len(group),  # 시도 횟수
            "rate": success / len(group) if group else None,  # 성공률
        }

    case_a = _case(rows_a, {"AVOIDED", "STOPPED", "COMPLETED", "ARRIVED", "DETOURED"})
    case_b = _case(rows_b, {"STATUS_BLOCKED", "BLOCKED"})
    times = _numbers(rows_b, "blocked_report_sec")  # 차단 보고 시간
    case_b.update({
        "report_mean_sec": _mean(times),  # 평균
        "report_p95_sec": _p95(times),  # P95
        "report_max_sec": _max(times),  # 최대
        "nav2_recovery_max": _max(_numbers(rows_b, "nav2_recovery_count")),  # 복구 최대
        "node_retry_max": _max(_numbers(rows_b, "node_retry_count")),  # 재시도 최대
    })
    checks = [
        _check("collisions", float(collisions), limit["collisions_max"]),
        _check("case_a_avoid_rate", case_a["rate"],
               limit["case_a_avoid_rate_min"], at_least=True),
        _check("case_b_blocked_report_rate", case_b["rate"],
               limit["case_b_blocked_report_rate_min"], at_least=True),
        _check("case_b_report_p95_sec", case_b["report_p95_sec"],
               limit["case_b_report_p95_max_sec"]),
        _check("case_b_report_max_sec", case_b["report_max_sec"],
               limit["case_b_report_max_sec"]),
        _check("nav2_recovery_max", case_b["nav2_recovery_max"], limit["nav2_recovery_max"]),
    ]
    for version, name in (("main", "node_retry_max"), ("optimized", "node_retry_max_optimized")):
        group = [r for r in rows_b if r["nav_version"].lower() == version]  # 같은 한도의 회차
        if group:  # 시험하지 않은 버전은 판정하지 않는다
            checks.append(_check(name, _max(_numbers(group, "node_retry_count")), limit[name]))
    warnings: List[str] = []  # 실패한 판정의 설명
    if len(rows_a) + len(rows_b) != len(rows):  # A/B가 아닌 행 존재
        warnings.append("case_type이 A/B가 아닌 행은 성공률 집계에서 제외했습니다.")
    missing = _missing(rows, flags=("collision",), choices={"case_type": ("a", "b")})
    missing += [f"회차 {r['trial'] or '?'}: outcome" for r in rows if not r["outcome"]]
    missing += _missing(  # 완전 차단 회차는 보고 시간과 재시도 횟수가 모두 필요하다
        rows_b, flags=("dock_return",),
        numbers=("blocked_report_sec", "nav2_recovery_count", "node_retry_count"),
        choices={"nav_version": ("main", "optimized")})
    observed = Counter((r["case_type"].upper(), r["robot_id"]) for r in rows)  # 로봇별 회차
    observed["T7b"] = sum(_flag(r["dock_return"]) for r in rows_b)  # 도크 복귀 차단
    checks += [
        _missing_check(missing, warnings),
        _plan_check(PLAN_Q02, observed, warnings),
    ]
    return _finish({
        "counts": {"trials": len(rows), "collisions": collisions},
        "case_a": case_a,
        "case_b": case_b,
        "checks": checks,
        "warnings": warnings,
        "rows": rows,
    })


def evaluate_nav_q03(csv_path: Path) -> dict:
    """NAV-Q03 실물 회귀 시험(2차 방식)과 선택적인 1차 비교 CSV를 CRITERIA_V02로 판정한다.

    입력: nav_q03_coverage_compare.csv 경로. 2차 행은 trial_type(find 발견, preempt 선점)을 적는다.
    출력: overall_pass, v1, v2, improvement_pp, checks, rows 요약 딕셔너리.
    주의: version이 '1st'/'v1' 포함이면 1차, '2nd'/'v2' 포함이면 2차로 묶는다.
          발견율과 커버리지는 발견 회차만, 정지 응답은 선점 회차만, 안전 지표는 모두 집계한다.
          1차 행이 없으면 개선폭을 판정하지 않고, sim과 real이 섞이면 개선폭 없이 실패한다.
    """
    limit = CRITERIA_V02["NAV-Q03"]  # Q03 합격 기준
    rows = _read_rows(csv_path, (  # 판정에 쓰는 필수 열
        "trial", "mode", "version", "trial_type", "item_zone", "found", "total_coverage_pct",
        "rooms_coverage_pct", "lobby_coverage_pct", "makespan_sec", "min_robot_sep_m",
        "room_dual_entry_count", "infinite_loop_count", "deadlock_count", "stop_response_sec",
        "collision"))

    def _group(words: Sequence[str]) -> List[dict]:
        """version 문자열에 지정 단어가 포함된 행을 모은다."""
        return [r for r in rows if any(w in r["version"].lower() for w in words)]

    def _kind(row: dict) -> str:
        """회차 종류(find 또는 preempt)를 소문자로 반환한다."""
        return row["trial_type"].lower()

    def _summary(group: List[dict]) -> dict:
        """한 버전의 커버리지·발견·안전·시간 지표를 집계한다."""
        finds = [r for r in group if _kind(r) != "preempt"]  # 선점 회차는 물건을 찾지 않는다
        found = sum(_flag(r["found"]) for r in finds)  # 발견 성공 횟수
        separations = _numbers(group, "min_robot_sep_m")  # 로봇 간 이격
        dual = _numbers(group, "room_dual_entry_count")  # 방 동시 진입
        loops = _numbers(group, "infinite_loop_count")  # 무한 루프
        deadlocks = _numbers(group, "deadlock_count")  # 교착
        return {
            "trials": len(group),  # 시도 횟수
            "find_trials": len(finds),  # 발견 회차 수
            "found": found,  # 발견 횟수
            "find_rate": found / len(finds) if finds else None,  # 발견율
            "total_coverage_pct": _mean(_numbers(finds, "total_coverage_pct")),  # 전체 평균
            "rooms_coverage_pct": _mean(_numbers(finds, "rooms_coverage_pct")),  # 방 평균
            "lobby_coverage_pct": _mean(_numbers(finds, "lobby_coverage_pct")),  # 로비 평균
            "min_robot_sep_m": min(separations) if separations else None,  # 최소 이격
            "room_dual_entry_count": sum(dual) if dual else None,  # 동시 진입 합
            "infinite_loop_count": sum(loops) if loops else None,  # 루프 합
            "deadlock_count": sum(deadlocks) if deadlocks else None,  # 교착 합
            "stop_response_max_sec": _max(_numbers(  # 선점 정지 응답 최대
                [r for r in group if _kind(r) == "preempt"], "stop_response_sec")),
            "collisions": float(sum(_flag(r["collision"]) for r in group)) if group else None,
            "makespan_max_sec": _max(_numbers(group, "makespan_sec")),  # 최대 완료 시간
        }

    rows_v1, rows_v2 = _group(("1st", "v1")), _group(("2nd", "v2"))  # 버전 분리
    v1, v2 = _summary(rows_v1), _summary(rows_v2)  # 버전별 집계
    modes = {r["mode"].lower() for r in rows}  # 시뮬레이션과 실물 구분
    gain = None  # 한쪽이 없거나 sim과 real이 섞이면 개선폭 미산출
    if (len(modes) == 1 and v1["total_coverage_pct"] is not None
            and v2["total_coverage_pct"] is not None):
        gain = v2["total_coverage_pct"] - v1["total_coverage_pct"]  # 퍼센트포인트 차이
    checks = [
        _check("v2_total_coverage_pct", v2["total_coverage_pct"],
               limit["v2_total_cov_min_pct"], at_least=True),
        _check("v2_rooms_coverage_pct", v2["rooms_coverage_pct"],
               limit["v2_rooms_cov_min_pct"], at_least=True),
        _check("v2_lobby_coverage_pct", v2["lobby_coverage_pct"],
               limit["v2_lobby_cov_min_pct"], at_least=True),
        _check("v2_find_rate", v2["find_rate"], limit["v2_find_rate_min"], at_least=True),
        _check("v2_min_robot_sep_m", v2["min_robot_sep_m"],
               limit["min_robot_sep_m"], at_least=True),
        _check("v2_room_dual_entry", v2["room_dual_entry_count"], limit["room_dual_entry_max"]),
        _check("v2_infinite_loop", v2["infinite_loop_count"], limit["infinite_loop_max"]),
        _check("v2_collisions", v2["collisions"], limit["collisions_max"]),
        _check("v2_deadlock", v2["deadlock_count"], limit["deadlock_max"]),
        _check("v2_makespan_max_sec", v2["makespan_max_sec"], limit["makespan_max_sec"]),
        _check("v2_stop_response_max_sec", v2["stop_response_max_sec"],
               limit["stop_response_max_sec"]),
        _check("mixed_modes", float(max(0, len(modes) - 1)), 0.0),  # sim과 real 분리
    ]
    if rows_v1:  # 1차 실물은 계획에 없으므로 비교 행이 있을 때만 판정한다
        checks.append(
            _check("coverage_gain_pp", gain, limit["cov_gain_min_pp"], at_least=True))
    warnings: List[str] = []  # 실패한 판정의 설명
    if {"sim", "real"} <= modes:  # 시뮬·실물 혼재
        warnings.append("sim과 real 데이터가 섞여 있습니다. 분리해서 다시 집계하세요.")
    missing = _missing(rows, choices={"mode": ("sim", "real")})
    missing += [f"회차 {r['trial'] or '?'}: version" for r in rows
                if (r in rows_v1) == (r in rows_v2)]  # 1차/2차로 구분할 수 없는 행
    missing += _missing(rows_v1, numbers=("total_coverage_pct",))  # 개선폭 계산용
    missing += _missing(  # 2차 회차의 공통 안전·시간 지표
        rows_v2, flags=("collision",), choices={"trial_type": ("find", "preempt")},
        numbers=("makespan_sec", "min_robot_sep_m", "room_dual_entry_count",
                 "infinite_loop_count", "deadlock_count"))
    missing += _missing(  # 발견 회차의 결과
        [r for r in rows_v2 if _kind(r) == "find"], flags=("found",),
        numbers=("total_coverage_pct", "rooms_coverage_pct", "lobby_coverage_pct"),
        choices={"item_zone": tuple(_ITEM_ZONES)})
    missing += _missing(  # 선점 회차의 결과
        [r for r in rows_v2 if _kind(r) == "preempt"], numbers=("stop_response_sec",))
    observed = Counter(  # 실물 2차 회차만 계획 횟수에 넣는다
        "preempt" if _kind(r) == "preempt" else _ITEM_ZONES.get(r["item_zone"].lower())
        for r in rows_v2 if r["mode"].lower() == "real" and _kind(r) in ("find", "preempt"))
    checks += [
        _missing_check(missing, warnings),
        _plan_check(PLAN_Q03, observed, warnings),
    ]
    return _finish({
        "v1": v1,
        "v2": v2,
        "improvement_pp": gain,
        "checks": checks,
        "warnings": warnings,
        "rows": rows,
    })


def plot_nav_q01(result: dict, out_path: Path) -> Path:
    """NAV-Q01 결과 그래프(지점별 실측/AMCL 오차 막대 + 오차 분포 박스플롯)를 영문 라벨 PNG로 저장한다.

    입력: evaluate_nav_q01() 결과, 저장할 PNG 경로.
    출력: 저장된 PNG Path.
    """
    limit = CRITERIA_V02["NAV-Q01"]  # 기준선 값
    rows = result["rows"]  # 원본 행
    points = list(result["per_point_std"])  # 지점 순서
    fig, (left, right) = plt.subplots(1, 2, figsize=(13, 5))  # 2패널
    index = np.arange(len(points))  # 막대 위치
    for offset, key, label in ((-0.2, "tape_err_m", "Tape"), (0.2, "amcl_err_m", "AMCL")):
        means = [  # 지점별 평균(값이 없으면 빈 막대)
            _mean(_numbers([r for r in rows if r["point_id"] == p], key)) or 0.0 for p in points]
        left.bar(index + offset, means, 0.4, label=label)  # 지점별 오차 막대
    left.set_xticks(index, points, rotation=45, ha="right")  # 지점 이름
    left.set_title("Mean arrival error by point")  # 왼쪽 제목
    left.set_xlabel("Point")  # X축
    samples = [_numbers(rows, "tape_err_m"), _numbers(rows, "amcl_err_m")]  # 분포 데이터
    right.boxplot([s or [float("nan")] for s in samples])  # 오차 분포
    right.set_xticks([1, 2], ["Tape", "AMCL"])  # 분포 이름
    right.set_title("Arrival error distribution")  # 오른쪽 제목
    lines = (  # 기준선 키, 범례 이름, 색
        ("tape_mean_max_m", "Mean limit", "green"),
        ("tape_max_m", "Max limit", "red"),
    )
    for axis in (left, right):  # 두 패널에 기준선 표시
        for key, label, color in lines:
            axis.axhline(limit[key], linestyle="--", color=color,
                         label=f"{label} {limit[key]:.2f} m")
        axis.set_ylabel("Error (m)")  # Y축
        axis.legend(fontsize=8)  # 범례
    out_path.parent.mkdir(parents=True, exist_ok=True)  # 저장 폴더 생성
    fig.tight_layout()  # 겹침 방지
    fig.savefig(out_path, dpi=150)  # PNG 저장
    plt.close(fig)  # 메모리 해제
    return out_path


def plot_nav_q02(result: dict, out_path: Path) -> Path:
    """NAV-Q02 결과 그래프(케이스별 성공률 + 케이스 B 차단 보고 시간 및 재시도 분포)를 영문 라벨 PNG로 저장한다.

    입력: evaluate_nav_q02() 결과, 저장할 PNG 경로.
    출력: 저장된 PNG Path.
    """
    limit = CRITERIA_V02["NAV-Q02"]  # 기준선 값
    rows_b = [r for r in result["rows"] if r["case_type"].upper() == "B"]  # 완전 차단 행
    fig, (left, right) = plt.subplots(1, 2, figsize=(13, 5))  # 2패널
    rates = [(result[key]["rate"] or 0.0) * 100 for key in ("case_a", "case_b")]  # 성공률(%)
    left.bar(["Case A (avoid/stop)", "Case B (blocked report)"], rates)  # 케이스별 막대
    for x, key, color in ((0, "case_a_avoid_rate_min", "orange"),
                          (1, "case_b_blocked_report_rate_min", "red")):
        left.hlines(limit[key] * 100, x - 0.4, x + 0.4, colors=color, linestyles="--",
                    label=f"Limit {limit[key] * 100:.0f}%")  # 케이스별 기준선
    left.set_ylim(0, 110)  # 퍼센트 범위
    left.set_title("Success rate by case")  # 왼쪽 제목
    left.set_ylabel("Success rate (%)")  # Y축
    left.legend(loc="lower right", fontsize=8)  # 범례
    index = np.arange(1, len(rows_b) + 1)  # 케이스 B 시도 번호
    times = [float(r["blocked_report_sec"] or "nan") for r in rows_b]  # 보고 시간
    right.bar(index, times, label="Report time")  # 시도별 보고 시간
    for key, label, color in (("case_b_report_p95_max_sec", "P95 limit", "orange"),
                              ("case_b_report_max_sec", "Max limit", "red")):
        right.axhline(limit[key], linestyle="--", color=color,
                      label=f"{label} {limit[key]:.0f} s")  # 시간 기준선
    counts = right.twinx()  # 재시도 횟수용 보조 축
    for key, label, marker in (("nav2_recovery_count", "Nav2 recoveries", "o"),
                               ("node_retry_count", "Node retries", "x")):
        counts.plot(index, [float(r[key] or "nan") for r in rows_b], marker,
                    color="black", label=label)  # 시도별 횟수
    counts.set_ylim(0, limit["nav2_recovery_max"] + 3)  # 횟수 범위
    counts.set_ylabel("Count")  # 보조 Y축
    right.set_title("Case B report time and retries")  # 오른쪽 제목
    right.set_xlabel("Case B trial")  # X축
    right.set_ylabel("Time to STATUS_BLOCKED (s)")  # Y축
    right.legend(loc="upper left", fontsize=8)  # 시간 범례
    counts.legend(loc="upper right", fontsize=8)  # 횟수 범례
    out_path.parent.mkdir(parents=True, exist_ok=True)  # 저장 폴더 생성
    fig.tight_layout()  # 겹침 방지
    fig.savefig(out_path, dpi=150)  # PNG 저장
    plt.close(fig)  # 메모리 해제
    return out_path


def plot_nav_q03(result: dict, out_path: Path) -> Path:
    """NAV-Q03 결과 그래프(1차 vs 2차 구역별 커버리지 막대 + 발견율/완료시간 비교)를 영문 라벨 PNG로 저장한다.

    입력: evaluate_nav_q03() 결과, 저장할 PNG 경로.
    출력: 저장된 PNG Path.
    """
    limit = CRITERIA_V02["NAV-Q03"]  # 기준선 값
    versions = (("v1", "1st"), ("v2", "2nd"))  # 결과 키와 표시 이름
    fig, (left, right) = plt.subplots(1, 2, figsize=(13, 5))  # 2패널
    keys = ("total_coverage_pct", "rooms_coverage_pct", "lobby_coverage_pct")  # 구역 지표
    index = np.arange(len(keys))  # 막대 위치
    for offset, (version, label) in zip((-0.2, 0.2), versions):
        left.bar(index + offset, [result[version][k] or 0.0 for k in keys], 0.4,
                 label=label)  # 버전별 커버리지
    left.set_xticks(index, ["Total", "Rooms", "Lobby"])  # 구역 이름
    left.axhline(limit["v2_total_cov_min_pct"], linestyle="--", color="red",
                 label="Total/Rooms limit 85%")  # 전체·방 기준선
    left.axhline(limit["v2_lobby_cov_min_pct"], linestyle="--", color="orange",
                 label="Lobby limit 80%")  # 로비 기준선
    left.set_ylim(0, 110)  # 퍼센트 범위
    left.set_title("Floor coverage: 1st vs 2nd")  # 왼쪽 제목
    left.set_ylabel("Coverage (%)")  # Y축
    left.legend(fontsize=8)  # 범례
    names = [  # 발견율을 함께 표시하는 축 이름
        f"{label}\nfind rate {(result[v]['find_rate'] or 0.0) * 100:.0f}%"
        for v, label in versions]
    right.bar(names, [result[v]["makespan_max_sec"] or 0.0 for v, _ in versions])  # 완료 시간
    right.axhline(limit["makespan_max_sec"], linestyle="--", color="red",
                  label="2nd limit 300 s")  # 완료 시간 기준선
    right.set_title("Max makespan and find rate")  # 오른쪽 제목
    right.set_ylabel("Makespan (s)")  # Y축
    right.legend(fontsize=8)  # 범례
    out_path.parent.mkdir(parents=True, exist_ok=True)  # 저장 폴더 생성
    fig.tight_layout()  # 겹침 방지
    fig.savefig(out_path, dpi=150)  # PNG 저장
    plt.close(fig)  # 메모리 해제
    return out_path


def render_markdown_summary(test_id: str, result: dict) -> str:
    """평가 결과 딕셔너리를 한글 Markdown 판정 요약표로 렌더링한다.

    입력: test_id('NAV-Q01'|'NAV-Q02'|'NAV-Q03'), evaluate_*() 반환 딕셔너리.
    출력: Markdown 문자열.
    """
    def _text(value) -> str:
        """표에 넣을 값을 문자열로 바꾼다."""
        if value is None:  # 측정값 없음
            return "미측정"
        return f"{value:.3f}" if isinstance(value, float) else str(value)

    if test_id == "NAV-Q01":  # 도착 정확도 지표
        table = list(result["metrics"].items())
        table += [  # 로봇별 성공률
            (f"{robot} 성공(횟수/시도, Wilson 95% 하한)",
             f"{s['successes']}/{s['trials']}, {s['wilson_lower']:.3f}")
            for robot, s in result["per_robot"].items()]
        table += [(f"{p} 지점 실측 표준편차(m)", v) for p, v in result["per_point_std"].items()]
    elif test_id == "NAV-Q02":  # 차단 대응 지표
        table = [(f"{case}.{key}", value)
                 for case in ("case_a", "case_b") for key, value in result[case].items()]
    else:  # 탐색 비교 지표
        table = [(f"{ver}.{key}", value)
                 for ver in ("v1", "v2") for key, value in result[ver].items()]
        table.append(("커버리지 개선폭(%p)", result["improvement_pp"]))
    lines = [
        f"# {test_id} 판정 요약", "",  # 제목
        f"- 전체 판정: **{'PASS' if result['overall_pass'] else 'FAIL'}**",
        f"- 데이터 행 수: {len(result['rows'])}", "",
        "## 핵심 지표", "", "| 지표 | 값 |", "|---|---|",
    ]
    lines += [f"| {name} | {_text(value)} |" for name, value in table]  # 지표 행
    lines += ["", "## 판정 항목", "", "| 항목 | 측정값 | 기준 | 판정 |", "|---|---|---|---|"]
    lines += [  # 개별 판정 행
        f"| {c['name']} | {_text(c['actual'])} | {_text(c['threshold'])} | "
        f"{'PASS' if c['passed'] else 'FAIL'} |"
        for c in result["checks"]]
    lines += ["", "## 경고", ""]  # 경고 목록
    lines += [f"- {w}" for w in result["warnings"]] or ["- 없음"]
    return "\n".join(lines) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    """명령행 인자(--test-id, --csv, --out-dir)를 받아 평가·그래프·요약 문서를 생성한다.

    입력: 인자 목록(None이면 sys.argv).
    출력: 종료 코드(정상 완료 0, 입력 오류 1).
    """
    parser = argparse.ArgumentParser(description="파트 1 NAV 시험 CSV 분석")  # 인자 정의
    parser.add_argument("--test-id", required=True, help="NAV-Q01, NAV-Q02, NAV-Q03")
    parser.add_argument("--csv", required=True, type=Path, help="시험 결과 CSV")
    parser.add_argument("--out-dir", required=True, type=Path, help="결과 저장 폴더")
    args = parser.parse_args(argv)  # 인자 해석
    handlers = {  # 시험 ID별 평가·그래프 함수
        "NAV-Q01": (evaluate_nav_q01, plot_nav_q01),
        "NAV-Q02": (evaluate_nav_q02, plot_nav_q02),
        "NAV-Q03": (evaluate_nav_q03, plot_nav_q03),
    }
    test_id = args.test_id.upper()  # 대소문자 허용
    if test_id not in handlers:  # 잘못된 시험 ID
        print(f"알 수 없는 test-id: {args.test_id}")
        return 1
    if not args.csv.is_file():  # CSV 없음
        print(f"CSV 파일이 없습니다: {args.csv}")
        return 1
    evaluate, plot = handlers[test_id]  # 함수 선택
    try:
        result = evaluate(args.csv)  # 집계·판정
    except ValueError as error:  # 열 누락·수치 형식 오류
        print(f"CSV 입력 오류: {error}")
        return 1
    stem = test_id.lower()  # 출력 파일 이름
    plot(result, args.out_dir / f"{stem}.png")  # 그래프 저장(폴더 생성 포함)
    summary = render_markdown_summary(test_id, result)  # 한글 요약
    (args.out_dir / f"{stem}_summary.md").write_text(summary, encoding="utf-8")  # 요약 저장
    print(summary)  # 표준 출력
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

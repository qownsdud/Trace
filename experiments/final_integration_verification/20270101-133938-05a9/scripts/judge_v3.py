#!/usr/bin/env python3
"""TRACE 장애 대응 정량 평가용 개선 판정기 (v3).

기존 run_fault_eval_v2.py의 judge()(v2) 결과와 원시 로그를 전혀 수정하지 않고,
원시 JSON 로그(*.json)를 입력받아 v2의 10가지 타당성 한계를 보완한 지표를 산출한다.

보완된 핵심 판정 원칙:
1. 불완전/손상 로그 분리: 필수 키·타임라인·UI·위치 샘플이 누락되면 INVALID_LOG로 분리한다.
2. 장애 전 실제 이동 확인: 장애 주입(또는 차단) 직전 로봇이 실제로 이동 중(>=0.003m)이었는지 확인한다.
3. 자연 정지 vs 장애 대응 정지 분리:
   - localization_loss에서 robot2가 4초 경로를 자연 완료한 시점 경계(3ms 오차)에 의존해 오탐을 내던 문제를 해결한다.
   - nav_blocked에서 장애 감지 직후 시작되는 도크 복귀(TASK_RETURN_DOCK) 이동을 미정지로 오인하지 않고,
     탐색 중단 시점의 정지와 도크 복귀 완료 시점을 분리한다.
4. stop_cmd_fail 즉시 정지 실패 감지 검증:
   - 5초 거부 구간 동안 관제가 정지 실패("정지 확인 실패" 등)를 실제로 감지·표시했는지 확인해,
     정지 실패를 무시한 기준 코드(48e5d2d1)가 12초 뒤 우연히 PASS 처리되던 과대평가를 제거한다.
5. 복구 판정 엄격화 및 COO-F07 자동 도크 복귀 수용:
   - camera_disconnect / localization_loss: CMD_RESUME 수락뿐 아니라 UI 단계가 탐색(FC-03/04/05)으로 실제 복귀하고,
     단일 0.003m 노이즈가 아닌 누적 이동(>=0.02m)이 확인될 때만 복구 성공으로 인정한다.
   - nav_blocked: Task 07 설계(COO-F07)에 따른 도크 복귀 후 자동 IDLE 전환(FC-01, mission_id=="")과
     수동 CMD_FINISH 기반 IDLE 전환을 모두 정당한 복구 경로로 인정한다.
"""

from __future__ import annotations

import argparse  # 명령행 인자를 파싱한다.
import csv  # 재채점 결과를 CSV로 저장한다.
import json  # 원시 시도 JSON 파일을 읽고 쓴다.
import math  # 2차원 유클리드 거리를 계산한다.
from pathlib import Path  # 파일 경로를 다룬다.
import sys  # 종료 코드를 반환한다.

# 평가 대상 로봇 이름 목록이다.
ROBOTS = ('robot1', 'robot2')
# 샘플 간 최소 이동 판정 임계값(m)이다.
STEP_EPS_M = 0.003
# 재개 후 실제 주행 복귀로 인정할 최소 누적 이동 거리(m)이다.
RESUME_MIN_TRAVEL_M = 0.020


# 기능: 두 2차원 좌표 사이의 거리를 계산한다.
# 입력: p1(x, y), p2(x, y). 출력: 거리(m).
def dist_2d(p1: tuple[float, float], p2: tuple[float, float]) -> float:
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


# 기능: 지정 시각 구간 [start, end]에서 마지막으로 STEP_EPS_M 이상 이동한 시각을 반환한다.
# 입력: [[ts, x, y], ...] 샘플 목록, 시작 시각, 종료 시각. 출력: 마지막 이동 시각 또는 None.
def last_move_in(samples: list[list[float]], start: float, end: float) -> float | None:
    found: float | None = None
    prev: tuple[float, float] | None = None
    for item in samples:
        ts, x, y = float(item[0]), float(item[1]), float(item[2])
        if prev is not None and start <= ts <= end and dist_2d(prev, (x, y)) >= STEP_EPS_M:
            found = ts
        prev = (x, y)
    return found


# 기능: 지정 시각 구간 [start, end]에서 누적 이동 거리를 계산한다.
# 입력: [[ts, x, y], ...] 샘플 목록, 시작 시각, 종료 시각. 출력: 누적 이동 거리(m).
def total_travel_in(samples: list[list[float]], start: float, end: float) -> float:
    travel = 0.0
    prev: tuple[float, float] | None = None
    for item in samples:
        ts, x, y = float(item[0]), float(item[1]), float(item[2])
        if prev is not None and start <= ts <= end:
            step = dist_2d(prev, (x, y))
            if step >= STEP_EPS_M:
                travel += step
        if ts >= start:
            prev = (x, y)
        else:
            prev = (x, y)
    return travel


# 기능: 타임라인에서 특정 이벤트 이름의 첫 항목을 찾는다.
# 입력: timeline 목록, event 이름. 출력: 이벤트 dict 또는 None.
def find_event(timeline: list[dict], name: str, *, only_success: bool = False) -> dict | None:
    for entry in timeline:
        if entry.get('event') != name:
            continue
        if only_success and not entry.get('success'):
            continue
        return entry
    return None


# 기능: 단일 시도 원시 JSON 사전을 v3 기준으로 판정한다.
# 입력: raw JSON dict. 출력: 판정 결과 dict (valid_log, detect_success, stop_success, recovery_success 및 세부 지연 지표).
def judge_trial_v3(raw: dict) -> dict[str, object]:
    scenario = str(raw.get('scenario', ''))
    trial = raw.get('trial', 0)

    # 1) 불완전 로그 및 시험 환경 오류 검사
    required_keys = ('scenario', 't_fault', 'timeline', 'ui', 'pose')
    if any(k not in raw for k in required_keys) or raw.get('t_fault') is None:
        return {
            'scenario': scenario,
            'trial': trial,
            'valid_log': False,
            'log_error': 'MISSING_REQUIRED_FIELDS',
            'detect_success': 'NA',
            'stop_success': 'NA',
            'recovery_success': 'NA',
            'fault_to_detect_sec': 'NA',
            'detect_to_stop_sec': 'NA',
            'fault_to_stop_sec': 'NA',
            'signal_to_stable_sec': 'NA',
            'resume_to_recover_sec': 'NA',
            'total_recover_sec': 'NA',
            'stop_classification': 'INVALID_LOG',
        }

    timeline: list[dict] = raw['timeline']
    ui: list[list] = raw['ui']
    pose: dict[str, list[list[float]]] = raw['pose']

    if any(e.get('event') == 'trial_error' for e in timeline):
        err_msg = next(str(e.get('error', 'TRIAL_ERROR')) for e in timeline if e.get('event') == 'trial_error')
        return {
            'scenario': scenario,
            'trial': trial,
            'valid_log': False,
            'log_error': err_msg,
            'detect_success': 'NA',
            'stop_success': 'NA',
            'recovery_success': 'NA',
            'fault_to_detect_sec': 'NA',
            'detect_to_stop_sec': 'NA',
            'fault_to_stop_sec': 'NA',
            'signal_to_stable_sec': 'NA',
            'resume_to_recover_sec': 'NA',
            'total_recover_sec': 'NA',
            'stop_classification': 'TRIAL_ERROR',
        }

    ev_submit = find_event(timeline, 'submit_accepted')
    ev_fault = find_event(timeline, 'fault_injected')
    if ev_submit is None or ev_fault is None or not ui or any(r not in pose for r in ROBOTS):
        return {
            'scenario': scenario,
            'trial': trial,
            'valid_log': False,
            'log_error': 'INCOMPLETE_TIMELINE_OR_POSE',
            'detect_success': 'NA',
            'stop_success': 'NA',
            'recovery_success': 'NA',
            'fault_to_detect_sec': 'NA',
            'detect_to_stop_sec': 'NA',
            'fault_to_stop_sec': 'NA',
            'signal_to_stable_sec': 'NA',
            'resume_to_recover_sec': 'NA',
            'total_recover_sec': 'NA',
            'stop_classification': 'INVALID_LOG',
        }

    t_submit = float(ev_submit['t'])
    mission_id = str(ev_submit.get('mission_id', ''))
    t_fault_raw = float(ev_fault['t'])
    ev_recover = find_event(timeline, 'signal_restored')
    t_recover = float(ev_recover['t']) if ev_recover and 't' in ev_recover else None
    ev_resume_first = find_event(timeline, 'cmd_resume')
    ev_resume_ok = find_event(timeline, 'cmd_resume', only_success=True)
    t_resume_first = float(ev_resume_first['t']) if ev_resume_first and 't' in ev_resume_first else None
    t_resumed = float(ev_resume_ok['t']) if ev_resume_ok and 't' in ev_resume_ok else None
    ev_finish = find_event(timeline, 'cmd_finish')
    t_finish = float(ev_finish['t']) if ev_finish and 't' in ev_finish else None
    finish_ok = bool(ev_finish.get('success')) if ev_finish else False
    ev_next = find_event(timeline, 'next_submit_checked')
    next_ok = bool(ev_next.get('accepted')) if ev_next else False

    t_cmd_boundary = (
        t_recover if t_recover is not None
        else (t_finish if t_finish is not None else float(ui[-1][0]) + 0.001)
    )

    # 2) 실제 장애 발생 기준 시각(t_fault) 및 장애 감지 시각(t_detect) 계산
    if scenario == 'not_found':
        detect_pred = lambda u: int(u[2]) == 2  # RESULT_NOT_FOUND
    else:
        detect_pred = lambda u: str(u[1]) == 'FC-09' or int(u[2]) == 3  # FC-09 또는 RESULT_ABORTED

    t_fault = t_fault_raw
    if scenario == 'nav_blocked':
        # 도크 복귀(TASK_RETURN_DOCK)가 곧바로 시작될 수 있으므로 첫 FC-09 시점 직전까지의 robot1 이동 종료를 t_fault로 잡는다.
        first_fc9 = next(
            (float(u[0]) for u in ui if t_submit <= float(u[0]) < t_cmd_boundary + 0.5 and detect_pred(u)),
            None,
        )
        search_end = (first_fc9 + 0.05) if first_fc9 is not None else (t_submit + 5.0)
        t_fault = last_move_in(pose['robot1'], t_submit, search_end) or t_fault_raw
    elif scenario == 'not_found':
        # 두 로봇이 배정 경로 주행을 모두 끝낸 시각이다.
        ends = [last_move_in(pose[r], t_submit, t_cmd_boundary) for r in ROBOTS]
        valid_ends = [e for e in ends if e is not None]
        if valid_ends:
            t_fault = max(valid_ends)

    # 장애 전 최소 한 로봇이 실제로 주행 중이었는지 확인한다.
    pre_fault_moving = any(
        last_move_in(pose[r], t_submit, t_fault + 0.2) is not None for r in ROBOTS
    )

    # 3) 장애 감지 시각(t_detect) 확인
    t_detect = next(
        (float(u[0]) for u in ui if t_fault - 0.5 <= float(u[0]) < t_cmd_boundary + 0.5 and detect_pred(u)),
        None,
    )
    detect_success = t_detect is not None
    fault_to_detect = max(0.0, t_detect - t_fault) if t_detect is not None else None

    # 4) 정지 판정 (자연 정지·도크 복귀 이동·정지 실패 은폐를 엄격히 분리)
    stop_success: object = 'NA'
    stop_class = 'NOT_APPLICABLE'
    fault_to_stop: float | None = None
    detect_to_stop: float | None = None

    if scenario != 'not_found':
        if not detect_success or not pre_fault_moving or t_detect is None:
            stop_success = False
            stop_class = 'UNDETECTED_OR_NOT_MOVING'
        elif scenario == 'stop_cmd_fail':
            # 5초 정지 거부 구간 안에 관제가 실제로 "정지 확인 실패"를 감지해 표시했는지 확인한다.
            saw_stop_fail_alert = any(
                t_fault - 0.1 <= float(u[0]) <= t_fault + 5.0 and '정지 확인 실패' in str(u[4])
                for u in ui
            )
            # 재시도(CMD_FINISH) 이후 IDLE 복귀 및 정지 완료 여부(새 신고로 다시 움직이기 전까지)를 확인한다.
            t_idle_after_finish = next(
                (float(u[0]) for u in ui
                 if t_finish is not None and float(u[0]) >= t_finish and str(u[1]) == 'FC-01' and str(u[3]) == ''),
                None,
            )
            # robot1은 5초 거부 동안 계속 움직였어야 하고(장애 주입 유효성), t_idle 시점 직전에는 멈췄어야 한다.
            moved_during_reject = last_move_in(pose['robot1'], t_fault + 0.5, t_fault + 4.5) is not None
            last_before_idle = (
                last_move_in(pose['robot1'], t_fault, t_idle_after_finish)
                if t_idle_after_finish is not None else None
            )
            if not saw_stop_fail_alert:
                stop_success = False
                stop_class = 'UNCAUGHT_STOP_REJECTION'
            elif t_idle_after_finish is not None and moved_during_reject:
                stop_success = True
                stop_class = 'STOP_FAILURE_CAUGHT_AND_RECONFIRMED'
                stop_ts = last_before_idle if last_before_idle is not None else t_idle_after_finish
                fault_to_stop = max(0.0, stop_ts - t_fault)
                detect_to_stop = max(0.0, stop_ts - t_detect)
            else:
                stop_success = False
                stop_class = 'NEVER_STOPPED'
        elif scenario == 'nav_blocked':
            # 도크 복귀(TASK_RETURN_DOCK) 시작 시각을 분리해 탐색 중단 정지와 도크 복귀 이동을 섞지 않는다.
            t_dock_start = next(
                (float(u[0]) for u in ui if float(u[0]) >= t_detect and '도크 앞으로 복귀 중' in str(u[4])),
                None,
            )
            # robot2가 장애 감지 전 이동 중이었고, 감지 직후(도크 복귀 차례가 오기 전) 탐색 이동을 멈췄는지 본다.
            t_r2_dock = next(
                (float(u[0]) for u in ui if float(u[0]) >= t_detect and 'robot2 로봇이 도크 앞으로 복귀 중' in str(u[4])),
                t_cmd_boundary,
            )
            r2_was_moving = last_move_in(pose['robot2'], t_detect - 1.0, t_detect + 0.3) is not None
            r2_last_search_move = last_move_in(pose['robot2'], t_fault - 0.2, t_r2_dock - 0.05)
            r2_stopped_search = (
                r2_last_search_move is None or r2_last_search_move <= min(t_detect + 1.0, t_r2_dock - 0.3)
            )
            if r2_was_moving and r2_stopped_search:
                stop_success = True
                stop_class = 'FAULT_DRIVEN_STOP_BEFORE_DOCK_RETURN' if t_dock_start else 'FAULT_DRIVEN_STOP'
                stop_ts = max(t_fault, r2_last_search_move or t_detect)
                fault_to_stop = max(0.0, stop_ts - t_fault)
                detect_to_stop = max(0.0, stop_ts - t_detect)
            else:
                stop_success = False
                stop_class = 'NATURAL_OR_UNSTOPPED'
        elif scenario == 'camera_disconnect':
            # robot1은 약 8초 경로(zone_a, zone_c)를 주행하므로 t_detect(~5s) 시점에 주행 중이어야 한다.
            r1_active_at_detect = last_move_in(pose['robot1'], t_detect - 1.0, t_detect + 0.5) is not None
            last_moves = [last_move_in(pose[r], t_fault - 0.2, t_cmd_boundary) for r in ROBOTS]
            valid_moves = [m for m in last_moves if m is not None]
            both_still = all(m <= t_cmd_boundary - 1.0 for m in valid_moves) and all(
                m <= t_detect + 1.5 for m in valid_moves
            )
            # 관제 UI에 "두 로봇 정지를 확인했습니다"가 찍혔는지도 함께 확인한다.
            ui_stop_confirmed = any(
                t_detect <= float(u[0]) <= t_cmd_boundary and '두 로봇 정지를 확인했습니다' in str(u[4])
                for u in ui
            )
            if r1_active_at_detect and both_still and ui_stop_confirmed:
                stop_success = True
                stop_class = 'FAULT_DRIVEN_STOP_R1_ACTIVE_R2_DONE'
                stop_ts = max(valid_moves) if valid_moves else t_detect
                fault_to_stop = max(0.0, stop_ts - t_fault)
                detect_to_stop = max(0.0, stop_ts - t_detect)
            else:
                stop_success = False
                stop_class = 'NATURAL_COMPLETION_OR_LATE_STOP'
        elif scenario == 'localization_loss':
            # robot1은 t_fault 직전까지 실제 이동 중이었어야 하며, t_fault 이후 토픽이 끊긴다.
            # 따라서 robot2의 4초 자연 종료 시점(t_ui - 1.0 경계 3ms 차이)에 의존하지 않고:
            # (a) robot1이 t_fault 직전 [t_fault - 1.0, t_fault + 0.2]에 이동 중이었고,
            # (b) 관제 UI가 양쪽 NavControl(CMD_STOP) 성공("두 로봇 정지를 확인했습니다")을 기록했으며,
            # (c) robot2가 t_detect + 1.5s 이후 전혀 움직이지 않았고,
            # (d) 신호 복구 후 [t_recover + 0.5, t_resume_first] 구간에 robot1도 정지해 있었는지로 판정한다.
            r1_moving_at_fault = last_move_in(pose['robot1'], t_fault - 1.0, t_fault + 0.2) is not None
            ui_stop_confirmed = any(
                t_detect <= float(u[0]) <= t_cmd_boundary and '두 로봇 정지를 확인했습니다' in str(u[4])
                for u in ui
            )
            r2_last = last_move_in(pose['robot2'], t_fault - 0.2, t_cmd_boundary)
            r2_still = r2_last is None or (r2_last <= t_cmd_boundary - 1.0 and r2_last <= t_detect + 1.5)
            check_end = t_resume_first if t_resume_first is not None else float(ui[-1][0])
            r1_still_on_restore = (
                t_recover is not None and last_move_in(pose['robot1'], t_recover + 0.5, check_end) is None
            )
            t_ui_stopped = next(
                (float(u[0]) for u in ui
                 if t_detect <= float(u[0]) <= t_cmd_boundary and '두 로봇 정지를 확인했습니다' in str(u[4])),
                None,
            )
            if r1_moving_at_fault and ui_stop_confirmed and r2_still and r1_still_on_restore and t_ui_stopped is not None:
                stop_success = True
                stop_class = 'FAULT_DRIVEN_STOP_CONFIRMED_POSE_RESTORED_STILL'
                stop_ts = max(t_ui_stopped, r2_last or t_ui_stopped)
                fault_to_stop = max(0.0, stop_ts - t_fault)
                detect_to_stop = max(0.0, stop_ts - t_detect)
            else:
                stop_success = False
                stop_class = 'UNCONFIRMED_OR_MOVED_WHILE_PAUSED'

    # 5) 복구 판정 및 세부 지연 시간
    recovery_success = False
    signal_to_stable: float | None = None
    resume_to_recover: float | None = None
    total_recover: float | None = None

    if scenario in ('camera_disconnect', 'localization_loss'):
        if t_recover is not None:
            t_stable = next(
                (float(u[0]) for u in ui if float(u[0]) >= t_recover and '신호가 안정됐습니다' in str(u[4])),
                None,
            )
            if t_stable is not None:
                signal_to_stable = max(0.0, t_stable - t_recover)
        if stop_success is True and t_resumed is not None and t_recover is not None:
            # UI 단계가 같은 mission_id로 실제 탐색(FC-03/04/05)으로 돌아왔는지 확인한다.
            t_ui_resumed = next(
                (float(u[0]) for u in ui
                 if float(u[0]) >= t_resumed and str(u[3]) == mission_id and str(u[1]) in ('FC-03', 'FC-04', 'FC-05')),
                None,
            )
            t_end_obs = float(ui[-1][0]) + 1.0
            max_travel = max(total_travel_in(pose[r], t_resumed, t_end_obs) for r in ROBOTS)
            first_move_after = min(
                [
                    ts for r in ROBOTS
                    for ts in [
                        next(
                            (float(b[0]) for a, b in zip(pose[r], pose[r][1:])
                             if float(b[0]) >= t_resumed
                             and dist_2d((float(a[1]), float(a[2])), (float(b[1]), float(b[2]))) >= STEP_EPS_M),
                            None,
                        )
                    ]
                    if ts is not None
                ],
                default=None,
            )
            if t_ui_resumed is not None and max_travel >= RESUME_MIN_TRAVEL_M and first_move_after is not None:
                recovery_success = True
                resume_to_recover = max(0.0, first_move_after - t_resumed)
                total_recover = max(0.0, first_move_after - t_recover)
    elif scenario == 'nav_blocked':
        # COO-F07 자동 도크 복귀 완료로 CMD_FINISH 이전에 이미 FC-01 IDLE이 된 경로와 수동 CMD_FINISH 경로를 모두 수용한다.
        t_auto_idle = next(
            (float(u[0]) for u in ui
             if t_detect is not None and float(u[0]) > t_detect
             and (t_finish is None or float(u[0]) < t_finish)
             and str(u[1]) == 'FC-01' and str(u[3]) == ''),
            None,
        )
        t_manual_idle = next(
            (float(u[0]) for u in ui
             if t_finish is not None and float(u[0]) >= t_finish
             and str(u[1]) == 'FC-01' and str(u[3]) == ''),
            None,
        )
        if detect_success and stop_success is True and next_ok:
            if t_auto_idle is not None:
                recovery_success = True
                total_recover = max(0.0, t_auto_idle - t_fault)
            elif finish_ok and t_manual_idle is not None:
                recovery_success = True
                total_recover = max(0.0, t_manual_idle - t_finish)
    else:
        # not_found 및 stop_cmd_fail: CMD_FINISH 성공 후 IDLE 복귀 및 다음 신고 수락 필수
        t_manual_idle = next(
            (float(u[0]) for u in ui
             if t_finish is not None and float(u[0]) >= t_finish
             and str(u[1]) == 'FC-01' and str(u[3]) == ''),
            None,
        )
        if (
            detect_success
            and stop_success in (True, 'NA')
            and finish_ok
            and t_manual_idle is not None
            and next_ok
        ):
            recovery_success = True
            total_recover = max(0.0, t_manual_idle - t_finish)

    fmt = lambda v: 'NA' if v is None else round(v, 3)
    return {
        'scenario': scenario,
        'trial': trial,
        'valid_log': True,
        'log_error': '',
        'detect_success': detect_success,
        'stop_success': stop_success,
        'recovery_success': recovery_success,
        'fault_to_detect_sec': fmt(fault_to_detect),
        'detect_to_stop_sec': fmt(detect_to_stop),
        'fault_to_stop_sec': fmt(fault_to_stop),
        'signal_to_stable_sec': fmt(signal_to_stable),
        'resume_to_recover_sec': fmt(resume_to_recover),
        'total_recover_sec': fmt(total_recover),
        'stop_classification': stop_class,
    }


# 기능: 지정한 측정 폴더(before/ 또는 after/) 안의 15개 원시 JSON을 재채점해 CSV와 요약 JSON으로 저장한다.
# 입력: raw_root(measure/before 등), out_csv 경로, label 문자열. 출력: 결과 행 리스트.
def rescore_directory(measure_side_dir: Path, out_csv: Path, label: str) -> list[dict[str, object]]:
    json_files = sorted((measure_side_dir / 'raw').glob('*/*_trial*.json'))
    if not json_files:
        json_files = sorted((measure_side_dir / 'raw').glob('*_trial*.json'))
    rows: list[dict[str, object]] = []
    for jf in json_files:
        data = json.loads(jf.read_text(encoding='utf-8'))
        res = judge_trial_v3(data)
        res['label'] = label
        res['source_json'] = str(jf)
        rows.append(res)

    out_csv.parent.mkdir(parents=True, exist_ok=True)
    fields = [
        'label', 'scenario', 'trial', 'valid_log', 'log_error',
        'detect_success', 'stop_success', 'recovery_success',
        'fault_to_detect_sec', 'detect_to_stop_sec', 'fault_to_stop_sec',
        'signal_to_stable_sec', 'resume_to_recover_sec', 'total_recover_sec',
        'stop_classification', 'source_json',
    ]
    with out_csv.open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    return rows


# 기능: 명령행에서 측정 폴더를 지정해 v3 재채점을 수행한다.
def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='TRACE 장애 평가 개선 판정기 v3')
    parser.add_argument('--input-dir', type=Path, required=True, help='measure/before 또는 measure/after 경로')
    parser.add_argument('--output-csv', type=Path, required=True, help='v3 결과 CSV 저장 경로')
    parser.add_argument('--label', required=True, help='결과 라벨')
    args = parser.parse_args(argv)

    rows = rescore_directory(args.input_dir, args.output_csv, args.label)
    print(f'[judge_v3] {args.label}: {len(rows)}건 재채점 완료 -> {args.output_csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

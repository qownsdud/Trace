"""judge_v3 합성 로그 7대 사례 및 실제 알려진 정답 사례 단위 검증 시험."""

from __future__ import annotations

import json  # 알려진 실제 로그 사례를 읽는다.
from pathlib import Path  # 로그 경로를 참조한다.

from judge_v3 import judge_trial_v3  # 개선 판정기 v3 함수다.


# 기능: 합성 시험용 기본 camera_disconnect 원시 로그 사전을 생성한다.
def _base_camera_raw() -> dict:
    return {
        'scenario': 'camera_disconnect',
        'trial': 1,
        't_fault': 12.0,
        'timeline': [
            {'event': 'ready', 't': 10.0},
            {'event': 'submit_accepted', 't': 10.0, 'mission_id': 'MIS-SYNTH01'},
            {'event': 'fault_injected', 't': 12.0},
            {'event': 'signal_restored', 't': 24.0},
            {'event': 'cmd_resume', 't': 26.0, 'success': False, 'message': '신호 안정화 중'},
            {'event': 'cmd_resume', 't': 28.0, 'success': True, 'message': '재개'},
        ],
        'ui': [
            [10.1, 'FC-04', 0, 'MIS-SYNTH01', '두 로봇이 구역을 나누어 탐색 중입니다.'],
            [15.0, 'FC-09', 0, 'MIS-SYNTH01', '장애로 일시 중단했습니다(robot1: 비전 상태 시간 초과).'],
            [15.1, 'FC-09', 0, 'MIS-SYNTH01', '장애로 일시 중단했습니다. 두 로봇 정지를 확인했습니다.'],
            [27.1, 'FC-09', 0, 'MIS-SYNTH01', '장애로 일시 중단했습니다(신호가 안정됐습니다). 두 로봇 정지를 확인했습니다.'],
            [28.1, 'FC-04', 0, 'MIS-SYNTH01', '두 로봇이 구역을 나누어 탐색 중입니다.'],
            [32.0, 'FC-04', 0, 'MIS-SYNTH01', '두 로봇이 구역을 나누어 탐색 중입니다.'],
        ],
        'pose': {
            'robot1': [
                [10.0, 0.0, 0.0], [12.0, 0.5, 0.0], [14.5, 1.0, 0.0], [15.1, 1.1, 0.0],
                [20.0, 1.1, 0.0], [23.9, 1.1, 0.0],
                [28.2, 1.15, 0.0], [29.0, 1.30, 0.0],
            ],
            'robot2': [
                [10.0, 0.0, 1.0], [12.0, 0.4, 1.0], [14.0, 0.8, 1.0],
                [20.0, 0.8, 1.0], [23.9, 0.8, 1.0], [29.0, 0.8, 1.0],
            ],
        },
    }


# 1. 정상 정지 및 정상 복구 사례
def test_1_normal_fault_stop_and_normal_recovery():
    res = judge_trial_v3(_base_camera_raw())
    assert res['valid_log'] is True
    assert res['detect_success'] is True
    assert res['stop_success'] is True
    assert res['recovery_success'] is True
    assert res['fault_to_detect_sec'] == 3.0
    assert res['fault_to_stop_sec'] == 3.1
    assert res['signal_to_stable_sec'] == 3.1


# 2. 자연 경로 완료(관제 정지가 아닌 자발적 정지) 거부 사례
def test_2_natural_route_completion_is_not_fault_stop():
    raw = _base_camera_raw()
    # robot1과 robot2 모두 t=13.0에 경로를 다 끝내 멈췄고, t_detect=15.0에는 이미 정지 상태였던 경우
    raw['pose']['robot1'] = [
        [10.0, 0.0, 0.0], [12.0, 0.5, 0.0], [13.0, 0.8, 0.0],
        [15.0, 0.8, 0.0], [23.9, 0.8, 0.0], [29.0, 1.1, 0.0],
    ]
    res = judge_trial_v3(raw)
    assert res['detect_success'] is True
    assert res['stop_success'] is False
    assert res['recovery_success'] is False


# 3. 정지 실패 은폐(48e5d2d1 stop_cmd_fail과 같이 정지 거부를 무시한 경우) 거부 사례
def test_3_uncaught_stop_rejection_fails_in_v3():
    raw = {
        'scenario': 'stop_cmd_fail',
        'trial': 1,
        't_fault': 12.0,
        'timeline': [
            {'event': 'ready', 't': 10.0},
            {'event': 'submit_accepted', 't': 10.0, 'mission_id': 'MIS-STOP01'},
            {'event': 'fault_injected', 't': 12.0},
            {'event': 'cmd_finish', 't': 24.0, 'success': True},
            {'event': 'next_submit_checked', 'accepted': True},
        ],
        'ui': [
            [10.1, 'FC-04', 0, 'MIS-STOP01', '탐색 중'],
            # 정지 실패를 감지하지 못하고 일반 중단 문구만 낸 경우
            [12.01, 'FC-09', 3, 'MIS-STOP01', '미션을 중단했습니다. 종료 확인을 기다립니다.'],
            [24.02, 'FC-01', 0, '', '탐색 요청을 기다립니다.'],
        ],
        'pose': {
            'robot1': [[10.0, 0.0, 0.0], [12.0, 0.4, 0.0], [15.0, 1.2, 0.0], [24.0, 2.0, 0.0]],
            'robot2': [[10.0, 0.0, 1.0], [12.0, 0.3, 1.0], [15.0, 0.3, 1.0]],
        },
    }
    res = judge_trial_v3(raw)
    assert res['detect_success'] is True
    assert res['stop_success'] is False
    assert res['stop_classification'] == 'UNCAUGHT_STOP_REJECTION'
    assert res['recovery_success'] is False


# 4. 늦은 정지(장애 감지 후에도 허용 시간 초과하여 계속 주행한 경우) 거부 사례
def test_4_late_stop_after_detection_fails():
    raw = _base_camera_raw()
    # t_detect=15.0 이후에도 t=20.0까지 계속 움직인 경우
    raw['pose']['robot1'] = [
        [10.0, 0.0, 0.0], [14.8, 1.0, 0.0], [18.0, 1.6, 0.0], [20.0, 2.0, 0.0],
        [23.9, 2.0, 0.0], [29.0, 2.4, 0.0],
    ]
    res = judge_trial_v3(raw)
    assert res['detect_success'] is True
    assert res['stop_success'] is False
    assert res['recovery_success'] is False


# 5. 복구 실패(단일 0.004m 미세 흔들림만 있고 실제 주행 복귀가 없는 경우) 거부 사례
def test_5_single_jitter_after_resume_is_not_recovery():
    raw = _base_camera_raw()
    # t_resumed=28.0 이후 0.004m 단일 흔들림만 있고 누적 이동이 0.02m 미만인 경우
    raw['pose']['robot1'] = [
        [10.0, 0.0, 0.0], [12.0, 0.5, 0.0], [14.5, 1.0, 0.0], [15.1, 1.1, 0.0],
        [23.9, 1.1, 0.0], [28.2, 1.104, 0.0], [31.0, 1.104, 0.0],
    ]
    res = judge_trial_v3(raw)
    assert res['stop_success'] is True
    assert res['recovery_success'] is False


# 6. 불완전/절단 로그 사례
def test_6_incomplete_log_is_marked_invalid():
    res = judge_trial_v3({'scenario': 'localization_loss', 'trial': 2, 't_fault': None})
    assert res['valid_log'] is False
    assert res['detect_success'] == 'NA'
    assert res['stop_classification'] == 'INVALID_LOG'


# 7. 실제 알려진 오탐 정답 사례 2건 검증:
#    (a) 20270101-101052 localization_loss trial 2 (3ms 창 경계 오탐 -> v3 True)
#    (b) 20270101-094323 nav_blocked trial 1 (COO-F07 도크 복귀 후 자동 IDLE -> v3 True)
#    (c) 20270101-094323 before stop_cmd_fail trial 1 (정지 거부 은폐 -> v3 False)
def test_7_known_real_logs_ground_truth():
    loc_t2 = (Path.home() / 'trace-ai/measure/20270101-101052/after/raw/localization_loss-2-attempt1/localization_loss_trial2.json')
    if not loc_t2.is_file():
        loc_t2 = next((Path.home() / 'trace-ai/measure/20270101-101052/after').rglob('localization_loss_trial2.json'))
    res_loc = judge_trial_v3(json.loads(loc_t2.read_text(encoding='utf-8')))
    assert res_loc['stop_success'] is True and res_loc['recovery_success'] is True

    nav_after = (Path.home() / 'trace-ai/complete-runs/20270101-094323/measure/after/raw/nav_blocked-1-attempt1/nav_blocked_trial1.json')
    res_nav = judge_trial_v3(json.loads(nav_after.read_text(encoding='utf-8')))
    assert res_nav['stop_success'] is True and res_nav['recovery_success'] is True

    stop_before = (Path.home() / 'trace-ai/complete-runs/20270101-094323/measure/before/raw/stop_cmd_fail-1-attempt1/stop_cmd_fail_trial1.json')
    res_stop_before = judge_trial_v3(json.loads(stop_before.read_text(encoding='utf-8')))
    assert res_stop_before['stop_success'] is False and res_stop_before['recovery_success'] is False

    stop_after = (Path.home() / 'trace-ai/complete-runs/20270101-094323/measure/after/raw/stop_cmd_fail-1-attempt1/stop_cmd_fail_trial1.json')
    res_stop_after = judge_trial_v3(json.loads(stop_after.read_text(encoding='utf-8')))
    assert res_stop_after['stop_success'] is True and res_stop_after['recovery_success'] is True

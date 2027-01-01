"""G01~G15. 실제 ROS 그래프는 기존 LOCALHOST/별도 도메인 fixture에서만 실행한다."""

import json
import time

import pytest
from rclpy.parameter import Parameter
from trace_interfaces.msg import GuideKioskAuthorized, MissionUiState
from trace_interfaces.srv import ConfirmCandidate, ConfirmDeparture, ControlMission, SubmitLostItem

from test_fakes_integration import launch_central
from test_fault_injection_integration import control, finish_until_idle, set_params
from trace_fakes.fake_guide_tracking_node import FakeGuideTrackingNode


# 기존 신고·후보·픽업 경로를 그대로 실행한다. 반환값은 실제 관제가 내준 미션 ID다.
def pickup(probe, guide="robot2"):
    result = probe.call(probe.submit_cli, SubmitLostItem.Request(
        item_type='가방', selected_zones=['zone_a', 'zone_b', 'zone_c'],
    ))
    assert result.accepted, result.message
    mission = result.mission_id
    state = probe.wait_state(
        lambda m: m.mission_id == mission and m.has_pending_candidate, 15, '후보 발견',
    )
    assert probe.call(probe.confirm_cli, ConfirmCandidate.Request(
        mission_id=mission, candidate_id=state.pending_candidate.candidate_id, accept=True,
    )).processed
    guard = 'robot1' if guide == 'robot2' else 'robot2'
    probe.wait_state(
        lambda m: m.mission_id == mission and m.waiting_departure_confirm
        and getattr(m, f'{guide}_role') == MissionUiState.ROLE_GUIDE
        and getattr(m, f'{guard}_role') == MissionUiState.ROLE_GUARD, 12, '픽업 도착',
    )
    return mission


# 비동기 가짜 발행과 관제 응답을 지정 시간 동안 진행한다.
def spin(probe, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        probe.executor.spin_once(timeout_sec=0.05)


# 짧은 시간 안에 정지 상태로 들어갔는지 실제 관제 출력으로 확인한다.
def wait_paused(probe, mission):
    return probe.wait_state(
        lambda m: m.mission_id == mission and '안내 일시 정지' in m.status_message,
        6, 'GUIDE PAUSE 응답',
    )


# 각 시험은 독립 프로세스, DB와 결과 파일을 가진다.
@pytest.mark.parametrize('case', range(1, 16), ids=[f'G{i:02}' for i in range(1, 16)])
def test_guide_tracking(tmp_path, case):
    params = tmp_path / 'guide.yaml'
    params.write_text(
        '/**:\n  ros__parameters:\n'
        f'    guide_tracking_enabled: {str(case != 14).lower()}\n'
        '    guide_long_loss_sec: 3.0\n'
        '    patrol_interval_sec: 0.0\n',
        encoding='utf-8',
    )
    log = tmp_path / 'guide_events.jsonl'
    with launch_central(tmp_path, 'robot1_finds', params_file=params) as (probe, _):
        fake = FakeGuideTrackingNode(context=probe.context)
        probe.executor.add_node(fake)
        auth = probe.node.create_publisher(GuideKioskAuthorized, '/ui/guide_kiosk_authorized', 5)

        # 키오스크 성공 이벤트만 모의 발행한다. PIN을 발급하거나 검증하지 않는다.
        def authorize(mission_id):
            spin(probe, 0.3)  # 가짜 Vision도 현재 출발 대기를 관측하게 한다.
            assert auth.get_subscription_count() >= 2
            msg = GuideKioskAuthorized(mission_id=mission_id)
            msg.header.stamp = probe.node.get_clock().now().to_msg()
            auth.publish(msg)

        # 상태 변경 단조 시각을 남겨 관제 명령·응답 로그와 대조한다.
        def mode(value):
            with log.open('a', encoding='utf-8') as file:
                file.write(json.dumps({'case': case, 'mode': value, 'monotonic_sec': time.monotonic()}) + '\n')
            assert fake.set_parameters([Parameter('mode', value=value)])[0].successful

        # 자동 재개가 없었는지 서비스 발행 로그와 UI 결과를 함께 확인한다.
        def no_resume():
            assert 'command=1 mission=' + mission not in (
                tmp_path / 'launch.log'
            ).read_text(encoding='utf-8')
            assert not any(m.mission_id == mission and '안내를 재개했습니다' in m.status_message
                           for m in probe.states)

        try:
            probe.wait_state(
                lambda m: m.fc_stage == 'FC-01' and '기다립니다' in m.status_message, 25, 'READY',
            )
            for robot in ('robot1', 'robot2'):
                set_params(probe, f'/{robot}/fake_navigation_node', travel_sec=4.0)
            mission = pickup(probe)
            depart = ConfirmDeparture.Request(mission_id=mission, confirmed=True)
            if case != 14:
                assert not probe.call(probe.dep_cli, depart).started
                authorize('other-mission')
                spin(probe, 0.2)
                assert not probe.call(probe.dep_cli, depart).started
                mode('silent')
                authorize(mission)
                spin(probe, 0.2)
                assert not probe.call(probe.dep_cli, depart).started
                mode('tracked')
                spin(probe, 1.1)
            else:
                mode('silent')
            set_params(
                probe, '/robot2/fake_navigation_node',
                travel_sec=2.0 if case in (1, 12, 14) else 30.0,
                publish_guide_odom=True, reject_pause=case == 15,
            )
            assert probe.call(probe.dep_cli, depart).started
            if case in (1, 12, 14):
                probe.wait_state(
                    lambda m: m.mission_id == mission
                    and m.mission_result == MissionUiState.RESULT_COMPLETED, 10, '정상 완료',
                )
                finish_until_idle(probe, mission)
                if case == 12:
                    old_mission = mission
                    for robot in ('robot1', 'robot2'):
                        set_params(probe, f'/{robot}/fake_navigation_node', travel_sec=4.0)
                    mission = pickup(probe)
                    authorize(old_mission)
                    spin(probe, 0.2)
                    depart.mission_id = mission
                    assert not probe.call(probe.dep_cli, depart).started
                    fake.set_parameters([Parameter('override_mission_id', value=old_mission)])
                    authorize(mission)
                    spin(probe, 1.2)
                    depart.mission_id = mission
                    assert not probe.call(probe.dep_cli, depart).started
                    fake.set_parameters([Parameter('override_mission_id', value='')])
                    spin(probe, 1.2)
                    assert probe.call(probe.dep_cli, depart).started
                return

            spin(probe, 0.4)  # 가짜 에스코트 Goal 수락이 진행되도록 한다.
            mode({7: 'camera', 8: 'stale', 9: 'duplicate'}.get(case, 'lost'))
            if case == 5:
                spin(probe, 0.2)
                mode('tracked')
                spin(probe, 1.2)
                assert 'command=0 mission=' + mission not in (
                    tmp_path / 'launch.log'
                ).read_text(encoding='utf-8')
                return
            if case == 15:
                probe.wait_state(
                    lambda m: m.mission_id == mission and m.fc_stage == 'FC-09', 8, 'PAUSE 실패',
                )
                mode('tracked')
                spin(probe, 1.0)
                assert not control(probe, mission, ControlMission.Request.CMD_RESUME).success
                no_resume()
                return

            wait_paused(probe, mission)
            if case == 3:
                mode('tracked')
                probe.wait_state(
                    lambda m: m.mission_id == mission and '안내를 재개했습니다' in m.status_message,
                    5, '동일 이용객 재개',
                )
            elif case == 4:
                mode('other')
                spin(probe, 1.3)
                no_resume()
            elif case == 6:
                spin(probe, 3.1)
                mode('tracked')
                spin(probe, 1.2)
                no_resume()
            elif case == 9:
                mode('reverse')
                spin(probe, 1.2)
                no_resume()
            elif case == 10:
                set_params(probe, '/robot1/fake_navigation_node', is_localized=False)
                set_params(probe, '/robot2/fake_navigation_node', fail_at=0)
                probe.wait_state(
                    lambda m: m.mission_id == mission and m.fc_stage == 'FC-09', 8, '복합 장애',
                )
                mode('tracked')
                spin(probe, 1.2)
                assert not control(probe, mission, ControlMission.Request.CMD_RESUME).success
                no_resume()
            elif case == 11:
                assert control(probe, mission, ControlMission.Request.CMD_ABORT).success
                mode('tracked')
                finish_until_idle(probe, mission)
                no_resume()
            elif case == 13:
                state = probe.states[-1]
                assert state.robot1_role == MissionUiState.ROLE_GUARD
                assert 'GUIDE nav_control robot=robot1' not in (
                    tmp_path / 'launch.log'
                ).read_text(encoding='utf-8')
            else:
                no_resume()
        finally:
            probe.executor.remove_node(fake)
            fake.destroy_node()


# 정상 인계 뒤 두 역할 배치에서 GUIDE가 먼저 움직이는지 ROS 상태 스트림으로 판정한다.
@pytest.mark.parametrize('guide,guard', [('robot1', 'robot2'), ('robot2', 'robot1')])
def test_guide_first_return(tmp_path, guide, guard):
    with launch_central(tmp_path, f'{guard}_finds') as (probe, _):
        probe.wait_state(
            lambda m: m.fc_stage == 'FC-01' and '기다립니다' in m.status_message, 25, 'READY',
        )
        for robot in (guide, guard):
            set_params(probe, f'/{robot}/fake_navigation_node', travel_sec=4.0)
        mission = pickup(probe, guide)
        assert probe.call(probe.dep_cli, ConfirmDeparture.Request(
            mission_id=mission, confirmed=True,
        )).started
        probe.wait_state(
            lambda m: m.mission_id == mission and m.mission_result == MissionUiState.RESULT_COMPLETED,
            12, '인계 완료',
        )
        probe.states.clear()
        assert control(probe, mission, ControlMission.Request.CMD_FINISH).success
        probe.wait_state(lambda m: '도크 앞 복귀 완료' in m.status_message, 16, '순차 복귀 완료')
        order = list(dict.fromkeys(
            state.status_message.split()[0] for state in probe.states
            if '로봇이 도크 앞으로 복귀 중입니다' in state.status_message
        ))
        assert order == [guide, guard]
        (tmp_path / 'return_order.json').write_text(
            json.dumps({'guide': guide, 'guard': guard, 'return_order': order}), encoding='utf-8',
        )

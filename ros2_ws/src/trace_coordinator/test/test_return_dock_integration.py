"""가짜 주행·비전 노드로 도크 앞 정상 복귀와 차단을 확인한다.

test_expanded_search_integration.py의 격리 설정과 도우미를 함께 쓴다.
"""

import time  # 위치 신호가 오래될 때까지 기다린다.

from test_expanded_search_integration import (  # noqa: F401 - central은 fixture로 쓴다.
    central, finish, set_fake, submit_and_expand,
)
from trace_interfaces.msg import MissionUiState  # 관제 상태 메시지다.


# 기능: 구역을 모두 확인해 미발견이 될 때까지 진행한 뒤 미션 ID를 돌려준다.
def not_found_mission(probe):
    mission_id = submit_and_expand(probe)
    probe.wait_state(
        lambda m: m.mission_id == mission_id
        and m.mission_result == MissionUiState.RESULT_NOT_FOUND,
        timeout_sec=20.0, desc='미발견',
    )
    return mission_id


# 기능: 상태 문구에 text가 나올 때까지 기다린다.
def wait_message(probe, text):
    return probe.wait_state(lambda m: text in m.status_message, timeout_sec=30.0, desc=text)


# 기능: 종료 뒤 두 로봇이 차례로 도크 앞에 도착한다.
def test_return_after_finish(central):
    probe, _reader = central
    finish(probe, not_found_mission(probe))
    wait_message(probe, '도크 앞 복귀 완료')


# 기능: 복귀 길이 막히면 다음 로봇을 보내지 않고 사유를 알린다.
def test_blocked_return(central):
    probe, _reader = central
    set_fake(probe, '/robot1/fake_navigation_node', block_return_dock=True)
    finish(probe, not_found_mission(probe))
    wait_message(probe, '복귀 길이 막혔습니다')


# 기능: 위치 신호가 끊긴 로봇이 있으면 복귀를 시작하지 않는다.
def test_stale_pose_blocks_return(central):
    probe, _reader = central
    mission_id = not_found_mission(probe)
    set_fake(probe, '/robot2/fake_navigation_node', publish_pose=False)
    time.sleep(4.0)  # 관제의 위치 유효 시간(3초)을 넘긴다.
    finish(probe, mission_id)
    wait_message(probe, '복귀하지 않습니다')


# 기능: 주행 실패 뒤에는 직원 조작 없이 복귀하고 대기로 돌아온다.
def test_auto_return_after_route_failure(central):
    probe, _reader = central
    set_fake(probe, '/robot2/fake_navigation_node', fail_at=0)
    mission_id = submit_and_expand(probe)
    probe.wait_state(
        lambda m: m.mission_id == mission_id
        and m.mission_result == MissionUiState.RESULT_ABORTED,
        timeout_sec=15.0, desc='주행 실패',
    )
    state = wait_message(probe, '도크 앞 복귀 완료')
    assert state.mission_id == ''

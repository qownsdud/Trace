#!/usr/bin/env python3
"""TRACE 전체 시스템 통합 검증 하네스 (17개 필수 시나리오).

기존 12개 통합 시나리오 구조를 17개 시스템 시나리오(S01~S17)로 확장한 명세·판정·실행 도구다.
현재 다른 AI의 ROS 회귀 시험과 충돌하지 않도록 기본 명령(`list`, `describe`, `dry-run`, `export-*`)은
ROS 프로세스를 실행하지 않는다. 실제 실행(`run`)은 `--confirm-no-active-ros-test`가 명시된 경우에만
허용되며, 실행 전 자동으로 `preflight.py`와 격리 `ROS_DOMAIN_ID`를 확인한다.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys

REPO_ROOT = Path(__file__).resolve().parents[2]
PREFLIGHT_SCRIPT = Path(__file__).resolve().with_name('preflight.py')


@dataclass(frozen=True)
class ScenarioSpec:
    """단일 시스템 통합 시험 시나리오 명세."""

    scenario_id: str
    title: str
    target_feature: str
    preconditions: list[str]
    inputs: list[str]
    expected_results: list[str]
    observed_topics_apis: list[str]
    pass_criteria: list[str]
    fail_criteria: list[str]
    modes: list[str]  # FAKE | HYBRID | REAL
    candidate_status: str  # READY_FOR_TEST | CONDITIONAL_UI | NOT_IMPLEMENTED | BLOCKED_MONITOR
    launch_profile: str
    logging: str


SCENARIOS: list[ScenarioSpec] = [
    ScenarioSpec(
        scenario_id='S01',
        title='전체 bringup 및 READY',
        target_feature='FC-01 전체 노드 기동, 서버 가용성 및 READY 전환(BOOT -> IDLE)',
        preconditions=[
            'Preflight 정적 점검 PASS 및 격리된 ROS_DOMAIN_ID 설정',
            '두 로봇(robot1, robot2) 주행·비전 노드 및 관제·Gateway 기동',
            'Monitor 미사용(use_health_monitor=false) 또는 정상 READY 상태',
        ],
        inputs=[
            '양 로봇 /robot{1,2}/robot_pose(is_localized=true) 10~20Hz 발행',
            '양 로봇 /robot{1,2}/perception/status(error_code="") 1Hz 발행',
        ],
        expected_results=[
            '관제 로그에 "FC-01 READY 달성 -> IDLE 대기 상태 진입" 출력',
            '/mission/ui_state가 fc_stage="FC-01", mission_id="", role=ROLE_IDLE 발행',
            'Web UI(/, /admin, /staff)가 WebSocket /ws/status 연결 및 대기 상태 표시',
        ],
        observed_topics_apis=[
            '/robot{1,2}/robot_pose',
            '/robot{1,2}/perception/status',
            '/mission/ui_state',
            'GET /api/zones, GET /api/map, WS /ws/status',
        ],
        pass_criteria=[
            '기동 후 15초 이내 IDLE 도달 및 모든 필수 액션/서비스 서버 1개씩 등록',
            '중복 노드 0건, 초기 미션 접수 가능 상태 확인',
        ],
        fail_criteria=[
            'BOOT 상태 고착, 중복 서버 발생, 또는 미준비 상태에서 신고 수락',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='scenario:=not_found, use_health_monitor:=false',
        logging='record_run.py + preflight JSON + coordinator/gateway stdout 로그',
    ),
    ScenarioSpec(
        scenario_id='S02',
        title='정상 신고 -> 탐색 -> 발견 -> 안내 -> 종료',
        target_feature='FC-04/06/07/09 End-to-End 분실물 탐색, 후보 수락, 대칭 GUARD/GUIDE 전환, 출발 확인, 인계 종료',
        preconditions=[
            'S01 READY(IDLE) 달성',
            'FAKE/HYBRID: robot1_finds(zone_a, 실물 HYBRID는 detect_after_sec >= 60s)',
            'REAL: zone_a 내부에 영문 검색어와 일치하는 실물 물품 배치',
        ],
        inputs=[
            'POST /api/missions 또는 /ui/submit_request (selected_zones=[zone_a, zone_b], item_type="bag", color="black")',
            '후보 수신 후 POST /api/candidates/{id}/decision (accept=true)',
            'GUIDE 픽업 도착 후 POST /api/missions/{id}/departure (confirmed=true)',
            '안내 도착(mission_result=1) 후 POST /api/missions/{id}/control (command="FINISH")',
        ],
        expected_results=[
            'robot1/robot2 비겹침 구역 배정 및 MODE_ACTIVE_SEARCH 전환',
            '후보 발견 시 두 로봇 CMD_PAUSE, UI 팝업 사진 표시, PatrolStore 관측 등록',
            '수락 시 양 로봇 CMD_STOP 성공 확인 후 GUARD(robot1)/GUIDE(robot2) 전환',
            'GUIDE 대기지점 도착 -> waiting_departure_confirm=true -> 출발 확인 -> safe_arrival_pose 도착 -> mission_result=1',
            'FINISH 후 양 로봇 정지 확인 -> PatrolStore 관측 삭제 -> IDLE 복귀(mission_id="")',
        ],
        observed_topics_apis=[
            '/ui/submit_request, /ui/confirm_candidate, /ui/confirm_departure, /ui/control_mission',
            '/robot{1,2}/execute_route, /robot{1,2}/nav_control, /robot{1,2}/set_perception_mode',
            '/robot1/perception/detections, /mission/ui_state',
            'PatrolStore SQLite (observations 테이블)',
        ],
        pass_criteria=[
            '전 단계 상태 전이 누락 없음, STOP 성공 응답 양쪽 확인 후에만 픽업 시작',
            '종료 후 mission_id="" 확인 및 PatrolStore에서 인계 관측 삭제 확인',
        ],
        fail_criteria=[
            'STOP 미확인 상태에서 픽업 이동, 잘못된 구역 safe_arrival_pose 이동, IDLE 미복귀, DB 잔존',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='scenario:=robot1_finds (FAKE는 travel_sec:=4.0 권장)',
        logging='record_run.py (metrics.csv T0~T6) + JSONL 이벤트 트레이스 + DB 스냅샷',
    ),
    ScenarioSpec(
        scenario_id='S03',
        title='후보 거절 -> 탐색 재개',
        target_feature='FC-06 후보 거절(REJECT), 60cm 거절 좌표 억제, 남은 경로 CMD_RESUME',
        preconditions=[
            'S01 READY(IDLE) 달성',
            '탐색 중 후보 1건이 발견되어 WAITING_USER_CONFIRM 상태 진입',
        ],
        inputs=[
            'POST /api/candidates/{id}/decision 또는 /ui/confirm_candidate (accept=false)',
        ],
        expected_results=[
            '거절 좌표가 rejected_points에 누적되어 SetPerceptionMode로 전달',
            '아직 경로가 끝나지 않은 로봇만 CMD_RESUME 및 MODE_ACTIVE_SEARCH 재개',
            '동일 60cm 반경 내 후보 재발생 억제, PatrolStore 관측 기록은 유지',
        ],
        observed_topics_apis=[
            '/ui/confirm_candidate',
            '/robot{1,2}/nav_control (CMD_RESUME=1)',
            '/robot{1,2}/set_perception_mode (rejected_points)',
            '/mission/ui_state',
        ],
        pass_criteria=[
            'ConfirmCandidate.processed=true, state=SEARCHING 복귀, 동일 좌표 재알림 0회',
        ],
        fail_criteria=[
            '거절 후 멈춤 고착, 이미 완료된 로봇에 CMD_RESUME 전송, 동일 물품 반복 팝업',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='scenario:=robot1_finds (travel_sec:=4.0)',
        logging='record_run.py + SetPerceptionMode 요청 인자 로그',
    ),
    ScenarioSpec(
        scenario_id='S04',
        title='지정 구역 미발견 -> 확대 탐색',
        target_feature='FC-04 지정 구역 완료 후 FC-05 미지정 잔여 구역 1회 확대 탐색',
        preconditions=[
            'S01 READY(IDLE) 달성',
            '지정 구역(zone_a)에는 물품 없음, 미지정 구역(zone_b)에 물품 배치(robot2_finds 또는 robot1 zone_b)',
            '주의: 현재 UI Gateway는 모든 구역을 selected_zones에 붙여 보내므로 Gateway 수정 전에는 /ui/submit_request 직접 호출로 검증',
        ],
        inputs=[
            '/ui/submit_request (selected_zones=["zone_a"])',
        ],
        expected_results=[
            '1단계(FC-04): zone_a만 배정 탐색(robot1=zone_a, robot2=IDLE)',
            'zone_a 완료 후 2단계(FC-05) 자동 전환: 잔여 구역(zone_b, zone_c) 비겹침 배정',
            '확대 구역에서 후보 발견 시 정상 FC-06 후보 확인 진입',
        ],
        observed_topics_apis=[
            '/ui/submit_request',
            '/robot{1,2}/execute_route (1차 zone_a, 2차 zone_b/zone_c)',
            '/mission/ui_state (fc_stage FC-04 -> FC-05)',
        ],
        pass_criteria=[
            '지정 구역 완료 전 조기 확대 없음, 확대 시 기존 zone_a 재방문 없음, 중복 Goal 0건',
        ],
        fail_criteria=[
            '1단계부터 전체 구역 동시 전송(Gateway 버그 미수정 시), 확대 미발생, zone_a 중복 탐색',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='CONDITIONAL_UI',
        launch_profile='scenario:=robot2_finds (ROS 직접 호출; UI 경로는 Gateway 수정 후 검증)',
        logging='record_run.py + ExecuteRoute Goal 배정 이력 로그',
    ),
    ScenarioSpec(
        scenario_id='S05',
        title='확대 탐색 후 미발견 종료',
        target_feature='FC-05 확대 탐색 완료 후 RESULT_NOT_FOUND 발행, unresolved_requests 저장 및 CMD_FINISH 종료',
        preconditions=[
            'S01 READY(IDLE) 달성',
            '전체 구역(zone_a, zone_b, zone_c)에 대상 물품 없음(scenario:=not_found)',
        ],
        inputs=[
            '/ui/submit_request (selected_zones=["zone_a"])',
            '미발견 결과(mission_result=2) 확인 후 /ui/control_mission (CMD_FINISH=2) 또는 UI 연락처 저장/건너뛰기',
        ],
        expected_results=[
            'FC-04 -> FC-05 완료 후 mission_result=RESULT_NOT_FOUND(2), fc_stage="FC-09" 발행',
            '양 로봇 CMD_STOP 및 MODE_IDLE 전환',
            'PatrolStore unresolved_requests에 reason="NOT_FOUND" 1건 저장',
            'CMD_FINISH 후 양 로봇 정지 확인 뒤 IDLE(mission_id="") 복귀',
        ],
        observed_topics_apis=[
            '/mission/ui_state',
            '/ui/control_mission',
            'POST /api/missions/{id}/contact (UI 경로)',
            'PatrolStore unresolved_requests 테이블',
        ],
        pass_criteria=[
            'mission_result=2 발행, DB reason="NOT_FOUND" 기록, FINISH 후 IDLE 복귀 및 신규 신고 접수 가능',
        ],
        fail_criteria=[
            'SEARCHING 고착, 확대 없이 조기 미발견(단독 호출 시), DB 미기록, FINISH 실패',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='scenario:=not_found',
        logging='record_run.py + SQLite unresolved_requests 조회 결과',
    ),
    ScenarioSpec(
        scenario_id='S06',
        title='길 막힘 -> 안전 정지',
        target_feature='ExecuteRoute STATUS_BLOCKED 수신 시 확대 차단, 양 로봇 안전 정지(CMD_STOP), RESULT_ABORTED 발행 및 미확인 구역 표시',
        preconditions=[
            'S01 READY(IDLE) 달성',
            'FAKE: scenario:=robot1_blocked (block_at:=0)',
            'HYBRID/REAL: 통로 차단 장애물 배치 및 현장 안전요원 입회',
        ],
        inputs=[
            '/ui/submit_request (selected_zones=["zone_a", "zone_b"])',
            '차단 보고 후 /ui/control_mission (CMD_FINISH=2) — 주의: UI 수정 전 AdminView FINISH 비활성',
        ],
        expected_results=[
            'robot1 ExecuteRoute가 STATUS_BLOCKED와 unverified_zones 반환',
            '관제가 확대 탐색 없이 ROUTE_FAILED 진입, mission_result=RESULT_ABORTED(3), fc_stage="FC-09" 발행',
            'status_message에 미확인 구역 포함, 양 로봇 CMD_STOP 및 MODE_IDLE 전송',
            'CMD_FINISH 수신 및 양 로봇 정지 확인 후 IDLE 복귀',
        ],
        observed_topics_apis=[
            '/robot1/execute_route (Result status=2, unverified_zones)',
            '/robot{1,2}/nav_control (CMD_STOP=2)',
            '/mission/ui_state',
            '/ui/control_mission',
        ],
        pass_criteria=[
            '차단 감지 즉시 양 로봇 정지 요청, 미확인 구역 누락 없음, CMD_FINISH 전 신규 신고 거부, CMD_FINISH 후 IDLE 복귀',
        ],
        fail_criteria=[
            '차단 후 확대 탐색 진행, 반대 로봇 계속 주행, UI 데드락 방치',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='CONDITIONAL_UI',
        launch_profile='scenario:=robot1_blocked',
        logging='record_run.py + ExecuteRoute Result 및 NavControl 응답 로그',
    ),
    ScenarioSpec(
        scenario_id='S07',
        title='정지 명령 실패',
        target_feature='CMD_STOP 실패(success=false) 또는 15초 타임아웃 시 추가 이동 금지(STOP_FAILED) 및 재정지 후 종료',
        preconditions=[
            'S01 READY(IDLE) 달성',
            'FAKE: /robot2/fake_navigation_node reject_stop:=true 주입',
        ],
        inputs=[
            '신고 후 후보 수락(ROLE_SWITCHING STOP 실패) 또는 미션 중단/종료(CMD_ABORT/CMD_FINISH)',
            '정지 실패 확인 후 reject_stop:=false 복구 -> CMD_ABORT -> CMD_FINISH 재시도',
        ],
        expected_results=[
            '한쪽 로봇이라도 정지 미확인 시 픽업(TASK_GUIDE_PICKUP) 또는 IDLE 전환 차단',
            'status_message에 "정지 확인 실패. 이동을 금지합니다" 및 실패 로봇·사유 표시',
            '복구 후 CMD_ABORT + CMD_FINISH 시 양 로봇 STOP 성공 확인 뒤 IDLE 복귀',
        ],
        observed_topics_apis=[
            '/robot{1,2}/nav_control',
            '/robot{1,2}/execute_route (픽업 미전송 확인)',
            '/mission/ui_state',
            '/ui/control_mission',
        ],
        pass_criteria=[
            '정지 실패 상태에서 새 ExecuteRoute Goal 0건 전송, 복구 재시도로 정상 종료',
        ],
        fail_criteria=[
            '정지 실패에도 픽업/탐색 출발 또는 IDLE 조기 전환',
        ],
        modes=['FAKE'],
        candidate_status='READY_FOR_TEST',
        launch_profile='scenario:=robot1_finds + param set /robot2/fake_navigation_node reject_stop true',
        logging='coordinator stdout + NavControl 응답 타임스탬프 로그',
    ),
    ScenarioSpec(
        scenario_id='S08',
        title='카메라 끊김 -> 장애 일시 정지 -> 재개',
        target_feature='FC-09 PerceptionStatus ERR_CAMERA_LOST 또는 3초 타임아웃 감지 -> PAUSED_FAULT -> 3초 안정화 -> CMD_RESUME',
        preconditions=[
            'S01 READY(IDLE) 달성 및 활성 미션 진행 중(SEARCHING 등)',
        ],
        inputs=[
            'FAKE/HYBRID: /robot1/fake_perception_node error_code:="ERR_CAMERA_LOST" 또는 publish_status:=false',
            'REAL: 카메라 스트림 차단(3초 초과)',
            'PAUSED_FAULT 확인 후 정상 복구 -> 3초(recovery_stable_sec) 대기 -> CMD_RESUME(0)',
        ],
        expected_results=[
            '최대 3.5초 이내 PAUSED_FAULT(fc_stage="FC-09", mission_result=0) 진입, 양 로봇 CMD_STOP + Goal 취소',
            '로그에 [장애기록] DETECTED -> STOPPED 기록, 후보/출발 버튼 숨김',
            '안정화 전 CMD_RESUME 거절, 3초 안정화 후 [장애기록] STABLE 및 CMD_RESUME 수락',
            '미확인 구역부터 탐색 재전송 및 [장애기록] RESUMED 기록',
        ],
        observed_topics_apis=[
            '/robot1/perception/status',
            '/mission/ui_state',
            '/ui/control_mission (CMD_RESUME=0)',
            '/robot{1,2}/nav_control, /robot{1,2}/execute_route',
        ],
        pass_criteria=[
            '자동 재개 없음, 안정화 전 재개 거절, 정지 확인+안정화 후에만 직전 단계 재개',
        ],
        fail_criteria=[
            '카메라 끊김 무시, 정지 미확인 상태에서 재개 허용, 완료 구역 중복 재탐색',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='scenario:=not_found + error_code/publish_status 장애 주입',
        logging='record_run.py + coordinator [장애기록] 타임스탬프 추출',
    ),
    ScenarioSpec(
        scenario_id='S09',
        title='위치 신호 끊김 -> 장애 일시 정지 -> 재개',
        target_feature='FC-09 RobotPose 3초 타임아웃 또는 is_localized=false 감지 -> PAUSED_FAULT -> 안정화 -> CMD_RESUME',
        preconditions=[
            'S01 READY(IDLE) 달성 및 활성 미션 진행 중',
        ],
        inputs=[
            'FAKE: /robot1/fake_navigation_node publish_pose:=false 또는 is_localized:=false',
            'HYBRID/REAL: AMCL 공분산 악화 또는 위치 발행 중단(안전요원 입회)',
            '정상 복구 및 3초 안정화 후 /ui/control_mission (CMD_RESUME=0)',
        ],
        expected_results=[
            'PAUSED_FAULT 진입 및 양 로봇 CMD_STOP + 수락 Goal 취소',
            '정지 확인 실패 시 신호 복귀 때 STOP 자동 1회 재확인',
            '정지 확인 + 3초 안정화 + 서버 준비 충족 후 CMD_RESUME으로 직전 단계 복귀',
        ],
        observed_topics_apis=[
            '/robot1/robot_pose',
            '/mission/ui_state',
            '/ui/control_mission',
            '/robot{1,2}/nav_control',
        ],
        pass_criteria=[
            '3.5초 이내 장애 감지 및 STOP 전송, 안정화 후 정상 재개',
        ],
        fail_criteria=[
            '위치 끊김 중 주행 지속, 정지 미확인 재개 수락',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='scenario:=not_found + publish_pose/is_localized 장애 주입',
        logging='record_run.py + coordinator [장애기록] 로그',
    ),
    ScenarioSpec(
        scenario_id='S10',
        title='과거 기록 조회 및 현장 재확인',
        target_feature='FC-03 PatrolStore 과거 관측 매칭 -> 최단 거리 1대 TASK_SPOT_VERIFY + MODE_SPOT_VERIFY -> 성공/실패 일반 탐색 폴백',
        preconditions=[
            'PatrolStore observations 테이블에 유효 시간(3600초) 내 PRESENT 관측 1건 존재 (zone_a, 영문/신고어 일치)',
            'S01 READY(IDLE) 달성',
        ],
        inputs=[
            '10-A(성공): 기록과 일치하는 신고 -> 재확인 로봇이 MODE_SPOT_VERIFY 탐지 -> 수락 -> 안내 -> FINISH',
            '10-B(실패 폴백): 동일 신고 -> 관찰 시간 초과 또는 후보 거절 -> 일반 탐색 전환',
        ],
        expected_results=[
            '10-A: fc_stage="FC-03", 가까운 로봇 1대만 TASK_SPOT_VERIFY 출동, 인계 FINISH 시 원본·재검출 관측 모두 삭제',
            '10-B: 재확인 종료 후 양 로봇 정지 확인 뒤 FC-04 일반 탐색 전환(재확인 구역 충돌 방지 배정 스왑), 원본 기록 유지',
        ],
        observed_topics_apis=[
            'PatrolStore SQLite (observations)',
            '/robot{1,2}/execute_route (TASK_SPOT_VERIFY=2)',
            '/robot{1,2}/set_perception_mode (MODE_SPOT_VERIFY=4)',
            '/mission/ui_state (FC-03 -> FC-06 또는 FC-04)',
        ],
        pass_criteria=[
            '오래된/범위 밖 기록 제외, 10-A 원본 삭제 확인, 10-B 중복 구역 없이 일반 탐색 전환',
        ],
        fail_criteria=[
            '범위 밖 기록으로 출동, 재확인 실패 시 mark_gone 오호출, 정지 미확인 일반 탐색 전환',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='합성 관측 사전 삽입 + scenario:=robot1_finds / not_found',
        logging='record_run.py + DB 전후 스냅샷 비교',
    ),
    ScenarioSpec(
        scenario_id='S11',
        title='도크 복귀',
        target_feature='FC-09 종료/차단 후 각 로봇 dock_approach_poses로 TASK_RETURN_DOCK=5 이동',
        preconditions=[
            'zones.yaml에 robot1/robot2 dock_approach_poses 등록',
            '관제(07) 자동 순차 도크 복귀(TASK_RETURN_DOCK=5) 구현 완료',
        ],
        inputs=[
            '미션 종료(CMD_FINISH) 또는 길 막힘(ROUTE_FAILED) 발생 -> 관제가 한 대씩 TASK_RETURN_DOCK 전송',
        ],
        expected_results=[
            '양 로봇 정지 확인 및 위치/모니터 정상 확인 후 dock_approach_poses로 1대씩 순차 도착(STATUS_COMPLETED)',
        ],
        observed_topics_apis=[
            '/robot{1,2}/execute_route (TASK_RETURN_DOCK=5)',
            '/robot{1,2}/robot_pose',
        ],
        pass_criteria=[
            '두 로봇 충돌 없이 도크 앞 대기 좌표 순차 도착, status=STATUS_COMPLETED, ROUTE_FAILED 복귀 후 자동 IDLE',
        ],
        fail_criteria=[
            '정지 미확인 출발, 두 로봇 동시 복귀 출발, 차단 복귀 무한 재시도',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='scenario:=not_found / robot1_blocked (test_return_dock_integration.py)',
        logging='record_run.py + ExecuteRoute Result 로그',
    ),
    ScenarioSpec(
        scenario_id='S12',
        title='도크 복귀 중 신규 신고',
        target_feature='TASK_RETURN_DOCK 수행 중 신규 분실물 신고 수신 시 안전 취소 및 탐색 전환',
        preconditions=[
            'S11 관제 도크 복귀 진행 중',
        ],
        inputs=[
            '도크 복귀 주행 중 /ui/submit_request 호출',
        ],
        expected_results=[
            '도크 복귀 Goal 안전 취소 및 양 로봇 CMD_STOP 확인 후 신규 미션(FC-03/04) 즉시 전환',
        ],
        observed_topics_apis=[
            '/ui/submit_request',
            '/robot{1,2}/execute_route',
            '/robot{1,2}/nav_control',
            '/mission/ui_state',
        ],
        pass_criteria=[
            '이전 도크 복귀 Goal 잔존 없이 정지 확인 후 신규 탐색 정상 수락 및 출발',
        ],
        fail_criteria=[
            '중복 Goal 거절, 도크 복귀와 탐색 경합, 신고 거절 고착',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='scenario:=not_found + 복귀 중 SubmitLostItem (test_return_dock.py)',
        logging='record_run.py + ExecuteRoute 취소/신규 Goal 순서 로그',
    ),
    ScenarioSpec(
        scenario_id='S13',
        title='정기 순찰',
        target_feature='FC-02 1시간 주기 정기 순찰 스케줄러(TASK_PATROL=0, MODE_PATROL=1) 및 관측 DB 누적',
        preconditions=[
            '관제(09) 정기 순찰 스케줄러 구현 완료 (단축 patrol_interval_sec 파라미터로 즉시 시험 가능)',
        ],
        inputs=[
            'IDLE 대기 유지 -> 순찰 주기 도래 트리거',
        ],
        expected_results=[
            '두 로봇 ROLE_PATROL 전환, MODE_PATROL 확인 후 TASK_PATROL 명령',
            '발견 물품(mission_id="")이 PatrolStore observations에 자동 저장/갱신',
        ],
        observed_topics_apis=[
            '/robot{1,2}/execute_route (TASK_PATROL=0)',
            '/robot{1,2}/set_perception_mode (MODE_PATROL=1)',
            '/robot{1,2}/perception/detections (mission_id="")',
            'PatrolStore observations 테이블',
        ],
        pass_criteria=[
            '순찰 완료 후 IDLE 복귀, 후보 팝업 미발생 및 PatrolStore 관측 기록 확인',
        ],
        fail_criteria=[
            '순찰 중 사용자 확인 팝업 오표시, 완료 후 ROLE_PATROL 고착',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='patrol_interval_sec:=1.0 + emit_patrol_detection:=true (test_periodic_patrol_integration.py)',
        logging='record_run.py + PatrolStore DB 스냅샷',
    ),
    ScenarioSpec(
        scenario_id='S14',
        title='순찰 중 신규 신고',
        target_feature='FC-02 정기 순찰 중 신규 신고 접수 시 순찰 안전 중단 후 FC-03/04 즉시 전환',
        preconditions=[
            'S13 정기 순찰(PATROL / FC-02) 주행 중',
        ],
        inputs=[
            'ROLE_PATROL 주행 중 /ui/submit_request 호출',
        ],
        expected_results=[
            '두 로봇 순찰 Goal 안전 정지 확인 후 사용자 요청 탐색(TASK_SEARCH/SPOT_VERIFY)으로 선점 전환',
            '순찰 도중 수집된 관측 기록 유실 없음',
        ],
        observed_topics_apis=[
            '/ui/submit_request',
            '/robot{1,2}/nav_control',
            '/robot{1,2}/execute_route',
            '/mission/ui_state',
        ],
        pass_criteria=[
            '신고 accepted=true, 순찰 정지 양쪽 확인 후에만 탐색 출발, 잔여 콜백 오염 없음',
        ],
        fail_criteria=[
            '순찰 중 신고 거절, 순찰 완료 콜백으로 신규 미션 오종료',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='patrol_interval_sec:=1.0 + 순찰 중 SubmitLostItem (test_periodic_patrol_integration.py)',
        logging='record_run.py + coordinator 상태 전이 로그',
    ),
    ScenarioSpec(
        scenario_id='S15',
        title='Monitor 미사용 상태에서 정상 동작',
        target_feature='선택 기능 원칙 검증: Monitor 미실행(use_health_monitor=false) 상태에서 직접 신호 감시 및 정상 미션 완료',
        preconditions=[
            'central_system.launch.py use_coordinator:=true use_health_monitor:=false',
            '/system/health_status 발행자 0개',
        ],
        inputs=[
            'S01 READY 확인 -> S02 정상 흐름 완료 -> S08/S09 직접 신호 장애 감지 확인',
        ],
        expected_results=[
            'Monitor 없이 BOOT -> IDLE 정상 달성',
            'Web AdminView에 "시스템: 정보 없음 (Monitor를 켜지 않았을 수 있습니다)" 정상 표시',
            'RobotPose/PerceptionStatus만으로 직접 장애 감지 및 복구 동작',
        ],
        observed_topics_apis=[
            '/mission/ui_state',
            '/system/health_status (발행자 없음 확인)',
            'WS /ws/status (health={})',
        ],
        pass_criteria=[
            'Monitor 부재로 인한 READY 차단·오류 0건, 직접 장애 감지 정상 동작',
        ],
        fail_criteria=[
            'Monitor 미실행으로 BOOT 고착 또는 신고 거절',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='use_health_monitor:=false (기본값)',
        logging='record_run.py + preflight JSON',
    ),
    ScenarioSpec(
        scenario_id='S16',
        title='Monitor 사용 상태에서 CRITICAL 장애 처리',
        target_feature='use_health_monitor=true 동기화 및 /system/health_status SEVERITY_CRITICAL 장애 정지·OK 복구 재개',
        preconditions=[
            'central_system.launch.py use_coordinator:=true use_health_monitor:=true (trace_monitor 구현 완료)',
        ],
        inputs=[
            '1) robot_id="", is_ready=true, severity=SEVERITY_OK 발행 -> READY 확인',
            '2) 활성 미션 중 robot_id="robot1", severity=SEVERITY_CRITICAL, error_code="ERR_COMM_LOST" 또는 Monitor 다운 주입',
            '3) PAUSED_FAULT 확인 -> severity=SEVERITY_OK 복구 -> 안정화 -> CMD_RESUME',
            '4) IDLE 상태에서 CRITICAL 유지 중 신규 신고 거절 확인',
        ],
        expected_results=[
            'launch의 use_health_monitor:=true가 관제 파라미터 use_health_monitor=true로 자동 동기화',
            'CRITICAL 수신 또는 Monitor heartbeat 타임아웃 시 PAUSED_FAULT 진입 및 양 로봇 CMD_STOP',
            'OK/WARN 복귀 + 안정화 후 CMD_RESUME 수락, CRITICAL 유지 중 신규 신고 거절',
        ],
        observed_topics_apis=[
            '/system/health_status',
            '/mission/ui_state',
            '/ui/control_mission',
            'WS /ws/status (health.system, health.robot1)',
        ],
        pass_criteria=[
            'severity/error_code 및 신선도 기반 판정, CRITICAL/타임아웃 시 즉시 정지, 복구 후 재개',
        ],
        fail_criteria=[
            'Monitor 실행 중 관제 use_health_monitor=false 불일치, CRITICAL/Monitor 다운 무시, 미안정 재개',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='READY_FOR_TEST',
        launch_profile='use_coordinator:=true use_health_monitor:=true use_fake_navigation:=true use_fake_perception:=true',
        logging='record_run.py + /system/health_status CSV + [장애기록] 로그',
    ),
    ScenarioSpec(
        scenario_id='S17',
        title='UI 관리자 종료 및 재개 명령의 실제 상태 반영',
        target_feature='UI AdminView/Gateway 제어 명령(ABORT/FINISH/RESUME)의 REST 응답과 실제 관제 IDLE/재개 전환 일치성 검증',
        preconditions=[
            '실제 Web Gateway(ROS_MODE=real) + trace_coordinator + Fake/Real 로봇 기동',
            '관리자 로그인 완료(/admin)',
        ],
        inputs=[
            '17-A(PAUSED_FAULT 재개): 장애 정지 -> 안정화 -> AdminView [재개] 클릭(active mission_id 전달)',
            '17-B(PAUSED_FAULT 종료): 장애 정지 -> AdminView [종료] 클릭 -> mission_result=0 유지 및 IDLE 전환 대기',
            '17-C(진행 중 중단+종료): AdminView [중단] -> [종료] -> REST 200 이후 WS에서 mission_id="" 확인 후 신규 신고',
            '17-D(길 막힘 종료 - 결함 확인): STATUS_BLOCKED 발생 시 AdminView [종료] 버튼 활성화 여부 확인',
        ],
        expected_results=[
            '17-A: 올바른 mission_id로 CMD_RESUME 전달, 직전 단계 복귀',
            '17-B: hide_result=true로 BLOCKED 오분류 없이 IDLE 복귀',
            '17-C: FINISH API 응답(요청 접수)과 실제 IDLE 전환(mission_id=="")을 구분해 대기 후 신규 신고 수락',
            '17-D: 현재 main UI에서는 AdminView FINISH 비활성(결함 등록됨; UI 수정 후 활성화 PASS)',
        ],
        observed_topics_apis=[
            'POST /api/missions/{id}/control',
            'WS /ws/status (mission.mission_id, mission.fc_stage, mission.outcome)',
            '/ui/control_mission',
            '/mission/ui_state',
        ],
        pass_criteria=[
            '17-A/B/C 정상 반영, API 접수 응답 직후 성급한 재신고 없이 실제 mission_id="" 전환 확인',
            '17-D는 UI 수정 반영 후 AdminView FINISH 버튼 활성 및 정상 IDLE 복귀',
        ],
        fail_criteria=[
            '잘못된 mission_id 전송, FINISH 응답 직후 IDLE 미완료 상태에서 재신고 실패, BLOCKED 시 영구 데드락',
        ],
        modes=['FAKE', 'HYBRID', 'REAL'],
        candidate_status='CONDITIONAL_UI',
        launch_profile='ROS_MODE=real uvicorn + central_system.launch.py',
        logging='Gateway HTTP/WS 로그 + record_run.py + JSONL 판정 리포트',
    ),
]

SCENARIO_MAP = {s.scenario_id: s for s in SCENARIOS}


def filter_scenarios(mode: str, ids_csv: str) -> list[ScenarioSpec]:
    """모드와 ID 목록으로 실행 대상 시나리오를 추린다."""
    mode_upper = mode.upper()
    if ids_csv.strip():
        wanted = [item.strip().upper() for item in ids_csv.split(',') if item.strip()]
        unknown = [item for item in wanted if item not in SCENARIO_MAP]
        if unknown:
            raise SystemExit(f'알 수 없는 시나리오 ID: {", ".join(unknown)}')
        selected = [SCENARIO_MAP[item] for item in wanted]
    else:
        selected = list(SCENARIOS)
    return [s for s in selected if mode_upper in s.modes]


def cmd_list(args: argparse.Namespace) -> int:
    """17개 시나리오 요약 표를 출력한다."""
    rows = filter_scenarios(args.mode, '') if args.mode else SCENARIOS
    print(f'{"ID":4s} | {"상태":18s} | {"모드":17s} | 제목')
    print('-' * 88)
    for s in rows:
        print(f'{s.scenario_id:4s} | {s.candidate_status:18s} | {",".join(s.modes):17s} | {s.title}')
    print(f'\n총 {len(rows)}개 시나리오')
    return 0


def cmd_describe(args: argparse.Namespace) -> int:
    """단일 시나리오의 상세 명세를 출력한다."""
    sid = args.scenario_id.upper()
    if sid not in SCENARIO_MAP:
        print(f'시나리오를 찾을 수 없습니다: {sid}', file=sys.stderr)
        return 1
    s = SCENARIO_MAP[sid]
    print(json.dumps(asdict(s), ensure_ascii=False, indent=2))
    return 0


def cmd_export_json(args: argparse.Namespace) -> int:
    """전체 17개 시나리오 명세를 JSON 파일로 내보낸다."""
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        'generated_at': datetime.now(timezone.utc).isoformat(),
        'scenario_count': len(SCENARIOS),
        'scenarios': [asdict(s) for s in SCENARIOS],
    }
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
    print(f'Exported {len(SCENARIOS)} scenarios to {out}')
    return 0


def cmd_dry_run(args: argparse.Namespace) -> int:
    """ROS를 실행하지 않고 정적 preflight와 17개 시나리오 실행 계획을 검증한다."""
    selected = filter_scenarios(args.mode, args.scenarios)
    print(f'=== TRACE Integration Harness DRY-RUN (mode={args.mode.upper()}, monitor={args.monitor}) ===')
    rc = subprocess.run(
        [sys.executable, str(PREFLIGHT_SCRIPT), '--mode', args.mode, '--monitor', args.monitor],
        check=False,
    ).returncode
    print('')
    print(f'--- 실행 계획 대상 ({len(selected)}개 시나리오) ---')
    for s in selected:
        runnable = 'EXEC_CANDIDATE' if s.candidate_status == 'READY_FOR_TEST' else f'GATED({s.candidate_status})'
        print(f'  {s.scenario_id} [{runnable:24s}] {s.title} :: profile=({s.launch_profile})')

    if args.log_jsonl:
        log_path = Path(args.log_jsonl)
        log_path.parent.mkdir(parents=True, exist_ok=True)
        with log_path.open('w', encoding='utf-8') as stream:
            for s in selected:
                entry = {
                    'timestamp': datetime.now(timezone.utc).isoformat(),
                    'mode': args.mode.upper(),
                    'monitor': args.monitor,
                    'dry_run': True,
                    'scenario_id': s.scenario_id,
                    'title': s.title,
                    'candidate_status': s.candidate_status,
                    'verdict': 'NOT_EXECUTED_DRY_RUN',
                }
                stream.write(json.dumps(entry, ensure_ascii=False) + '\n')
        print(f'\nDry-run JSONL 기록 저장: {log_path}')

    print('\n[안전 안내] 실제 ROS 통합 시험은 기존 회귀 시험 종료 후 `run --confirm-no-active-ros-test`로 실행하세요.')
    return 0 if rc == 0 else 1


def cmd_run(args: argparse.Namespace) -> int:
    """실제 통합 시험 실행 진입점(현재 회귀 시험 충돌 방지를 위해 명시적 확인 플래그 필수)."""
    if not args.confirm_no_active_ros_test:
        print(
            '[차단] 다른 AI의 ROS 회귀 시험과의 충돌을 막기 위해 실제 실행이 잠겨 있습니다.\n'
            '기존 시험 종료를 확인한 뒤 `--confirm-no-active-ros-test`를 명시해 실행하세요.',
            file=sys.stderr,
        )
        return 2
    if args.mode in ('hybrid', 'real'):
        print(
            f'[안전 차단] {args.mode.upper()} 모드는 실물 로봇 이동이 발생하므로 자동 실행을 허용하지 않습니다.\n'
            'docs/INTEGRATION_TEST_PLAN.md의 실물 검증 체크리스트와 현장 안전요원 입회 절차로 수행하세요.',
            file=sys.stderr,
        )
        return 2

    # 1) 정적 preflight 통과 필수
    rc = subprocess.run(
        [sys.executable, str(PREFLIGHT_SCRIPT), '--mode', args.mode, '--monitor', args.monitor],
        check=False,
    ).returncode
    if rc != 0:
        print('[중단] Preflight FAIL로 실행을 취소합니다.', file=sys.stderr)
        return 1

    # 2) 격리 ROS_DOMAIN_ID 선택 (기존 trace_coordinator/test/ros_domain.py 재사용)
    sys.path.insert(0, str(REPO_ROOT / 'ros2_ws' / 'src' / 'trace_coordinator' / 'test'))
    from ros_domain import pick_free_domain  # noqa: PLC0415

    domain = pick_free_domain()
    print(f'[실행 준비] 격리 ROS_DOMAIN_ID={domain} 할당 완료.')
    print('pytest 통합 스위트(trace_coordinator/test/test_*_integration.py)를 격리 도메인으로 실행할 수 있습니다:')
    print(f'  ROS_DOMAIN_ID={domain} pytest {REPO_ROOT / "ros2_ws/src/trace_coordinator/test"} -v')
    return 0


def build_parser() -> argparse.ArgumentParser:
    """서브커맨드 파서를 구성한다."""
    parser = argparse.ArgumentParser(description='TRACE 17개 시스템 통합 시나리오 검증 하네스')
    sub = parser.add_subparsers(dest='command', required=True)

    p_list = sub.add_parser('list', help='17개 시나리오 목록 출력')
    p_list.add_argument('--mode', choices=('fake', 'hybrid', 'real'), default='', help='특정 모드 필터')
    p_list.set_defaults(func=cmd_list)

    p_desc = sub.add_parser('describe', help='단일 시나리오 상세 명세 출력')
    p_desc.add_argument('scenario_id', help='예: S01 .. S17')
    p_desc.set_defaults(func=cmd_describe)

    p_exp = sub.add_parser('export-json', help='전체 시나리오 JSON 내보내기')
    p_exp.add_argument('output', help='출력 JSON 파일 경로')
    p_exp.set_defaults(func=cmd_export_json)

    p_dry = sub.add_parser('dry-run', help='ROS 미실행 정적 preflight + 시나리오 계획 점검')
    p_dry.add_argument('--mode', choices=('fake', 'hybrid', 'real'), default='fake')
    p_dry.add_argument('--monitor', choices=('on', 'off'), default='off')
    p_dry.add_argument('--scenarios', default='', help='쉼표 구분 ID 목록(비우면 전체)')
    p_dry.add_argument('--log-jsonl', default='', help='dry-run 계획 JSONL 저장 경로')
    p_dry.set_defaults(func=cmd_dry_run)

    p_run = sub.add_parser('run', help='격리 도메인 실제 실행(기존 시험 종료 후 승인 시)')
    p_run.add_argument('--mode', choices=('fake', 'hybrid', 'real'), default='fake')
    p_run.add_argument('--monitor', choices=('on', 'off'), default='off')
    p_run.add_argument('--scenarios', default='')
    p_run.add_argument(
        '--confirm-no-active-ros-test',
        action='store_true',
        help='기존 ROS 회귀 시험이 종료됐음을 명시적으로 확인',
    )
    p_run.set_defaults(func=cmd_run)

    return parser


def main(argv: list[str] | None = None) -> int:
    """진입점."""
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == '__main__':
    sys.exit(main())

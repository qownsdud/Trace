#!/usr/bin/env python3
"""TRACE 시스템 통합 Preflight 및 인터페이스 계약 정적/동적 검증 도구.

기본 실행은 **정적 검증 전용**으로 동작하며 ROS 프로세스, colcon, pytest, Gazebo를
실행하지 않는다. 실제 실행 중인 ROS 2 그래프 검사는 `--check-graph`를 명시할 때만 수행한다.

사용 예:
    python3 tools/integration/preflight.py --mode fake --monitor off
    python3 tools/integration/preflight.py --mode hybrid --monitor off
    python3 tools/integration/preflight.py --mode real --monitor on --json /tmp/preflight.json
    python3 tools/integration/preflight.py --mode fake --check-graph
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from typing import Any

import yaml

# 저장소 루트와 주요 경로 상수다.
REPO_ROOT = Path(__file__).resolve().parents[2]
ROS_SRC = REPO_ROOT / 'ros2_ws' / 'src'
ROS_INSTALL = REPO_ROOT / 'ros2_ws' / 'install'

# 모드별 필수 패키지 및 실행 파일(console_scripts / lib programs) 계약이다.
BASE_PACKAGES: dict[str, list[str]] = {
    'trace_interfaces': [],
    'trace_storage': [],
    'trace_bringup': ['wait_initial_pose.py'],
    'trace_coordinator': ['coordinator_node'],
}

MODE_PACKAGES: dict[str, dict[str, list[str]]] = {
    'fake': {
        'trace_fakes': ['fake_navigation_node', 'fake_perception_node'],
        'trace_navigation': ['navigation_node'],
    },
    'hybrid': {
        'trace_navigation': ['navigation_node', 'part1_integration_test'],
        'trace_fakes': ['fake_perception_node'],
    },
    'real': {
        'trace_navigation': ['navigation_node', 'part1_integration_test'],
        'trace_perception': ['perception_node'],
    },
}

MONITOR_PACKAGE: dict[str, list[str]] = {
    'trace_monitor': ['health_monitor_node'],
}

# trace_interfaces 14종 공식 계약이다.
EXPECTED_IDLS: dict[str, list[str]] = {
    'msg': [
        'DetectionEvent.msg',
        'GuardAlert.msg',
        'MissionUiState.msg',
        'PerceptionStatus.msg',
        'RobotPose.msg',
        'SystemHealth.msg',
    ],
    'srv': [
        'ConfirmCandidate.srv',
        'ConfirmDeparture.srv',
        'ControlMission.srv',
        'NavControl.srv',
        'SetPerceptionMode.srv',
        'SubmitLostItem.srv',
        'ValidatePath.srv',
    ],
    'action': [
        'ExecuteRoute.action',
    ],
}

# 개선 관제(integration/eunjeong-trace-robustness)의 신규 파라미터 및 안전 하한이다.
REQUIRED_COORDINATOR_PARAMS = (
    'stop_response_timeout_sec',
    'recovery_stable_sec',
    'health_timeout_sec',
    'return_timeout_sec',
    'spot_verify_max_age_sec',
    'spot_verify_timeout_sec',
    'spot_verify_observe_sec',
    'patrol_interval_sec',
    'patrol_timeout_sec',
    'use_health_monitor',
)

# 실제 trace_perception 노드가 필수 선언하는 perception.yaml 키 17종이다.
REQUIRED_PERCEPTION_YAML_KEYS = (
    'yoloe_weights',
    'finetuned_weights',
    'device',
    'image_size',
    'confidence',
    'patrol_names',
    'process_hz',
    'pair_slop_sec',
    'camera_timeout_sec',
    'focal_scale',
    'robot1_camera_pitch_deg',
    'depth_min_mm',
    'depth_max_mm',
    'same_item_radius_m',
    'guard_radius_m',
    'guard_missing_sec',
    'crop_margin',
)

# 정적 인터페이스 연결 계약: (파일 상대 경로, 필수 토큰 목록, 설명)
STATIC_CONTRACT_RULES: list[tuple[str, list[str], str]] = [
    (
        'ros2_ws/src/trace_coordinator/trace_coordinator/coordinator_node.py',
        [
            '/mission/ui_state',
            '/system/health_status',
            '/ui/submit_request',
            '/ui/confirm_candidate',
            '/ui/confirm_departure',
            '/ui/control_mission',
            'set_perception_mode',
            'nav_control',
            'execute_route',
            'robot_pose',
            'perception/detections',
            'perception/guard_alert',
            'perception/status',
        ],
        'Coordinator ROS 2 인터페이스 계약',
    ),
    (
        'ros2_ws/src/trace_navigation/trace_navigation/navigation_node.py',
        ['execute_route', 'nav_control', 'trace_navigation_node'],
        'Navigation 노드 ROS 2 인터페이스 계약',
    ),
    (
        'ros2_ws/src/trace_perception/trace_perception/perception_node.py',
        [
            'trace_perception_node',
            'perception/detections',
            'perception/guard_alert',
            'perception/status',
            'set_perception_mode',
            'oakd/rgb',
            'oakd/stereo',
        ],
        'Perception 노드 ROS 2 인터페이스 계약',
    ),
    (
        'ros2_ws/src/trace_ui/backend/contract.py',
        [
            '/mission/ui_state',
            '/system/health_status',
            '/ui/submit_request',
            '/ui/confirm_candidate',
            '/ui/confirm_departure',
            '/ui/control_mission',
        ],
        'UI Gateway ROS 2 인터페이스 계약',
    ),
    (
        'ros2_ws/src/trace_monitor/trace_monitor/health_monitor_node.py',
        [
            'trace_health_monitor_node',
            '/system/health_status',
            'robot_pose',
            'perception/status',
        ],
        'Health Monitor 노드 ROS 2 인터페이스 계약',
    ),
]

# 라이브 그래프 검증 시 기대되는 토픽/서비스/액션 타입 계약이다.
LIVE_TOPIC_CONTRACTS: dict[str, str] = {
    '/mission/ui_state': 'trace_interfaces/msg/MissionUiState',
    '/robot1/robot_pose': 'trace_interfaces/msg/RobotPose',
    '/robot2/robot_pose': 'trace_interfaces/msg/RobotPose',
    '/robot1/perception/status': 'trace_interfaces/msg/PerceptionStatus',
    '/robot2/perception/status': 'trace_interfaces/msg/PerceptionStatus',
    '/robot1/perception/detections': 'trace_interfaces/msg/DetectionEvent',
    '/robot2/perception/detections': 'trace_interfaces/msg/DetectionEvent',
    '/robot1/perception/guard_alert': 'trace_interfaces/msg/GuardAlert',
    '/robot2/perception/guard_alert': 'trace_interfaces/msg/GuardAlert',
}

LIVE_SERVICE_CONTRACTS: dict[str, str] = {
    '/ui/submit_request': 'trace_interfaces/srv/SubmitLostItem',
    '/ui/confirm_candidate': 'trace_interfaces/srv/ConfirmCandidate',
    '/ui/confirm_departure': 'trace_interfaces/srv/ConfirmDeparture',
    '/ui/control_mission': 'trace_interfaces/srv/ControlMission',
    '/robot1/nav_control': 'trace_interfaces/srv/NavControl',
    '/robot2/nav_control': 'trace_interfaces/srv/NavControl',
    '/robot1/set_perception_mode': 'trace_interfaces/srv/SetPerceptionMode',
    '/robot2/set_perception_mode': 'trace_interfaces/srv/SetPerceptionMode',
}

LIVE_ACTION_CONTRACTS: dict[str, str] = {
    '/robot1/execute_route': 'trace_interfaces/action/ExecuteRoute',
    '/robot2/execute_route': 'trace_interfaces/action/ExecuteRoute',
}


@dataclass
class CheckResult:
    """단일 Preflight 점검 항목 결과."""

    check_id: str
    category: str  # static | env | gpu | live_graph
    status: str  # PASS | WARN | FAIL | SKIP
    summary: str
    detail: str = ''


def parse_console_scripts(pkg_dir: Path) -> set[str]:
    """패키지의 setup.py 또는 CMakeLists.txt에서 등록된 실행 파일 이름을 정적으로 추출한다."""
    executables: set[str] = set()
    setup_py = pkg_dir / 'setup.py'
    if setup_py.is_file():
        text = setup_py.read_text(encoding='utf-8')
        for match in re.finditer(r"['\"]([A-Za-z0-9_.-]+)\s*=\s*[A-Za-z0-9_.:]+['\"]", text):
            executables.add(match.group(1))
    cmake = pkg_dir / 'CMakeLists.txt'
    if cmake.is_file():
        text = cmake.read_text(encoding='utf-8')
        for block in re.finditer(r'PROGRAMS\s+([^\)]+)', text):
            for token in block.group(1).split():
                if token == 'DESTINATION':
                    break
                if '/' in token or token.endswith('.py'):
                    executables.add(Path(token).name)
    return executables


def check_packages_and_executables(mode: str, monitor: bool) -> list[CheckResult]:
    """필수 ROS 패키지 존재 여부, package.xml, 실행 파일 등록 및 설치 여부를 점검한다."""
    results: list[CheckResult] = []
    required: dict[str, list[str]] = {}
    for mapping in (BASE_PACKAGES, MODE_PACKAGES[mode]):
        for pkg, exes in mapping.items():
            required.setdefault(pkg, [])
            for exe in exes:
                if exe not in required[pkg]:
                    required[pkg].append(exe)
    if monitor:
        for pkg, exes in MONITOR_PACKAGE.items():
            required[pkg] = list(exes)

    for pkg, expected_exes in required.items():
        pkg_dir = ROS_SRC / pkg
        pkg_xml = pkg_dir / 'package.xml'
        if not pkg_xml.is_file():
            status = 'FAIL'
            detail = (
                f'{pkg_xml} 없음. '
                + ('trace_monitor는 현재 미구현(선택 기능)이므로 --monitor off로 실행해야 함.' if pkg == 'trace_monitor' else '')
            )
            results.append(CheckResult(f'PKG-{pkg}', 'static', status, f'{pkg} ROS 패키지 누락', detail.strip()))
            continue

        registered = parse_console_scripts(pkg_dir)
        missing_exes = [exe for exe in expected_exes if exe not in registered]
        if missing_exes:
            results.append(
                CheckResult(
                    f'PKG-{pkg}',
                    'static',
                    'FAIL',
                    f'{pkg} 실행 파일 미등록: {", ".join(missing_exes)}',
                    f'등록 확인됨: {sorted(registered)}',
                )
            )
            continue

        installed_dir = ROS_INSTALL / pkg
        if not installed_dir.is_dir():
            results.append(
                CheckResult(
                    f'PKG-{pkg}',
                    'static',
                    'WARN',
                    f'{pkg} 소스·실행 파일 정적 확인 완료 (미빌드 상태)',
                    f'실행 전 colcon build 필요: {expected_exes or ["library/config"]}',
                )
            )
        else:
            missing_bins = [
                exe
                for exe in expected_exes
                if not (installed_dir / 'lib' / pkg / exe).is_file()
            ]
            if missing_bins:
                results.append(
                    CheckResult(
                        f'PKG-{pkg}',
                        'static',
                        'FAIL',
                        f'{pkg} install/lib 실행 파일 누락: {", ".join(missing_bins)}',
                        'colcon build 재실행 필요',
                    )
                )
            else:
                results.append(
                    CheckResult(
                        f'PKG-{pkg}',
                        'static',
                        'PASS',
                        f'{pkg} 소스 및 설치 산출물 확인 완료',
                        f'executables={expected_exes}',
                    )
                )
    return results


def check_idls_and_contracts() -> list[CheckResult]:
    """trace_interfaces 14종 IDL 존재 및 주요 노드의 인터페이스 이름 정적 계약을 검증한다."""
    results: list[CheckResult] = []
    idl_root = ROS_SRC / 'trace_interfaces'
    missing: list[str] = []
    for subdir, filenames in EXPECTED_IDLS.items():
        for name in filenames:
            if not (idl_root / subdir / name).is_file():
                missing.append(f'{subdir}/{name}')
    if missing:
        results.append(CheckResult('IDL-14', 'static', 'FAIL', 'trace_interfaces IDL 누락', ', '.join(missing)))
    else:
        results.append(CheckResult('IDL-14', 'static', 'PASS', 'trace_interfaces 14종(msg 6, srv 7, action 1) 확인'))

    for idx, (rel_path, tokens, label) in enumerate(STATIC_CONTRACT_RULES, start=1):
        target = REPO_ROOT / rel_path
        if not target.is_file():
            results.append(CheckResult(f'CONTRACT-{idx}', 'static', 'FAIL', f'{label}: 파일 없음', rel_path))
            continue
        text = target.read_text(encoding='utf-8')
        absent = [tok for tok in tokens if tok not in text]
        if absent:
            results.append(
                CheckResult(
                    f'CONTRACT-{idx}',
                    'static',
                    'FAIL',
                    f'{label}: 인터페이스 토큰 누락',
                    f'missing={absent} in {rel_path}',
                )
            )
        else:
            results.append(CheckResult(f'CONTRACT-{idx}', 'static', 'PASS', f'{label} 정적 일치'))
    return results


def check_configs_and_ssot(mode: str, monitor: bool) -> list[CheckResult]:
    """YAML 설정, map.yaml/pgm, zones.yaml, zone_areas SSOT, Monitor 동기화를 점검한다."""
    results: list[CheckResult] = []
    bringup = ROS_SRC / 'trace_bringup'

    # 1) map.yaml & map.pgm
    map_yaml = bringup / 'maps' / 'map.yaml'
    if not map_yaml.is_file():
        results.append(CheckResult('CFG-MAP', 'static', 'FAIL', 'map.yaml 없음', str(map_yaml)))
    else:
        data = yaml.safe_load(map_yaml.read_text(encoding='utf-8')) or {}
        img_name = data.get('image', '')
        img_path = map_yaml.parent / img_name if img_name else None
        if not img_name or not img_path or not img_path.is_file():
            results.append(CheckResult('CFG-MAP', 'static', 'FAIL', 'map.yaml의 image(.pgm) 누락', str(img_path)))
        else:
            results.append(
                CheckResult(
                    'CFG-MAP',
                    'static',
                    'PASS',
                    f'지도 파일 확인 ({img_name}, resolution={data.get("resolution")})',
                    f'origin={data.get("origin")}',
                )
            )

    # 2) zones.yaml
    zones_yaml = bringup / 'config' / 'zones.yaml'
    zones_data: dict[str, Any] = {}
    if not zones_yaml.is_file():
        results.append(CheckResult('CFG-ZONES', 'static', 'FAIL', 'zones.yaml 없음', str(zones_yaml)))
    else:
        zones_data = yaml.safe_load(zones_yaml.read_text(encoding='utf-8')) or {}
        map_frame = zones_data.get('map_frame')
        zone_ids = [z.get('zone_id') for z in zones_data.get('zones', [])]
        wait_ids = [w.get('zone_id') for w in zones_data.get('user_wait_zones', [])]
        dock_ns = [d.get('robot_ns') for d in zones_data.get('dock_approach_poses', [])]
        issues = []
        if map_frame != 'map':
            issues.append(f'map_frame={map_frame!r} != "map"')
        if not zone_ids:
            issues.append('zones 비어 있음')
        if not wait_ids:
            issues.append('user_wait_zones 비어 있음')
        if set(dock_ns) != {'robot1', 'robot2'}:
            issues.append(f'dock_approach_poses={dock_ns} (robot1, robot2 필요)')
        if issues:
            results.append(CheckResult('CFG-ZONES', 'static', 'FAIL', 'zones.yaml 계약 오류', '; '.join(issues)))
        else:
            results.append(
                CheckResult(
                    'CFG-ZONES',
                    'static',
                    'PASS',
                    f'zones.yaml 정합 (zones={zone_ids}, wait={wait_ids}, docks={dock_ns})',
                )
            )

    # 3) trace_params.yaml & 신규 관제 파라미터
    params_yaml = bringup / 'config' / 'trace_params.yaml'
    if not params_yaml.is_file():
        results.append(CheckResult('CFG-PARAMS', 'static', 'FAIL', 'trace_params.yaml 없음', str(params_yaml)))
    else:
        pdata = yaml.safe_load(params_yaml.read_text(encoding='utf-8')) or {}
        coord_params = (pdata.get('trace_coordinator_node') or {}).get('ros__parameters') or {}
        missing_params = [k for k in REQUIRED_COORDINATOR_PARAMS if k not in coord_params]
        stop_to = coord_params.get('stop_response_timeout_sec')
        if missing_params:
            results.append(
                CheckResult(
                    'CFG-PARAMS',
                    'static',
                    'FAIL',
                    f'trace_params.yaml 관제 신규 파라미터 누락: {", ".join(missing_params)}',
                )
            )
        elif not isinstance(stop_to, (int, float)) or stop_to <= 12.0:
            results.append(
                CheckResult(
                    'CFG-PARAMS',
                    'static',
                    'FAIL',
                    f'stop_response_timeout_sec={stop_to} 안전 조건 위반 (> 12.0 필요)',
                )
            )
        else:
            results.append(
                CheckResult(
                    'CFG-PARAMS',
                    'static',
                    'PASS',
                    'trace_params.yaml 관제 신규 파라미터 10종 반영 확인',
                    f'stop_response_timeout_sec={stop_to}, use_health_monitor={coord_params.get("use_health_monitor")}',
                )
            )
        if 'trace_common' in pdata:
            results.append(
                CheckResult(
                    'CFG-COMMON-KEY',
                    'static',
                    'WARN',
                    'trace_params.yaml의 trace_common 섹션은 ROS 노드명이 아니어서 노드에 자동 주입되지 않음',
                    '팀 합의 후 /** 전환 또는 참조 템플릿 유지 결정 필요',
                )
            )

    # 4) zone_areas.yaml SSOT 중복 및 좌표 드리프트 검사
    ui_areas_path = ROS_SRC / 'trace_ui' / 'config' / 'zone_areas.yaml'
    coord_areas_path = ROS_SRC / 'trace_coordinator' / 'trace_coordinator' / 'zone_areas.yaml'
    if ui_areas_path.is_file() and coord_areas_path.is_file():
        ui_areas = (yaml.safe_load(ui_areas_path.read_text(encoding='utf-8')) or {}).get('areas', {})
        coord_areas = (yaml.safe_load(coord_areas_path.read_text(encoding='utf-8')) or {}).get('areas', {})
        drift = [
            z for z in coord_areas
            if ui_areas.get(z) != coord_areas.get(z)
        ]
        if drift:
            results.append(
                CheckResult(
                    'SSOT-AREAS',
                    'static',
                    'FAIL',
                    f'zone_areas.yaml UI↔Coordinator 사본 불일치: {drift}',
                    f'{ui_areas_path} vs {coord_areas_path}',
                )
            )
        else:
            results.append(
                CheckResult(
                    'SSOT-AREAS',
                    'static',
                    'WARN',
                    'zone_areas.yaml UI↔Coordinator A~C 좌표 일치 (단, SSOT 사본 분리 상태)',
                    '정식 실측 후 trace_bringup/config/zones.yaml 통합 합의 필요',
                )
            )
    else:
        results.append(
            CheckResult(
                'SSOT-AREAS',
                'static',
                'WARN',
                'zone_areas.yaml 파일 일부 없음',
                f'ui={ui_areas_path.is_file()}, coord={coord_areas_path.is_file()}',
            )
        )

    # 5) real perception YAML 검사
    perc_yaml = ROS_SRC / 'trace_perception' / 'config' / 'perception.yaml'
    if mode == 'real':
        if not perc_yaml.is_file():
            results.append(CheckResult('CFG-PERCEPTION', 'static', 'FAIL', 'perception.yaml 없음', str(perc_yaml)))
        else:
            ydata = yaml.safe_load(perc_yaml.read_text(encoding='utf-8')) or {}
            pparams = (ydata.get('/**') or {}).get('ros__parameters') or {}
            missing_p = [k for k in REQUIRED_PERCEPTION_YAML_KEYS if k not in pparams]
            if missing_p:
                results.append(
                    CheckResult(
                        'CFG-PERCEPTION',
                        'static',
                        'FAIL',
                        f'perception.yaml 필수 파라미터 누락: {", ".join(missing_p)}',
                    )
                )
            else:
                results.append(
                    CheckResult(
                        'CFG-PERCEPTION',
                        'static',
                        'PASS',
                        f'perception.yaml 17종 파라미터 확인 (weights={pparams.get("yoloe_weights")})',
                    )
                )

    # 6) nav2.yaml 및 행동 트리 파일 검사 (hybrid/real)
    nav2_yaml = bringup / 'config' / 'nav2.yaml'
    bt_xml = bringup / 'config' / 'replan_2hz_smooth.xml'
    if mode in ('hybrid', 'real'):
        if not nav2_yaml.is_file() or not bt_xml.is_file():
            results.append(
                CheckResult(
                    'CFG-NAV2',
                    'static',
                    'FAIL',
                    'nav2.yaml 또는 replan_2hz_smooth.xml 누락',
                )
            )
        else:
            nav2_text = nav2_yaml.read_text(encoding='utf-8')
            trace_root_env = os.environ.get('TRACE_ROOT', '')
            if 'TRACE_ROOT' in nav2_text and not trace_root_env:
                results.append(
                    CheckResult(
                        'CFG-NAV2',
                        'static',
                        'WARN',
                        'nav2.yaml이 TRACE_ROOT 환경변수를 참조하나 현재 셸에 미설정',
                        'robot_nav_stack.launch.py/robots_bringup.launch.py가 자동 설정하지만 직접 Nav2 실행 시 export TRACE_ROOT 필요',
                    )
                )
            else:
                results.append(CheckResult('CFG-NAV2', 'static', 'PASS', 'nav2.yaml 및 replan_2hz_smooth.xml 확인'))

    # 7) central_system.launch.py Monitor 동기화 및 비전 네임스페이스 개선 반영 확인
    launch_py = bringup / 'launch' / 'central_system.launch.py'
    if launch_py.is_file():
        ltext = launch_py.read_text(encoding='utf-8')
        has_sync = 'coordinator_use_health_monitor' in ltext and "values['use_health_monitor']" in ltext
        has_perc_ns = 'perception_robots' in ltext and 'perception_params_file' in ltext
        if has_sync and has_perc_ns:
            results.append(
                CheckResult(
                    'LAUNCH-CENTRAL',
                    'static',
                    'PASS',
                    'central_system.launch.py 비전 로봇별 네임스페이스 및 Monitor 동기화 확인',
                )
            )
        else:
            results.append(
                CheckResult(
                    'LAUNCH-CENTRAL',
                    'static',
                    'FAIL',
                    'central_system.launch.py 개선 미반영',
                    f'monitor_sync={has_sync}, perception_per_robot={has_perc_ns}',
                )
            )
    if monitor:
        mon_node_py = ROS_SRC / 'trace_monitor' / 'trace_monitor' / 'health_monitor_node.py'
        mon_eval_py = ROS_SRC / 'trace_monitor' / 'trace_monitor' / 'health_evaluator.py'
        if mon_node_py.is_file() and mon_eval_py.is_file():
            results.append(
                CheckResult(
                    'MONITOR-IMPL',
                    'static',
                    'PASS',
                    'trace_monitor(health_monitor_node / health_evaluator) 구현 확인 완료',
                )
            )
        else:
            results.append(
                CheckResult(
                    'MONITOR-IMPL',
                    'static',
                    'FAIL',
                    'Monitor(--monitor on) 활성화 요청됐으나 trace_monitor 구현 파일 누락',
                    f'node={mon_node_py.is_file()}, evaluator={mon_eval_py.is_file()}',
                )
            )

    return results


def check_known_integration_risks(mode: str) -> list[CheckResult]:
    """코드 정적 대조로 확인된 UI·Vision·AMR 통합 경고를 실행 전 명시적으로 알린다."""
    results: list[CheckResult] = []
    ui_main = ROS_SRC / 'trace_ui' / 'backend' / 'main.py'
    admin_js = ROS_SRC / 'trace_ui' / 'frontend' / 'src' / 'pages' / 'AdminView.js'
    if ui_main.is_file():
        text = ui_main.read_text(encoding='utf-8')
        if 'values["selected_zones"] = route["sequence"]' in text:
            results.append(
                CheckResult(
                    'RISK-UI-EXPAND',
                    'static',
                    'WARN',
                    'UI Gateway가 미선택 구역까지 selected_zones에 붙여 보내 관제 2단계 확대 탐색(FC-05)이 무력화됨',
                    'trace_ui/backend/main.py 및 route.py 확인 필요 (직접 ROS 서비스 호출 시에는 정상 동작)',
                )
            )
    if admin_js.is_file():
        text = admin_js.read_text(encoding='utf-8')
        if 'mission.outcome !== "BLOCKED"' in text:
            results.append(
                CheckResult(
                    'RISK-UI-BLOCKED',
                    'static',
                    'WARN',
                    'UI AdminView/UserView가 길 막힘(BLOCKED) 시 자동 IDLE을 가정해 관리자 FINISH 버튼이 비활성화됨',
                    '관제는 CMD_FINISH를 대기하므로 UI 수정 전에는 CLI(/ui/control_mission command=2)로 종료 필요',
                )
            )
    if mode == 'real':
        results.append(
            CheckResult(
                'RISK-VISION-LANG',
                'static',
                'WARN',
                'main 기준 UI는 한글 신고를 그대로 전달하고 trace_perception은 영문 text_prompts만 처리함',
                'UI 브랜치(origin/test-trace-mock-verification 7f3f0f0) 병합 전에는 영문 item_type/color 입력 필요',
            )
        )
    return results


def check_environment_and_runtime(mode: str) -> list[CheckResult]:
    """ROS_DOMAIN_ID, Discovery 설정, DB/runtime 경로, 디스크 여유 공간을 점검한다."""
    results: list[CheckResult] = []
    domain = os.environ.get('ROS_DOMAIN_ID')
    discovery = os.environ.get('ROS_DISCOVERY_SERVER', '')
    super_client = os.environ.get('ROS_SUPER_CLIENT', '')

    if domain is None or not domain.strip():
        results.append(
            CheckResult(
                'ENV-DOMAIN',
                'env',
                'WARN',
                'ROS_DOMAIN_ID 미설정(기본 0 사용). 시험 격리를 위해 전용 도메인 지정 권장',
                'Fake 시험은 215~231 범위 권장(trace_coordinator/test/ros_domain.py 기준)',
            )
        )
    else:
        results.append(
            CheckResult(
                'ENV-DOMAIN',
                'env',
                'PASS',
                f'ROS_DOMAIN_ID={domain}',
                f'ROS_DISCOVERY_SERVER={discovery or "(unset)"}, ROS_SUPER_CLIENT={super_client or "(unset)"}',
            )
        )

    if mode in ('hybrid', 'real') and discovery and super_client.lower() != 'true':
        results.append(
            CheckResult(
                'ENV-DISCOVERY',
                'env',
                'WARN',
                'ROS_DISCOVERY_SERVER 사용 중이나 ROS_SUPER_CLIENT=True 미설정',
                'ros2 topic/node 조회 및 wait_initial_pose.py [1/3] 대기에서 노드 누락 가능',
            )
        )

    patrol_db = os.environ.get('TRACE_PATROL_DB', '')
    if not patrol_db:
        results.append(
            CheckResult(
                'ENV-DB',
                'env',
                'WARN',
                'TRACE_PATROL_DB 미설정 (관제·웹 실행 폴더가 다르면 서로 다른 SQLite 파일을 열 수 있음)',
                f'권장: export TRACE_PATROL_DB={REPO_ROOT / "runtime/logs/patrol.sqlite3"}',
            )
        )
    else:
        p = Path(patrol_db)
        if not p.is_absolute():
            results.append(
                CheckResult('ENV-DB', 'env', 'WARN', f'TRACE_PATROL_DB가 상대 경로임: {patrol_db}', '절대 경로 지정 권장')
            )
        else:
            results.append(CheckResult('ENV-DB', 'env', 'PASS', f'TRACE_PATROL_DB={patrol_db}'))

    runtime_dir = REPO_ROOT / 'runtime'
    usage = shutil.disk_usage(runtime_dir if runtime_dir.exists() else REPO_ROOT)
    free_gb = usage.free / (1024 ** 3)
    if free_gb < 2.0:
        results.append(
            CheckResult(
                'ENV-DISK',
                'env',
                'FAIL',
                f'디스크 여유 공간 부족: {free_gb:.2f} GB (< 2.0 GB, record_run.py 시작 불가)',
            )
        )
    else:
        results.append(CheckResult('ENV-DISK', 'env', 'PASS', f'디스크 여유 공간 {free_gb:.1f} GB (>= 2.0 GB)'))

    return results


def check_vision_gpu_env(mode: str) -> list[CheckResult]:
    """REAL 모드에서 GPU, ultralytics/torch, 가중치 파일 존재를 정적으로 점검한다."""
    if mode != 'real':
        return [CheckResult('GPU-VISION', 'gpu', 'SKIP', f'{mode.upper()} 모드에서는 실제 Vision GPU 점검 생략')]

    results: list[CheckResult] = []
    nvidia_smi = shutil.which('nvidia-smi')
    if nvidia_smi:
        proc = subprocess.run([nvidia_smi, '--query-gpu=name,memory.total', '--format=csv,noheader'],
                              capture_output=True, text=True, timeout=5, check=False)
        if proc.returncode == 0 and proc.stdout.strip():
            results.append(CheckResult('GPU-DEVICE', 'gpu', 'PASS', f'GPU 감지: {proc.stdout.strip().splitlines()[0]}'))
        else:
            results.append(CheckResult('GPU-DEVICE', 'gpu', 'WARN', 'nvidia-smi 실행 실패 (CPU 폴백 시 추론 지연 가능)'))
    else:
        results.append(CheckResult('GPU-DEVICE', 'gpu', 'WARN', 'nvidia-smi 없음 (GPU 미장착 또는 드라이버 미설치)'))

    for mod in ('torch', 'ultralytics'):
        try:
            __import__(mod)
            results.append(CheckResult(f'PY-{mod.upper()}', 'gpu', 'PASS', f'Python 패키지 {mod} import 가능'))
        except Exception as exc:  # noqa: BLE001
            results.append(CheckResult(f'PY-{mod.upper()}', 'gpu', 'FAIL', f'Python 패키지 {mod} import 실패', str(exc)))

    perc_yaml = ROS_SRC / 'trace_perception' / 'config' / 'perception.yaml'
    if perc_yaml.is_file():
        ydata = yaml.safe_load(perc_yaml.read_text(encoding='utf-8')) or {}
        pparams = (ydata.get('/**') or {}).get('ros__parameters') or {}
        weights = str(pparams.get('yoloe_weights', '')).strip()
        candidates = [
            Path(weights),
            REPO_ROOT / weights,
            ROS_SRC / 'trace_perception' / 'weights' / weights,
            Path.home() / weights,
        ]
        found = next((p for p in candidates if weights and p.is_file()), None)
        if found:
            results.append(CheckResult('VISION-WEIGHTS', 'gpu', 'PASS', f'YOLOE 가중치 확인: {found}'))
        else:
            results.append(
                CheckResult(
                    'VISION-WEIGHTS',
                    'gpu',
                    'WARN',
                    f'YOLOE 가중치 파일({weights})을 로컬 표준 경로에서 찾지 못함',
                    '실행 시 자동 다운로드 또는 weights 경로 확인 필요 (미준비 시 PerceptionNode가 5초 간격 재시도 대기)',
                )
            )
    return results


def _run_ros2_cmd(args: list[str], timeout_sec: float = 8.0) -> tuple[int, str, str]:
    """ros2 CLI 명령을 실행한다(`--check-graph` 전용)."""
    proc = subprocess.run(['ros2', *args], capture_output=True, text=True, timeout=timeout_sec, check=False)
    return proc.returncode, proc.stdout, proc.stderr


def check_live_ros_graph(mode: str, monitor: bool) -> list[CheckResult]:
    """실행 중인 ROS 2 그래프의 노드 중복, Fake/Real 혼입, 토픽·서비스·액션 타입을 점검한다."""
    results: list[CheckResult] = []
    if shutil.which('ros2') is None:
        return [CheckResult('GRAPH-CLI', 'live_graph', 'FAIL', 'ros2 CLI를 찾을 수 없음 (setup.bash 미적용)')]

    rc, out, err = _run_ros2_cmd(['node', 'list'])
    if rc != 0:
        return [CheckResult('GRAPH-NODES', 'live_graph', 'FAIL', 'ros2 node list 실패', err.strip())]
    nodes = [line.strip() for line in out.splitlines() if line.strip()]

    # 중복 노드 및 Fake/Real 혼입 검사
    seen: dict[str, int] = {}
    for n in nodes:
        seen[n] = seen.get(n, 0) + 1
    dups = [n for n, cnt in seen.items() if cnt > 1]
    if dups:
        results.append(CheckResult('GRAPH-DUP', 'live_graph', 'FAIL', f'동일 ROS 노드 중복 실행 감지: {dups}'))
    else:
        results.append(CheckResult('GRAPH-DUP', 'live_graph', 'PASS', f'실행 노드 {len(nodes)}개 중복 없음'))

    has_fake_nav = any('fake_navigation_node' in n for n in nodes)
    has_real_nav = any('trace_navigation_node' in n for n in nodes)
    has_fake_perc = any('fake_perception_node' in n for n in nodes)
    has_real_perc = any('trace_perception_node' in n for n in nodes)
    mix_issues = []
    if has_fake_nav and has_real_nav:
        mix_issues.append('fake_navigation_node와 trace_navigation_node 동시 실행')
    if has_fake_perc and has_real_perc:
        mix_issues.append('fake_perception_node와 trace_perception_node 동시 실행')
    if mode in ('hybrid', 'real') and has_fake_nav:
        mix_issues.append(f'{mode.upper()} 모드에서 fake_navigation_node 감지')
    if mode == 'real' and has_fake_perc:
        mix_issues.append('REAL 모드에서 fake_perception_node 감지')
    if mix_issues:
        results.append(CheckResult('GRAPH-MIX', 'live_graph', 'FAIL', '실제/가짜 노드 혼입 감지', '; '.join(mix_issues)))
    else:
        results.append(CheckResult('GRAPH-MIX', 'live_graph', 'PASS', f'{mode.upper()} 모드 노드 조합 정상'))

    # 토픽/서비스/액션 타입 계약 확인
    for kind, cli_args, contracts in (
        ('TOPIC', ['topic', 'list', '-t'], LIVE_TOPIC_CONTRACTS),
        ('SERVICE', ['service', 'list', '-t'], LIVE_SERVICE_CONTRACTS),
        ('ACTION', ['action', 'list', '-t'], LIVE_ACTION_CONTRACTS),
    ):
        expected = dict(contracts)
        if kind == 'TOPIC' and monitor:
            expected['/system/health_status'] = 'trace_interfaces/msg/SystemHealth'
        rc, out, err = _run_ros2_cmd(cli_args)
        if rc != 0:
            results.append(CheckResult(f'GRAPH-{kind}', 'live_graph', 'FAIL', f'ros2 {" ".join(cli_args)} 실패', err.strip()))
            continue
        actual: dict[str, str] = {}
        for line in out.splitlines():
            m = re.match(r'^(\S+)\s+\[([^\]]+)\]', line.strip())
            if m:
                actual[m.group(1)] = m.group(2)
        missing_names = [name for name in expected if name not in actual]
        mismatched = [
            f'{name}(expected={etype}, actual={actual[name]})'
            for name, etype in expected.items()
            if name in actual and etype not in actual[name]
        ]
        if missing_names or mismatched:
            detail = f'missing={missing_names}, type_mismatch={mismatched}'
            results.append(CheckResult(f'GRAPH-{kind}', 'live_graph', 'FAIL', f'{kind} 계약 불일치/누락', detail))
        else:
            results.append(CheckResult(f'GRAPH-{kind}', 'live_graph', 'PASS', f'{kind} {len(expected)}종 타입 일치'))

    return results


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """CLI 인자를 해석한다."""
    parser = argparse.ArgumentParser(description='TRACE 시스템 통합 Preflight 검증 도구')
    parser.add_argument('--mode', choices=('fake', 'hybrid', 'real'), default='fake', help='검증 대상 실행 모드')
    parser.add_argument('--monitor', choices=('on', 'off'), default='off', help='Monitor 연동 여부')
    parser.add_argument(
        '--check-graph',
        action='store_true',
        help='실행 중인 ROS 2 그래프 검사 포함 (기본 false: 정적 검증만 수행)',
    )
    parser.add_argument('--json', dest='json_path', default='', help='결과를 JSON으로 저장할 경로')
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Preflight 점검을 실행하고 요약 결과와 종료 코드를 반환한다."""
    args = parse_args(argv)
    monitor = args.monitor == 'on'

    results: list[CheckResult] = []
    results.extend(check_packages_and_executables(args.mode, monitor))
    results.extend(check_idls_and_contracts())
    results.extend(check_configs_and_ssot(args.mode, monitor))
    results.extend(check_known_integration_risks(args.mode))
    results.extend(check_environment_and_runtime(args.mode))
    results.extend(check_vision_gpu_env(args.mode))
    if args.check_graph:
        results.extend(check_live_ros_graph(args.mode, monitor))
    else:
        results.append(
            CheckResult(
                'GRAPH-LIVE',
                'live_graph',
                'SKIP',
                '정적 모드 실행 중 (--check-graph 미지정으로 라이브 ROS 그래프 검사 생략)',
            )
        )

    counts = {status: sum(1 for r in results if r.status == status) for status in ('PASS', 'WARN', 'FAIL', 'SKIP')}
    print(f'=== TRACE Preflight ({args.mode.upper()}, monitor={args.monitor}, live_graph={args.check_graph}) ===')
    for r in results:
        line = f'[{r.status:4s}] {r.check_id:16s} ({r.category:10s}) {r.summary}'
        if r.detail:
            line += f' :: {r.detail}'
        print(line)
    print(
        f'--- Summary: PASS={counts["PASS"]} WARN={counts["WARN"]} '
        f'FAIL={counts["FAIL"]} SKIP={counts["SKIP"]} ---'
    )

    if args.json_path:
        payload = {
            'mode': args.mode,
            'monitor': args.monitor,
            'check_graph': args.check_graph,
            'repo_root': str(REPO_ROOT),
            'counts': counts,
            'results': [asdict(r) for r in results],
        }
        out_path = Path(args.json_path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
        print(f'Saved JSON report to {out_path}')

    return 1 if counts['FAIL'] > 0 else 0


if __name__ == '__main__':
    sys.exit(main())

"""zones.yaml 구역 좌표 로딩, PoseStamped 변환, 구역 순서 분배 유틸리티다."""

from __future__ import annotations

import math  # yaw 라디안을 쿼터니언(z, w)으로 바꿀 때 쓴다.
import os  # 파일 경로 존재 여부를 확인한다.
from pathlib import Path  # 설정 파일 경로를 안전하게 다룬다.
from typing import Any  # YAML 딕셔너리 타입을 표기한다.

from ament_index_python.packages import (  # trace_bringup 설치 위치를 찾는다.
    PackageNotFoundError,
    get_package_share_directory,
)
from geometry_msgs.msg import PoseStamped  # 지도 기준 목표 좌표를 만든다.
import yaml  # zones.yaml 파일을 읽는다.


# 기능: 파라미터로 받은 경로 또는 trace_bringup 기본 위치에서 zones.yaml 절대 경로를 찾는다.
# 입력: zones_file_param(문자열, 빈 값/파일명/절대 경로 모두 허용).
# 출력: 실제 존재하는 zones.yaml의 문자열 경로.
# 주의: 파일을 찾지 못하면 FileNotFoundError를 발생시킨다.
def resolve_zones_file(zones_file_param: str = '') -> str:
    # 앞뒤 공백을 제거해 빈 문자열 여부를 판단한다.
    candidate = (zones_file_param or '').strip()
    # 절대·상대 경로로 바로 존재하면 그대로 돌려준다.
    if candidate and os.path.isfile(candidate):
        return os.path.abspath(candidate)
    # 파일 이름만 전달됐거나 비어 있으면 trace_bringup/config 아래에서 찾는다.
    filename = candidate or 'zones.yaml'
    try:
        bringup_share = get_package_share_directory('trace_bringup')
        installed = os.path.join(bringup_share, 'config', filename)
        if os.path.isfile(installed):
            return installed
    except PackageNotFoundError:
        pass
    # colcon 설치 전 단위 시험 환경에서는 저장소 내부 상대 경로도 보조로 확인한다.
    repo_fallback = Path(__file__).resolve().parents[2] / 'trace_bringup' / 'config' / filename
    if repo_fallback.is_file():
        return str(repo_fallback)
    # 어느 위치에서도 찾지 못했으면 명확한 오류를 알린다.
    raise FileNotFoundError(f'zones.yaml 파일을 찾을 수 없습니다: {zones_file_param!r}')


# 기능: zones.yaml을 읽어 관제 노드가 바로 쓰기 쉬운 딕셔너리 구조로 정리한다.
# 입력: zones_file_path(실제 zones.yaml 파일 경로).
# 출력: map_frame, zone_order, zones, user_wait_zones, dock_approach_poses를 담은 dict.
# 주의: zones 목록이 비어 있으면 ValueError를 발생시킨다.
def load_zones_config(zones_file_path: str) -> dict[str, Any]:
    # 한글 주석이 포함된 YAML이므로 UTF-8로 연다.
    with open(zones_file_path, encoding='utf-8') as stream:
        raw = yaml.safe_load(stream) or {}
    # 지도 기준 좌표계 이름을 읽는다(기본값: map).
    map_frame = str(raw.get('map_frame') or 'map')
    # 구역 목록을 원래 순서를 유지하면서 zone_id 사전으로 바꾼다.
    zones: dict[str, dict[str, Any]] = {}
    zone_order: list[str] = []
    for item in raw.get('zones', []):
        zone_id = str(item['zone_id'])
        zones[zone_id] = {
            'zone_id': zone_id,
            'name': str(item.get('name', zone_id)),
            'search_waypoints': list(item.get('search_waypoints', [])),
            'safe_arrival_pose': dict(item['safe_arrival_pose']),
        }
        zone_order.append(zone_id)
    # 탐색 구역이 하나도 없으면 관제를 시작할 수 없다.
    if not zones:
        raise ValueError(f'zones.yaml에 정의된 구역이 없습니다: {zones_file_path}')
    # 이용객 대기 지점(wait_desk 등)을 zone_id 기준으로 정리한다.
    user_wait_zones: dict[str, dict[str, Any]] = {}
    wait_zone_order: list[str] = []
    for item in raw.get('user_wait_zones', []):
        wait_id = str(item['zone_id'])
        user_wait_zones[wait_id] = dict(item['pose'])
        wait_zone_order.append(wait_id)
    # 로봇별 도킹 전 위치를 robot_ns 기준으로 정리한다.
    dock_approach_poses: dict[str, dict[str, Any]] = {}
    for item in raw.get('dock_approach_poses', []):
        dock_approach_poses[str(item['robot_ns'])] = dict(item['pose'])
    return {
        'map_frame': map_frame,
        'zone_order': zone_order,
        'zones': zones,
        'wait_zone_order': wait_zone_order,
        'user_wait_zones': user_wait_zones,
        'dock_approach_poses': dock_approach_poses,
    }


# 기능: x, y, yaw(rad) 좌표를 ROS 2 PoseStamped 메시지로 변환한다.
# 입력: pose_dict({'x', 'y', 'yaw' 포함}), frame_id(기본값 'map'), stamp(선택 ROS Time).
# 출력: PoseStamped 메시지.
# 주의: RouteExecutor 규약상 모든 목표 웨이포인트의 frame_id는 'map'이어야 한다.
def make_pose_stamped(
    pose_dict: dict[str, Any],
    frame_id: str = 'map',
    stamp: Any = None,
) -> PoseStamped:
    # PoseStamped 메시지 인스턴스를 생성한다.
    pose = PoseStamped()
    # 지도 기준 좌표계와 시각을 기록한다.
    pose.header.frame_id = frame_id
    if stamp is not None:
        pose.header.stamp = stamp
    # 평면 위치(x, y)를 실수로 변환해 넣는다.
    pose.pose.position.x = float(pose_dict['x'])
    pose.pose.position.y = float(pose_dict['y'])
    pose.pose.position.z = float(pose_dict.get('z', 0.0))
    # yaw(라디안)를 2D 평면 회전 쿼터니언(z, w)으로 바꾼다.
    yaw = float(pose_dict.get('yaw', 0.0))
    pose.pose.orientation.x = 0.0
    pose.pose.orientation.y = 0.0
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


# 기능: 요청으로 받은 selected_zones 순서를 유지한 채 두 로봇에 겹치지 않게 분배한다.
# 입력: selected_zones(요청 구역 순서 목록), valid_zones(zones.yaml에 등록된 유효 구역 집합/순서),
#       robots(배정할 로봇 이름 튜플, 기본값 ('robot1', 'robot2')).
# 출력: {'robot1': [...], 'robot2': [...]} 형태의 비겹침 배정 사전.
# 주의: 받은 순서를 절대 재정렬하지 않고 중복만 제거한 뒤 순서대로 번갈아 배정한다.
#       예: ['zone_a', 'zone_b', 'zone_c'] -> robot1=['zone_a', 'zone_c'], robot2=['zone_b'].
def split_zones_in_order(
    selected_zones: list[str],
    valid_zone_order: list[str],
    robots: tuple[str, str] = ('robot1', 'robot2'),
) -> dict[str, list[str]]:
    # 등록된 구역 집합을 빠르게 조회할 수 있도록 set으로 만든다.
    valid_set = set(valid_zone_order)
    # 요청 목록이 비어 있으면 zones.yaml의 기본 순서를 사용한다.
    source = list(selected_zones) if selected_zones else list(valid_zone_order)
    # 순서를 그대로 유지하면서 중복과 미등록 구역을 걸러낸다.
    ordered_unique: list[str] = []
    seen: set[str] = set()
    for zone_id in source:
        if zone_id in valid_set and zone_id not in seen:
            ordered_unique.append(zone_id)
            seen.add(zone_id)
    # 두 로봇에 받은 순서대로 번갈아(0 -> robot1, 1 -> robot2, 2 -> robot1 ...) 나눈다.
    assignments: dict[str, list[str]] = {robot: [] for robot in robots}
    for index, zone_id in enumerate(ordered_unique):
        target_robot = robots[index % len(robots)]
        assignments[target_robot].append(zone_id)
    return assignments

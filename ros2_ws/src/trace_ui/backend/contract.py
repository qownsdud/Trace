"""검증 UI가 사용하는 TRACE 지도와 공통 서비스 이름."""

from math import cos, sin
import os
from pathlib import Path
import sys
from time import time_ns

import yaml

# ROS 이름과 제어 번호는 trace_interfaces의 정의와 일치시킨다.
MISSION_TOPIC = "/mission/ui_state"
HEALTH_TOPIC = "/system/health_status"
SERVICES = {
    "submit": "/ui/submit_request",
    "decision": "/ui/confirm_candidate",
    "departure": "/ui/confirm_departure",
    "control": "/ui/control_mission",
}
# 관리자 화면이 보기만 하는 로봇별 토픽이다. {ns}에는 robot1, robot2가 들어간다.
ROBOT_TOPICS = {
    "pose": "/{ns}/robot_pose",
    "vision": "/{ns}/perception/status",
    "plan": "/{ns}/plan",  # Nav2 planner_server가 계산할 때마다 발행하는 전역 경로
    # ExecuteRoute 액션이 스스로 발행하는 토픽이다. 구독만 하므로 관제의 목표에 영향이 없다.
    "nav_status": "/{ns}/execute_route/_action/status",
    "nav_feedback": "/{ns}/execute_route/_action/feedback",
}
COMMANDS = {"RESUME": 0, "ABORT": 1, "FINISH": 2}
# MissionUiState.mission_result의 RESULT_* 번호다.
COMPLETED, NOT_FOUND, ABORTED = 1, 2, 3
# 길 막힘 뒤 [다시 찾기]를 허용하는 횟수다(04_detailed_design.md의 max_path_blocked_retries).
MAX_BLOCKED_RETRIES = 3
SOURCE = Path(__file__).resolve().parents[2]
# colcon으로 설치하지 않은 Mock 환경에서는 옆 폴더의 trace_storage를 바로 사용한다.
sys.path.append(str(SOURCE / "trace_storage"))
BRINGUP = Path(__file__).resolve().parents[2] / "trace_bringup"
AREAS = Path(__file__).resolve().parents[1] / "config/zone_areas.yaml"
PHOTO = BRINGUP.parent / "trace_perception/test/photos/black_bag/1.5m/1798532481082.jpg"


# 시뮬레이션 시각을 ROS Header의 초·나노초로 표현한다.
def header(frame_id=""):
    sec, nanosec = divmod(time_ns(), 1_000_000_000)
    return {"stamp": {"sec": sec, "nanosec": nanosec}, "frame_id": frame_id}


# zones.yaml의 미터·라디안 값을 ROS PoseStamped에 옮긴다.
def pose_stamped(pose):
    yaw = pose.get("yaw", 0.0)
    return {
        "header": header("map"),
        "pose": {
            "position": {"x": float(pose["x"]), "y": float(pose["y"]), "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": sin(yaw / 2), "w": cos(yaw / 2)},
        },
    }


# 지도와 구역은 bringup의 설정 파일에서 읽고, 아직 거기에 없는 구역 범위를 붙인다.
# provisional이 True이면 측정하지 않은 임시 구역도 넣는다. Mock에서만 쓴다.
def load_zones(provisional=False):
    settings = yaml.safe_load((BRINGUP / "config/zones.yaml").read_text(encoding="utf-8"))
    extra = yaml.safe_load(AREAS.read_text(encoding="utf-8"))
    known = {zone["zone_id"] for zone in settings["zones"]}
    if provisional:
        settings["zones"] += [zone for zone in extra["provisional_zones"] if zone["zone_id"] not in known]
    for zone in settings["zones"]:
        zone.setdefault("area", extra["areas"].get(zone["zone_id"], []))
    return settings


# 카메라 토픽 이름은 로봇마다 다를 수 있어 설정에서 읽는다. TRACE_CAMERA_TOPIC이 있으면 그 값을 먼저 쓴다.
# 설계(docs/04 7-1절)의 새 항목 이름을 먼저 찾고, 없으면 지금 trace_params.yaml에 있는 항목을 쓴다.
def camera_topic():
    settings = yaml.safe_load((BRINGUP / "config/trace_params.yaml").read_text(encoding="utf-8"))
    common = settings["trace_common"]["ros__parameters"]
    return (os.environ.get("TRACE_CAMERA_TOPIC") or common.get("camera_rgb_topic_template")
            or common["camera_topic_template"])


# 서비스 타입은 ROS가 있는 환경에서만 불러온다.
def ros_services():
    from trace_interfaces.srv import ConfirmCandidate, ConfirmDeparture, ControlMission, SubmitLostItem

    return {
        "submit": SubmitLostItem,
        "decision": ConfirmCandidate,
        "departure": ConfirmDeparture,
        "control": ControlMission,
    }

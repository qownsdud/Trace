"""검증 UI가 사용하는 TRACE 지도와 공통 서비스 이름."""

from math import cos, sin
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
COMMANDS = {"RESUME": 0, "ABORT": 1, "FINISH": 2}
# 길이 막혀 로봇이 돌아온 뒤 이용객에게 묻는 문구다(04_detailed_design.md Phase 4).
# MissionUiState에 오류 코드 필드가 없어 이 문구로 통신 장애와 구분한다. 필드가 생기면 바꾼다.
RETRY_QUESTION = "다시 찾아보시겠습니까?"
# 안내를 마친 상태(ARRIVED_HANDOFF)를 구분하는 문구다. 이 상태도 전용 필드가 없다.
ARRIVED_MESSAGE = "안내를 완료했습니다."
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


# 서비스 타입은 ROS가 있는 환경에서만 불러온다.
def ros_services():
    from trace_interfaces.srv import ConfirmCandidate, ConfirmDeparture, ControlMission, SubmitLostItem

    return {
        "submit": SubmitLostItem,
        "decision": ConfirmCandidate,
        "departure": ConfirmDeparture,
        "control": ControlMission,
    }

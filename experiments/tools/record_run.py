#!/usr/bin/env python3
"""통합 시험의 토픽을 녹화하고, 끝나면 표와 단계별 시간을 만드는 스크립트다. 합격 여부는 판정하지 않는다.

녹화는 ros2 bag record를 사용한다. 실행하기 전에 ROS 2와 ros2_ws/install/setup.bash를 불러와야 한다.
"""

import csv  # 표를 저장한다.
import math  # 이동 거리와 방향을 계산한다.
import re  # 실험명과 실행 ID의 형식을 검사한다.
import shlex  # 실행한 명령을 다시 쓸 수 있는 글로 바꾼다.
import shutil  # 남은 디스크와 ros2 명령을 확인한다.
import signal  # Ctrl+C를 받아 녹화를 정상 종료한다.
import subprocess  # ros2 bag record를 실행한다.
import sys  # 오류 출력과 종료 코드를 다룬다.
import time  # 녹화가 끝나기를 기다린다.
from datetime import datetime  # 시각을 읽기 쉬운 글로 바꾼다.

import create_experiment as experiment  # 실험 폴더 생성과 옵션 검사를 그대로 쓴다.

# 녹화하는 두 로봇의 이름이다.
ROBOTS = ("robot1", "robot2")
# 관제 상태 토픽이다. 단계별 시간을 계산하는 데 쓴다.
UI_TOPIC = "/mission/ui_state"
# 장애 상태 토픽이다.
HEALTH_TOPIC = "/system/health_status"
# 로봇마다 녹화하는 토픽 이름의 뒷부분이다.
ROBOT_TOPICS = ("robot_pose", "perception/status", "perception/detections", "perception/guard_alert")
# 녹화할 전체 토픽이다. 카메라 영상은 넣지 않는다.
TOPICS = [UI_TOPIC, HEALTH_TOPIC] + [f"/{robot}/{name}" for robot in ROBOTS for name in ROBOT_TOPICS]

# 녹화를 시작하는 데 필요한 남은 디스크(바이트)다. 2GB는 측정 없이 정한 임시 기준이다.
MIN_FREE_BYTES = 2 * 10**9
# Ctrl+C 뒤에 bag이 닫히기를 기다리는 시간(초)이다. 임시 기준이다.
STOP_WAIT_SEC = 60
# 위치가 크게 튄 것으로 세는 거리(m)다. 측정 없이 정한 임시 기준이다.
JUMP_M = 0.5
# 메시지 사이에 정상적으로 움직일 수 있는 속도(m/s)다. nav2.yaml의 최고 속도 0.26을 쓴다.
MAX_SPEED_MPS = 0.26

# MissionUiState.msg의 역할 값과 이름이다.
ROLES = {0: "IDLE", 1: "PATROL", 2: "SEARCH", 3: "GUARD", 4: "GUIDE"}
# MissionUiState.msg의 결과 값과 이름이다.
RESULTS = {0: "NONE", 1: "COMPLETED", 2: "NOT_FOUND", 3: "ABORTED"}
# SystemHealth.msg의 장애 등급 값과 이름이다.
SEVERITIES = {0: "OK", 1: "WARN", 2: "CRITICAL", 3: "UNKNOWN"}
# SetPerceptionMode.srv의 비전 모드 값과 이름이다.
PERCEPTION_MODES = {
    0: "IDLE",  # 쉬기
    1: "PATROL",  # 순찰
    2: "PATROL_PLUS_RESEARCH",  # 순찰하며 다시 찾기
    3: "ACTIVE_SEARCH",  # 탐색
    4: "SPOT_VERIFY",  # 현장 재확인
    5: "GUARD",  # 지키기
}
# 장애로 멈췄을 때의 단계 이름이다. 상세 설계의 FC-09를 쓴다.
FAULT_STAGE = "FC-09"

# raw/에 저장할 표의 이름과 열이다. 사진과 자유 문구는 넣지 않는다.
TABLES = {
    "robot_pose.csv": (
        "received_at", "message_stamp", "robot_id", "x_m", "y_m", "yaw_rad",
        "zone_id", "is_localized", "position_covariance",
    ),
    "mission_state.csv": (
        "received_at", "message_stamp", "mission_id", "fc_stage", "robot1_role", "robot2_role",
        "has_pending_candidate", "pending_candidate_id", "waiting_departure_confirm",
        "guard_missing", "mission_result", "blocked_retry_count",
    ),
    "detections.csv": (
        "received_at", "message_stamp", "robot_id", "candidate_id", "label", "confidence",
        "x_m", "y_m", "z_m", "zone_id",
    ),
    "perception_status.csv": (
        "received_at", "message_stamp", "robot_id", "mode",
        "last_frame_stamp", "last_infer_stamp", "error_code",
    ),
    "events.csv": (
        "received_at", "message_stamp", "event", "robot_id", "is_missing", "missing_duration_sec",
        "reason", "is_ready", "severity", "fault_module", "error_code",
    ),
}
# metrics.csv의 열이다. experiments/README.md의 권장 열과 같다.
METRIC_COLUMNS = ("trial", "robot_id", "metric", "value", "unit", "note")

# 결과 문서 양식에서 스크립트가 채우는 줄이다. 사람이 고친 줄은 이 글과 달라 건드리지 않는다.
README_COMMAND = "(실행 명령과 재현 순서)"
README_FILES = "- 파일:\n"
README_SHARE = "- 공유 상태: (Git 포함 / 별도 보관 위치 / 미업로드)\n"


# ---------------------------------------------------------------- 단계별 시간 계산


# 기능: 두 로봇이 GUARD와 GUIDE를 하나씩 맡았는지 본다.
# 입력: 관제 상태 하나. 출력: 맡았으면 True.
def has_guard_and_guide(state):
    # 어느 로봇이 어느 역할인지는 가리지 않는다.
    return {state["robot1_role"], state["robot2_role"]} == {"GUARD", "GUIDE"}


# 기능: 어떤 항목이 켜져 있던 구간을 모두 찾는다.
# 입력: 관제 상태 목록, 켜졌는지 보는 함수(꺼지면 None, 켜지면 구분할 값).
# 출력: (시작 순번, 꺼진 순번, 구분할 값) 목록. 끝까지 켜져 있으면 꺼진 순번은 None이다.
def find_spans(states, key_of):
    # 찾은 구간을 모은다.
    spans = []
    # 지금 켜져 있는 구간의 시작 순번과 값이다.
    start, current = None, None
    # 상태를 받은 순서대로 본다.
    for index, state in enumerate(states):
        key = key_of(state)
        # 값이 그대로면 구간이 이어진다.
        if key == current:
            continue
        # 켜져 있던 구간이 끝났다.
        if current is not None:
            spans.append((start, index, current))
        # 새 구간을 시작하거나 꺼진 상태로 둔다.
        start, current = index, key
    # 녹화가 끝날 때까지 켜져 있던 구간이다.
    if current is not None:
        spans.append((start, None, current))
    # 찾은 구간을 돌려준다.
    return spans


# 기능: 미션 하나에서 T0~T6 시점을 찾는다. 이유를 알 수 없는 시점은 비워 둔다.
# 입력: 같은 미션 ID의 관제 상태 목록(받은 순서), 녹화가 끝날 때도 이 미션이었는지 여부.
# 출력: (시점별 순번, 찾지 못한 이유, 거절 횟수, 참고할 내용).
# 주의: 버튼을 누른 기록이 없으므로 수락, 거절, 출발은 뒤에 나타난 상태로 추정한다.
def find_points(states, ongoing):
    # 찾은 시점의 순번, 찾지 못한 이유, 참고할 내용을 모은다.
    points, reasons, remarks = {"T0": 0}, {}, []
    # 마지막으로 보인 결과다.
    result = states[-1]["mission_result"]

    # 후보 대기 구간을 찾는다. 후보 ID가 바뀌면 다른 구간으로 본다.
    pendings = find_spans(states, lambda s: s["pending_candidate_id"] if s["has_pending_candidate"] else None)
    # 이유를 찾지 못한 채 끝난 후보 대기 횟수와 거절로 추정한 횟수다.
    unknown, rejected = 0, 0
    # 후보가 한 번도 없었으면 그 뒤 시점도 없다.
    if pendings:
        points["T1"] = pendings[0][0]
        reasons["T2"] = "수락을 확인할 수 없음"
    else:
        reasons["T1"] = f"후보가 나타나지 않음(결과 {result})"
        reasons["T2"] = "후보가 나타나지 않음"
    # 후보 대기가 끝난 이유를 하나씩 추정한다.
    for order, (start, end, candidate) in enumerate(pendings):
        # 녹화가 끝날 때까지 대기 중이었다.
        if end is None:
            reasons["T2"] = "후보 대기 중에 기록이 끝남"
            continue
        # 다음 후보가 나오기 전까지의 상태만 본다.
        following = pendings[order + 1] if order + 1 < len(pendings) else None
        after = states[end:following[0] if following else None]
        # 장애로 창이 닫혔다가 같은 후보가 다시 보이면 같은 대기가 이어진 것이다.
        if following and candidate and following[2] == candidate:
            remarks.append("후보 대기가 끊겼다가 같은 후보로 이어짐")
            continue
        # 장애 단계로 바뀌며 끝난 대기는 버튼 때문인지 알 수 없다.
        by_fault = states[end]["fc_stage"] == FAULT_STAGE
        # 결과가 나오기 전에 두 역할이 나타난 순번을 찾는다.
        switched = next((
            index for index, state in enumerate(after, end)
            if has_guard_and_guide(state) and state["mission_result"] == "NONE"
        ), None)
        # 두 역할이 나타났으면 수락으로 추정한다.
        if switched is not None:
            points["T3"] = switched
            # 장애로 대기가 끝났으면 수락한 시점만 비워 둔다.
            if by_fault:
                reasons["T2"] = "후보 대기가 장애 단계로 바뀌며 끝나 수락 시점을 알 수 없음"
            else:
                points["T2"] = end
                points["accepted_start"] = start
            break
        # 탐색을 다시 했고 다른 후보, 미발견, 기록 끝까지 이어졌으면 거절로 추정한다.
        searched = any("SEARCH" in (s["robot1_role"], s["robot2_role"]) for s in after)
        last_result = after[-1]["mission_result"]
        moved_on = following or last_result == "NOT_FOUND" or (ongoing and last_result == "NONE")
        if not by_fault and moved_on and (searched or following):
            rejected += 1
            reasons["T2"] = "거절로 추정한 뒤 수락한 후보가 없음"
        # 중단이나 신호 끊김일 수 있으므로 추측하지 않는다.
        else:
            unknown += 1
            reasons["T2"] = "후보 대기가 끝난 이유를 알 수 없음"
    # 이유를 모르는 대기가 있었다는 사실을 남긴다.
    if unknown:
        remarks.append(f"이유를 알 수 없이 끝난 후보 대기 {unknown}회")
    # 두 역할이 나타나지 않은 이유다.
    if "T3" not in points:
        reasons["T3"] = "GUARD와 GUIDE 역할이 함께 나타나지 않음"

    # 출발 확인을 기다린 구간을 찾는다.
    waits = find_spans(states, lambda s: True if s["waiting_departure_confirm"] else None)
    if waits:
        points["T4"] = waits[0][0]
        # 신호 끊김 뒤에 다시 기다릴 수 있으므로 마지막 구간으로 출발을 본다.
        if len(waits) > 1:
            remarks.append(f"출발 대기가 {len(waits)}번 나타나 마지막 대기로 T5를 봄")
        end = waits[-1][1]
        # 녹화가 끝날 때까지 기다리고 있었다.
        if end is None:
            reasons["T5"] = "출발 대기 중에 기록이 끝남"
        else:
            # 대기가 끝난 순간에도 안내가 이어지고 있어야 한다.
            state = states[end]
            guiding = "GUIDE" in (state["robot1_role"], state["robot2_role"])
            guiding = guiding and state["mission_result"] == "NONE" and state["fc_stage"] != FAULT_STAGE
            # 그 뒤 안내가 완료됐거나 기록 끝까지 안내 중이었는지 본다.
            completed = any(s["mission_result"] == "COMPLETED" for s in states[end:])
            kept = ongoing and all(
                "GUIDE" in (s["robot1_role"], s["robot2_role"])
                and s["mission_result"] == "NONE" and s["fc_stage"] != FAULT_STAGE
                for s in states[end:]
            )
            # 두 조건이 모두 맞을 때만 출발로 추정한다.
            if guiding and (completed or kept):
                points["T5"] = end
            else:
                reasons["T5"] = "출발 대기가 끝난 이유를 알 수 없음"
    else:
        reasons["T4"] = "출발 대기가 나타나지 않음"
        reasons["T5"] = "출발 대기가 나타나지 않음"

    # 안내 완료가 처음 보인 순번을 찾는다.
    completed_at = next((i for i, s in enumerate(states) if s["mission_result"] == "COMPLETED"), None)
    if completed_at is None:
        reasons["T6"] = f"안내 완료가 나타나지 않음(결과 {result})"
    else:
        points["T6"] = completed_at
    # 찾은 결과를 돌려준다.
    return points, reasons, rejected, remarks


# 기능: 미션 ID마다 단계별 시간을 계산한다. ROS가 없어도 쓸 수 있다.
# 입력: 받은 순서의 관제 상태 목록(각 상태의 time_ns는 받은 시각). 출력: metrics.csv의 행 목록.
def stage_metrics(states):
    # 미션 ID마다 (전체 순번, 상태)를 모은다. 빈 ID는 대기 중이므로 뺀다.
    missions = {}
    for index, state in enumerate(states):
        if state["mission_id"]:
            missions.setdefault(state["mission_id"], []).append((index, state))
    # 계산할 구간의 시작과 끝 시점이다.
    intervals = [(f"T{number}", f"T{number + 1}") for number in range(6)]
    # 미션이 없으면 모든 구간을 측정하지 못한 것으로 남긴다.
    if not missions:
        cause = "진행한 미션이 없음" if states else f"{UI_TOPIC} 받은 메시지 없음"
        return [
            {"metric": f"{begin}-{finish}", "unit": "s", "note": f"측정 불가: {cause}"}
            for begin, finish in intervals
        ]
    # 모든 미션의 행을 모은다.
    rows = []
    for mission_id, items in missions.items():
        mission_states = [state for _, state in items]
        # 결과 없이 다른 미션이나 대기 상태로 바뀌었는지 구분한다.
        ongoing = items[-1][0] == len(states) - 1
        points, reasons, rejected, remarks = find_points(mission_states, ongoing)
        # 순번을 받은 시각으로 바꾼다.
        times = {name: mission_states[index]["time_ns"] for name, index in points.items()}
        # 녹화의 첫 메시지에서 이미 진행 중이던 시점은 언제 시작됐는지 알 수 없다.
        if items[0][0] == 0:
            for name in [name for name, index in points.items() if index == 0]:
                del times[name]
                reasons[name] = "녹화를 시작할 때 이미 지난 시점"
        # 어느 단계까지 갔는지 적는다.
        last = max(name for name in points if name.startswith("T"))
        # 구간마다 한 행을 만든다.
        for begin, finish in intervals:
            row = {"trial": mission_id, "metric": f"{begin}-{finish}", "unit": "s"}
            missing = [name for name in (begin, finish) if name not in times]
            if missing:
                # 값을 비우고 찾지 못한 시점과 이유를 적는다.
                causes = ", ".join(f"{name} {reasons[name]}" for name in missing)
                row["note"] = f"측정 불가: {causes}. {last}까지 확인"
            else:
                # 나노초 차이를 초로 바꾼다.
                row["value"] = f"{(times[finish] - times[begin]) / 1e9:.3f}"
                row["note"] = "근사값: 상태 메시지를 받은 시각으로 계산"
                # 실제 버튼 시각이 아닌 구간을 표시한다.
                if {begin, finish} & {"T0", "T2", "T5"}:
                    row["note"] += ". 버튼을 누른 시각이 아니며 정확한 값에는 관제의 명령·응답 로그가 필요함"
                # 전환 시간이 0으로 나온 이유를 적는다.
                if (begin, finish) == ("T2", "T3") and points["T2"] == points["T3"]:
                    row["note"] += ". 같은 메시지에서 함께 바뀌어 0으로 나옴"
                # 다시 찾은 시간이 섞였음을 알리고 마지막 후보의 시간을 따로 적는다.
                if (begin, finish) == ("T1", "T2") and points["accepted_start"] != points["T1"]:
                    seconds = (times["T2"] - times["accepted_start"]) / 1e9
                    row["note"] += f". 첫 후보부터 잰 값이며, 마지막 후보가 보인 뒤로는 {seconds:.3f}s"
                # 주행 액션이 끝난 시각과 다름을 적는다.
                if finish == "T6":
                    row["note"] += ". T6는 주행 액션이 끝난 시각이 아님"
            rows.append(row)
        # 거절 횟수를 구간 시간과 따로 적는다.
        rows.append({
            "trial": mission_id, "metric": "rejection_count", "value": rejected, "unit": "회",
            "note": ". ".join(["근사값: 후보 대기 뒤 탐색이 이어진 횟수"] + remarks),
        })
        # 마지막으로 확인한 단계다.
        rows.append({"trial": mission_id, "metric": "last_point", "value": last, "note": "근사값: 마지막으로 확인한 시점"})
        # 미발견과 중단도 그대로 남긴다.
        result = next(
            (s["mission_result"] for s in reversed(mission_states) if s["mission_result"] != "NONE"), "NONE")
        note = "MissionUiState에 보인 결과" if result != "NONE" else "결과가 나오지 않음"
        rows.append({"trial": mission_id, "metric": "mission_result", "value": result, "note": note})
    # 계산한 행을 돌려준다.
    return rows


# 기능: 로봇별 이동 거리와 위치 메시지의 최대 수신 간격을 계산한다.
# 입력: 로봇별 (받은 시각 ns, x, y, is_localized) 목록, 녹화의 마지막 메시지 시각 ns. 출력: metrics.csv의 행 목록.
def pose_metrics(poses, end_ns):
    # 두 로봇의 행을 모은다.
    rows = []
    for robot in ROBOTS:
        samples = poses.get(robot, [])
        # 두 값에 함께 쓰는 항목이다.
        distance_row = {"trial": "recording", "robot_id": robot, "metric": "travel_distance", "unit": "m"}
        gap_row = {"trial": "recording", "robot_id": robot, "metric": "robot_pose_max_gap", "unit": "s"}
        rows += [distance_row, gap_row]
        # 비교할 메시지가 없으면 0으로 채우지 않는다.
        if len(samples) < 2:
            distance_row["note"] = gap_row["note"] = f"측정 불가: 위치 메시지 {len(samples)}개"
            continue
        # 거리 합, 튄 횟수, 가장 긴 간격이다.
        distance, jumps, max_gap = 0.0, 0, 0.0
        # 이웃한 두 위치를 차례로 비교한다.
        for (time_a, xa, ya, _), (time_b, xb, yb, _) in zip(samples, samples[1:]):
            gap = (time_b - time_a) / 1e9
            step = math.hypot(xb - xa, yb - ya)
            distance += step
            max_gap = max(max_gap, gap)
            # 받지 못한 동안 정상적으로 움직인 거리는 튄 것으로 보지 않는다.
            if step > JUMP_M + MAX_SPEED_MPS * gap:
                jumps += 1
        # 위치 추정이 되지 않은 메시지 수다.
        lost = sum(not sample[3] for sample in samples)
        distance_row["value"] = f"{distance:.3f}"
        distance_row["note"] = (
            f"근사값: 위치 추정값으로 계산한 거리. 크게 튄 구간 {jumps}회도 포함(임시 기준 {JUMP_M}m), "
            f"is_localized=false 메시지 {lost}개"
        )
        gap_row["value"] = f"{max_gap:.3f}"
        # 중간에 끊긴 뒤 돌아오지 않은 시간은 간격에 잡히지 않으므로 따로 적는다.
        tail = (end_ns - samples[-1][0]) / 1e9
        gap_row["note"] = f"녹화 PC가 받은 시각 기준. 마지막 위치 뒤 녹화의 마지막 메시지까지 {tail:.3f}s"
    # 계산한 행을 돌려준다.
    return rows


# ---------------------------------------------------------------- bag 읽기와 표 저장


# 기능: 나노초 시각을 한국 시간 문자열로 바꾼다.
# 입력: 1970년부터의 나노초. 출력: 마이크로초까지의 시각. 0이면 빈 문자열.
def format_time(nanoseconds):
    # 메시지에 시각이 적히지 않은 경우다.
    if not nanoseconds:
        return ""
    # 실험 폴더의 생성 시각과 같은 시간대를 쓴다.
    return datetime.fromtimestamp(nanoseconds / 1e9, experiment.KST).isoformat(timespec="microseconds")


# 기능: 메시지 안의 시각을 문자열로 바꾼다.
# 입력: ROS 시각(sec, nanosec). 출력: 한국 시간 문자열.
def format_stamp(stamp):
    return format_time(stamp.sec * 10**9 + stamp.nanosec)


# 기능: 소수점이 있는 값을 정한 자리까지 적는다.
# 입력: 숫자, 소수 자릿수. 출력: 문자열.
def number(value, digits=4):
    return f"{value:.{digits}f}"


# 기능: 녹화한 메시지를 한 번 읽어 표의 행과 계산에 쓸 값을 모은다.
# 입력: bag 폴더. 출력: 표별 행, 관제 상태 목록, 로봇별 위치, 토픽별 메시지 수, 첫 시각과 마지막 시각.
# 주의: 사진, status_message, SystemHealth의 message는 읽은 뒤 버린다.
def read_bag(bag_dir):
    # 계산 시험은 ROS 없이 할 수 있도록 여기서 불러온다.
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    import rosbag2_py

    # 저장 형식은 bag의 metadata.yaml에서 알아낸다.
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir)),  # bag 위치
        rosbag2_py.ConverterOptions("", ""),  # 저장된 형식 그대로 읽기
    )
    # 토픽마다 메시지 종류를 찾는다.
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    # 결과를 모을 자리다.
    tables = {name: [] for name in TABLES}
    states, poses, counts = [], {}, {topic: 0 for topic in TOPICS}
    # 값이 바뀐 시점만 남기기 위해 직전 값을 기억한다.
    last_state, last_health = None, {}
    first_ns, last_ns = None, None
    # 받은 순서대로 하나씩 읽는다.
    while reader.has_next():
        topic, data, time_ns = reader.read_next()
        message = deserialize_message(data, types[topic])
        counts[topic] += 1
        first_ns, last_ns = first_ns or time_ns, time_ns
        # 모든 표에 공통으로 넣는 두 시각이다.
        row = {"received_at": format_time(time_ns), "message_stamp": format_stamp(message.header.stamp)}
        # 관제 상태다.
        if topic == UI_TOPIC:
            state = {
                "mission_id": message.mission_id,  # 미션 ID
                "fc_stage": message.fc_stage,  # 단계
                "robot1_role": ROLES.get(message.robot1_role, message.robot1_role),  # 로봇 1 역할
                "robot2_role": ROLES.get(message.robot2_role, message.robot2_role),  # 로봇 2 역할
                "has_pending_candidate": message.has_pending_candidate,  # 후보 대기
                # 대기 중이 아닐 때 남아 있는 이전 후보 ID는 적지 않는다.
                "pending_candidate_id":
                    message.pending_candidate.candidate_id if message.has_pending_candidate else "",
                "waiting_departure_confirm": message.waiting_departure_confirm,  # 출발 대기
                "guard_missing": message.guard_missing,  # 물품 미확인
                "mission_result": RESULTS.get(message.mission_result, message.mission_result),  # 결과
                "blocked_retry_count": message.blocked_retry_count,  # 다시 찾기 횟수
            }
            # 계산에는 모든 메시지를 쓴다.
            states.append({**state, "time_ns": time_ns})
            # 표에는 값이 바뀐 시점만 남긴다.
            if state != last_state:
                tables["mission_state.csv"].append({**row, **state})
                last_state = state
            continue
        # 장애 상태다.
        if topic == HEALTH_TOPIC:
            health = {
                "robot_id": message.robot_id or "system",  # 빈 값은 시스템 전체를 뜻한다.
                "is_ready": message.is_ready,  # 준비 완료
                "severity": SEVERITIES.get(message.severity, message.severity),  # 장애 등급
                "fault_module": message.fault_module,  # 이상 모듈
                "error_code": message.error_code,  # 원인 코드
            }
            # 로봇마다 따로 비교해 바뀐 시점만 남긴다.
            if health != last_health.get(health["robot_id"]):
                tables["events.csv"].append({**row, "event": "health", **health})
                last_health[health["robot_id"]] = health
            continue
        # 나머지는 로봇별 토픽이다. 토픽 이름에서 로봇을 읽는다.
        robot, name = topic[1:].split("/", 1)
        row["robot_id"] = robot
        # 로봇 위치다.
        if name == "robot_pose":
            pose = message.map_pose.pose
            # 지도 위의 방향만 쓰므로 사원수에서 yaw를 구한다.
            q = pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            row.update({
                "x_m": number(pose.position.x),  # 지도 x
                "y_m": number(pose.position.y),  # 지도 y
                "yaw_rad": number(yaw),  # 방향
                "zone_id": message.zone_id,  # 구역
                "is_localized": message.is_localized,  # 위치 추정 여부
                "position_covariance": number(message.position_covariance, 6),  # 분산
            })
            tables["robot_pose.csv"].append(row)
            # 거리 계산에는 반올림하지 않은 값을 쓴다.
            poses.setdefault(robot, []).append(
                (time_ns, pose.position.x, pose.position.y, message.is_localized))
        # 비전 상태다.
        elif name == "perception/status":
            row.update({
                "mode": PERCEPTION_MODES.get(message.mode, message.mode),  # 비전 모드
                "last_frame_stamp": format_stamp(message.last_frame_stamp),  # 마지막 영상
                "last_infer_stamp": format_stamp(message.last_infer_stamp),  # 마지막 추론
                "error_code": message.error_code,  # 오류 코드
            })
            tables["perception_status.csv"].append(row)
        # 후보다. 사진은 넣지 않는다.
        elif name == "perception/detections":
            row.update({
                "candidate_id": message.candidate_id,  # 후보 ID
                "label": message.label,  # 물품명
                "confidence": number(message.confidence),  # 점수
                "x_m": number(message.object_pose.x),  # 지도 x
                "y_m": number(message.object_pose.y),  # 지도 y
                "z_m": number(message.object_pose.z),  # 높이
                "zone_id": message.zone_id,  # 구역
            })
            tables["detections.csv"].append(row)
        # 물품 미확인 알림이다.
        else:
            row.update({
                "event": "guard_alert",  # 알림 종류
                "is_missing": message.is_missing,  # 미확인 여부
                "missing_duration_sec": number(message.missing_duration_sec, 3),  # 보이지 않은 시간
                "reason": message.reason,  # 사유 코드
            })
            tables["events.csv"].append(row)
    # 읽은 내용을 돌려준다.
    return tables, states, poses, counts, first_ns, last_ns


# 기능: 행 목록을 CSV로 저장한다.
# 입력: 저장할 파일, 열 이름, 행 목록. 출력: 없음. 행에 없는 열은 빈칸으로 둔다.
def write_csv(path, columns, rows):
    # raw 폴더가 없으면 만든다.
    path.parent.mkdir(exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        # 다른 기록과 같은 줄바꿈을 쓴다.
        writer = csv.DictWriter(stream, columns, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


# 기능: 결과 문서에서 양식 그대로 남아 있는 줄만 바꾼다.
# 입력: 실험 폴더, (양식의 글, 넣을 글) 목록. 출력: 없음.
def fill_readme(run_dir, replacements):
    path = run_dir / "README.md"
    text = path.read_text(encoding="utf-8")
    # 사람이 이미 고친 줄은 양식의 글이 없으므로 그대로 남는다.
    for old, new in replacements:
        text = text.replace(old, new, 1)
    path.write_text(text, encoding="utf-8")


# 기능: 저장소 기준 상대 경로를 구한다. 공개 기록에 개인 PC 경로가 남지 않게 한다.
# 입력: 저장소 안의 경로. 출력: 상대 경로 문자열.
def relative(path):
    return path.relative_to(experiment.REPO_ROOT).as_posix()


# 기능: 실험 폴더와 짝이 되는 bag의 위치를 구한다.
# 입력: 실험 폴더. 출력: bag 폴더 경로.
def bag_path(run_dir):
    # runtime/logs/는 Git에서 제외되므로 사진이 든 bag을 여기에 둔다.
    logs = experiment.REPO_ROOT / "runtime" / "logs" / "experiments"
    return logs / run_dir.parent.name / run_dir.name / "bag"


# 기능: bag을 읽어 표와 metrics.csv를 만들고 결과 문서의 원본 데이터 칸을 채운다.
# 입력: 실험 폴더, 이미 있는 표를 바꿀지 여부. 출력: 없음(결과 안내 출력).
def export_tables(run_dir, force=False):
    bag_dir = bag_path(run_dir)
    # 다른 PC에서 녹화했거나 녹화가 시작되지 않은 경우다.
    if not bag_dir.is_dir():
        raise experiment.ExperimentError(f"이 PC에 bag이 없습니다: {relative(bag_dir)}")
    # 비정상 종료로 정보 파일이 만들어지지 않은 경우다. 원본을 바꾸는 복구는 사람이 정한다.
    if not (bag_dir / "metadata.yaml").is_file():
        raise experiment.ExperimentError(
            "bag이 정상적으로 닫히지 않아 metadata.yaml이 없습니다. 기록은 지우지 않았습니다. "
            f"bag 폴더를 복사해 둔 뒤 'ros2 bag reindex {relative(bag_dir)}'를 실행하고 export를 다시 하세요."
        )
    # 덮어쓰면 안 되는 파일이 있는지 먼저 본다.
    paths = {name: run_dir / "raw" / name for name in TABLES}
    metrics_path = run_dir / "metrics.csv"
    existing = [relative(path) for path in [*paths.values(), metrics_path] if path.exists()]
    if existing and not force:
        raise experiment.ExperimentError(f"이미 있는 표를 덮어쓰지 않았습니다. 바꾸려면 --force를 쓰세요: {', '.join(existing)}")

    # 읽기에 실패하면 파일을 하나도 쓰지 않도록 먼저 모두 읽는다.
    try:
        tables, states, poses, counts, first_ns, last_ns = read_bag(bag_dir)
    # ROS 2나 trace_interfaces를 불러오지 않은 터미널이다.
    except ImportError as error:
        raise experiment.ExperimentError(ROS_SETUP_HELP) from error
    # bag 파일이 손상됐거나 읽을 수 없는 경우다. rosbag2는 원인을 RuntimeError로 알린다.
    except RuntimeError as error:
        raise experiment.ExperimentError(
            f"bag을 읽지 못했습니다. 기록은 지우지 않았습니다: {relative(bag_dir)}") from error
    # 메시지가 있는 표만 저장한다.
    written = []
    for name, rows in tables.items():
        if rows:
            write_csv(paths[name], TABLES[name], rows)
            written.append(f"raw/{name}")
    # 단계별 시간과 위치 지표를 저장한다.
    write_csv(metrics_path, METRIC_COLUMNS, stage_metrics(states) + pose_metrics(poses, last_ns))
    written.append("metrics.csv")

    # 만든 표와 받지 못한 토픽을 알린다.
    print(f"표를 만들었습니다: {', '.join(written)}")
    for topic, count in counts.items():
        print(f"  {topic}: {f'{count}개' if count else '받은 메시지 없음'}")
    # bag 폴더 안의 모든 파일 크기를 더한다.
    size_mb = sum(path.stat().st_size for path in bag_dir.rglob("*") if path.is_file()) / 1e6
    # 토픽마다 한 줄씩 메시지 수를 적는다.
    count_lines = "".join(
        f"  - `{topic}`: {f'{count}개' if count else '받은 메시지 없음'}\n" for topic, count in counts.items())
    # 메시지가 하나도 없으면 녹화 시각도 알 수 없다.
    period = f"{format_time(first_ns)} ~ {format_time(last_ns)}" if first_ns else "받은 메시지 없음"
    # 양식 그대로인 칸만 채운다.
    fill_readme(run_dir, [
        (README_FILES, (
            f"- 파일: {', '.join(f'`{name}`' for name in written)}\n"
            f"- bag: `{relative(bag_dir)}` ({size_mb:.1f}MB). 후보 사진이 들어 있어 Git에 올리지 않음\n"
            f"- 첫 메시지와 마지막 메시지를 받은 시각: {period}\n"
            f"- 토픽별 메시지 수:\n{count_lines}"
            "- 단계별 시간은 상태 메시지로 본 근사값이다. 정확한 값에는 관제의 명령·응답 로그가 필요하다.\n"
        )),
        (README_SHARE, "- 공유 상태: bag은 미업로드(녹화한 PC에만 있음)\n"),
    ])


# ---------------------------------------------------------------- 녹화


# ROS 환경이 준비되지 않았을 때 보여 줄 안내다.
ROS_SETUP_HELP = (
    "ROS 2 또는 trace_interfaces를 찾지 못했습니다. "
    "'source /opt/ros/jazzy/setup.bash'와 'source ros2_ws/install/setup.bash'를 먼저 실행하세요."
)


# 기능: 실험 폴더를 만들기 전에 녹화할 수 있는 상태인지 확인한다.
# 입력: 없음. 출력: 없음(준비되지 않았으면 ExperimentError 발생).
def check_ready():
    # 녹화와 표 만들기에 필요한 명령과 패키지가 있는지 본다.
    try:
        import rosbag2_py  # noqa: F401  녹화 파일 읽기
        import trace_interfaces.msg  # noqa: F401  프로젝트 메시지
    except ImportError as error:
        raise experiment.ExperimentError(ROS_SETUP_HELP) from error
    if shutil.which("ros2") is None:
        raise experiment.ExperimentError(ROS_SETUP_HELP)
    # 녹화 중에 디스크가 차지 않도록 남은 용량을 본다.
    free = shutil.disk_usage(experiment.REPO_ROOT).free
    if free < MIN_FREE_BYTES:
        raise experiment.ExperimentError(
            f"남은 디스크가 {free / 1e9:.1f}GB입니다. {MIN_FREE_BYTES / 1e9:.0f}GB(임시 기준) 이상 비운 뒤 다시 실행하세요.")


# 기능: ros2 bag record를 실행하고 Ctrl+C를 받으면 정상 종료한다.
# 입력: bag을 저장할 폴더. 출력: 정상적으로 끝났으면 True.
def run_recorder(bag_dir):
    # 종료 신호를 받았는지 기억한다.
    stop = []
    # 터미널 닫힘과 종료 요청도 Ctrl+C와 같게 처리한다. 표를 만드는 동안 다시 눌러도 멈추지 않는다.
    for number_ in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(number_, lambda *_: stop.append(True))
    # ros2 bag이 bag 폴더를 직접 만들므로 상위 폴더만 만든다.
    bag_dir.parent.mkdir(parents=True, exist_ok=True)
    # 정한 토픽만 녹화한다. 나중에 나타난 토픽도 ros2 bag이 찾아 녹화한다.
    process = subprocess.Popen(
        [
            "ros2", "bag", "record",
            "--disable-keyboard-controls",  # 터미널 단축키를 쓰지 않는다.
            # 기본 설정은 메모리에 모았다가 쓰므로 강제로 꺼지면 0바이트가 된다. 받는 대로 저장하게 한다.
            "--max-cache-size", "0", "--storage-preset-profile", "fastwrite",
            "-o", str(bag_dir),  # 저장 위치
            "--topics", *TOPICS,  # 녹화할 토픽
        ],
        stdin=subprocess.DEVNULL,  # 키보드 입력을 가져가지 않게 한다.
        start_new_session=True,  # Ctrl+C를 두 번 받아 저장이 중단되지 않게 한다.
    )
    print("녹화를 시작합니다. 시험이 끝나면 Ctrl+C를 누르세요.")
    # 종료 신호를 받거나 녹화가 스스로 끝날 때까지 기다린다.
    while not stop and process.poll() is None:
        time.sleep(0.2)
    # 사용자가 끝내지 않았는데 꺼졌으면 비정상 종료다.
    if not stop:
        return False
    print("녹화를 끝내고 저장하는 중입니다.")
    process.send_signal(signal.SIGINT)
    # bag이 닫힐 때까지 기다린다.
    try:
        return process.wait(STOP_WAIT_SEC) == 0
    # 강제로 끄면 기록이 손상될 수 있으므로 직접 확인하게 한다.
    except subprocess.TimeoutExpired:
        print(f"경고: {STOP_WAIT_SEC}초 안에 저장이 끝나지 않았습니다. 프로세스 번호: {process.pid}", file=sys.stderr)
        return False


# 기능: 실험 폴더 생성, 녹화, 표 만들기를 차례로 한다.
# 입력: create_experiment에 전달할 옵션 목록. 출력: 종료 코드(정상 0, 비정상 종료 1).
def record(argv):
    # 도움말만 볼 때는 ROS 환경이 없어도 된다.
    if not {"-h", "--help"} & set(argv):
        check_ready()
    # 옵션 검사와 폴더 생성을 기존 스크립트에 맡긴다.
    run_dir = experiment.create_experiment(argv)
    # 개인 PC 경로가 남지 않도록 저장소 경로를 지운 명령을 적는다.
    command = shlex.join(["python3", "experiments/tools/record_run.py", "record", *argv])
    command = command.replace(f"{experiment.REPO_ROOT}/", "")
    # 녹화가 실패해도 실행한 명령이 남도록 먼저 적는다.
    fill_readme(run_dir, [(README_COMMAND, f"```bash\n{command}\n```")])
    # 녹화가 끝날 때까지 기다린다.
    finished = run_recorder(bag_path(run_dir))
    if not finished:
        print("경고: 녹화가 비정상 종료됐습니다. 기록은 지우지 않았습니다.", file=sys.stderr)
    # 남은 기록으로 표를 만들어 본다.
    export_tables(run_dir)
    return 0 if finished else 1


# 기능: 이미 녹화한 bag으로 표를 다시 만든다.
# 입력: export 뒤의 옵션 목록. 출력: 종료 코드(정상 0).
def export(argv):
    parser = experiment.KoreanArgumentParser(
        prog="record_run.py export", description="녹화한 bag으로 표를 만듭니다.", allow_abbrev=False)
    # 녹화할 때 쓴 실험명이다.
    parser.add_argument("--name", required=True, help="필수. 실험명")
    # 녹화할 때 만들어진 실행 ID다.
    parser.add_argument("--run-id", required=True, help="필수. 실행 ID")
    # 이미 있는 표를 바꿀 때만 쓴다.
    parser.add_argument("--force", action="store_true", help="선택. 이미 있는 표를 새로 만든 표로 바꿈")
    args = parser.parse_args(argv)
    # 다른 폴더를 가리키는 값을 막는다.
    if not re.fullmatch(r"[a-z][a-z0-9_]*", args.name) or not re.fullmatch(r"[0-9]{8}-[0-9]{6}-[0-9a-f]{4}", args.run_id):
        raise experiment.ExperimentError("--name 또는 --run-id의 형식이 잘못됐습니다.")
    run_dir = experiment.EXPERIMENTS_DIR / args.name / args.run_id
    # 결과를 저장할 실험 폴더가 있어야 한다.
    if not (run_dir / "README.md").is_file():
        raise experiment.ExperimentError(f"실험 폴더가 없습니다: {relative(run_dir)}")
    export_tables(run_dir, args.force)
    return 0


# 기능: record와 export 중 하나를 실행하고 오류를 한국어로 알린다.
# 입력: 옵션 목록(None이면 실제 명령행). 출력: 종료 코드(성공 0, 실패 1).
def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    commands = {"record": record, "export": export}
    # 예상할 수 있는 오류를 한곳에서 처리한다.
    try:
        # 첫 단어로 할 일을 고른다.
        if not argv or argv[0] not in commands:
            raise experiment.ExperimentError(
                "record 또는 export를 적어 주세요. 예: record_run.py record --help")
        return commands[argv[0]](argv[1:])
    # 잘못된 입력이나 준비되지 않은 환경이다.
    except experiment.ExperimentError as error:
        print(f"오류: {error}", file=sys.stderr)
        return 1
    # 권한이나 디스크 문제다. 절대 경로가 보이지 않도록 원인만 출력한다.
    except OSError as error:
        print(f"오류: 파일을 읽거나 쓰지 못했습니다. ({error.strerror})", file=sys.stderr)
        return 1


# 다른 파일에서 불러올 때는 실행하지 않는다.
if __name__ == "__main__":
    # 종료 코드를 셸에 전달한다.
    sys.exit(main())

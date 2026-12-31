#!/usr/bin/env python3
"""가상 물건을 숨기고 두 로봇의 탐색을 시작한 뒤, 로봇이 물건을 바라보면 발견으로 판정해 멈춘다.

입력: 두 로봇의 `/robotN/robot_pose`, 저장한 지도, `zones.yaml`.
출력: 탐색 노드 실행과 정지, RViz 표시 `/virtual_item`, 결과 JSON, 다음 명령 안내.
주의: 실행하면 5초 뒤 두 로봇이 움직인다. 카메라와 탐지 모델을 쓰지 않는 가상 발견이다.
"""
import argparse  # 명령행 옵션을 읽는다.
from datetime import datetime  # 결과에 실제 시각을 남긴다.
import json  # 정지 명령과 결과를 JSON으로 쓴다.
import math  # 거리와 각도를 계산한다.
import os  # 탐색 노드의 프로세스 묶음에 신호를 보낸다.
from pathlib import Path  # 저장소 안의 파일 경로를 만든다.
import random  # 물건을 숨길 곳을 고른다.
import signal  # 종료 신호를 받아 로봇을 먼저 멈춘다.
import subprocess  # 탐색 노드를 함께 켠다.
import sys  # 종료 코드를 전달한다.
import time  # 관측 시간을 잰다.

import numpy as np  # 지도 그림을 배열로 읽는다.
import yaml  # 지도 정보와 구역 좌표를 읽는다.

# 저장소 최상위 폴더다.
REPO = Path(__file__).resolve().parents[2]
# 지도와 구역 파일이 있는 폴더다.
BRINGUP = REPO / 'ros2_ws/src/trace_bringup'
# 발견으로 인정하는 거리(m). 최소는 설계 문서의 탐지 기준, 최대는 커버리지 탐색 설정과 같다.
MIN_RANGE_M, MAX_RANGE_M = 0.7, 1.6
# 정면에서 좌우로 인정하는 각도(rad). 커버리지 탐색의 화각 60도와 같다.
HALF_FOV_RAD = math.radians(30.0)
# 발견까지 필요한 누적 관측 시간(초). 커버리지 탐색의 required_seen_sec와 같다.
NEED_SEEN_SEC = 1.5
# 찾은 로봇과 방 앞 지점의 최소 거리(m). 커버리지 탐색의 로봇 간 이격 거리와 같다.
GUIDE_GAP_M = 0.8
# 정지로 보는 1초간 이동 거리(m)와 회전(rad). 위치 추정의 흔들림을 고려한 임시값이다.
STILL_M, STILL_RAD = 0.03, 0.05
# 정지를 기다리는 최대 시간(초). 커버리지 탐색의 정지 확인 제한 시간과 같다.
STOP_WAIT_SEC = 10.0
# 이미 켜진 탐색 노드를 찾는 시간, 출발 전 대기, 탐색 노드 준비 제한 시간(초). 모두 임시값이다.
CHECK_SEC, COUNTDOWN_SEC, READY_SEC = 3.0, 5, 20.0
# 탐색 노드를 켜는 명령이다. 설정은 저장소의 원본 파일을 쓴다.
SEARCH_COMMAND = [
    'ros2', 'run', 'trace_navigation', 'coverage_search_node',
    '--ros-args', '--params-file', str(BRINGUP / 'config/coverage_params.yaml'),
]


class FloorMap:
    """저장한 지도에서 빈 바닥과 벽 가림을 확인한다."""

    def __init__(self, map_yaml):
        """입력: map.yaml 경로. 출력: 빈 바닥 배열과 좌표 변환 값."""
        # 해상도와 원점을 읽는다.
        info = yaml.safe_load(Path(map_yaml).read_text(encoding='utf-8'))
        self.res = float(info['resolution'])
        self.ox, self.oy = map(float, info['origin'][:2])
        # PGM 머리말에서 주석을 빼고 형식, 크기, 최댓값을 읽는다.
        raw, pos, head = (Path(map_yaml).parent / info['image']).read_bytes(), 0, []
        while len(head) < 4:
            end = raw.index(b'\n', pos)
            head += raw[pos:end].split(b'#')[0].split()
            pos = end + 1
        width, height = int(head[1]), int(head[2])
        # 그림은 위에서 아래로 저장되므로 뒤집어 y가 커지는 방향에 맞춘다.
        image = np.frombuffer(raw, np.uint8, width * height, pos).reshape(height, width)
        # 254는 확인된 빈 바닥이다. 벽과 모르는 곳은 모두 막힌 것으로 본다.
        self.free = np.flipud(image) >= 250

    def is_free(self, x, y):
        """입력: 지도 좌표(m). 출력: 빈 바닥이면 True."""
        row, col = math.floor((y - self.oy) / self.res), math.floor((x - self.ox) / self.res)
        inside = 0 <= row < self.free.shape[0] and 0 <= col < self.free.shape[1]
        return bool(inside and self.free[row, col])

    def is_clear(self, a, b):
        """입력: 두 지점. 출력: 사이에 벽이 없으면 True."""
        # 격자 절반 간격으로 직선 위의 점을 확인한다.
        steps = max(1, math.ceil(math.dist(a, b) / (self.res / 2)))
        return all(
            self.is_free(a[0] + (b[0] - a[0]) * i / steps, a[1] + (b[1] - a[1]) * i / steps)
            for i in range(steps + 1)
        )


def xy(pose):
    """입력: zones.yaml의 좌표 하나. 출력: (x, y)."""
    return float(pose['x']), float(pose['y'])


def hide_item(floor, zone, rng):
    """방 안에서 물건을 숨길 곳을 고른다.

    입력: 지도, zones.yaml의 구역 하나, 난수 생성기. 출력: 물건 좌표 (x, y).
    """
    # 탐색 지점은 방 입구, 방 안 순서로 등록돼 있다.
    entrance, inside = xy(zone['search_waypoints'][0]), xy(zone['search_waypoints'][-1])
    spots = []
    for row, col in np.argwhere(floor.free):
        # 격자 중심의 지도 좌표다.
        spot = (floor.ox + (col + 0.5) * floor.res, floor.oy + (row + 0.5) * floor.res)
        # 입구보다 방 안 지점에 가깝고, 방 안 지점에서 발견할 수 있는 곳만 남긴다.
        if (math.dist(spot, inside) < math.dist(spot, entrance)
                and MIN_RANGE_M <= math.dist(spot, inside) <= MAX_RANGE_M
                and floor.is_clear(inside, spot)):
            spots.append(spot)
    # 숨길 곳이 없으면 이유를 알리고 멈춘다.
    if not spots:
        raise ValueError(f"{zone['zone_id']}에 물건을 숨길 곳이 없습니다.")
    return rng.choice(spots)


def can_see(floor, pose, item, door_front):
    """로봇이 지금 물건을 발견할 수 있는 자세인지 확인한다.

    입력: 지도, 로봇 (x, y, yaw), 물건 좌표, 안내 로봇이 설 방 앞 좌표. 출력: True 또는 False.
    """
    here = pose[:2]
    # 정면과 물건 방향의 차이를 -180~180도로 맞춘다.
    turn = math.atan2(item[1] - here[1], item[0] - here[0]) - pose[2]
    turn = math.atan2(math.sin(turn), math.cos(turn))
    return (
        MIN_RANGE_M <= math.dist(here, item) <= MAX_RANGE_M  # 탐지 거리 안
        and abs(turn) <= HALF_FOV_RAD  # 카메라 화각 안
        and math.dist(here, door_front) >= GUIDE_GAP_M  # 안내 로봇이 설 자리를 막지 않음
        and floor.is_clear(here, item)  # 벽에 가리지 않음
    )


def next_commands(finder, zone_id):
    """입력: 찾은 로봇과 구역. 출력: 다른 로봇의 안내와 두 로봇의 복귀 명령."""
    # 찾지 못한 로봇이 안내를 맡는다.
    guide = 'robot2' if finder == 'robot1' else 'robot1'
    base = 'ros2 run trace_navigation part1_integration_test --robots'
    return [
        f'{base} {guide} --scenarios T5 --guide-zone {zone_id} --output-dir <새 폴더>',
        f'{base} {guide} --scenarios T7 --output-dir <새 폴더>',
        f'{base} {finder} --scenarios T7 --output-dir <새 폴더>',
    ]


def close_search(search):
    """탐색 노드를 끝낸다. 입력: 실행 중인 프로세스 또는 None. 출력: 없음."""
    # Ctrl+C와 같은 신호부터 보내고, 끝나지 않으면 더 강한 신호를 보낸다.
    for sign in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if search is None or search.poll() is not None:
            return
        try:
            os.killpg(search.pid, sign)
            search.wait(timeout=5.0)
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def run(args):
    """물건을 숨기고 탐색을 시작해 발견을 기다린다. 입력: 명령행 옵션. 출력: 종료 코드."""
    # 계산 부분은 ROS 2 없이도 시험할 수 있게 여기서 불러온다.
    import rclpy
    from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    from trace_interfaces.msg import RobotPose
    from visualization_msgs.msg import Marker

    # 지도와 구역을 읽고 물건을 숨긴다.
    floor = FloorMap(BRINGUP / 'maps/map.yaml')
    data = yaml.safe_load((BRINGUP / 'config/zones.yaml').read_text(encoding='utf-8'))
    zones = {zone['zone_id']: zone for zone in data['zones']}
    rng = random.Random(args.seed)
    zone_id = rng.choice(sorted(zones)) if args.zone == 'random' else args.zone
    if zone_id not in zones:
        print(f'없는 구역입니다: {zone_id}')
        return 1
    item, door_front = hide_item(floor, zones[zone_id], rng), xy(zones[zone_id]['safe_arrival_pose'])

    # 터미널을 닫거나 종료 신호를 받아도 Ctrl+C처럼 로봇을 먼저 멈춘다.
    def interrupt(*_):
        raise KeyboardInterrupt
    for sign in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sign, interrupt)
    # 종료할 때 정지 명령을 보낼 수 있도록 ROS 2가 신호를 가로채지 않게 한다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('virtual_find')
    command_pub = node.create_publisher(String, '/coverage/command', 10)
    # 늦게 켠 RViz도 표시를 받도록 마지막 메시지를 보관한다.
    marker_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    marker_pub = node.create_publisher(Marker, '/virtual_item', marker_qos)
    seen = {'robot1': 0.0, 'robot2': 0.0}  # 로봇별 누적 관측 시간(초)
    history = {'robot1': [], 'robot2': []}  # 로봇별 최근 (시각, x, y, yaw)
    found = []  # 가장 먼저 발견한 로봇 하나

    def on_pose(name, msg):
        """입력: 로봇 이름과 위치. 출력: 관측 시간과 발견 로봇 갱신."""
        point, q, now = msg.map_pose.pose.position, msg.map_pose.pose.orientation, time.monotonic()
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # 직전 수신과의 간격이다. 통신이 끊긴 시간은 최대 0.2초만 센다.
        gap = min(now - history[name][-1][0], 0.2) if history[name] else 0.0
        history[name] = [h for h in history[name] if now - h[0] < 2.0] + [(now, point.x, point.y, yaw)]
        # 위치를 믿을 수 있고 물건이 보일 때만 시간을 더한다.
        if not found and msg.is_localized and can_see(floor, (point.x, point.y, yaw), item, door_front):
            seen[name] += gap
            if seen[name] >= NEED_SEEN_SEC:
                found.append(name)

    def is_still(name):
        """입력: 로봇 이름. 출력: 최근 1초 동안 거의 움직이지 않았으면 True."""
        now = time.monotonic()
        recent = [h for h in history[name] if now - h[0] <= 1.0]
        # 위치가 드물게 오거나 끊겼으면 정지로 판단하지 않는다.
        if len(recent) < 3 or recent[-1][0] - recent[0][0] < 0.7:
            return False
        first = recent[0]
        return all(
            math.dist(h[1:3], first[1:3]) < STILL_M
            and abs(math.atan2(math.sin(h[3] - first[3]), math.cos(h[3] - first[3]))) < STILL_RAD
            for h in recent
        )

    # 두 로봇의 위치를 받는다.
    for name in seen:
        node.create_subscription(
            RobotPose, f'/{name}/robot_pose', lambda msg, n=name: on_pose(n, msg), qos_profile_sensor_data)

    def spin_for(seconds):
        """입력: 시간(초). 출력: 없음. 그동안 로봇 위치를 계속 받는다."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def stop_robots():
        """탐색을 멈춘다. 입력: 없음. 출력: (두 로봇의 정지 확인 여부, 걸린 시간(초))."""
        began, last_sent, stopped = time.monotonic(), 0.0, False
        while not stopped and time.monotonic() - began < STOP_WAIT_SEC:
            # 정지를 확인할 때까지 1초마다 pause를 보낸다.
            if time.monotonic() - last_sent >= 1.0:
                command_pub.publish(String(data=json.dumps({'cmd': 'pause'})))
                last_sent = time.monotonic()
            rclpy.spin_once(node, timeout_sec=0.05)
            # 명령을 보낸 뒤 1초 이상 지난 위치만으로 정지를 판단한다.
            stopped = time.monotonic() - began > 1.2 and all(map(is_still, seen))
        return stopped, time.monotonic() - began

    search = None  # 탐색 노드 프로세스
    warning = '경고: 두 로봇의 정지를 확인하지 못했습니다. 현장에서 바로 비상 정지하세요.'
    try:
        # 두 로봇의 위치를 받을 때까지 기다린다.
        print('두 로봇의 위치를 기다립니다.')
        while not all(history.values()):
            rclpy.spin_once(node, timeout_sec=0.2)
        # 탐색 노드가 이미 있으면 서로 다른 목표를 보내므로 시작하지 않는다.
        spin_for(CHECK_SEC)
        if command_pub.get_subscription_count():
            print('탐색 노드가 이미 켜져 있습니다. 먼저 끄고 다시 실행하세요.')
            return 1
        print('가상 물건을 숨겼습니다.')
        # 취소할 시간을 준 뒤 출발한다.
        for left in range(COUNTDOWN_SEC, 0, -1):
            print(f'{left}초 뒤 두 로봇이 움직입니다. 취소: Ctrl+C', flush=True)
            spin_for(1.0)

        # 탐색 노드의 긴 로그는 화면 대신 파일에 남긴다.
        args.output_dir.mkdir(parents=True, exist_ok=True)
        log_path = args.output_dir / f'{datetime.now():%Y%m%d-%H%M%S}-search.log'
        seen.update(robot1=0.0, robot2=0.0)
        found.clear()
        started, started_at = time.monotonic(), datetime.now().astimezone().isoformat(timespec='seconds')
        with open(log_path, 'w', encoding='utf-8') as log:
            # Ctrl+C가 탐색 노드에 먼저 닿지 않게 따로 묶어, 정지 명령부터 보낸다.
            search = subprocess.Popen(
                SEARCH_COMMAND, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        # 정지 명령을 받을 준비가 될 때까지 기다린다.
        while not command_pub.get_subscription_count():
            rclpy.spin_once(node, timeout_sec=0.1)
            if search.poll() is not None or time.monotonic() - started > READY_SEC:
                print(f'탐색 노드를 켜지 못했습니다. 빌드와 로그를 확인하세요: {log_path}')
                return 1
        print('탐색을 시작했습니다. 두 로봇이 물건을 찾습니다.', flush=True)

        # 한 로봇이 발견할 때까지 위치를 계속 받는다.
        while not found and time.monotonic() - started <= args.timeout_sec:
            rclpy.spin_once(node, timeout_sec=0.2)
            if search.poll() is not None:
                print(f'탐색 노드가 중간에 꺼졌습니다. 로그: {log_path}')
                break
        search_sec = time.monotonic() - started

        # 두 로봇을 멈춘 뒤 탐색 노드를 끝내, 새 목표를 보내지 않게 한다.
        stopped, stop_sec = stop_robots()
        close_search(search)

        # 이제 RViz에 숨긴 물건을 노란 상자로 보여 준다.
        marker = Marker(type=Marker.CUBE, action=Marker.ADD)
        marker.header.frame_id = 'map'
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = *item, 0.1
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.2
        marker.color.r, marker.color.g, marker.color.a = 1.0, 0.8, 1.0
        marker_pub.publish(marker)

        # 가상 결과임을 함께 적어 새 파일로 저장한다.
        finder = found[0] if found else None
        result = {
            'kind': '가상 발견(카메라·탐지 모델 미사용)', 'started_at': started_at,
            'zone': zone_id, 'item_xy_m': [round(v, 3) for v in item], 'seed': args.seed,
            'finder': finder, 'search_sec': round(search_sec, 1),
            'all_stopped': stopped, 'stop_confirm_sec': round(stop_sec, 1),
        }
        path = args.output_dir / f'{datetime.now():%Y%m%d-%H%M%S}.json'
        path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

        # 결과를 화면에 알린다.
        print(f'\n{finder}이(가) {zone_id}에서 물건을 발견했습니다. ({search_sec:.1f}초)' if finder
              else '\n발견하지 못했습니다.')
        print(f'결과 파일: {path}')
        if not stopped:
            print(warning)
            return 1
        if finder:
            print('두 로봇이 멈췄습니다. 눈으로 확인한 뒤 한 줄씩 실행하세요.')
            print('\n'.join(next_commands(finder, zone_id)))
        # RViz가 물건 표시를 받을 시간을 준다.
        spin_for(3.0)
        return 0 if finder else 1
    except KeyboardInterrupt:
        # 정지를 확인하는 동안 신호가 또 와도 끊기지 않게 한다.
        for sign in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sign, signal.SIG_IGN)
        # 탐색을 켜기 전이면 로봇은 움직이지 않았다.
        if search is None:
            return 130
        # 닫힌 터미널에는 글을 쓸 수 없으므로, 안내보다 정지를 먼저 한다.
        stopped, _ = stop_robots()
        try:
            print('\n중단했습니다. ' + ('두 로봇이 멈췄습니다.' if stopped else warning), flush=True)
        except OSError:
            pass  # 터미널이 닫혀도 정리는 계속한다.
        return 130
    finally:
        # 어떤 이유로 끝나도 탐색 노드가 남지 않게 한 뒤 통신을 정리한다.
        close_search(search)
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    """입력: 명령행 옵션. 출력: 종료 코드."""
    parser = argparse.ArgumentParser(description='가상 물건을 숨기고 탐색을 시작한다. 5초 뒤 로봇이 움직인다.')
    parser.add_argument('--zone', default='random', help='zone_a, zone_b, zone_c 또는 random')
    parser.add_argument('--seed', type=int, help='같은 위치에 다시 숨길 때 쓰는 번호')
    parser.add_argument('--timeout-sec', type=float, default=300.0, help='탐색 제한 시간(초, 임시값)')
    parser.add_argument('--output-dir', type=Path, default=Path(__file__).parent / 'results')
    return run(parser.parse_args())


# 직접 실행했을 때만 시작한다.
if __name__ == '__main__':
    sys.exit(main())

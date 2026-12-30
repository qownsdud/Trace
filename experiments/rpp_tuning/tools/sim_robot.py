"""실물 없이 Nav2를 시험하는 간단한 가상 로봇. 저장한 지도로 LiDAR 값을 만들고 최종 cmd_vel대로 움직인다.

입력: 시나리오 이름, 결과를 저장할 폴더
출력: <폴더>/sim_result.csv (도착 여부, 시간, 실제 최소 간격)
주의: 바퀴 미끄러짐, 통신 끊김, AMCL 오차가 없다. 결과를 실물 성능으로 쓰지 않는다.
      실물과 섞이지 않게 run_sim.sh로만 실행한다.
"""
import collections
import csv
import math
import os
import pathlib
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

if 'ROS_DISCOVERY_SERVER' in os.environ:                  # 실물 로봇 통신망에서는 실행하지 않는다
    sys.exit('실물 로봇과 연결된 터미널입니다. run_sim.sh로 실행하세요.')

REPO = pathlib.Path(__file__).resolve().parents[3]
ROBOT_RADIUS = 0.189                                      # nav2.yaml의 footprint 반경(m)
LIDAR_X, LIDAR_Z = -0.04, 0.19                            # 몸체 중심 기준 LiDAR 위치(m). 높이는 가정값
DELAY, ACC_V, ACC_W = 0.10, 2.5, 3.2                      # 명령 지연(s)과 가속 한계. 실측이 아닌 가정값
TIMEOUT = 75.0                                            # 목표 하나를 기다리는 최대 시간(s)


def load_points():
    """zones.yaml에서 바닥 번호별 좌표를 읽는다. 임시 좌표인 wait_desk는 읽지 않는다."""
    data = yaml.safe_load((REPO / 'ros2_ws/src/trace_bringup/config/zones.yaml').read_text(encoding='utf-8'))
    points = {}
    for zone, (first, second, safe) in zip(data['zones'], ((2, 1, 3), (5, 4, 6), (8, 7, 9))):
        poses = [*zone['search_waypoints'], zone['safe_arrival_pose']]
        points.update({n: (p['x'], p['y'], p['yaw']) for n, p in zip((first, second, safe), poses)})
    for n, dock in zip((10, 11), data['dock_approach_poses']):
        points[n] = tuple(dock['pose'][k] for k in ('x', 'y', 'yaw'))
    return points


# 상자: (중심 x, 중심 y, 가로, 세로, 나타나는 거리 m 또는 None=처음부터, 사라지는 시간 s 또는 None)
SCENARIOS = {
    'straight': (5, [4, 5], []),                                         # 구역 B 직선 왕복
    'zone_a': (6, [1, 2, 3], []),                                        # A구역 진입, 1→2→3
    'route_1to6': (1, [6], []),                                          # A구역 이탈
    'zone_c': (9, [7, 8], []),                                           # 가장 좁은 구역 C 왕복
    'box_static': (10, [6], [(-0.90, 1.10, 0.30, 0.30, None, None)]),    # 처음부터 놓인 상자, 옆 공간 있음
    'box_popup': (6, [9], [(-1.60, 1.10, 0.30, 0.30, 1.0, None)]),       # 1 m 앞에 갑자기 나타남
    'blocked': (6, [4], [(-0.60, 3.30, 1.40, 0.20, 0.7, 12.0)]),         # 통로를 막았다가 12초 뒤 치움
}


class SimRobot:
    """가상 로봇의 위치, 센서, 상자와 목표 전송을 맡는다."""

    def __init__(self, name):
        """시나리오의 출발 지점에 로봇을 두고 토픽을 연결한다."""
        self.points = load_points()
        start, self.goals, self.boxes = SCENARIOS[name]
        self.pose = list(self.points[start])              # 실제 위치 x, y, yaw
        self.v = self.w = 0.0                             # 현재 속도
        self.command, self.queue = (0.0, 0.0), collections.deque()   # 지연을 거친 명령과 대기 명령
        self.grid = self.info = None                      # 벽 지도
        self.shown = [None] * len(self.boxes)             # 상자가 나타난 시각
        self.started = False                              # 첫 목표를 보냈는지. 출발 전에는 갑자기 나타나는 상자를 숨긴다
        self.gap, self.count = 9.0, 0                     # 가장 좁았던 간격, 계산 횟수
        self.rng = np.random.default_rng(1)               # 같은 잡음을 다시 만들기 위한 고정 번호
        self.node = rclpy.create_node('sim_robot', namespace='robot1')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.node.create_subscription(TwistStamped, 'cmd_vel', self.on_command, 10)
        self.odom = self.node.create_publisher(Odometry, 'odom', 10)
        self.scan = self.node.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.tf = self.node.create_publisher(TFMessage, 'tf', 100)
        self.tf_static = self.node.create_publisher(TFMessage, 'tf_static', latched)
        self.tf_static.publish(TFMessage(transforms=[
            self.transform('base_link', 'rplidar_link', LIDAR_X, 0.0, math.pi / 2, LIDAR_Z)]))
        self.navigate = ActionClient(self.node, NavigateToPose, 'navigate_to_pose')
        self.last = time.monotonic()
        self.node.create_timer(0.025, self.step)          # 40 Hz로 움직임 계산

    def on_map(self, msg):
        """지도에서 벽인 칸을 기억한다."""
        self.info = msg.info
        self.grid = np.array(msg.data).reshape(msg.info.height, msg.info.width) >= 65

    def on_command(self, msg):
        """최종 속도 명령을 지연 시간 뒤에 적용하도록 넣는다."""
        self.queue.append((time.monotonic() + DELAY, msg.twist.linear.x, msg.twist.angular.z))

    def transform(self, parent, child, x, y, yaw, z=0.0, ahead=0.0):
        """두 좌표계 사이의 위치 관계 메시지를 만든다. ahead는 미래로 표시할 시간(s)이다."""
        msg = TransformStamped()
        msg.header.stamp = (self.node.get_clock().now() + rclpy.duration.Duration(seconds=ahead)).to_msg()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = x, y, z
        msg.transform.rotation.z, msg.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return msg

    def world(self):
        """지금 보이는 상자까지 표시한 벽 지도를 반환한다."""
        grid = self.grid.copy()
        for i, (x, y, width, height, near, remove) in enumerate(self.boxes):
            distance = math.hypot(max(abs(self.pose[0] - x) - width / 2, 0), max(abs(self.pose[1] - y) - height / 2, 0))
            if self.shown[i] is None and (near is None or (self.started and distance < near)):
                self.shown[i] = time.monotonic()          # 가까이 오면 상자가 나타난다
            if self.shown[i] is None or (remove and time.monotonic() - self.shown[i] > remove):
                continue                                  # 아직 없거나 이미 치운 상자
            left, right = ((x + s * width / 2 - self.info.origin.position.x) / self.info.resolution for s in (-1, 1))
            low, high = ((y + s * height / 2 - self.info.origin.position.y) / self.info.resolution for s in (-1, 1))
            grid[max(int(low), 0):int(high) + 1, max(int(left), 0):int(right) + 1] = True
        return grid

    def step(self):
        """시간이 흐른 만큼 로봇을 움직이고 위치와 LiDAR 값을 보낸다."""
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.1), now
        while self.queue and self.queue[0][0] <= now:
            self.command = self.queue.popleft()[1:]
        self.v += np.clip(self.command[0] - self.v, -ACC_V * dt, ACC_V * dt)
        self.w += np.clip(self.command[1] - self.w, -ACC_W * dt, ACC_W * dt)
        self.pose[2] += self.w * dt
        self.pose[0] += self.v * math.cos(self.pose[2]) * dt
        self.pose[1] += self.v * math.sin(self.pose[2]) * dt
        self.count += 1
        if self.count % 2 == 0:                           # 실물에서 잰 값과 같은 20 Hz
            self.send_pose()
        if self.count % 5 == 0 and self.grid is not None: # 실물에서 잰 값과 같은 8 Hz
            self.send_scan(self.world())

    def send_pose(self):
        """odom과 TF를 보낸다. AMCL은 없으므로 map과 odom은 같은 위치로 둔다."""
        base = self.transform('odom', 'base_link', *self.pose)
        self.tf.publish(TFMessage(transforms=[base, self.transform('map', 'odom', 0.0, 0.0, 0.0, ahead=0.5)]))
        msg = Odometry()
        msg.header, msg.child_frame_id = base.header, 'base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.pose[:2]
        msg.pose.pose.orientation = base.transform.rotation
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = float(self.v), float(self.w)
        self.odom.publish(msg)

    def send_scan(self, grid):
        """벽 지도에서 360방향 거리를 계산해 보내고, 실제 최소 간격을 갱신한다."""
        res, origin = self.info.resolution, self.info.origin.position
        x, y, yaw = self.pose
        rows, cols = np.nonzero(grid)
        # 칸을 점이 아닌 사각형으로 보고 로봇 중심에서 가장 가까운 거리를 잰다
        dx = np.maximum(np.abs((cols + .5) * res + origin.x - x) - res / 2, 0)
        dy = np.maximum(np.abs((rows + .5) * res + origin.y - y) - res / 2, 0)
        self.gap = min(self.gap, float(np.hypot(dx, dy).min()) - ROBOT_RADIUS)
        lx, ly = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
        angles = np.arange(360) * math.pi / 180
        reach = np.arange(0.15, 6.0, 0.02)
        cx = ((lx + np.outer(np.cos(yaw + math.pi / 2 + angles), reach) - origin.x) / res).astype(int)
        cy = ((ly + np.outer(np.sin(yaw + math.pi / 2 + angles), reach) - origin.y) / res).astype(int)
        inside = (cx >= 0) & (cy >= 0) & (cx < self.info.width) & (cy < self.info.height)
        hit = np.zeros_like(inside)
        hit[inside] = grid[cy[inside], cx[inside]]
        ranges = np.where(hit.any(1), reach[hit.argmax(1)] + self.rng.normal(0, 0.01, 360), np.inf)
        msg = LaserScan(angle_min=0.0, angle_max=float(angles[-1]), angle_increment=math.pi / 180,
                        range_min=0.1, range_max=12.0, ranges=ranges.astype(np.float32).tolist())
        msg.header.stamp, msg.header.frame_id = self.node.get_clock().now().to_msg(), 'rplidar_link'
        self.scan.publish(msg)

    def go(self, number):
        """지점 번호로 이동을 요청하고 (결과, 걸린 시간)을 반환한다."""
        x, y, yaw = self.points[number]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        begin, self.started = time.monotonic(), True
        handle = wait(self.navigate.send_goal_async(goal), 10)
        if handle is None or not handle.accepted:
            return '거부', 0.0
        result = wait(handle.get_result_async(), TIMEOUT)
        seconds = time.monotonic() - begin
        if result is None:
            wait(handle.cancel_goal_async(), 5)
            return '시간 초과', seconds
        return ('도착' if result.status == GoalStatus.STATUS_SUCCEEDED else '실패'), seconds


def wait(future, seconds):
    """응답을 기다린다. 시간 안에 오지 않으면 None을 반환한다."""
    end = time.monotonic() + seconds
    while not future.done() and time.monotonic() < end:
        time.sleep(0.02)
    return future.result() if future.done() else None


def main():
    """시나리오의 목표를 차례로 보내고 결과를 CSV에 남긴다."""
    name, out = sys.argv[1], pathlib.Path(sys.argv[2])
    rclpy.init()
    robot = SimRobot(name)
    executor = SingleThreadedExecutor()
    executor.add_node(robot.node)
    threading.Thread(target=executor.spin, daemon=True).start()
    # Nav2가 켜지고 (out/ready가 생겨) 녹화까지 시작된 뒤에 출발한다
    end = time.monotonic() + 60
    while not ((out / 'ready').exists() and robot.navigate.server_is_ready()) and time.monotonic() < end:
        time.sleep(0.2)
    with open(out / 'sim_result.csv', 'w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(('goal', 'result', 'time_s', 'true_min_gap_m', 'position_error_m'))
        for number in robot.goals:
            robot.gap = 9.0
            result, seconds = robot.go(number)
            error = math.hypot(robot.pose[0] - robot.points[number][0], robot.pose[1] - robot.points[number][1])
            writer.writerow((number, result, f'{seconds:.1f}', f'{robot.gap:.3f}', f'{error:.2f}'))
            print(number, result, f'{seconds:.1f}s 간격 {robot.gap:.2f}m', flush=True)
    os._exit(0)                                           # 뒤에서 도는 통신 작업까지 함께 끝낸다


if __name__ == '__main__':
    main()

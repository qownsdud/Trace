#!/usr/bin/env python3
"""RViz 없이 라이다를 지도에 맞춰 로봇의 초기 위치를 찾는다. 로봇을 움직이는 명령은 보내지 않는다.

확인만:   python3 experiments/tools/fix_pose.py robot1
적용까지: python3 experiments/tools/fix_pose.py robot1 --apply
"""

import argparse  # 명령행 옵션을 읽는다.
import math  # 각도와 거리를 계산한다.
import sys  # 판정 이유를 출력하고 끝낸다.
import time  # 기다리는 시간을 잰다.
from pathlib import Path  # 지도 파일 경로를 다룬다.

import numpy as np  # 많은 자세를 한 번에 계산한다.
from scipy.ndimage import distance_transform_edt  # 칸마다 가장 가까운 벽까지의 거리를 구한다.
import yaml  # map.yaml을 읽는다.

# 이 파일은 <저장소>/experiments/tools/에 있으므로 두 단계 위가 저장소 루트다.
REPO_ROOT = Path(__file__).resolve().parents[2]
# 기본 지도다.
DEFAULT_MAP = REPO_ROOT / 'ros2_ws/src/trace_bringup/maps/map.yaml'
# 이보다 먼 점(사람, 다른 로봇 등)은 모두 같은 벌점으로 센다(m).
CLAMP_M = 0.30
# 벽에서 이 거리 안에 있으면 지도와 겹친 점으로 센다(m).
NEAR_WALL_M = 0.10
# 겹친 점이 이보다 적으면 적용하지 않는다(%, 임시 기준).
MIN_PERCENT = 75
# 다른 자리와의 차이가 이보다 작으면 헷갈리는 것으로 본다(%p, 임시 기준).
MIN_GAP = 10


# 기능: P5 형식의 PGM 지도 그림을 읽는다.
# 입력: 파일 경로. 출력: 높이 x 너비 배열(0~255).
def read_pgm(path):
    # 파일 전체를 읽는다.
    data = Path(path).read_bytes()
    # 머리말의 값(형식, 너비, 높이, 최댓값)과 읽는 위치다.
    tokens, pos = [], 0
    # 머리말 값 4개를 차례로 읽는다.
    while len(tokens) < 4:
        # 공백과 줄바꿈을 건너뛴다.
        while data[pos:pos + 1].isspace():
            pos += 1
        # 주석 줄은 줄 끝까지 건너뛴다.
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos)
            continue
        # 다음 공백 전까지가 값 하나다.
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        # 읽은 값을 담고 다음 위치로 옮긴다.
        tokens.append(data[pos:end])
        pos = end
    # 너비와 높이를 숫자로 바꾼다.
    width, height = int(tokens[1]), int(tokens[2])
    # 머리말 뒤의 공백 한 칸 다음부터가 그림이다.
    return np.frombuffer(data, np.uint8, width * height, pos + 1).reshape(height, width)


# 기능: 지도와 라이다 점이 얼마나 겹치는지 계산하고 가장 잘 맞는 자세를 찾는다.
# 입력: map.yaml 경로. 자세는 (x, y, yaw), 점은 base_link 기준 (x, y)이다.
class Matcher:
    """지도 하나를 읽어 자세 후보를 비교한다."""

    # 기능: 지도를 읽고 벽까지의 거리표를 만든다.
    # 입력: map.yaml 경로. 출력: 없음.
    def __init__(self, map_yaml):
        # 지도 설정을 읽는다.
        path = Path(map_yaml).expanduser()
        meta = yaml.safe_load(path.read_text())
        # 0번 행이 지도 아래쪽이 되도록 그림을 뒤집는다.
        image = np.flipud(read_pgm(path.parent / meta['image'])).astype(float)
        # 어두울수록 벽일 확률이 높다.
        occupied = (255 - image) / 255
        # 벽인 칸이다.
        self.wall = occupied > meta['occupied_thresh']
        # 비어 있는 칸이다.
        self.free = occupied < meta['free_thresh']
        # 한 칸의 크기(m)다.
        self.res = meta['resolution']
        # 지도 왼쪽 아래의 좌표다.
        self.ox, self.oy = meta['origin'][:2]
        # 칸마다 가장 가까운 벽까지의 거리(m)다.
        self.dist = distance_transform_edt(~self.wall) * self.res

    # 기능: 자세마다 각 점에서 가장 가까운 벽까지의 거리를 구한다.
    # 입력: 자세 목록, 점 목록. 출력: 자세 수 x 점 수 배열(m, 최대 CLAMP_M).
    def errors(self, poses, points):
        # 자세가 하나여도 목록으로 다룬다.
        poses = np.atleast_2d(poses)
        # 방향의 코사인과 사인이다.
        c, s = np.cos(poses[:, 2:3]), np.sin(poses[:, 2:3])
        # 점을 지도 좌표로 옮긴다.
        x = poses[:, 0:1] + c * points[:, 0] - s * points[:, 1]
        y = poses[:, 1:2] + s * points[:, 0] + c * points[:, 1]
        # 지도 좌표를 칸 번호로 바꾼다.
        col = np.floor((x - self.ox) / self.res).astype(int)
        row = np.floor((y - self.oy) / self.res).astype(int)
        # 지도 안에 있는 점만 거리표를 읽는다.
        height, width = self.dist.shape
        inside = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        # 지도 밖의 점은 가장 큰 벌점을 준다.
        out = np.full(x.shape, CLAMP_M)
        out[inside] = np.minimum(self.dist[row[inside], col[inside]], CLAMP_M)
        # 거리 배열을 돌려준다.
        return out

    # 기능: 자세마다 평균 거리를 구한다. 작을수록 잘 맞는다.
    # 입력: 자세 목록, 점 목록. 출력: 자세별 평균(m).
    def score(self, poses, points):
        # 메모리를 아끼려고 4000개씩 나눠 계산한다.
        parts = np.array_split(poses, max(1, len(poses) // 4000))
        return np.concatenate([self.errors(part, points).mean(axis=1) for part in parts])

    # 기능: 벽 가까이에 있는 점의 비율을 구한다.
    # 입력: 자세 하나, 점 목록. 출력: 비율(%).
    def percent(self, pose, points):
        return float((self.errors(pose, points)[0] <= NEAR_WALL_M).mean() * 100)

    # 기능: 지도 전체에서 가장 잘 맞는 자세와, 떨어진 곳의 다음 자세를 찾는다.
    # 입력: 점 목록. 출력: (평균 거리, 자세) 두 개. 다음 자세가 없으면 None.
    def solve(self, points):
        # 처음에는 점을 90개쯤만 써서 빨리 훑는다.
        few = points[::max(1, len(points) // 90)]
        # 로봇이 설 수 있도록 벽에서 0.17m보다 떨어진 빈칸만 고른다.
        rows, cols = np.nonzero(self.free & (self.dist > 0.17))
        # 두 칸마다 하나씩만 본다(약 10cm 간격).
        keep = (rows % 2 == 0) & (cols % 2 == 0)
        # 고른 칸의 가운데 좌표다.
        xs = self.ox + (cols[keep] + 0.5) * self.res
        ys = self.oy + (rows[keep] + 0.5) * self.res
        # 방향은 5도 간격으로 본다.
        yaws = np.radians(np.arange(0, 360, 5))
        # 위치와 방향의 모든 조합을 만든다.
        grid = np.column_stack([
            np.repeat(xs, len(yaws)), np.repeat(ys, len(yaws)), np.tile(yaws, len(xs))])
        # 모든 조합의 점수를 구한다.
        scores = self.score(grid, few)
        # 서로 다른 자리의 후보만 12개까지 모은다.
        seeds = []
        for index in np.argsort(scores):
            # 이미 고른 후보와 떨어진 자세만 담는다.
            if all(self.apart(grid[index], seed) for seed in seeds):
                seeds.append(grid[index])
            # 충분히 모으면 멈춘다.
            if len(seeds) == 12:
                break
        # 후보마다 주변을 점점 촘촘하게 다시 찾는다.
        found = []
        for pose in seeds:
            # 위치 간격(m)과 방향 간격(도)이다.
            for step, degree in ((0.05, 2.5), (0.02, 1.0), (0.01, 0.5)):
                # 앞뒤로 세 칸씩 움직여 본다.
                shift = np.arange(-3, 4)
                a, b, t = np.meshgrid(shift * step, shift * step, np.radians(shift * degree))
                near = pose + np.column_stack([a.ravel(), b.ravel(), t.ravel()])
                # 그중 가장 잘 맞는 자세로 옮긴다.
                pose = near[np.argmin(self.score(near, points))]
            # 다듬은 자세와 점수를 담는다.
            found.append((float(self.score(pose[None], points)[0]), pose))
        # 잘 맞는 순서로 정렬한다.
        found.sort(key=lambda item: item[0])
        # 가장 좋은 자세와, 그와 떨어진 다음 자세를 돌려준다.
        best = found[0]
        second = next((item for item in found[1:] if self.apart(item[1], best[1])), None)
        return best, second

    # 기능: 두 자세가 다른 자리인지 확인한다.
    # 입력: 자세 두 개. 출력: 0.35m 또는 20도보다 멀면 True.
    @staticmethod
    def apart(a, b):
        # 방향 차이를 -180~180도로 맞춘 뒤 크기만 본다.
        turn = abs(math.remainder(a[2] - b[2], math.tau))
        return math.hypot(a[0] - b[0], a[1] - b[1]) > 0.35 or turn > math.radians(20)


# 기능: 찾은 자세를 써도 되는지 판단한다.
# 입력: 가장 좋은 자세의 겹침(%), 다음 자세의 겹침(%, 없으면 None). 출력: 써도 되면 True.
def is_reliable(best_percent, second_percent):
    # 잘 겹치지 않으면 쓰지 않는다.
    if best_percent < MIN_PERCENT:
        return False
    # 다른 자리도 비슷하게 맞으면 쓰지 않는다.
    return second_percent is None or second_percent <= best_percent - MIN_GAP


# 기능: 쿼터니언을 평면 방향(yaw)으로 바꾼다.
# 입력: 쿼터니언. 출력: yaw(rad).
def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


# 기능: 자세와 겹침 비율을 한 줄로 출력한다.
# 입력: 이름, 자세, 비율(%). 출력: 화면.
def show(name, pose, percent):
    # 방향은 읽기 쉽게 도 단위로 바꾼다.
    degree = math.degrees(math.remainder(pose[2], math.tau))
    print(f'{name}: x={pose[0]:.3f}, y={pose[1]:.3f}, 방향={degree:.0f}도 -> 벽과 겹침 {percent:.0f}%')


# 기능: 라이다를 받아 위치를 찾고, --apply일 때만 AMCL에 보낸다.
# 입력: 명령행 옵션. 출력: 화면. 확실하지 않으면 적용하지 않고 오류 코드로 끝난다.
def main():
    # 명령행 옵션을 정한다.
    parser = argparse.ArgumentParser(description='라이다를 지도에 맞춰 초기 위치를 찾습니다.')
    parser.add_argument('robot', choices=['robot1', 'robot2'], help='로봇 이름')
    parser.add_argument('--apply', action='store_true', help='찾은 위치를 AMCL에 보낸다')
    parser.add_argument('--map', default=DEFAULT_MAP, help='map.yaml 경로')
    args = parser.parse_args()
    # 지도를 먼저 읽어 경로 오류를 빨리 알린다.
    matcher = Matcher(args.map)

    # ROS 없이도 계산 시험을 할 수 있도록 여기서 불러온다.
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    # 로봇마다 TF 토픽이 다르므로 이름을 바꿔 받는다.
    ns = args.robot
    rclpy.init(args=['--ros-args', '-r', f'/tf:=/{ns}/tf', '-r', f'/tf_static:=/{ns}/tf_static'])
    node = rclpy.create_node(f'fix_pose_{ns}')
    # TF를 모으는 버퍼다. listener는 지워지지 않도록 변수에 담아 둔다.
    buffer = Buffer()
    listener = TransformListener(buffer, node)  # noqa: F841
    # 받은 라이다를 차례로 담는다.
    scans = []
    node.create_subscription(LaserScan, f'/{ns}/scan', scans.append, qos_profile_sensor_data)
    # 초기 위치를 보낼 발행자다.
    publisher = node.create_publisher(PoseWithCovarianceStamped, f'/{ns}/initialpose', 10)

    # 기능: 두 좌표계 사이의 최신 TF를 읽는다.
    # 입력: 기준 좌표계, 대상 좌표계. 출력: (x, y, yaw), 없으면 None.
    def lookup(target, source):
        try:
            tf = buffer.lookup_transform(target, source, Time()).transform
            return np.array([tf.translation.x, tf.translation.y, yaw_of(tf.rotation)])
        except TransformException:
            return None

    # 기능: 정한 시간 동안 메시지를 받는다.
    # 입력: 시간(초), 먼저 끝낼 조건. 출력: 없음.
    def spin(seconds, done=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not done():
            rclpy.spin_once(node, timeout_sec=0.1)

    try:
        # 라이다와 라이다 위치(TF)를 15초까지 기다린다.
        print(f'[{ns}] 라이다를 기다리는 중...')
        spin(15, lambda: scans and lookup('base_link', scans[-1].header.frame_id) is not None)
        # 라이다가 없으면 확인할 것을 알려 준다.
        if not scans:
            sys.exit('라이다가 안 들어옵니다. 로봇 전원, 도킹 여부, 통신을 확인하세요.')
        # 로봇 몸체 기준 라이다의 위치다.
        laser = lookup('base_link', scans[-1].header.frame_id)
        if laser is None:
            sys.exit('로봇의 라이다 위치(TF)를 받지 못했습니다.')
        # 지금 위치의 TF와 최신 라이다를 더 받는다.
        spin(2)
        scan = scans[-1]
        # 거리와 각도를 배열로 만든다.
        ranges = np.array(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        # 너무 가깝거나 먼 값과 빈 값을 뺀다.
        ok = (np.isfinite(ranges) & (ranges > max(scan.range_min, 0.25))
              & (ranges < min(scan.range_max, 11.0)))
        # 라이다 기준 점을 구한다.
        lx, ly = ranges[ok] * np.cos(angles[ok]), ranges[ok] * np.sin(angles[ok])
        # 로봇 몸체 기준으로 옮긴다.
        c, s = math.cos(laser[2]), math.sin(laser[2])
        points = np.column_stack([laser[0] + c * lx - s * ly, laser[1] + s * lx + c * ly])
        # 점이 적으면 판단하지 않는다.
        if len(points) < 60:
            sys.exit(f'라이다 점이 너무 적습니다({len(points)}개).')

        # 지금 AMCL이 아는 위치를 먼저 보여 준다.
        now = lookup('map', 'base_link')
        if now is None:
            print('지금 로봇이 아는 위치: 없음 (초기 위치가 아직 안 들어감)')
        else:
            show('지금 로봇이 아는 위치', now, matcher.percent(now, points))
        # 지도 전체에서 위치를 찾는다.
        (_, pose), second = matcher.solve(points)
        percent = matcher.percent(pose, points)
        show('라이다로 찾은 위치', pose, percent)
        # 비슷하게 맞는 다른 자리도 보여 준다.
        second_percent = None if second is None else matcher.percent(second[1], points)
        if second is not None and second_percent > percent - MIN_GAP:
            show('비슷하게 맞는 다른 곳', second[1], second_percent)
        # 확실하지 않으면 적용하지 않고 끝낸다.
        if not is_reliable(percent, second_percent):
            sys.exit('판정: 확실하지 않아 적용하지 않습니다. 주변을 비우거나 로봇을 조금 옮겨 다시 실행하세요.')
        print('판정: 믿을 만합니다. 실제 로봇이 서 있는 자리와 맞는지 눈으로 확인하세요.')
        # --apply가 없으면 확인만 한다.
        if not args.apply:
            print('이 위치를 쓰려면 같은 명령 끝에 --apply 를 붙이세요.')
            return

        # AMCL에 보낼 초기 위치를 만든다. 시각은 비워 최신 TF를 쓰게 한다.
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(pose[0])
        msg.pose.pose.position.y = float(pose[1])
        msg.pose.pose.orientation.z = math.sin(pose[2] / 2)
        msg.pose.pose.orientation.w = math.cos(pose[2] / 2)
        # x, y, yaw의 불확실성이다(임시값).
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01
        msg.pose.covariance[35] = 0.01
        # 받는 노드가 보일 때까지 10초 기다린다.
        spin(10, lambda: publisher.get_subscription_count() > 0)
        if publisher.get_subscription_count() == 0:
            sys.exit('AMCL이 보이지 않습니다. 위치 추정과 Nav2를 켠 터미널을 확인하세요.')
        # 첫 메시지를 놓칠 수 있어 다섯 번 보낸다.
        for _ in range(5):
            publisher.publish(msg)
            spin(0.5)
        # AMCL이 반영할 시간을 준다.
        spin(3)
        # 실제로 바뀌었는지 확인한다.
        now = lookup('map', 'base_link')
        if now is None or matcher.apart(now, pose):
            sys.exit('보냈지만 로봇 위치가 바뀌지 않았습니다. 한 번 더 실행하세요.')
        show('적용 완료', now, matcher.percent(now, points))
    finally:
        # 노드와 ROS를 정리한다.
        node.destroy_node()
        rclpy.try_shutdown()


# 직접 실행할 때만 시작한다.
if __name__ == '__main__':
    main()

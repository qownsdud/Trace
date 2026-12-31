#!/usr/bin/env python3
"""fix_pose.py의 위치 계산을 시험한다. ROS 2와 로봇 없이 지도에서 만든 가상 라이다를 쓴다."""

import math  # 각도를 계산한다.
import unittest  # 시험을 실행한다.

import numpy as np  # 가상 라이다를 만든다.

from fix_pose import DEFAULT_MAP, MIN_PERCENT, Matcher, is_reliable  # 시험할 코드다.

# 실제로 쓰는 좌표다(zones.yaml의 도킹 전 위치와 탐색 지점).
KNOWN_POSES = (
    (-0.714, -0.026, math.pi),  # 로봇 1 도킹 전 위치, 반대 방향
    (-0.605, -1.140, math.pi),  # 로봇 2 도킹 전 위치, 반대 방향
    (-2.210, 2.880, 1.347),  # 구역 A 입구
    (-0.517, 2.398, 1.662),  # 구역 B 입구
    (-2.147, -1.169, 1.564),  # 구역 C 안쪽
)


# 기능: 지도에서 라이다가 볼 점을 만든다. 옆에 지름 0.4m 물체를 하나 둔다.
# 입력: Matcher, 로봇 자세, 난수 생성기. 출력: 로봇 기준 점 목록.
def cast(matcher, pose, rng):
    # 지도에 없는 물체(사람 등)의 위치다.
    blob = (pose[0] + 0.5, pose[1] + 0.6)
    points = []
    # 한 바퀴를 720개 방향으로 나눈다.
    for angle in np.linspace(-math.pi, math.pi, 720, endpoint=False):
        # 가까운 곳부터 2cm씩 나아간다.
        for distance in np.arange(0.2, 11, 0.02):
            # 지금 보는 지도 좌표다.
            x = pose[0] + distance * math.cos(pose[2] + angle)
            y = pose[1] + distance * math.sin(pose[2] + angle)
            # 칸 번호로 바꾼다.
            col = int((x - matcher.ox) / matcher.res)
            row = int((y - matcher.oy) / matcher.res)
            # 지도 밖으로 나가면 그 방향은 버린다.
            if not (0 <= col < matcher.dist.shape[1] and 0 <= row < matcher.dist.shape[0]):
                break
            # 벽이나 물체에 닿으면 1cm 정도의 잡음을 더해 담는다.
            if matcher.wall[row, col] or math.hypot(x - blob[0], y - blob[1]) < 0.2:
                measured = distance + rng.normal(0, 0.01)
                points.append((measured * math.cos(angle), measured * math.sin(angle)))
                break
    # 배열로 바꿔 돌려준다.
    return np.array(points)


class FixPoseTest(unittest.TestCase):
    """위치 찾기와 판정 규칙을 확인한다."""

    # 기능: 지도를 한 번만 읽는다.
    @classmethod
    def setUpClass(cls):
        cls.matcher = Matcher(DEFAULT_MAP)

    # 기능: 찾은 위치가 실제 위치와 맞는지 확인한다.
    # 주의: 구역 C 안쪽은 비슷한 자리가 있어 적용을 거부할 수 있다. 거부는 안전한 결과라 실패로 보지 않는다.
    def test_known_poses(self):
        # 같은 결과가 나오도록 난수를 고정한다.
        rng = np.random.default_rng(0)
        for pose in KNOWN_POSES:
            with self.subTest(pose=pose):
                # 가상 라이다로 위치를 찾는다.
                points = cast(self.matcher, pose, rng)
                (_, found), _ = self.matcher.solve(points)
                # 벽과 충분히 겹쳐야 한다.
                self.assertGreaterEqual(self.matcher.percent(found, points), MIN_PERCENT)
                # 위치는 5cm, 방향은 2도 안이어야 한다.
                self.assertLess(math.hypot(found[0] - pose[0], found[1] - pose[1]), 0.05)
                self.assertLess(abs(math.remainder(found[2] - pose[2], math.tau)), math.radians(2))

    # 기능: 반대로 놓은 초기 위치가 낮은 겹침으로 드러나는지 확인한다.
    def test_reversed_pose_scores_low(self):
        pose = np.array(KNOWN_POSES[0])
        points = cast(self.matcher, pose, np.random.default_rng(0))
        # 방향만 180도 돌린 자세다.
        reversed_pose = pose + (0, 0, math.pi)
        self.assertFalse(is_reliable(self.matcher.percent(reversed_pose, points), None))

    # 기능: 헷갈리는 결과를 적용하지 않는지 확인한다.
    def test_reliability_rule(self):
        # 다른 자리와 차이가 크면 적용한다.
        self.assertTrue(is_reliable(98, 60))
        # 다른 자리도 비슷하면 적용하지 않는다(2026-12-31 로봇 2의 실제 값).
        self.assertFalse(is_reliable(95, 87))
        # 겹침이 낮으면 적용하지 않는다.
        self.assertFalse(is_reliable(74, None))


# 직접 실행할 때만 시작한다.
if __name__ == '__main__':
    unittest.main()

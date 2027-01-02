"""순찰(모드 1)에서만 쓰는 거르기. 분실물이 아닌 것을 관제로 보내기 전에 뺀다.

정우현 님의 순찰 코드(V7.3)에서 네 가지만 옮겼다. 숫자는 모두 perception.yaml에 있다.
    1) 충전 독 위의 상자        : drop_docks()
    2) 사람이 든 물품           : drop_unlikely()의 _is_held()
    3) 바닥에서 떨어진 물품     : drop_unlikely()의 _is_raised()
    4) 상대 로봇               : OtherRobots
공통 규칙: 거리(Depth)나 위치를 몰라서 판단할 수 없으면 빼지 않는다. 진짜 분실물을 놓치지 않기 위해서다.
"""
from math import cos, hypot, sin

import cv2
import numpy as np
from rclpy.time import Time
from tf2_ros import Buffer, TransformException

# 이름표에서 물품이 아닌 것을 나타내는 표시. 거르는 데만 쓰고 관제로 보내지 않는다.
PERSON, DOCK = '__person__', '__dock__'
LEARNED = ('wallet', 'passport')  # 학습한 모델이 찾는 물품. YOLOE보다 이 두 물건을 잘 안다

FLOOR_STEP = 8  # 바닥을 찾을 때 가로세로 8픽셀마다 한 점만 쓴다. 바닥은 넓어서 모두 볼 필요가 없다
FLOOR_TRIES = 48  # 점 3개를 골라 평면을 만들어 보는 횟수
FLOOR_MIN_POINTS = 100  # 바닥으로 볼 점이 이보다 적으면 바닥을 모르는 것으로 한다
MIN_PIXELS = 10  # 물품 영역이 이보다 작으면 거리를 믿지 않는다
BOTTOM = 0.7  # 물품 영역의 위에서 70% 지점부터를 '아래쪽'으로 본다


def read_names(entries):
    """설정의 이름 목록을 {찾는 말: 보낼 이름} 표로 바꾼다. 'smartphone=phone'은 smartphone으로 찾아 phone으로 보낸다."""
    names = {}
    for entry in entries:
        word, _, label = entry.partition('=')  # '='가 없으면 label은 빈 글자다
        names[word.strip()] = label.strip() or word.strip()  # 보낼 이름이 없으면 찾는 말을 그대로 쓴다
    return names


def covered(box, other):
    """box의 넓이 가운데 other와 겹치는 비율(0~1)."""
    width = min(box[2], other[2]) - max(box[0], other[0])  # 겹치는 부분의 가로
    height = min(box[3], other[3]) - max(box[1], other[1])  # 겹치는 부분의 세로
    if width <= 0 or height <= 0:  # 떨어져 있는 상자
        return 0.0
    return width * height / ((box[2] - box[0]) * (box[3] - box[1]))


def camera_to_base(transform, pitch_rad):
    """카메라 좌표를 로봇 좌표로 옮기는 회전(3x3)과 이동(3)을 만든다.

    pitch_rad는 좌표 계산(RobotTransforms.locate)이 쓰는 기울기 보정과 같은 값이다. 여기서 한 번만 적용한다.
    """
    q, t = transform.transform.rotation, transform.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    # 사원수(x, y, z, w)를 회전 행렬로 바꾸는 공식
    rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    c, s = cos(pitch_rad), sin(pitch_rad)
    tilt = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])  # 카메라의 가로축을 중심으로 돌리는 회전
    return rotation @ tilt, np.array([t.x, t.y, t.z])


class Scene:
    """영상 한 장의 Depth로 물품 영역과 바닥 높이를 구한다."""

    def __init__(self, frame, max_depth_m, same_depth_m):
        """frame: FrameBuilder의 결과, max_depth_m: 믿을 거리, same_depth_m: 같은 물체로 볼 거리 차이."""
        self.frame = frame
        self.depth = frame.depth / 1000.0  # mm를 m로 바꾼다
        self.usable = frame.valid & (self.depth <= max_depth_m)  # 거리를 믿을 수 있는 픽셀
        self.same_depth_m = same_depth_m

    def region(self, item):
        """물품이 차지하는 픽셀을 Depth와 같은 자리로 맞춰 True로 표시한다."""
        if item.mask is not None:  # YOLOE는 물품의 모양(마스크)을 알려 준다
            shape = item.mask.astype(np.uint8)
        else:  # 지갑·여권 모델은 상자만 알려 주므로 상자를 채워 시작한다
            shape = np.zeros(self.frame.rgb_shape, np.uint8)
            x1, y1, x2, y2 = item.bbox
            shape[y1:y2, x1:x2] = 1
        # 컬러의 렌즈 왜곡을 펴는 표로 옮긴다. 좌표 계산(detections.py)과 같은 방법이다.
        region = cv2.remap(shape, *self.frame.rgb_maps, cv2.INTER_NEAREST) > 0
        if item.mask is None:
            region = self._same_depth(region)
        return region

    def _same_depth(self, region):
        """상자 안에서 한가운데와 거리가 비슷한 픽셀만 남긴다. 상자에 섞인 뒤쪽 배경을 빼려는 것이다."""
        rows, columns = np.nonzero(region)
        if not len(rows):  # 영상 가장자리라 펴는 동안 사라진 상자
            return region
        # 상자의 위아래와 양옆에서 1/4씩 뺀 가운데 부분
        top, bottom = np.quantile(rows, [0.25, 0.75]).astype(int)
        left, right = np.quantile(columns, [0.25, 0.75]).astype(int)
        middle = np.s_[top:bottom + 1, left:right + 1]
        samples = self.depth[middle][self.usable[middle]]
        if not len(samples):  # 가운데의 거리를 모르면 상자를 그대로 둔다. 아래 계산이 '모름'으로 답한다
            return region
        return region & ~(self.usable & (abs(self.depth - np.median(samples)) > self.same_depth_m))

    def points(self, rows, columns, pose):
        """픽셀들을 로봇 기준 좌표(앞, 왼쪽, 위, 단위 m)로 바꾼다."""
        rotation, translation = pose
        depth = self.depth[rows, columns]
        x, y = self.frame.ray(columns, rows)  # focal_scale을 이미 곱한 초점거리를 쓴다
        return np.column_stack((x * depth, y * depth, depth)) @ rotation.T + translation

    def depth_range(self, region):
        """영역의 가까운 쪽(10%)과 먼 쪽(90%) 거리. 거리를 아는 픽셀이 부족하면 None."""
        samples = self.depth[region & self.usable]
        return np.quantile(samples, [0.1, 0.9]) if len(samples) >= MIN_PIXELS else None

    def floor(self, pose, band_m, tolerance_m, max_slope, min_ratio):
        """영상에 보이는 바닥을 평면 z = a*x + b*y + c로 구한다. 바닥이 잘 안 보이면 None.

        로봇이 조금 기울거나 카메라 각도가 덜 맞아도, 실제로 보이는 바닥을 기준으로 높이를 재려는 것이다.
        """
        rows, columns = np.mgrid[0:self.depth.shape[0]:FLOOR_STEP, 0:self.depth.shape[1]:FLOOR_STEP]
        rows, columns = rows.ravel(), columns.ravel()
        known = self.usable[rows, columns]
        points = self.points(rows[known], columns[known], pose)
        points = points[abs(points[:, 2]) < band_m]  # 예상한 바닥 높이 근처의 점만 쓴다
        if len(points) < FLOOR_MIN_POINTS:
            return None
        flat = np.column_stack((points[:, :2], np.ones(len(points))))  # 한 줄이 (x, y, 1)
        best = np.zeros(len(points), bool)
        picker = np.random.default_rng(0)  # 같은 영상이면 늘 같은 답이 나오게 고정한다
        for _ in range(FLOOR_TRIES):
            chosen = picker.choice(len(points), 3, replace=False)
            try:
                plane = np.linalg.solve(flat[chosen], points[chosen, 2])  # 점 3개를 지나는 평면
            except np.linalg.LinAlgError:  # 세 점이 한 줄에 있으면 평면을 못 만든다
                continue
            if hypot(plane[0], plane[1]) > max_slope:  # 벽처럼 가파른 평면은 바닥이 아니다
                continue
            near = abs(points[:, 2] - flat @ plane) < tolerance_m
            if near.sum() > best.sum():  # 가장 많은 점이 놓인 평면을 고른다
                best = near
        # 바닥 점이 적거나 한 줄로만 모여 있으면 평면을 믿지 않는다.
        if best.sum() < FLOOR_MIN_POINTS or best.mean() < min_ratio or np.ptp(points[best, :2], axis=0).min() < 0.25:
            return None
        plane = np.linalg.lstsq(flat[best], points[best, 2], rcond=None)[0]  # 고른 점 전체로 다시 맞춘다
        return plane if hypot(plane[0], plane[1]) <= max_slope else None


class PatrolFilter:
    """순찰에서 찾은 것 가운데 분실물이 아닌 것을 뺀다."""

    def __init__(self, config, log=lambda text: None):
        """config: perception.yaml의 설정, log: 뺀 이유를 알릴 함수."""
        self.config = config
        self.log = log
        self.names = read_names(config.patrol_names)  # {찾는 말: 보낼 이름}

    def sort(self, found):
        """찾은 것을 물품, 사람, 충전 독으로 나누고, 이름을 관제로 보낼 이름으로 바꾼다."""
        items, persons, docks = [], [], []
        for item in found:
            item.label = self.names.get(item.label, item.label)
            {PERSON: persons, DOCK: docks}.get(item.label, items).append(item)
        # YOLOE는 지갑을 '충전 독'이나 '보조 배터리'라고도 부른다. 그대로 두면 지갑이 빠지거나 두 번 나간다.
        # 그래서 지갑·여권과 거의 같은 자리의 다른 이름은 버리고 학습한 모델의 답을 따른다.
        learned = [item for item in items if item.label in LEARNED]
        limit = self.config.same_box_overlap

        def is_learned_item(other):
            """두 상자가 서로를 대부분 덮으면 같은 물건을 본 것이다."""
            return any(min(covered(other.bbox, item.bbox), covered(item.bbox, other.bbox)) >= limit for item in learned)
        items = [item for item in items if item.label in LEARNED or not is_learned_item(item)]
        docks = [dock for dock in docks if not is_learned_item(dock)]
        return items, persons, docks

    def drop_docks(self, items, docks):
        """대부분이 충전 독 상자 안에 있는 물품을 뺀다. 독의 일부를 물품으로 잘못 본 것이다."""
        limit = self.config.dock_overlap
        return self._keep(items, lambda item: any(covered(item.bbox, dock.bbox) >= limit for dock in docks), '충전 독')

    def drop_unlikely(self, items, persons, frame, transforms):
        """사람이 들고 있거나 바닥에서 떨어져 있는 물품을 뺀다."""
        c = self.config
        scene = Scene(frame, c.patrol_depth_max_m, c.same_depth_m)
        # 사람의 거리는 물품마다 다시 재지 않게 먼저 한 번만 구한다.
        people = [(person.bbox, scene.depth_range(scene.region(person))) for person in persons]
        # 사진을 찍은 순간의 카메라 위치. 아직 모르면 높이를 잴 수 없어 바닥도 구하지 않는다.
        transform = transforms.at_capture(frame.metadata['frame'], frame.depth_stamp)[0]
        pose = camera_to_base(transform, transforms.optical_rotation_rad) if transform else None
        floor = scene.floor(pose, c.floor_band_m, c.floor_tolerance_m, c.floor_max_slope,
                            c.floor_min_ratio) if pose else None
        regions = {id(item): scene.region(item) for item in items}
        items = self._keep(items, lambda item: self._is_held(item, regions[id(item)], people, scene), '사람이 듦')
        if floor is None:
            return items
        return self._keep(items, lambda item: self._is_raised(regions[id(item)], scene, pose, floor), '바닥에서 떨어짐')

    def _is_held(self, item, region, people, scene):
        """사람과 영상에서 겹치고 거리도 비슷하면 사람이 든 물품으로 본다."""
        c = self.config
        height, width = scene.frame.rgb_shape
        dx, dy = width * c.person_margin, height * c.person_margin  # 손에 든 가방은 사람 상자 밖으로 조금 나온다
        for box, person_range in people:
            wide = box[0] - dx, box[1] - dy, box[2] + dx, box[3] + dy
            if covered(item.bbox, wide) < c.person_overlap:  # 영상에서 떨어져 있다
                continue
            item_range = scene.depth_range(region)
            if item_range is None or person_range is None:  # 거리를 모르면 빼지 않는다
                continue
            # 물품과 사람 사이의 빈 거리. 두 거리 범위가 겹치면 0이다.
            gap = max(0.0, item_range[0] - person_range[1], person_range[0] - item_range[1])
            if gap <= c.person_gap_m:
                return True
        return False

    def _is_raised(self, region, scene, pose, floor):
        """물품의 아래쪽이 바닥보다 높이 있으면 True. 책상이나 의자 위의 물건을 빼려는 것이다."""
        rows, columns = np.nonzero(region)
        if len(rows) < MIN_PIXELS:
            return False
        known = scene.usable[rows, columns]
        bottom = rows >= np.quantile(rows, BOTTOM)
        # 전체나 아래쪽에서 거리를 아는 픽셀이 너무 적으면 높이를 믿을 수 없으므로 남긴다.
        if min(known.mean(), known[bottom].mean()) < self.config.height_min_known:
            return False
        pick = known & bottom
        points = scene.points(rows[pick], columns[pick], pose)
        heights = points[:, 2] - np.column_stack((points[:, :2], np.ones(len(points)))) @ floor  # 바닥에서 잰 높이
        # 가장 낮은 한 점은 잘못 잰 값일 수 있어 아래에서 20% 지점의 높이를 쓴다.
        return bool(np.quantile(heights, 0.2) > self.config.floor_height_m)

    def _keep(self, items, is_bad, reason):
        """is_bad에 걸리지 않은 물품만 남기고, 뺀 것은 이유와 함께 알린다."""
        kept = []
        for item in items:
            if is_bad(item):
                self.log(f'순찰에서 뺌: {item.label} {item.confidence:.2f} ({reason})')
            else:
                kept.append(item)
        return kept

    def drop_robots(self, items, robots, stamp_ns):
        """상대 로봇이 서 있는 자리의 물품을 뺀다. 지도 좌표를 구한 뒤에 부른다."""
        return self._keep(items, lambda item: robots.is_at(item.map_xyz, stamp_ns), '상대 로봇')


class OtherRobots:
    """상대 로봇이 사진을 찍은 때 어디에 있었는지 알아내고, 어떤 자리가 그 로봇의 자리인지 답한다.

    위치는 TF에서, 그 위치를 믿어도 되는지는 amcl_pose의 오차에서 얻는다.
    amcl_pose의 위치를 쓰지 않는 이유: 로봇이 조금 움직인 뒤에야 새로 와서 달리는 로봇의 위치로는 늦다.
    """

    def __init__(self, radius, max_age, max_covariance):
        """radius: 로봇 몸으로 볼 거리(m), max_age: 영상과의 시각 차이(초), max_covariance: 믿을 위치 오차(분산)."""
        self.radius = radius
        self.max_age = max_age
        self.max_covariance = max_covariance
        self.buffers = {}  # {로봇 이름: 그 로봇의 TF}. 두 로봇의 좌표 이름이 같아서 따로 모은다
        self.covariances = {}  # {로봇 이름: 마지막 위치 오차}

    def on_tf(self, robot, message):
        """움직이는 좌표 관계(지도 → 로봇)를 모은다."""
        for transform in message.transforms:
            self.buffers.setdefault(robot, Buffer()).set_transform(transform, robot)

    def on_static_tf(self, robot, message):
        """변하지 않는 좌표 관계(로봇 몸체 안)를 모은다."""
        for transform in message.transforms:
            self.buffers.setdefault(robot, Buffer()).set_transform_static(transform, robot)

    def on_amcl(self, robot, message):
        """위치 오차를 적는다. 36칸 가운데 0번이 x, 7번이 y의 분산이고 둘 중 큰 쪽을 쓴다."""
        # 파이썬의 max는 숫자가 아닌 값(nan)을 놓칠 수 있어 np.max를 쓴다.
        self.covariances[robot] = float(np.max([message.pose.covariance[0], message.pose.covariance[7]]))

    def is_at(self, point, stamp_ns):
        """사진을 찍은 때 그 자리에 상대 로봇이 있었으면 True. 상대 위치를 모르면 False."""
        if point is None:  # 물품의 지도 좌표를 못 구했다
            return False
        for robot, buffer in list(self.buffers.items()):  # 도는 중에 새 로봇이 더해져도 되게 복사한다
            # 오차를 모르거나 크면 믿지 않는다. 비교식은 숫자가 아닌 값(nan)도 걸러 낸다.
            if not 0 <= self.covariances.get(robot, -1.0) <= self.max_covariance:
                continue
            place = self._place(buffer, stamp_ns)
            if place is not None and hypot(point[0] - place.x, point[1] - place.y) <= self.radius:
                return True
        return False

    def _place(self, buffer, stamp_ns):
        """사진을 찍은 때의 로봇 위치. 그때의 값이 없으면 가장 최근 값을 쓰고, 그것도 오래됐으면 None."""
        for when in (Time(nanoseconds=stamp_ns), Time()):  # 시각이 없는 Time()은 '가장 최근'이라는 뜻
            try:
                found = buffer.lookup_transform('map', 'base_link', when)
            except TransformException:
                continue
            gap_sec = abs(Time.from_msg(found.header.stamp).nanoseconds - stamp_ns) / 1e9
            if gap_sec <= self.max_age:
                return found.transform.translation
        return None

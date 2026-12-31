# 배치 위치 추정의 연속 측정값을 완만하게 만드는 선택 모듈이다.
# 외부 객체 ID를 받아 이력을 분리하며, 객체 추적이나 물품 식별을 직접 수행하지 않는다.
"""Model-independent stabilization for externally identified observations."""

from collections import deque
from dataclasses import dataclass
from math import isfinite
from statistics import median
from threading import Lock
from time import monotonic
from typing import Literal

MapPoint = tuple[float, float, float]


# 유한한 표본의 중앙값을 구한다. 짝수 표본에서 두 수의 합이 넘치면 스케일을 낮춰 다시 구한다.
def finite_median(values):
    samples = tuple(values)
    result = median(samples)
    if not isfinite(result):
        result = 2 * median(value / 2 for value in samples)
    return float(result)


@dataclass(frozen=True)
# 원본과 안정화 거리·Map 좌표(m)를 함께 담고, 확보된 표본 수와 상태를 알려 준다.
class StabilizationResult:
    raw_distance_m: float | None
    raw_map_xyz_m: MapPoint | None
    stable_distance_m: float | None
    stable_map_xyz_m: MapPoint | None
    valid_samples: int
    required_samples: int
    status: Literal["stable", "warming_up", "invalid_measurement", "stale_measurement"]

    @property
    def has_min_samples(self):
        return self.valid_samples >= self.required_samples


@dataclass(frozen=True)
class _Sample:
    capture_stamp_ns: int
    received_at: float
    distance_m: float
    map_xyz_m: MapPoint


class MeasurementStabilizer:
    """Keep one window per (robot_id, object_id) in a common, unchanged map frame.

    Submit each observation with its original positive Depth timestamp. Older or
    repeated timestamps are rejected while a newer sample remains in history.
    History age is measured by the local monotonic clock at submission, so it
    does not depend on ROS or wall-clock adjustments. Reset affected histories
    when object IDs are reused, a map frame changes, or a capture clock restarts.
    """

    # 물품별 최근 유효 5프레임을 보관하고 최소 3개가 있어야 결과를 낸다.
    # 창이 크면 순간 튐의 영향을 줄이는 대신 물품 이동 반영이 늦어질 수 있다.
    # 5초가 지난 표본은 다음 입력 때 만료된다. 시간을 줄이면 느린 입력에서 표본 확보가 어려울 수 있다.
    def __init__(self, *, window_size=5, min_samples=3, max_age_s=5.0, clock=monotonic):
        if (type(window_size) is not int or type(min_samples) is not int
                or not 1 <= min_samples <= window_size):
            raise ValueError("min_samples and window_size must satisfy 1 <= min_samples <= window_size")
        if not isfinite(max_age_s) or max_age_s <= 0:
            raise ValueError("max_age_s must be finite and positive")
        self.window_size = window_size
        self.min_samples = min_samples
        self.max_age_s = max_age_s
        self._clock = clock
        self._history: dict[tuple[str, str], deque[_Sample]] = {}
        self._lock = Lock()

    def update(
        self,
        robot_id: str,
        object_id: str,
        *,
        capture_stamp_ns: int,
        distance_m: float | None,
        map_xyz_m: MapPoint | None,
    ) -> StabilizationResult:
        """Record a valid measurement and return the current result.

        Failed measurements must carry None for the unavailable distance or Map
        coordinates. An invalid or stale observation never yields a stabilized
        coordinate. Sample counts describe the unexpired accepted history.
        """
        if not isinstance(robot_id, str) or not robot_id.strip():
            raise ValueError("robot_id must be a nonempty string")
        if not isinstance(object_id, str) or not object_id.strip():
            raise ValueError("object_id must be a nonempty string")
        if map_xyz_m is not None:
            map_xyz_m = tuple(map_xyz_m)
            if not all(map(isfinite, map_xyz_m)):
                map_xyz_m = None  # 직접 호출에서도 비유한 원본 좌표를 결과에 넣지 않는다.
        if distance_m is not None and not isfinite(distance_m):
            distance_m = None

        # 로봇·객체의 조합을 저장 키로 쓰고, 잠금으로 동시에 여러 요청이 같은 이력을 바꾸지 못하게 한다.
        key = (robot_id, object_id)
        with self._lock:
            # 경과 시간은 시스템 날짜 변경과 무관한 단조 시계(초)로 재고,
            # 입력의 순서와 중복은 Depth 촬영 시각(ns)으로 판단한다.
            now = self._clock()
            self._expire(now - self.max_age_s)
            history = self._history.get(key)
            count = len(history) if history is not None else 0
            # 깊이 또는 Map 변환 실패값은 이력에 넣지 않고, 이번 요청에는 과거 안정화 좌표도 돌려주지 않는다.
            if (type(capture_stamp_ns) is not int or capture_stamp_ns <= 0
                    or distance_m is None or distance_m <= 0
                    or map_xyz_m is None or len(map_xyz_m) != 3):
                return StabilizationResult(distance_m, map_xyz_m, None, None, count,
                                           self.min_samples, "invalid_measurement")
            if history and capture_stamp_ns <= history[-1].capture_stamp_ns:
                return StabilizationResult(distance_m, map_xyz_m, None, None, count,
                                           self.min_samples, "stale_measurement")

            if history is None:
                history = deque(maxlen=self.window_size)
                self._history[key] = history
            history.append(_Sample(capture_stamp_ns, now, distance_m, map_xyz_m))
            count = len(history)
            if count < self.min_samples:
                return StabilizationResult(distance_m, map_xyz_m, None, None, count,
                                           self.min_samples, "warming_up")

            # 최신 창의 거리와 Map의 X·Y·Z별 중앙값을 계산해 소수의 튀는 값을 완화한다.
            # 관측마다 로봇의 위치·방향이 달라지므로 base_link 좌표를 섞지 않는다.
            stable_distance = finite_median(sample.distance_m for sample in history)
            x, y, z = zip(*(sample.map_xyz_m for sample in history))
            stable_map = (finite_median(x), finite_median(y), finite_median(z))
            return StabilizationResult(distance_m, map_xyz_m, stable_distance, stable_map,
                                       count, self.min_samples, "stable")

    # 시간 기준을 넘긴 표본을 오래된 순서로 제거하고, 비어 있는 객체의 목록도 정리한다.
    def _expire(self, cutoff):
        for key, history in list(self._history.items()):
            while history and history[0].received_at <= cutoff:
                history.popleft()
            if not history:
                del self._history[key]

    # 지도 변경, 객체 ID 재사용, 촬영 시계 재시작 시 호출자가 전체 또는 지정 이력을 비울 수 있다.
    def reset(self, *, robot_id: str | None = None, object_id: str | None = None):
        """Clear all histories or those matching the supplied IDs."""
        with self._lock:
            for key in list(self._history):
                robot, obj = key
                if (robot_id is None or robot == robot_id) and (object_id is None or obj == object_id):
                    del self._history[key]

"""물품이 지도 안쪽에 있는지 본다. 시연장 벽 너머에 있는 다른 사람의 물건을 후보에서 빼려고 쓴다."""
import cv2
import numpy as np


class MapArea:
    """로봇이 다닐 수 있는 바닥과 그 둘레(margin)를 '지도 안'으로 본다."""

    def __init__(self, margin):
        """margin: 바닥 밖으로 이만큼(m)까지는 안으로 봐 준다. 벽에 붙여 둔 물건의 위치가 조금 틀릴 수 있어서다."""
        self.margin = margin
        self.inside = None  # 칸마다 지도 안이면 True. 지도를 받기 전에는 None

    def set_map(self, message):
        """지도(OccupancyGrid)를 받아 안쪽인 칸을 미리 표시해 둔다. 지도는 안 변하므로 한 번만 계산한다."""
        info = message.info
        cells = np.array(message.data, np.int8).reshape(info.height, info.width)
        floor = (cells == 0).astype(np.uint8)  # 0은 빈 바닥, 100은 벽, -1은 모르는 곳이다
        # 벽 틈에 점처럼 찍힌 바닥이 섞여 있어, 이어진 바닥 가운데 가장 넓은 것만 쓴다.
        count, labels, stats, _ = cv2.connectedComponentsWithStats(floor, connectivity=4)
        if count < 2:  # 0번은 바닥이 아닌 곳이라, 2개가 안 되면 바닥이 없는 지도다
            return
        largest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        # 바닥에서 떨어진 거리(칸)를 재어 margin 안인 칸까지 안쪽으로 표시한다.
        away = cv2.distanceTransform((labels != largest).astype(np.uint8), cv2.DIST_L2, 5)
        self.resolution = info.resolution  # 한 칸의 크기(m)
        self.origin = (info.origin.position.x, info.origin.position.y)  # 왼쪽 아래 칸의 지도 좌표
        self.inside = away * info.resolution <= self.margin

    def contains(self, point):
        """지도 좌표 (x, y)가 안쪽이면 True. 지도를 아직 못 받았으면 물품을 놓치지 않게 True로 답한다."""
        if self.inside is None:
            return True
        # 지도 좌표(m)를 몇 번째 칸인지로 바꾼다.
        column = int((point[0] - self.origin[0]) // self.resolution)
        row = int((point[1] - self.origin[1]) // self.resolution)
        height, width = self.inside.shape
        return 0 <= row < height and 0 <= column < width and bool(self.inside[row, column])

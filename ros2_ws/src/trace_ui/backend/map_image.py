"""화면에 보여 줄 지도 그림을 만든다. 거리 계산과 주행에 쓰는 원본 지도(map.pgm)는 바꾸지 않는다."""

import io
from math import cos, sin

from PIL import Image, ImageChops, ImageDraw, ImageFilter

SCALE = 12        # 지도 한 칸을 그릴 픽셀 수. 0.05 m 칸의 계단이 보이지 않을 만큼 키운다.
FINE = 4          # 벽 두께를 다듬을 때 쓰는 칸당 픽셀 수
MARGIN = 3        # 벽 바깥에 남길 칸 수
SPECK = 12        # 이보다 작은 덩어리(칸)는 라이다 잡음으로 보고 그림에서만 뺀다. 눈으로 맞춘 값이다.
OUTSIDE, FLOOR, WALL = "#eef2f7", "#ffffff", "#3b4a63"
# 구역 A, B, C 순서의 바닥색이다. style.css의 구역 이름 색과 짝을 맞춘다.
ZONE_COLORS = ("#dfe9ff", "#d8f3ea", "#ffe8d9", "#efe3f7")


# 이어진 칸끼리 묶어 SPECK보다 작은 덩어리를 뺀다. cells는 (열, 행) 집합이다.
def without_specks(cells):
    left, kept = set(cells), set()
    while left:
        group, queue = set(), [left.pop()]
        while queue:
            column, row = queue.pop()
            group.add((column, row))
            for near in [(column + dx, row + dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1)]:
                if near in left:
                    left.remove(near)
                    queue.append(near)
        if len(group) >= SPECK:
            kept |= group
    return kept


# 칸 집합을 칸마다 FINE 픽셀인 흑백 그림으로 바꾼다.
def mask_of(cells, size):
    mask = Image.new("L", size)
    for cell in cells:
        mask.putpixel(cell, 255)
    return mask.resize((size[0] * FINE, size[1] * FINE), Image.Resampling.NEAREST)


# 흰 부분을 사방으로 count 픽셀 넓힌다.
def grow(mask, count):
    for _ in range(count):
        mask = mask.filter(ImageFilter.MaxFilter(3))
    return mask


# 화면 크기로 키우며 계단을 둥글린다. 흐린 경계에서 좁은 범위만 남겨 선은 또렷하게 한다.
def smooth(mask):
    large = mask.resize((mask.width * SCALE // FINE, mask.height * SCALE // FINE), Image.Resampling.BICUBIC)
    return large.filter(ImageFilter.GaussianBlur(SCALE)).point(lambda value: max(0, min(255, (value - 128) * 8 + 128)))


# 원본 지도에서 로봇이 확인한 부분만 잘라 그린다. (PNG 바이트, 화면이 쓸 크기·원점)을 돌려준다.
def render(image, metadata, zones):
    image = image.convert("L")
    resolution, (x0, y0, yaw) = metadata["resolution"], metadata["origin"]
    cells = {(column, row): image.getpixel((column, row)) for row in range(image.height) for column in range(image.width)}
    # map.yaml의 trinary 지도는 0이 벽, 254가 빈 곳, 205가 모르는 곳이다.
    walls = without_specks(cell for cell, value in cells.items() if value < 100)
    floor = without_specks(cell for cell, value in cells.items() if value > 230)
    known = walls | floor or set(cells)
    columns, rows = [cell[0] for cell in known], [cell[1] for cell in known]
    left, top = min(columns) - MARGIN, min(rows) - MARGIN
    width, height = max(columns) + 1 + MARGIN - left, max(rows) + 1 + MARGIN - top

    def shifted(group):
        return {(column - left, row - top) for column, row in group}

    # map 좌표(m)를 자른 그림의 픽셀 위치로 바꾼다.
    def pixel(x, y):
        dx, dy = x - x0, y - y0
        return ((cos(yaw) * dx + sin(yaw) * dy) / resolution - left) * SCALE, (
            image.height - (cos(yaw) * dy - sin(yaw) * dx) / resolution - top) * SCALE

    size = (width, height)
    solid, ground = mask_of(shifted(walls), size), mask_of(shifted(floor), size)
    # 벽 바깥쪽은 라이다 값이 들쭉날쭉하므로 바닥에서 2.5칸까지만 그려 두께를 고르게 한다.
    # 원본에서 벽을 본 곳 가까이에만 그리므로 없는 벽이 생기지 않는다. 한 칸짜리 얇은 벽은 반 칸씩 넓혀 보이게 한다.
    band = grow(ground, FINE * 5 // 2)
    filled = ImageChops.subtract(grow(solid, FINE * 2), ground)
    wall = smooth(ImageChops.darker(band, ImageChops.lighter(filled, grow(solid, FINE // 2))))
    # 바닥은 벽 밑까지 넓혀 벽과 바닥 사이에 틈이 보이지 않게 한다.
    ground = smooth(grow(ground, FINE // 2))
    colored = Image.new("RGB", wall.size, FLOOR)
    draw = ImageDraw.Draw(colored)
    for index, zone in enumerate(zones):
        for x1, y1, x2, y2 in zone["area"]:
            draw.polygon([pixel(x1, y1), pixel(x2, y1), pixel(x2, y2), pixel(x1, y2)], ZONE_COLORS[index % 4])
    picture = Image.new("RGB", wall.size, OUTSIDE)
    picture.paste(colored, mask=ground)
    picture.paste(Image.new("RGB", wall.size, WALL), mask=wall)
    output = io.BytesIO()
    picture.save(output, "PNG", optimize=True)
    # 자른 만큼 왼쪽 아래 원점을 옮겨야 표시와 누른 위치의 좌표가 그대로 맞는다.
    dx, dy = left * resolution, (image.height - top - height) * resolution
    origin = [x0 + cos(yaw) * dx - sin(yaw) * dy, y0 + sin(yaw) * dx + cos(yaw) * dy, yaw]
    return output.getvalue(), {"width": width, "height": height, "origin": origin, "resolution": resolution}

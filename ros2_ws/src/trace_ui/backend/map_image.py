"""화면에 보여 줄 반듯한 지도 그림을 만든다. 거리 계산과 주행에 쓰는 원본 지도(map.pgm)는 바꾸지 않는다."""

import io

from PIL import Image, ImageDraw

SCALE = 12     # 지도 한 칸(0.05 m)을 그릴 픽셀 수
THICK = 2      # 화면에 그릴 벽의 두께(칸). 실제 벽 두께가 아니다.
MARGIN = 3     # 벽 바깥에 남길 칸 수
OUTSIDE, FLOOR, WALL = "#eef2f7", "#ffffff", "#3b4a63"
# 구역 A, B, C 순서의 바닥색이다. style.css의 구역 이름 색과 짝을 맞춘다.
ZONE_COLORS = ("#dfe9ff", "#d8f3ea", "#ffe8d9", "#efe3f7")


# config/map_layout.yaml의 벽과 구역 바닥색을 그린다. 벽은 모두 가로나 세로다.
# 입력: 벽 배치(map 좌표 m), 한 칸의 크기(m), 구역 목록. 출력: (PNG 바이트, 화면이 쓸 크기·원점).
def render(layout, resolution, zones):
    left, bottom, right, top = layout["outer"]
    width = round((right - left) / resolution) + 2 * MARGIN
    height = round((top - bottom) / resolution) + 2 * MARGIN
    x0, y0 = left - MARGIN * resolution, bottom - MARGIN * resolution

    # map 좌표의 사각형을 그림의 픽셀 사각형으로 바꾼다. grow는 사방으로 넓힐 픽셀 수다.
    def box(x1, y1, x2, y2, grow=0):
        xs = sorted((x - x0) / resolution * SCALE for x in (x1, x2))
        ys = sorted((height - (y - y0) / resolution) * SCALE for y in (y1, y2))
        return [round(xs[0] - grow), round(ys[0] - grow), round(xs[1] + grow) - 1, round(ys[1] + grow) - 1]

    picture = Image.new("RGB", (width * SCALE, height * SCALE), OUTSIDE)
    draw = ImageDraw.Draw(picture)
    draw.rectangle(box(left, bottom, right, top), FLOOR)
    for index, zone in enumerate(zones):
        for x1, y1, x2, y2 in zone["area"]:
            # 구역 범위가 바깥 벽을 넘으면 벽까지만 칠한다.
            x1, y1, x2, y2 = max(x1, left), max(y1, bottom), min(x2, right), min(y2, top)
            if x1 < x2 and y1 < y2:
                draw.rectangle(box(x1, y1, x2, y2), ZONE_COLORS[index % 4])
    outer = [(left, bottom, right, bottom), (left, top, right, top), (left, bottom, left, top), (right, bottom, right, top)]
    for wall in [*outer, *layout["walls"]]:
        draw.rectangle(box(*wall, grow=THICK * SCALE / 2), WALL)
    output = io.BytesIO()
    picture.save(output, "PNG", optimize=True)
    return output.getvalue(), {"width": width, "height": height, "origin": [x0, y0, 0], "resolution": resolution}

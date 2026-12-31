"""화면에 보여 줄 지도 그림을 만든다. 거리 계산과 주행에 쓰는 원본 지도(map.pgm)는 바꾸지 않는다."""

import io
from math import atan2, cos, degrees, hypot, radians, sin

from PIL import Image, ImageChops, ImageDraw, ImageFilter

SCALE = 12        # 지도 한 칸을 그릴 픽셀 수. 0.05 m 칸의 계단이 보이지 않을 만큼 키운다.
SMOOTH = 2        # 비스듬한 선이 매끈하도록 이 배수로 크게 그린 뒤 줄인다.
STRAIGHT = 1.6    # 벽이 이 칸 수(0.08 m) 안에서 들쭉날쭉하면 한 직선으로 본다. 눈으로 맞춘 화면용 값이다.
THICK = 2         # 화면에 그릴 벽 선의 두께(칸)
JOIN = 2.5        # 이어진 두 변을 한 직선으로 봐도 이 칸 수보다 벗어나지 않으면 한 벽으로 합친다.
GAP = 4           # 벽 선 사이의 틈이 이 칸 수보다 좁으면 메워 한 벽으로 보이게 한다.
SHORT = 6         # 이보다 짧은 변(칸)은 벽 끝이나 모서리로 보고 가로·세로로 맞춘다.
BEVEL = 4.5       # 두 벽 사이를 비스듬히 자른 변이 이 칸 수보다 짧으면 각진 모서리로 잇는다.
LEVEL = 20        # 가로·세로에서 이 각도(도) 안으로 기운 벽만 반듯하게 맞춘다.
SHIFT = 1.4       # 반듯하게 맞출 때 벽 끝이 움직여도 되는 최대 칸 수(0.07 m)
NEAR_WALL = 3     # 바닥 가장자리가 원본 벽에서 이 칸 수 안에 있을 때만 벽으로 그린다.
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


# 바닥 칸의 가장자리를 한 바퀴씩 이은 꼭짓점 목록으로 바꾼다. 바닥 안의 빈 곳도 따로 한 바퀴가 된다.
def outlines(cells):
    following = {}
    for x, y in cells:
        # 바닥이 늘 진행 방향의 오른쪽에 오도록 네 변의 방향을 맞춘다.
        for near, start, end in (((x, y - 1), (x, y), (x + 1, y)), ((x + 1, y), (x + 1, y), (x + 1, y + 1)),
                                 ((x, y + 1), (x + 1, y + 1), (x, y + 1)), ((x - 1, y), (x, y + 1), (x, y))):
            if near not in cells:
                following.setdefault(start, []).append(end)
    loops = []
    while following:
        start = next(iter(following))
        loop, point = [], start
        while point in following:
            loop.append(point)
            ends = following[point]
            following_point = ends.pop()
            if not ends:
                del following[point]
            point = following_point
        loops.append(loop)
    return loops


# 점에서 두 점을 지나는 직선까지의 거리(칸)를 구한다.
def distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = hypot(dx, dy)
    if not length:
        return hypot(point[0] - start[0], point[1] - start[1])
    return abs(dy * (point[0] - start[0]) - dx * (point[1] - start[1])) / length


# 양 끝을 이은 직선에서 STRAIGHT보다 벗어난 모서리의 순번만 남긴다(Douglas-Peucker 방법).
def corners(points, first, last):
    if last - first < 2:
        return [first]
    middle = max(range(first + 1, last), key=lambda index: distance(points[index], points[first], points[last]))
    if distance(points[middle], points[first], points[last]) <= STRAIGHT:
        return [first]
    return corners(points, first, middle) + corners(points, middle, last)


# 가장자리 한 변에 맞는 직선을 (지나는 점, 방향)으로 구한다. 가로·세로에 가까우면 반듯하게 맞춘다.
def fit(points):
    count = len(points)
    mx, my = sum(x for x, _ in points) / count, sum(y for _, y in points) / count
    dx, dy = points[-1][0] - points[0][0], points[-1][1] - points[0][1]
    sxx, syy = sum((x - mx) ** 2 for x, _ in points), sum((y - my) ** 2 for _, y in points)
    sxy = sum((x - mx) * (y - my) for x, y in points)
    angle = atan2(2 * sxy, sxx - syy) / 2   # 점들이 가장 길게 퍼진 방향(최소제곱 직선)
    ux, uy = cos(angle), sin(angle)
    if ux * dx + uy * dy < 0:
        ux, uy = -ux, -uy
    flat, length = abs(dx) >= abs(dy), hypot(dx, dy)
    tilt = degrees(atan2(min(abs(ux), abs(uy)), max(abs(ux), abs(uy))))
    # 긴 벽은 조금만 기울어도 끝이 많이 움직이므로 SHIFT를 넘으면 기운 그대로 둔다.
    if length < SHORT or (tilt < LEVEL and length / 2 * sin(radians(tilt)) <= SHIFT):
        ux, uy = ((1 if dx > 0 else -1), 0) if flat else (0, (1 if dy > 0 else -1))
    return (mx, my), (ux, uy)


# 닫힌 가장자리를 곧은 변으로 나누고, 이웃한 변의 직선이 만나는 곳을 새 모서리로 삼는다.
def straighten(loop):
    first = min(range(len(loop)), key=lambda index: sum(loop[index]))
    loop = loop[first:] + loop[:first]
    far = max(range(len(loop)), key=lambda index: hypot(loop[index][0] - loop[0][0], loop[index][1] - loop[0][1]))
    closed = loop + loop[:1]
    marks = corners(closed, 0, far) + corners(closed, far, len(loop)) + [len(loop)]
    sides = [closed[start:end + 1] for start, end in zip(marks, marks[1:])]

    # 벽 하나가 둘로 나뉘면 이음매에 없는 턱이 생기므로 거의 한 직선인 이웃 변을 합친다.
    joined = sides[:1]
    for side in sides[1:]:
        both = joined[-1] + side[1:]
        long = all(hypot(part[-1][0] - part[0][0], part[-1][1] - part[0][1]) >= SHORT for part in (joined[-1], side))
        if long and max(distance(point, both[0], both[-1]) for point in both) <= JOIN:
            joined[-1] = both
        else:
            joined.append(side)
    lines = [(fit(side), side) for side in joined]

    def across(one, other):   # 두 방향이 이루는 각의 사인. 0이면 나란하다.
        return one[1][0] * other[1][1] - one[1][1] * other[1][0]

    # 모서리를 비스듬히 자르는 짧은 변은 빼고 양옆 벽을 이어 각진 모서리로 만든다.
    kept = [line for index, line in enumerate(lines)
            if hypot(line[1][-1][0] - line[1][0][0], line[1][-1][1] - line[1][0][1]) >= BEVEL
            or abs(across(lines[index - 1][0], lines[(index + 1) % len(lines)][0])) < 0.7]
    if len(kept) < 3:
        return [side[0] for side in sides]
    result = []
    for index, (line, side) in enumerate(kept):
        before, old = kept[index - 1]
        (ax, ay), (ux, uy) = before
        (bx, by), (vx, vy) = line
        cross = ux * vy - uy * vx
        if abs(cross) > 0.3:
            step = ((bx - ax) * vy - (by - ay) * vx) / cross
            result.append((ax + ux * step, ay + uy * step))
        else:
            # 거의 나란한 두 변은 만나는 점이 멀어지므로 각 변의 끝점을 직선 위로 옮겨 잇는다.
            for (cx, cy), (wx, wy), (px, py) in ((before[0], before[1], old[-1]), (line[0], line[1], side[0])):
                along = (px - cx) * wx + (py - cy) * wy
                result.append((cx + wx * along, cy + wy * along))
    return result


# 폭이 3칸보다 좁은 바닥은 벽 틈으로 샌 라이다 값으로 보고 그림에서만 뺀다.
def without_slivers(cells):
    kept = set()
    for x, y in cells:
        block = {(x + dx, y + dy) for dx in range(3) for dy in range(3)}
        if block <= cells:
            kept |= block
    return kept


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

    size = (width * SCALE * SMOOTH, height * SCALE * SMOOTH)
    colored = Image.new("RGB", size, FLOOR)
    draw = ImageDraw.Draw(colored)
    for index, zone in enumerate(zones):
        for x1, y1, x2, y2 in zone["area"]:
            area = [pixel(x1, y1), pixel(x2, y1), pixel(x2, y2), pixel(x1, y2)]
            draw.polygon([(x * SMOOTH, y * SMOOTH) for x, y in area], ZONE_COLORS[index % 4])

    # 라이다 칸의 계단 대신 바닥 가장자리를 직선으로 펴고, 그 위에 같은 두께의 벽을 그린다.
    solid, ground = shifted(walls), without_slivers(shifted(floor))
    loops = [straighten(loop) for loop in outlines(ground)]
    shape, lines = Image.new("L", size), Image.new("L", size)
    fill, stroke = ImageDraw.Draw(shape), ImageDraw.Draw(lines)
    unit, radius = SCALE * SMOOTH, THICK * SCALE * SMOOTH / 2

    # 원본에서 벽을 본 곳 가까이인지 확인한다. 벽이 없는 가장자리에 없는 벽을 그리지 않기 위해서다.
    def beside_wall(x, y):
        return any((int(x) + dx, int(y) + dy) in solid for dx in range(-NEAR_WALL, NEAR_WALL + 1)
                   for dy in range(-NEAR_WALL, NEAR_WALL + 1))

    # 바깥 가장자리를 먼저 칠하고 그 안의 빈 곳을 나중에 비우도록 넓은 것부터 그린다.
    def signed(loop):
        return sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(loop, loop[1:] + loop[:1])) / 2

    for loop in sorted(loops, key=lambda loop: -abs(signed(loop))):
        if len(loop) > 2:
            fill.polygon([(x * unit, y * unit) for x, y in loop], 255 if signed(loop) > 0 else 0)
        for start, end in zip(loop, loop[1:] + loop[:1]):
            steps = max(1, round(hypot(end[0] - start[0], end[1] - start[1])))
            along = [(start[0] + (end[0] - start[0]) * step / steps, start[1] + (end[1] - start[1]) * step / steps)
                     for step in range(steps + 1)]
            if sum(beside_wall(x, y) for x, y in along) * 2 < len(along):
                continue
            stroke.line([(x * unit, y * unit) for x, y in (start, end)], 255, round(radius * 2))
            # 선이 만나는 모서리가 끊기지 않게 양 끝을 둥글게 채운다.
            for x, y in (start, end):
                stroke.ellipse([x * unit - radius, y * unit - radius, x * unit + radius, y * unit + radius], 255)
    # 얇은 벽의 양쪽 선 사이에 남은 좁은 틈을 메운다(넓힌 뒤 같은 만큼 줄이기). 속도를 위해 작은 그림에서 한다.
    small = lines.resize((width * 4, height * 4), Image.Resampling.BOX).point(lambda value: 255 if value > 127 else 0)
    # 두 픽셀 더 줄여 작은 그림의 계단이 벽 선 밖으로 나오지 않게 한다.
    for step, count in ((ImageFilter.MaxFilter(3), GAP * 2), (ImageFilter.MinFilter(3), GAP * 2 + 2)):
        for _ in range(count):
            small = small.filter(step)
    # 넓힌 그림이 바닥을 덮지 않도록 바닥이 아닌 곳만 메운다.
    closed = small.resize(size, Image.Resampling.BICUBIC).point(lambda value: 255 if value > 127 else 0)
    lines = ImageChops.lighter(lines, ImageChops.subtract(closed, shape))
    picture = Image.new("RGB", size, OUTSIDE)
    picture.paste(colored, mask=shape)
    picture.paste(Image.new("RGB", size, WALL), mask=lines)
    picture = picture.resize((width * SCALE, height * SCALE), Image.Resampling.LANCZOS)
    output = io.BytesIO()
    picture.save(output, "PNG", optimize=True)
    # 자른 만큼 왼쪽 아래 원점을 옮겨야 표시와 누른 위치의 좌표가 그대로 맞는다.
    dx, dy = left * resolution, (image.height - top - height) * resolution
    origin = [x0 + cos(yaw) * dx - sin(yaw) * dy, y0 + sin(yaw) * dx + cos(yaw) * dy, yaw]
    return output.getvalue(), {"width": width, "height": height, "origin": origin, "resolution": resolution}

# inflation 값별로 지점 사이 최단 비용 경로가 벽에서 얼마나 떨어지는지 지도만으로 계산한다(NavFn 근사).
# 실행: /usr/bin/python3 <이 파일>     로봇에는 연결하지 않는다. 실시간 장애물과 경로 다듬기는 반영하지 않는다.
import heapq, math, pathlib
import numpy as np, yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

B = pathlib.Path(__file__).resolve().parents[3] / "ros2_ws/src/trace_bringup"   # 지도와 구역 설정
RES, OX, OY, INS = 0.05, -3.243, -2.387, 0.175          # 지도 해상도, 원점, 로봇 외형의 내접 반지름(m)
img = np.array(Image.open(B / "maps/map.pgm").convert("L"))[::-1].astype(float)  # y가 위로 가게 뒤집음
occ = (255 - img) / 255                                 # 점유 확률
dist = distance_transform_edt(occ <= 0.65) * RES        # 칸마다 가장 가까운 벽까지 거리(m)
unknown = (occ <= 0.65) & (occ >= 0.196)                # 미확인 칸
cfg = yaml.safe_load(open(B / "config/zones.yaml"))
P = {}                                                  # 지점 번호 -> (x, y)
for zone, names in zip(cfg["zones"], ["213", "546", "879"]):
    P.update(zip(names, [(p["x"], p["y"]) for p in zone["search_waypoints"] + [zone["safe_arrival_pose"]]]))
docks = {d["robot_ns"]: (d["pose"]["x"], d["pose"]["y"]) for d in cfg["dock_approach_poses"]}
P.update({"10": docks["robot2"], "11": docks["robot1"]})
ROUTE = ["2", "1", "3", "5", "4", "6", "8", "7", "9", "10", "11"]
cell = lambda p: (int((p[1] - OY) / RES), int((p[0] - OX) / RES))                 # 좌표 -> 칸


def plan(a, b, radius, k):
    """a에서 b까지의 경로에서 (벽까지 최소 거리, 길이)를 돌려준다. radius, k는 inflation 설정."""
    v = np.where(dist <= radius, 252 * np.exp(-k * np.maximum(dist - INS, 0)), 0.0)  # inflation 비용
    w = np.minimum(50 + 0.8 * v, 252)                   # NavFn의 칸 비용
    w[unknown] = 252
    start, goal = cell(a), cell(b)
    best, prev, queue = {start: 0}, {}, [(0, start)]
    while queue:
        c, u = heapq.heappop(queue)
        if u == goal:
            break
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                n = (u[0] + dy, u[1] + dx)
                if n == u or not (0 <= n[0] < w.shape[0] and 0 <= n[1] < w.shape[1]) or dist[n] <= INS:
                    continue                            # 지도 밖이거나 로봇이 닿는 칸
                nc = c + w[n] * math.hypot(dy, dx)
                if nc < best.get(n, 1e18):
                    best[n], prev[n] = nc, u
                    heapq.heappush(queue, (nc, n))
    path = [goal]
    while path[-1] != start:
        path.append(prev[path[-1]])
    return min(dist[c] for c in path), sum(math.dist(x, y) for x, y in zip(path, path[1:])) * RES


for radius, k in [(0.2, 4.0), (0.35, 3.0), (0.45, 3.0)]:
    res = [plan(P[a], P[b], radius, k) for a, b in zip(ROUTE, ROUTE[1:])]
    print(f"radius {radius} scale {k}: 1->3 벽 {res[1][0]:.2f} m, 전체 길이 {sum(r[1] for r in res):.2f} m")
    print("  구간별 최소 벽 거리:", " ".join(f"{a}-{b}:{r[0]:.2f}" for a, b, r in zip(ROUTE, ROUTE[1:], res)))

# zones.yaml의 좌표를 측정값, 벽 거리, 지도에서의 연결 여부로 검사한다. 로봇에는 연결하지 않는다.
# 실행: /usr/bin/python3 experiments/zone_points/20261229-211120/check_zones.py
import csv, math, pathlib
import numpy as np, yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt, label

HERE = pathlib.Path(__file__).resolve().parent                       # 이 실험 폴더
B = HERE.parents[2] / "ros2_ws/src/trace_bringup"                    # 지도와 구역 설정이 있는 패키지
RES, OX, OY = 0.05, -3.243, -2.387                                   # map.yaml의 해상도와 원점(m)
img = np.array(Image.open(B / "maps/map.pgm").convert("L"))[::-1]    # y가 위로 가도록 뒤집음
dist = distance_transform_edt((255 - img.astype(float)) / 255 <= 0.65) * RES  # 벽까지 거리(m)
area, _ = label((img > 250) & (dist > 0.20))                         # 벽에서 0.2 m 넘게 떨어진 이어진 공간
cell = lambda x, y: (int((y - OY) / RES), int((x - OX) / RES))       # 지도 좌표를 칸 번호로 바꿈

raw = {r["번호"]: r for r in csv.DictReader(open(HERE / "points_check.csv"))}  # 정리한 측정값
order = {"zone_a": "213", "zone_b": "546", "zone_c": "879"}          # 입구, 방 안, 방 밖 순서의 바닥 번호
cfg = yaml.safe_load(open(B / "config/zones.yaml"))
regions = set()
for z in cfg["zones"]:
    for n, p in zip(order[z["zone_id"]], z["search_waypoints"] + [z["safe_arrival_pose"]]):
        r = raw[n]
        want = (float(r["제안_x_m"] or r["x_m"]), float(r["제안_y_m"] or r["y_m"]))  # 조정값이 있으면 조정값
        yaw_err = abs(p["yaw"] - math.radians(float(r["방향_deg"])))
        same = math.dist(want, (p["x"], p["y"])) < 0.001 and yaw_err < 0.001
        d, reg = dist[cell(p["x"], p["y"])], area[cell(p["x"], p["y"])]
        regions.add(int(reg))
        print(z["zone_id"], n + "번", "측정값 일치" if same else "측정값과 다름",
              f"벽 {d:.2f} m", "기준 통과" if d >= 0.4 - 1e-6 else "기준 미달")
        assert same and d >= 0.4 - 1e-6 and reg > 0
print("모든 지점이 한 공간으로 이어짐" if len(regions) == 1 else f"공간이 나뉨: {regions}")
w = cfg["user_wait_zones"][0]["pose"]
print(f"대기 지점(임시) 벽 {dist[cell(w['x'], w['y'])]:.2f} m")

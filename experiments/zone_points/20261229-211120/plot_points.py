# points.csv의 지점을 저장한 지도 위에 그리고, 벽 거리와 조정 후보를 표로 저장한다. 로봇에는 연결하지 않는다.
# 실행: 저장소 최상위 폴더에서 /usr/bin/python3 experiments/zone_points/20261229-211120/plot_points.py
import csv, math, pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image
from scipy.ndimage import distance_transform_edt

HERE = pathlib.Path(__file__).resolve().parent                      # 이 실험 폴더
MAP = HERE.parents[2] / "ros2_ws/src/trace_bringup/maps/map.pgm"     # 저장한 지도
RES, OX, OY = 0.05, -3.243, -2.387                                  # map.yaml의 해상도와 원점(m)
LIMIT, TARGET = 0.40, 0.45                                          # 임시 기준과 조정할 때의 목표(m)
plt.rcParams["font.family"] = "NanumSquareRound"                    # 한글 글꼴
plt.rcParams["axes.unicode_minus"] = False                           # 음수 기호가 깨지지 않게 함

img = np.array(Image.open(MAP).convert("L"))[::-1]                  # y가 위로 가도록 뒤집음
wall = (255 - img.astype(float)) / 255 > 0.65                       # map.yaml의 occupied_thresh
dist = distance_transform_edt(~wall) * RES                          # 각 칸에서 가장 가까운 벽(m)


def near_wall(x, y):
    """지도 좌표(m)를 받아 가장 가까운 벽까지의 거리(m)를 돌려준다."""
    return float(dist[int((y - OY) / RES), int((x - OX) / RES)])


def suggest(x, y):
    """기준에 못 미치는 지점에서 가장 조금 움직여 목표 거리를 얻는 좌표를 찾는다."""
    c = [(math.hypot(i, j) * RES, round(x + i * RES, 2), round(y + j * RES, 2))
         for i in range(-8, 9) for j in range(-8, 9)]
    # 알려진 빈 공간만 후보로 사용한다.
    ok = [v for v in c if near_wall(*v[1:]) >= TARGET - 1e-6
          and img[int((v[2] - OY) / RES), int((v[1] - OX) / RES)] > 250]
    return min(ok)


rows = [r for r in csv.DictReader(open(HERE / "points.csv")) if r["번호"] != "8"]  # 8번은 재측정(8-2)을 사용
fig, ax = plt.subplots(figsize=(6.2, 12.5))
ax.imshow(img, cmap="gray", origin="lower", extent=[OX, OX + img.shape[1] * RES, OY, OY + img.shape[0] * RES])
out = []
for r in rows:
    n = r["번호"].split("-")[0]
    x, y, a = (float(r[k]) for k in ("LiDAR맞춤_x_m", "LiDAR맞춤_y_m", "LiDAR맞춤_방향_deg"))
    d = near_wall(x, y)
    ok = d >= LIMIT - 1e-6
    col = "#1864ab" if ok else "#c92a2a"                            # 파랑: 통과, 빨강: 기준 미달
    ax.add_patch(plt.Circle((x, y), 0.17, fc=col, alpha=.85))       # 로봇 크기(반지름 약 0.17 m)
    ax.annotate("", (x + .42 * math.cos(math.radians(a)), y + .42 * math.sin(math.radians(a))), (x, y),
                arrowprops=dict(arrowstyle="-|>", color=col, lw=2))
    ax.text(x, y, n, color="white", ha="center", va="center", fontsize=12, fontweight="bold")
    s = suggest(x, y) if not ok else None
    if s:
        ax.add_patch(plt.Circle(s[1:], 0.17, fill=False, ec="#2b8a3e", lw=2, ls="--"))
    out.append([n, x, y, a, f"{d:.2f}"] + ([f"{s[0]:.2f}", s[1], s[2], f"{near_wall(*s[1:]):.2f}"] if s else [""] * 4))
ax.set(xlabel="x (m)", ylabel="y (m)", title="측정한 9곳 (파랑: 벽 0.4m 이상, 빨강: 미달, 초록 점선: 조정 제안)")
ax.title.set_fontsize(10)
fig.tight_layout()
fig.savefig(HERE / "points_map.png", dpi=110)
with open(HERE / "points_check.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["번호", "x_m", "y_m", "방향_deg", "벽거리_m", "조정거리_m", "제안_x_m", "제안_y_m", "제안_벽거리_m"])
    w.writerows(out)
print(open(HERE / "points_check.csv").read())
for i, p in enumerate(out):
    for q in out[i + 1:]:
        if math.dist(p[1:3], q[1:3]) < 1.0:
            print(p[0], q[0], "사이 %.2f m" % math.dist(p[1:3], q[1:3]))

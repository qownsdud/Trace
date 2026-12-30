# 1->3 구간의 rosbag에서 설정별 계획 경로, 실제 궤적, 로봇이 향한 방향을 비교한다. 로봇에는 연결하지 않는다.
# 실행: source /opt/ros/jazzy/setup.bash 후 /usr/bin/python3 <이 파일>  (결과: compare_1to3.txt, compare_1to3.png)
import csv, datetime, math, pathlib
import matplotlib; matplotlib.use("Agg")                     # 화면 없이 그림 저장
import matplotlib.pyplot as plt
import numpy as np, rosbag2_py
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.ndimage import distance_transform_edt

HERE = pathlib.Path(__file__).resolve().parent
GOAL = (-2.64, 2.93)                                         # 3번 지점
RES, OX, OY = 0.05, -3.243, -2.387                           # map.yaml의 해상도와 원점
img = np.array(Image.open(HERE.parents[1] / "ros2_ws/src/trace_bringup/maps/map.pgm").convert("L"))[::-1]
dist = distance_transform_edt((255 - img.astype(float)) / 255 <= 0.65) * RES   # 벽까지 거리(m)


def clear(x, y):
    """(x, y)에서 가장 가까운 벽까지 거리(m)."""
    return dist[int((y - OY) / RES), int((x - OX) / RES)]


def yaw(q):
    """쿼터니언의 평면 회전각(rad)."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def read_run(folder, end):
    """기록 시각 end 이전 200초의 (계획 경로 목록, map 기준 궤적)을 bag에서 읽는다."""
    plans, traj, m2o = [], [], None
    for bag in sorted(b for b in folder.glob("bag_*") if b.is_dir()):   # 로그 파일은 제외
        reader = rosbag2_py.SequentialReader()
        try:
            reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions("", ""))
        except RuntimeError:                                            # 시작 직후 중단해 열 수 없는 bag
            continue
        types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            stamp /= 1e9
            if topic not in ("/robot2/plan", "/robot2/tf") or not end - 200 < stamp < end:
                continue
            msg = deserialize_message(data, get_message(types[topic]))
            if topic == "/robot2/plan":
                pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
                if pts and math.dist(pts[-1], GOAL) < 0.6:              # 3번이 목표인 경로만
                    plans.append((stamp, pts))
                continue
            for t in msg.transforms:
                v = t.transform
                if t.child_frame_id == "odom":                          # AMCL의 map -> odom
                    m2o = (v.translation.x, v.translation.y, yaw(v.rotation))
                elif t.child_frame_id == "base_link" and m2o:           # odom -> base_link를 map으로 변환
                    c, s = math.cos(m2o[2]), math.sin(m2o[2])
                    x, y = v.translation.x, v.translation.y
                    traj.append((stamp, m2o[0] + c * x - s * y, m2o[1] + s * x + c * y, m2o[2] + yaw(v.rotation)))
    return plans, traj


def off_heading_seconds(plans, moved):
    """로봇 방향이 당시 계획 경로의 진행 방향과 90도 넘게 어긋난 시간(초)."""
    total = 0.0
    for (t0, x, y, th), (t1, *_) in zip(moved, moved[1:]):
        path = [p for stamp, p in plans if stamp <= t0][-1]
        ahead = next((p for p in path if math.dist(p, (x, y)) > 0.25), path[-1])
        if math.dist(ahead, GOAL) < 1e-6 and math.dist((x, y), GOAL) < 0.35:
            continue                                                    # 도착 직전의 마지막 방향 맞춤은 제외
        if abs(math.remainder(math.atan2(ahead[1] - y, ahead[0] - x) - th, math.tau)) > math.pi / 2:
            total += t1 - t0
    return total


def main():
    """설정마다 가장 최근의 1->3 기록 하나를 골라 수치와 그림을 저장한다."""
    lines = []
    fig, axes = plt.subplots(1, 3, figsize=(15, 6))
    for ax, case in zip(axes, ["team", "wide", "shim"]):
        folder = sorted(HERE.glob(f"*-{case}"))[-1]
        with open(folder / "results.csv", encoding="utf-8") as f:
            row = [r for r in csv.DictReader(f) if r["출발지점"] == "1" and r["지점"] == "3"][-1]
        end = datetime.datetime.fromisoformat(row["시각"]).timestamp()   # 기록 시각(메모 입력 뒤)
        plans, traj = read_run(folder, end)
        start = plans[0][0]
        moved = [m for m in traj if start <= m[0] <= start + float(row["소요_초"])]
        first = plans[0][1]
        lines.append(f"{case}: {row['결과']} {row['소요_초']}초 | 첫 계획 경로의 벽 최소 {min(clear(*p) for p in first):.2f} m | "
                     f"실제 궤적의 벽 최소 {min(clear(m[1], m[2]) for m in moved):.2f} m | "
                     f"경로와 90도 넘게 어긋난 시간 {off_heading_seconds(plans, moved):.1f}초")
        ax.imshow(img, cmap="gray", origin="lower", extent=[OX, OX + img.shape[1] * RES, OY, OY + img.shape[0] * RES])
        ax.plot(*zip(*first), "m--", label="first plan")
        ax.plot([m[1] for m in moved], [m[2] for m in moved], "g", label="actual")
        ax.plot(moved[-1][1], moved[-1][2], "go")
        ax.set_xlim(-3.1, -1.4)
        ax.set_ylim(2.4, 4.5)
        ax.set_title(f"{case} 1->3 {row['결과']}")
        ax.legend()
    (HERE / "compare_1to3.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    fig.tight_layout()
    fig.savefig(HERE / "compare_1to3.png", dpi=130)


if __name__ == "__main__":
    main()

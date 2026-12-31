# zones.yaml 좌표로 Nav2 목표를 하나씩 보내고 도착 결과를 results.csv에 덧붙인다.
# 실행: /usr/bin/python3 <이 파일>  →  보낼 지점 번호를 입력하면 그곳으로 간다. 지점 이름은 바닥 테이프 번호 1~9, 도킹 전 위치 10(robot2 자리), 11(robot1 자리)
# 기본 로봇은 robot2, 다른 로봇은 --robot robot1. 목록만 보기(로봇에 연결하지 않음): --list
# 판정: Nav2 성공 + 줄자 거리 25cm 이하이면 통과(임시 기준). 옮긴 좌표(2, 3, 9)는 주행 성공만 본다.
# 주의: 실제 로봇이 움직인다. 주행 중 Ctrl+C를 누르면 목표를 취소한다.
import argparse, csv, datetime, math, pathlib, shutil, subprocess, sys, time

import yaml  # 설정 파일 읽기

HERE = pathlib.Path(__file__).resolve().parent                    # 이번 실행의 실험 폴더
BRINGUP = HERE.parents[2] / "ros2_ws/src/trace_bringup/config"    # 팀 설정 폴더
TAPE = {"zone_a": "213", "zone_b": "546", "zone_c": "879"}        # 입구, 방 안, 방 밖의 테이프 번호
MOVED_CM = {"2": 18, "3": 11, "9": 11}                            # 테이프에서 옮겨 등록한 거리(points_check.csv)
TIMEOUT_SEC = 120                                                 # 이 시간을 넘기면 목표 취소(임시 기준)
PASS_CM = 25                                                      # 통과 거리, Nav2 xy_goal_tolerance와 같음(임시)
FROM_M = 0.35                                                     # 이 거리 안의 지점을 출발지점으로 기록(임시)


def nearest_name(points, x, y):
    """(x, y)에서 FROM_M 안의 가장 가까운 지점 이름을 돌려준다. 없으면 '기타'."""
    name = min(points, key=lambda n: math.hypot(points[n]["x"] - x, points[n]["y"] - y))
    return name if math.hypot(points[name]["x"] - x, points[name]["y"] - y) <= FROM_M else "기타"


def judge(result, tape_cm, moved):
    """주행 결과, 줄자 거리(cm, 안 쟀으면 None), 옮긴 좌표 여부로 판정을 돌려준다."""
    if result == "USER_CANCELED":
        return "중단"
    if result != "SUCCEEDED":
        return "실패"
    if moved:
        return "주행만 통과"                                           # 좌표가 테이프와 달라 줄자로 판정하지 않음
    if tape_cm is None:
        return "미측정"
    return "통과" if tape_cm <= PASS_CM else "실패"


def ask_cm():
    """줄자 거리를 숫자로 받는다. 빈 입력은 None, 오타는 다시 묻는다."""
    while True:
        text = input("줄자: 로봇 중심 ~ 테이프 중심 거리(cm, 안 쟀으면 Enter): ").strip()
        if not text:
            return None
        try:
            return float(text)
        except ValueError:
            print("숫자만 입력하세요 (예: 12.5)")


def load_points():
    """zones.yaml에서 {지점 이름: 좌표}를 주행 순서대로 읽는다. 마지막에 도킹 전 위치 두 곳을 넣는다."""
    cfg = yaml.safe_load((BRINGUP / "zones.yaml").read_text(encoding="utf-8"))
    points = {}
    for zone in cfg["zones"]:
        poses = zone["search_waypoints"] + [zone["safe_arrival_pose"]]     # 입구, 방 안, 방 밖
        points.update(zip(TAPE[zone["zone_id"]], poses))                   # 테이프 번호를 이름으로 사용
    docks = {d["robot_ns"]: d["pose"] for d in cfg["dock_approach_poses"]}
    points.update({"10": docks["robot2"], "11": docks["robot1"]})         # 10: robot2 자리, 11: robot1 자리
    return points


def main():
    """지점마다 확인을 받고 주행한 뒤, 도착 위치와 줄자 측정값을 기록한다."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", choices=["robot1", "robot2"], default="robot2")
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()
    # 판정 경계값 자체 점검
    assert [judge("SUCCEEDED", 25, False), judge("SUCCEEDED", 26, False), judge("FAILED", 1, False)] == ["통과", "실패", "실패"]
    sample = {"a": {"x": 0, "y": 0}, "b": {"x": 1, "y": 0}}           # 출발지점 이름 자체 점검
    assert [nearest_name(sample, 0.1, 0), nearest_name(sample, 0.9, 0), nearest_name(sample, 0.5, 0)] == ["a", "b", "기타"]

    points = load_points()
    if args.list:
        for n in points:
            print(n, points[n])
        return

    import rclpy, tf2_ros                                              # --list는 ROS 없이 동작
    from rclpy.signals import SignalHandlerOptions
    from action_msgs.srv import CancelGoal
    from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Navigator

    ns = "/" + args.robot
    # Ctrl+C 뒤에도 취소 요청을 보낼 수 있도록 rclpy의 종료 처리를 끈다
    rclpy.init(args=["--ros-args", "-r", f"/tf:={ns}/tf", "-r", f"/tf_static:={ns}/tf_static"],
               signal_handler_options=SignalHandlerOptions.NO)
    nav = TurtleBot4Navigator(namespace=args.robot)
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, nav)                  # 참조를 유지해야 수신됨
    canceler = nav.create_client(CancelGoal, "navigate_to_pose/_action/cancel_goal")

    def stop_robot():
        """진행 중인 주행 목표를 모두 취소한다. 목표 수락 전에 Ctrl+C를 눌러도 적용되도록 전체 취소를 쓴다."""
        rclpy.spin_until_future_complete(nav, canceler.call_async(CancelGoal.Request()), timeout_sec=5)

    def current_pose():
        """map 기준 현재 (x, y, yaw)를 돌려준다. 15초 안에 못 읽으면 None."""
        start = time.monotonic()
        while time.monotonic() - start < 15:
            rclpy.spin_once(nav, timeout_sec=0.1)
            if time.monotonic() - start > 2 and buffer.can_transform("map", "base_link", rclpy.time.Time()):
                t = buffer.lookup_transform("map", "base_link", rclpy.time.Time()).transform
                q = t.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
                return t.translation.x, t.translation.y, yaw
        return None

    # waitUntilNav2Active는 위치를 못 받으면 초기 위치를 (0,0)으로 보낼 수 있어 쓰지 않는다
    if not nav.nav_to_pose_client.wait_for_server(timeout_sec=15):
        sys.exit(f"{ns} Nav2가 없습니다. localization과 nav2를 먼저 실행하세요.")
    if current_pose() is None:
        sys.exit("현재 위치가 없습니다. RViz에서 2D Pose Estimate를 하세요.")

    for name, filename in (("zones.yaml", "zones_used.yaml"), ("nav2.yaml", "nav2_used.yaml")):
        if not (HERE / filename).exists() and not (HERE / name).exists():  # 시험용 설정이 폴더에 있으면 생략
            shutil.copy(BRINGUP / name, HERE / filename)
    commit = subprocess.run(["git", "-C", str(HERE), "rev-parse", "--short", "HEAD"],
                            capture_output=True, text=True).stdout.strip()

    summary = []                                                       # 이번 실행의 (이동 구간, 판정)
    try:
        while True:
            n = input(f"\n[{args.robot}] 보낼 지점 번호 (l=목록, q=종료): ").strip()
            if n == "q":
                break
            if n not in points:                                        # 목록 요청과 잘못된 입력
                print("지점:", " ".join(points))
                continue
            goal = points[n]
            before = current_pose()                                    # 출발 위치
            sx, sy = before[:2] if before else (math.nan, math.nan)
            origin = nearest_name(points, sx, sy) if before else "기타"
            note = f" (테이프에서 {MOVED_CM[n]}cm 옮긴 좌표)" if n in MOVED_CM else ""
            print(f"{origin} -> {n}{note} 주행 시작 (멈추려면 Ctrl+C)")
            start = time.monotonic()
            timed_out = False
            try:
                if not nav.goToPose(nav.getPoseStamped([goal["x"], goal["y"]], math.degrees(goal["yaw"]))):
                    result = "REJECTED"
                else:
                    while not nav.isTaskComplete():
                        if not timed_out and time.monotonic() - start > TIMEOUT_SEC:
                            timed_out = True
                            stop_robot()
                    result = "TIMEOUT" if timed_out else nav.getResult().name
            except KeyboardInterrupt:
                stop_robot()                                           # 로봇을 멈춤
                result = "USER_CANCELED"
            seconds = time.monotonic() - start
            pose = current_pose()
            x, y, yaw = pose if pose else (math.nan,) * 3
            dist = math.hypot(x - goal["x"], y - goal["y"])            # AMCL 기준 도착 오차
            yaw_err = math.degrees(math.remainder(yaw - goal["yaw"], math.tau))
            print(f"결과 {result}, AMCL 기준 오차 {dist:.2f} m / {yaw_err:.0f}도, {seconds:.1f}초")
            tape = ask_cm()
            verdict = judge(result, tape, n in MOVED_CM)
            print(f"판정: {verdict}")
            summary.append((f"{origin} -> {n}", verdict))
            memo = input("메모(충돌, 정체 등, 없으면 Enter): ").strip()

            out = HERE / "results.csv"
            new = not out.exists()
            with out.open("a", newline="", encoding="utf-8") as f:     # 덮어쓰지 않고 덧붙임
                w = csv.writer(f)
                if new:
                    w.writerow(["시각", "커밋", "로봇", "출발지점", "출발_x_m", "출발_y_m", "지점", "목표_x_m", "목표_y_m", "목표_yaw_rad", "결과",
                                "소요_초", "AMCL_x_m", "AMCL_y_m", "AMCL_yaw_rad", "AMCL오차_m",
                                "방향오차_deg", "줄자거리_cm", "판정", "메모"])
                w.writerow([datetime.datetime.now().isoformat(timespec="seconds"), commit, args.robot,
                            origin, f"{sx:.3f}", f"{sy:.3f}", n,
                            goal["x"], goal["y"], goal["yaw"], result, f"{seconds:.1f}", f"{x:.3f}", f"{y:.3f}",
                            f"{yaw:.3f}", f"{dist:.3f}", f"{yaw_err:.1f}", tape, verdict, memo])
    except (KeyboardInterrupt, EOFError):
        print("\n종료")
    finally:
        for leg, verdict in summary:
            print(f"{leg}: {verdict}")
        nav.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

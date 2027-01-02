#!/usr/bin/env python3
"""초기 위치(RViz 수동 또는 자동 발행)와 안정화를 기다리는 브링업 헬퍼.

선택 기능: 자동 언독·LiDAR 확인(`--auto-undock`), 초기 위치 자동 발행(`--auto-initial-pose`),
발행 직전 scan-지도 정합 보정(`--map-file`).
종료 코드: 0 정상(런치가 Nav2 기동), 1 언독·좌표 확보·amcl_pose 확인 실패, 130 중단, 2 인자 오류.
실행: python3 wait_initial_pose.py --robot-ns robot1 --post-pose-delay-sec 2.5
"""
import argparse  # 명령행 인자 해석
import math  # 쿼터니언 계산·유한값 검사
import os  # 지도 이미지 경로 조합
import signal  # 종료 시그널 처리
import sys  # 프로세스 종료 코드
import threading  # 스레드 안전 플래그 `Event`
import time  # 역행 없는 `monotonic` 시계

from geometry_msgs.msg import PoseWithCovarianceStamped  # initialpose 타입
import numpy as np  # 지도 격자·정합 벡터 연산
import rclpy  # ROS 2 클라이언트
from rclpy.node import Node  # 노드 기반 클래스
from rclpy.qos import (  # 통신 품질(QoS)
    DurabilityPolicy,  # 과거 메시지 전달 여부
    HistoryPolicy,  # 보관 방식
    QoSProfile,  # 설정 묶음
    ReliabilityPolicy,  # 유실 재전송 여부
)
from rclpy.signals import SignalHandlerOptions  # rclpy 시그널 처리기 설치 선택
from rclpy.time import Time  # 0 시각 생성
import yaml  # zones.yaml 파싱

DOCK_STATUS_TIMEOUT_SEC = 5.0  # dock_status 확인 제한(초)
UNDOCK_TIMEOUT_SEC = 45.0  # 언독 액션 완료 제한(초)
MOTOR_SCAN_TIMEOUT_SEC = 10.0  # start_motor 후 scan 추가 대기(초)
AMCL_POSE_RETRY_SEC = 1.0  # initialpose 재발행 간격(초)
AMCL_POSE_ACK_TIMEOUT_SEC = 15.0  # amcl_pose 확인 제한(초)
SCAN_MATCH_MIN_SCORE = 0.55  # 정합 보정을 채택할 최소 점수(0~1)
SCAN_MATCH_MAX_RANGE_M = 8.0  # 정합에 쓰는 빔 거리 상한(m)


def load_pose_from_zones(zones_file: str, robot_ns: str, section: str) -> tuple:
    """zones YAML의 `section`에서 `robot_ns` 항목의 (x[m], y[m], yaw[rad]) 반환.

    주의: 파일 오류는 `OSError`/`yaml.YAMLError`, 항목 누락·형식 오류는 `ValueError`.
    """
    with open(zones_file, encoding='utf-8') as stream:  # 자동 닫기
        data = yaml.safe_load(stream)  # 임의 객체 생성 차단
    ns = robot_ns.strip().strip('/')  # 이름 정리
    try:  # 구조 오류 감시
        for entry in data[section]:  # 로봇별 목록 순회
            if entry['robot_ns'] != ns:  # 다른 로봇
                continue  # 건너뜀
            pose = entry['pose']  # 좌표 묶음
            values = tuple(float(pose[key]) for key in ('x', 'y', 'yaw'))  # 실수 변환
            if not all(math.isfinite(value) for value in values):  # NaN·무한대 차단
                raise ValueError(f'{section}의 {ns} 좌표가 유한값이 아닙니다.')  # 거부
            return values  # (x, y, yaw)
    except (KeyError, TypeError) as error:  # 구조 오류
        raise ValueError(f'{zones_file!r}의 {section} 형식 오류: {error}') from error  # 변환
    raise ValueError(f'{zones_file!r}의 {section}에 {ns} 항목이 없습니다.')  # 로봇 누락


def build_initial_pose_msg(x: float, y: float, yaw: float, stamp_msg) -> PoseWithCovarianceStamped:
    """map 좌표계의 initialpose 메시지 생성. 입력: x·y[m], yaw[rad], 시각 메시지."""
    msg = PoseWithCovarianceStamped()  # 빈 메시지
    msg.header.frame_id = 'map'  # 지도 기준
    msg.header.stamp = stamp_msg  # 발행 시각
    msg.pose.pose.position.x = float(x)  # x(m)
    msg.pose.pose.position.y = float(y)  # y(m)
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)  # yaw → 쿼터니언 z
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)  # yaw → 쿼터니언 w
    msg.pose.covariance[0] = 0.05  # x 분산
    msg.pose.covariance[7] = 0.05  # y 분산
    msg.pose.covariance[35] = 0.02  # yaw 분산
    return msg  # 완성 메시지


def load_occupancy_score_map(map_yaml_path: str) -> tuple[np.ndarray, float, float, float]:
    """지도 YAML·P5 PGM을 읽어 정합용 점수 격자 생성.

    출력: (score_map[height, width] float32, resolution[m], origin_x[m], origin_y[m]).
    점수는 점유 셀 1.0, 1셀 이웃 0.6, 2셀 이웃 0.25. row 0은 지도 최상단(y 최대).
    주의: 파일 오류는 `OSError`/`yaml.YAMLError`, 형식 오류는 `KeyError`/`ValueError` 등.
    origin의 yaw는 0으로 가정.
    """
    with open(map_yaml_path, encoding='utf-8') as stream:  # 자동 닫기
        data = yaml.safe_load(stream)  # 임의 객체 생성 차단
    resolution = float(data['resolution'])  # 셀 크기(m)
    origin_x, origin_y = float(data['origin'][0]), float(data['origin'][1])  # 좌하단 좌표(m)
    if not resolution > 0.0:  # 0·음수·NaN 차단
        raise ValueError(f'지도 resolution이 올바르지 않습니다: {resolution}')  # 거부
    image_path = os.path.join(os.path.dirname(os.path.abspath(map_yaml_path)), data['image'])  # PGM 절대 경로

    with open(image_path, 'rb') as stream:  # 이진 읽기
        raw = stream.read()  # 전체 바이트
    tokens = []  # 헤더 항목: P5, 너비, 높이, 최댓값
    position = 0  # 현재 읽기 위치
    while len(tokens) < 4:  # 헤더 4개 수집
        if position >= len(raw):  # 헤더 도중 끝남
            raise ValueError(f'PGM 헤더가 불완전합니다: {image_path!r}')  # 거부
        if raw[position:position + 1] == b'#':  # 주석 줄
            newline = raw.find(b'\n', position)  # 줄 끝
            position = len(raw) if newline < 0 else newline + 1  # 주석 건너뜀
        elif raw[position:position + 1].isspace():  # 구분 공백
            position += 1  # 건너뜀
        else:  # 항목 시작
            start = position  # 시작 위치
            while position < len(raw) and not raw[position:position + 1].isspace():  # 공백 전까지
                position += 1  # 전진
            tokens.append(raw[start:position])  # 항목 저장
    if tokens[0] != b'P5':  # 이진 PGM만 지원
        raise ValueError(f'P5 PGM이 아닙니다: {image_path!r}')  # 거부
    width, height, max_value = (int(token) for token in tokens[1:])  # 크기·최댓값
    if width <= 0 or height <= 0 or not 0 < max_value <= 255:  # 8비트만 지원
        raise ValueError(f'지원하지 않는 PGM 형식입니다: {image_path!r}')  # 거부
    pixels = np.frombuffer(  # 헤더 뒤 공백 1바이트 다음부터 화소
        raw, dtype=np.uint8, count=width * height, offset=position + 1  # uint8 1채널 배열
    ).reshape(height, width)  # 행 우선 배치

    occupied = pixels < 128  # 점유 화소
    score_map = np.zeros((height, width), dtype=np.float32)  # 점수 격자
    for radius, score in ((2, 0.25), (1, 0.6), (0, 1.0)):  # 낮은 점수부터 덮어씀
        padded = np.pad(occupied, radius)  # 가장자리 순환 방지
        dilated = np.zeros_like(occupied)  # 팽창 결과
        for row_shift in range(2 * radius + 1):  # 세로 이동
            for col_shift in range(2 * radius + 1):  # 가로 이동
                dilated |= padded[row_shift:row_shift + height, col_shift:col_shift + width]  # 이웃 점유 합집합
        score_map[dilated] = score  # 해당 거리의 점수
    return score_map, resolution, origin_x, origin_y  # 격자와 좌표 정보


def refine_pose_with_scan(
        x0: float, y0: float, yaw0: float, ranges, angle_min: float, angle_increment: float,
        range_min: float, range_max: float, score_map: np.ndarray, resolution: float,
        origin_x: float, origin_y: float, laser_x: float = 0.0, laser_y: float = 0.0,
        laser_yaw: float = 0.0) -> tuple[float, float, float, float]:
    """scan 1프레임이 지도와 가장 잘 겹치는 자세를 초기값 주위에서 2단계 격자 탐색.

    입력: 초기 자세(m, rad), LaserScan 값, 점수 격자 정보, `base_link` 기준 LiDAR 장착 자세.
    출력: (x[m], y[m], yaw[rad, -pi~pi], score[0~1]).
    주의: 유효 빔이 10개 미만이면 초기값과 점수 0.0 반환. 점수 채택 판단은 호출자 담당.
    """
    ranges = np.asarray(ranges, dtype=np.float64)  # 거리 배열
    upper = min(range_max, SCAN_MATCH_MAX_RANGE_M)  # 거리 상한(m)
    valid = np.flatnonzero(  # 유효 빔 번호
        np.isfinite(ranges) & (ranges > range_min) & (ranges < upper))  # 유한·거리 범위 내 빔만
    if valid.size < 10:  # 정합 근거 부족
        return x0, y0, yaw0, 0.0  # 보정 없음
    if valid.size > 120:  # 계산량 제한
        valid = valid[np.linspace(0, valid.size - 1, 120).astype(int)]  # 균등 샘플
    angles = angle_min + valid * angle_increment + laser_yaw  # base_link 기준 빔 각도
    bx = laser_x + ranges[valid] * np.cos(angles)  # 빔 끝점 x(m)
    by = laser_y + ranges[valid] * np.sin(angles)  # 빔 끝점 y(m)
    height, width = score_map.shape  # 격자 크기

    def _search(center, offsets_xy, offsets_yaw):
        """`center` 주위 후보를 모두 평가. 출력: (x, y, yaw, score) 최고 후보."""
        xs = center[0] + offsets_xy  # x 후보
        ys = center[1] + offsets_xy  # y 후보
        yaws = center[2] + offsets_yaw  # yaw 후보
        cos_yaw, sin_yaw = np.cos(yaws)[:, None], np.sin(yaws)[:, None]  # (yaw, 1)
        rotated_x = cos_yaw * bx - sin_yaw * by  # 회전한 x(yaw, 빔)
        rotated_y = sin_yaw * bx + cos_yaw * by  # 회전한 y(yaw, 빔)
        mx = xs[:, None, None] + rotated_x[None]  # 월드 x(x, yaw, 빔)
        my = ys[:, None, None] + rotated_y[None]  # 월드 y(y, yaw, 빔)
        cols = np.floor((mx - origin_x) / resolution).astype(int)  # 열 번호
        rows = (height - 1) - np.floor((my - origin_y) / resolution).astype(int)  # y축 뒤집기
        cols, rows = cols[:, None], rows[None]  # (x, y, yaw, 빔)으로 확장
        inside = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)  # 지도 안
        hits = np.where(  # 지도 밖은 0점
            inside, score_map[np.clip(rows, 0, height - 1), np.clip(cols, 0, width - 1)], 0.0)  # 지도 내 점수 조회
        scores = hits.mean(axis=-1)  # 후보별 평균(x, y, yaw)
        ix, iy, iyaw = np.unravel_index(np.argmax(scores), scores.shape)  # 최고 후보 위치
        return float(xs[ix]), float(ys[iy]), float(yaws[iyaw]), float(scores[ix, iy, iyaw])  # 최고 자세·점수

    coarse = _search(  # 넓은 범위 탐색
        (x0, y0, yaw0), np.linspace(-0.15, 0.15, 7), np.deg2rad(np.linspace(-35.0, 35.0, 15)))  # ±15cm, ±35°
    best_x, best_y, best_yaw, best_score = _search(  # 최고점 주위 정밀 탐색
        coarse[:3], np.linspace(-0.04, 0.04, 5), np.deg2rad(np.linspace(-6.0, 6.0, 13)))  # ±4cm, ±6°
    best_yaw = math.atan2(math.sin(best_yaw), math.cos(best_yaw))  # -pi~pi 정규화
    return best_x, best_y, best_yaw, best_score  # 최적 자세와 점수


def _spin_until(node: Node, done,timeout_sec: float, stop_event: threading.Event) -> bool:
    """`done()`이 참이 될 때까지 spin. 출력: 성공 True, 시간 초과·중단 False."""
    deadline = time.monotonic() + timeout_sec  # 만료 시각
    while not stop_event.is_set():  # 중단 감시
        if done():  # 조건 충족
            return True  # 성공
        if time.monotonic() >= deadline:  # 시간 초과
            break  # 대기 종료
        rclpy.spin_once(node, timeout_sec=0.1)  # 콜백 처리
    return False  # 실패


def _sensor_qos() -> QoSProfile:
    """로봇 상태·센서 구독용 BEST_EFFORT QoS."""
    return QoSProfile(  # 최신 1건
        history=HistoryPolicy.KEEP_LAST,  # 최신분만 유지
        depth=1,  # 1개
        reliability=ReliabilityPolicy.BEST_EFFORT,  # 유실 허용
        durability=DurabilityPolicy.VOLATILE,  # 구독 후 발행분
    )


def _read_dock_status(node: Node, ns: str, stop_event: threading.Event):
    """`/<ns>/dock_status`를 읽음. 출력: True(도크), False(언독), None(미수신·중단)."""
    from irobot_create_msgs.msg import DockStatus  # 실물 전용 의존성

    received = []  # 수신 값
    subscription = node.create_subscription(  # 상태 구독
        DockStatus, f'/{ns}/dock_status',  # 타입·토픽
        lambda msg: received.append(msg.is_docked), _sensor_qos())  # 도크 여부 저장
    _spin_until(node, lambda: bool(received), DOCK_STATUS_TIMEOUT_SEC, stop_event)  # 첫 수신
    node.destroy_subscription(subscription)  # 구독 해제
    return received[-1] if received else None  # 최신 값


def _undock(node: Node, ns: str, stop_event: threading.Event) -> bool:
    """`/<ns>/undock` 액션 실행 후 완료 대기. 출력: 성공 여부.

    주의: 중단·시간 초과 시 수락된 목표는 취소 요청.
    """
    from action_msgs.msg import GoalStatus  # 액션 결과 상태
    from irobot_create_msgs.action import Undock  # 실물 전용 의존성
    from rclpy.action import ActionClient  # 액션 클라이언트

    client = ActionClient(node, Undock, f'/{ns}/undock')  # 언독 클라이언트
    deadline = time.monotonic() + UNDOCK_TIMEOUT_SEC  # 전체 제한

    def _wait(done) -> bool:
        """남은 시간 안에서 `done` 대기."""
        return _spin_until(node, done, deadline - time.monotonic(), stop_event)  # 잔여 시간

    try:  # 클라이언트 해제 보장
        if not _wait(client.server_is_ready):  # 서버 준비
            return False  # 서버 없음·중단
        goal_future = client.send_goal_async(Undock.Goal())  # 목표 전송
        if not _wait(goal_future.done):  # 수락 응답
            return False  # 응답 없음·중단
        handle = goal_future.result()  # 목표 핸들
        if not handle.accepted:  # 거절
            return False  # 실패
        result_future = handle.get_result_async()  # 결과 요청
        if not _wait(result_future.done):  # 완료 대기
            cancel_future = handle.cancel_goal_async()  # 로봇 동작 취소
            rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=1.0)  # 전달 여유
            return False  # 실패
        response = result_future.result()  # 결과 응답
        return (response.status == GoalStatus.STATUS_SUCCEEDED  # 액션 성공
                and not response.result.is_docked)  # 실제 도크 이탈
    finally:  # 항상 정리
        client.destroy()  # 클라이언트 해제


def _ensure_scan(node: Node, ns: str, scan_timeout_sec: float,
                 stop_event: threading.Event) -> None:
    """scan 1프레임 확인, 없으면 `start_motor` 1회 호출 후 추가 대기.

    주의: 끝내 없으면 경고만 출력. 중단 여부는 호출자가 `stop_event`로 확인.
    """
    from sensor_msgs.msg import LaserScan  # LiDAR 메시지
    from std_srvs.srv import Empty  # 모터 서비스

    received = []  # 수신 표시
    subscription = node.create_subscription(  # scan 구독
        LaserScan, f'/{ns}/scan', lambda msg: received.append(True), _sensor_qos())  # 수신 표시
    try:  # 구독 해제 보장
        if _spin_until(node, lambda: bool(received), scan_timeout_sec, stop_event):  # 정상 동작
            return  # 추가 조치 불필요
        if stop_event.is_set():  # 중단
            return  # 서비스 호출 금지
        client = node.create_client(Empty, f'/{ns}/start_motor')  # 모터 클라이언트
        called = []  # 1회 호출 제한

        def _scan_received() -> bool:
            """서비스가 준비되면 한 번 호출하고 scan 수신 여부 반환."""
            if not called and client.service_is_ready():  # 첫 준비 시점
                print(f'[경고] /{ns} scan이 없어 start_motor를 호출합니다.', flush=True)  # 실제 호출 안내
                called.append(client.call_async(Empty.Request()))  # 비차단 호출
            return bool(received)  # 수신 여부

        if (not _spin_until(node, _scan_received, MOTOR_SCAN_TIMEOUT_SEC, stop_event)
                and not stop_event.is_set()):  # 끝내 미수신
            if called:  # 호출했지만 scan 없음
                print(f'[경고] /{ns} scan을 받지 못했습니다. LiDAR를 확인하세요.', flush=True)  # 계속 진행
            else:  # 서비스 미준비
                print(f'[경고] /{ns} start_motor 서비스가 없습니다. '  # 원인 안내
                      'rplidar_composition 노드를 확인하세요.', flush=True)  # 조치 안내
        node.destroy_client(client)  # 클라이언트 해제
    finally:  # 항상 정리
        node.destroy_subscription(subscription)  # 구독 해제


def _read_scan_and_laser_tf(node: Node, ns: str, stop_event: threading.Event,
                            timeout_sec: float = 2.0):
    """`/<ns>/scan` 1프레임과 `base_link` 기준 LiDAR 장착 자세를 읽음.

    출력: (LaserScan, laser_x[m], laser_y[m], laser_yaw[rad]), 시간 초과·중단 시 None.
    주의: `TransformListener`의 토픽이 고정이라 `/<ns>/tf`로 리맵한 보조 노드를 사용.
    """
    from rclpy.executors import SingleThreadedExecutor  # 두 노드 동시 처리
    from sensor_msgs.msg import LaserScan  # LiDAR 메시지
    from tf2_ros import Buffer, TransformListener  # TF 수집·조회

    received = []  # 수신 scan
    subscription = None  # 정리 대상
    tf_node = None  # 정리 대상
    executor = None  # 정리 대상
    try:  # 자원 해제 보장
        tf_node = rclpy.create_node(  # TF 전용 보조 노드
            'wait_initial_pose_tf', use_global_arguments=False, cli_args=[  # 전역 인자 미사용
                '--ros-args', '-r', f'/tf:=/{ns}/tf', '-r', f'/tf_static:=/{ns}/tf_static'])  # 로봇별 TF 리맵
        buffer = Buffer()  # TF 저장소
        _listener = TransformListener(buffer, tf_node)  # 참조 보관으로 구독 유지
        subscription = node.create_subscription(  # scan 구독
            LaserScan, f'/{ns}/scan', received.append, _sensor_qos())  # 메시지 저장
        executor = SingleThreadedExecutor()  # 지속 executor로 tf_static 처리 누락 방지
        executor.add_node(node)  # scan 처리
        executor.add_node(tf_node)  # TF 처리
        deadline = time.monotonic() + timeout_sec  # 만료 시각
        while not stop_event.is_set() and time.monotonic() < deadline:  # 수신 대기
            executor.spin_once(timeout_sec=0.05)  # 콜백 1건 처리
            if not received:  # scan 미수신
                continue  # 계속 대기
            frame = received[-1].header.frame_id  # LiDAR 좌표계
            if not buffer.can_transform('base_link', frame, Time()):  # TF 미수신
                continue  # 계속 대기
            transform = buffer.lookup_transform('base_link', frame, Time()).transform  # 장착 자세
            q = transform.rotation  # 쿼터니언
            laser_yaw = math.atan2(  # 평면 회전각
                2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))  # 쿼터니언 → yaw(rad)
            return (received[-1], transform.translation.x,  # scan과 x
                    transform.translation.y, laser_yaw)  # y와 yaw
        return None  # 시간 초과·중단
    finally:  # 항상 정리
        if executor is not None:  # 생성분
            executor.remove_node(node)  # 이후 전역 executor가 다시 사용
            executor.shutdown()  # executor 종료
        if subscription is not None:  # 생성분
            node.destroy_subscription(subscription)  # 구독 해제
        if tf_node is not None:  # 생성분
            tf_node.destroy_node()  # 보조 노드와 TF 구독 해제


def _correct_pose_with_scan(node: Node, ns: str, map_file: str, x: float, y: float,
                            yaw: float, stop_event: threading.Event) -> tuple:
    """scan-지도 정합으로 초기 자세 보정. 출력: (x[m], y[m], yaw[rad]).

    주의: 어떤 실패든 경고만 출력하고 입력 자세를 그대로 반환(브링업을 멈추지 않음).
    """
    try:  # 선택 기능이라 모든 오류 허용
        score_map, resolution, origin_x, origin_y = load_occupancy_score_map(map_file)  # 지도
        sensed = _read_scan_and_laser_tf(node, ns, stop_event)  # 최대 2초
        if sensed is None:  # 센서 정보 없음
            if not stop_event.is_set():  # 중단이면 안내 생략
                print(f'[경고] /{ns} scan 또는 LiDAR TF 미수신, 스캔 정합 생략', flush=True)
            return x, y, yaw  # 원래 값
        scan, laser_x, laser_y, laser_yaw = sensed  # 수신 값 분리
        best_x, best_y, best_yaw, score = refine_pose_with_scan(  # 격자 탐색
            x, y, yaw, scan.ranges, scan.angle_min, scan.angle_increment,  # 초기값·빔
            scan.range_min, scan.range_max, score_map, resolution, origin_x, origin_y,  # 지도
            laser_x, laser_y, laser_yaw)  # 장착 자세
    except Exception as error:  # noqa: B902  파일·TF·통신 오류
        print(f'[경고] /{ns} 스캔 정합 실패: {error}', flush=True)  # 원인 안내
        return x, y, yaw  # 원래 값
    if score < SCAN_MATCH_MIN_SCORE:  # 신뢰 부족
        print(f'[경고] /{ns} 스캔 정합 점수 부족(score={score:.2f}), 원래 좌표 사용', flush=True)
        return x, y, yaw  # 원래 값
    print(  # 보정 내역
        f'/{ns} 스캔 정합 보정(score={score:.2f}, x={x:.2f}->{best_x:.2f}, '  # 점수·x
        f'y={y:.2f}->{best_y:.2f}, '  # y
        f'yaw={math.degrees(yaw):.1f}->{math.degrees(best_yaw):.1f}deg)',  # yaw(도)
        flush=True,  # 즉시 표시
    )
    return best_x, best_y, best_yaw  # 보정 값


def _publish_until_amcl_pose(node: Node, publisher, x: float, y: float, yaw: float,
                             received: list, stop_event: threading.Event) -> bool:
    """`received`(amcl_pose 수신 표시)가 찰 때까지 initialpose 재발행.

    입력: x·y[m], yaw[rad]. 출력: 확인 True, 시간 초과·중단 False.
    """
    deadline = time.monotonic() + AMCL_POSE_ACK_TIMEOUT_SEC  # 전체 제한
    while not stop_event.is_set() and time.monotonic() < deadline:  # 재시도 반복
        stamp = Time(seconds=0).to_msg()  # 0 시각: AMCL이 최신 TF 사용
        publisher.publish(build_initial_pose_msg(x, y, yaw, stamp))  # 재발행
        wait_sec = min(AMCL_POSE_RETRY_SEC, deadline - time.monotonic())  # 제한 초과 방지
        if _spin_until(node, lambda: bool(received), wait_sec, stop_event):  # 확인 대기
            return True  # AMCL 반영 확인
    return False  # 미확인


def _settle(delay_sec: float, stop_event: threading.Event) -> int:
    """AMCL `map→odom` TF 안정화 대기. 출력: 0 완료, 130 중단."""
    end_time = time.monotonic() + delay_sec  # 완료 시각
    while not stop_event.is_set():  # 안정화 중 중단 감시
        remaining = end_time - time.monotonic()  # 잔여(초)
        if remaining <= 0.0:  # 완료
            return 0  # Nav2 기동 허용
        stop_event.wait(min(0.1, remaining))  # 초과 대기 방지
    return 130  # 안정화 중 중단


class InitialPoseWaiter(Node):
    """`/<robot_ns>/initialpose` 첫 수신 대기 노드.

    출력: `pose_event`(수신 여부), `received_xy`(x, y[m] 또는 None, frame_id 미확인).
    주의: spin해야 콜백 호출.
    """

    def __init__(self, robot_ns: str):
        """구독자 생성. 입력: `robot_ns`(앞뒤 `/` 허용). 주의: `rclpy.init` 이후 호출."""
        super().__init__('wait_initial_pose')  # 노드 이름 등록
        self.robot_ns = robot_ns.strip().strip('/')  # 공백·슬래시 제거
        self.topic_name = f'/{self.robot_ns}/initialpose'  # 절대 토픽명
        self.pose_event = threading.Event()  # 수신 완료 플래그
        self.received_xy = None  # 첫 수신 좌표

        qos = QoSProfile(  # RViz 발행과 호환
            history=HistoryPolicy.KEEP_LAST,  # 최신분만 유지
            depth=1,  # 1개
            reliability=ReliabilityPolicy.RELIABLE,  # 전달 보장
            durability=DurabilityPolicy.VOLATILE,  # 구독 전 발행분 제외
        )
        self.subscription = self.create_subscription(  # 참조 보관으로 구독 유지
            PoseWithCovarianceStamped, self.topic_name, self._on_initial_pose, qos)  # 콜백 연결

    def _on_initial_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """첫 `msg`의 x·y 저장 후 이벤트 설정.

        주의: 이후 수신 무시. 위치 추정은 AMCL 담당.
        """
        if self.pose_event.is_set():  # 중복 수신
            return  # 무시
        position = msg.pose.pose.position  # 공분산 pose 안의 위치
        self.received_xy = (position.x, position.y)  # 플래그보다 먼저 저장
        self.pose_event.set()  # 대기 루프에 알림


def parse_args(argv=None) -> argparse.Namespace:
    """명령행 해석. 입력: `argv`(None이면 `sys.argv[1:]`). 출력: Namespace.

    주의: 형식 오류 시 argparse가 종료. 시간의 음수 검사는 런치 담당.
    """
    parser = argparse.ArgumentParser(  # 인자 해석기
        description='RViz 2D Pose Estimate 수신을 기다립니다.')  # --help 문구
    parser.add_argument('--robot-ns', required=True)  # 대상 로봇(필수)
    parser.add_argument('--post-pose-delay-sec', type=float, default=2.5)  # 안정화(초)
    parser.add_argument('--amcl-wait-timeout-sec', type=float, default=30.0)  # 경고 기준(초)
    parser.add_argument('--auto-undock', action='store_true')  # 자동 언독
    parser.add_argument('--auto-initial-pose', action='store_true')  # 초기 위치 자동 발행
    parser.add_argument('--zones-file', default='')  # 좌표 YAML
    parser.add_argument('--map-file', default='')  # 스캔 정합용 지도 YAML(빈 값이면 생략)
    parser.add_argument('--initial-x', type=float, default=None)  # 직접 지정 x(m)
    parser.add_argument('--initial-y', type=float, default=None)  # 직접 지정 y(m)
    parser.add_argument('--initial-yaw', type=float, default=None)  # 직접 지정 yaw(rad)
    parser.add_argument('--scan-wait-timeout-sec', type=float, default=4.0)  # scan 대기(초)
    args = parser.parse_args(argv)  # 이름의 `-`는 속성 `_`
    given = [v for v in (args.initial_x, args.initial_y, args.initial_yaw) if v is not None]  # 지정분
    if given and len(given) != 3:  # 부분 지정
        parser.error('--initial-x/--initial-y/--initial-yaw는 모두 함께 지정해야 합니다.')  # 종료 코드 2
    if not all(math.isfinite(v) for v in given):  # NaN·무한대
        parser.error('초기 좌표는 유한값이어야 합니다.')  # 종료 코드 2
    return args  # 검증된 설정


def main(argv=None) -> int:
    """(언독·scan 확인) → AMCL 대기 → initialpose 발행 또는 수신 → 안정화.

    출력: 0 정상, 1 언독·좌표 확보·amcl_pose 확인 실패, 130 중단.
    주의: AMCL·수동 입력은 중단 전까지 무기한 대기. 메인 스레드에서 호출.
    """
    args = parse_args(argv)  # 설정 읽기
    stop_event = threading.Event()  # 중단 요청 플래그

    def _request_stop(signum, frame):
        """시그널 처리기. 플래그만 설정, 정리는 대기 루프 쪽에서 수행."""
        stop_event.set()  # 안전 종료 요청

    signal.signal(signal.SIGINT, _request_stop)  # Ctrl+C의 KeyboardInterrupt 대체
    signal.signal(signal.SIGTERM, _request_stop)  # 즉시 종료 대신 정리

    node = None  # 정리 대상
    try:
        # NO: rclpy 처리기 미설치, 위 처리기로 130 보장
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # ROS 2 초기화
        node = InitialPoseWaiter(args.robot_ns)  # 구독 시작
        ns = node.robot_ns  # 정리된 이름

        is_docked = None  # 도크 상태(미확인)
        explicit_pose = args.initial_x is not None  # 좌표 직접 지정 여부
        if args.auto_undock or (args.auto_initial_pose and not explicit_pose):  # 상태 필요
            is_docked = _read_dock_status(node, ns, stop_event)  # 최대 5초
            if stop_event.is_set():  # 중단
                return 130  # Nav2 차단
        if args.auto_undock:  # 언독 → LiDAR 확인
            if is_docked is not False:  # 도크 상태 또는 미수신
                print(f'/{ns} 언독을 시작합니다.', flush=True)  # 동작 예고
                undocked = _undock(node, ns, stop_event)  # 완료 대기
                if stop_event.is_set():  # 중단
                    return 130  # Nav2 차단
                if not undocked:  # 실패 시 Nav2 차단
                    print(f'[오류] /{ns} 언독에 실패했습니다.', flush=True)  # 원인 안내
                    return 1  # 실패 코드
            is_docked = False  # 언독 확정
            _ensure_scan(node, ns, args.scan_wait_timeout_sec, stop_event)  # LiDAR 기동 확인
            if stop_event.is_set():  # 중단
                return 130  # Nav2 차단

        publisher = None  # 자동 발행 모드에서만 생성
        amcl_received = []  # amcl_pose 수신 표시
        if args.auto_initial_pose:  # AMCL 대기 전에 만들어 탐색 시간 확보
            node.create_subscription(  # 발행보다 먼저 구독(노드 해제 시 정리)
                PoseWithCovarianceStamped, f'/{ns}/amcl_pose',  # 타입·토픽
                lambda msg: amcl_received.append(True), QoSProfile(  # 수신 표시·QoS
                    history=HistoryPolicy.KEEP_LAST,  # 최신분만 유지
                    depth=1,  # 1개
                    reliability=ReliabilityPolicy.RELIABLE,  # 전달 보장
                    durability=DurabilityPolicy.VOLATILE,  # 과거 latched 값 무시
                ))
            publisher = node.create_publisher(  # initialpose 발행자
                PoseWithCovarianceStamped, node.topic_name, QoSProfile(  # 타입·토픽·QoS
                    history=HistoryPolicy.KEEP_LAST,  # 최신분만 유지
                    depth=1,  # 1개
                    reliability=ReliabilityPolicy.RELIABLE,  # 전달 보장
                    durability=DurabilityPolicy.VOLATILE,  # 과거분 미전달
                ))

        print(f'[1/3] /{ns} Localization(AMCL) 준비 대기 중...', flush=True)  # 버퍼 없이 출력
        deadline = time.monotonic() + args.amcl_wait_timeout_sec  # 경고 시각
        warned = False  # 경고 1회 제한
        # 구독자 수(자신 포함) 2 미만이면 AMCL 미준비. 구독자 종류는 구분 불가
        while node.count_subscribers(node.topic_name) < 2:  # 자신 + AMCL 대기
            if stop_event.is_set():  # 중단 확인
                return 130  # 128+SIGINT 관례, SIGTERM도 동일
            if not warned and time.monotonic() >= deadline:  # 시간 초과
                print(f'[경고] /{ns} AMCL이 아직 없습니다. 계속 기다립니다.', flush=True)  # 안내만
                warned = True  # 재경고 방지
            stop_event.wait(0.1)  # 0.1초 대기, 중단 시 즉시 해제

        if publisher is not None:  # 자동 발행 모드
            if explicit_pose:  # 직접 지정 우선
                x, y, yaw = args.initial_x, args.initial_y, args.initial_yaw  # 지정값
            elif is_docked is None:  # 좌표 선택 불가
                print(f'[오류] /{ns} dock_status 미수신으로 좌표 선택 불가', flush=True)  # 안내
                return 1  # 추측 발행 금지
            else:  # 상태 확인됨
                section = 'dock_poses' if is_docked else 'post_undock_poses'  # 상태별 좌표
                try:  # YAML 읽기
                    x, y, yaw = load_pose_from_zones(args.zones_file, ns, section)  # SSOT 좌표
                except (OSError, ValueError, yaml.YAMLError) as error:  # 읽기·형식 오류
                    print(f'[오류] /{ns} 초기 좌표를 읽지 못했습니다: {error}', flush=True)  # 안내
                    return 1  # 실패 코드
            # 발행자가 AMCL과 자체 구독을 모두 발견한 뒤 발행 시작
            while not _spin_until(  # 구독 발견까지 반복
                    node, lambda: publisher.get_subscription_count() >= 2, 0.1, stop_event):  # 자신 + AMCL 확인
                if stop_event.is_set():  # 중단
                    return 130  # Nav2 차단
            if args.map_file and not explicit_pose:  # 직접 지정 좌표는 보정하지 않음
                x, y, yaw = _correct_pose_with_scan(  # 발행 직전 제자리 보정
                    node, ns, args.map_file, x, y, yaw, stop_event)
                if stop_event.is_set():  # 보정 중 중단
                    return 130  # Nav2 차단
            acked = _publish_until_amcl_pose(  # 확인될 때까지 재발행
                node, publisher, x, y, yaw, amcl_received, stop_event)
            if stop_event.is_set():  # 중단
                return 130  # Nav2 차단
            if not acked:  # AMCL 미반영
                print(f'[오류] /{ns} initialpose 발행 후 amcl_pose 미수신', flush=True)  # 안내
                return 1  # 실패 코드
            print(f'/{ns} 초기 위치 적용 확인(amcl_pose 수신)', flush=True)  # 확인 안내
            print(  # 발행 결과
                f'/{ns} 초기 위치 발행(x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}). '  # 좌표 표시
                f'{args.post_pose_delay_sec:.1f}초 후 Nav2를 시작합니다...',  # 예고
                flush=True,  # 즉시 표시
            )
            return _settle(args.post_pose_delay_sec, stop_event)  # 안정화

        print(  # 조작 안내
            f"[2/3] /{ns} AMCL 준비 완료! RViz 상단 '2D Pose Estimate'로 "  # 버튼 지정
            '로봇 초기 위치를 지정하세요.',  # 사용자 작업
            flush=True,  # 즉시 표시
        )
        while not node.pose_event.is_set():  # 수신 전까지
            if stop_event.is_set():  # 매 주기 확인
                return 130  # 수신 전 중단
            rclpy.spin_once(node, timeout_sec=0.1)  # 콜백 1건 처리 또는 0.1초 대기

        x, y = node.received_xy  # 저장 좌표
        print(  # 수신 결과
            f'[3/3] /{ns} 초기 위치 수신(x={x:.2f}, y={y:.2f}). '  # 좌표 표시
            f'{args.post_pose_delay_sec:.1f}초 후 Nav2를 시작합니다...',  # 예고
            flush=True,  # 지연 없이 표시
        )
        return _settle(args.post_pose_delay_sec, stop_event)  # 안정화
    finally:
        if node is not None:  # 생성 성공분
            node.destroy_node()  # shutdown 전 해제
        if rclpy.ok():  # 초기화 성공분
            rclpy.shutdown()  # ROS 2 종료


if __name__ == '__main__':  # 직접 실행 시만
    sys.exit(main())  # 결과를 종료 코드로 전달

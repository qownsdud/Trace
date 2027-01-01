#!/usr/bin/env python3
"""FAKE 스택(관제, 가짜 주행 2, 가짜 비전 2, 선택 Monitor)을 켜고 조작하는 공용 도구다.

모든 결과는 FAKE 검증이다. 여기서 켠 프로세스 그룹에만 신호를 보낸다.
"""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from trace_interfaces.msg import DetectionEvent, GuardAlert, MissionUiState, SystemHealth
from trace_interfaces.srv import ConfirmCandidate, ConfirmDeparture, ControlMission, SubmitLostItem

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
SHARE = REPO / 'ros2_ws/install/trace_bringup/share/trace_bringup/config'
ROBOTS = ('robot1', 'robot2')
CLK = os.sysconf('SC_CLK_TCK')
PAGE = os.sysconf('SC_PAGE_SIZE')


# 기능: 격리된 ROS 환경 변수를 만든다. 입력: 도메인 번호. 출력: 환경 dict.
def isolate(domain):
    for key in [k for k in os.environ if k.startswith(('ROS_', 'RMW_'))]:
        if key not in ('ROS_DISTRO', 'ROS_VERSION', 'ROS_PYTHON_VERSION'):
            os.environ.pop(key)
    for key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI'):
        os.environ.pop(key, None)
    os.environ.update(
        ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(domain), RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
    )
    return dict(os.environ)


# 기능: 프로세스 하나의 누적 CPU 초와 RSS(MiB)를 읽는다. 없으면 None.
def usage(pid):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        rss = int(Path(f'/proc/{pid}/statm').read_text().split()[1]) * PAGE / 2**20
    except (FileNotFoundError, ProcessLookupError):
        return None
    return {'cpu_sec': (int(fields[11]) + int(fields[12])) / CLK, 'rss_mib': round(rss, 2),
            'threads': int(fields[17])}


class Stack:
    """프로세스를 직접 켜고, 드라이버 노드로 서비스·파라미터·장애 주입을 수행한다."""

    # 기능: 격리 도메인에서 관제와 가짜 노드를 띄운다.
    def __init__(self, out_dir, name, domain=88, monitor=False, params=None, fakes=None, monitor_params=None):
        self.out = Path(out_dir)
        self.out.mkdir(parents=True, exist_ok=True)
        self.name, self.domain, self.monitor = name, domain, monitor
        self.params = params or {}  # 관제 파라미터 덮어쓰기
        self.fakes = fakes or {}    # {(kind, robot): {param: value}}
        self.monitor_params = monitor_params or {}
        self.procs = {}
        self.missions = []
        self.ui = None
        self.ui_log = []
        self.cursor = 0
        self.events = []

    # ------------------------------------------------------------ 기동과 종료
    def __enter__(self):
        env = isolate(self.domain)
        self.tmp = tempfile.TemporaryDirectory(prefix=f'trace_av_{self.name}_')
        self.event_path = self.out / f'{self.name}.events.jsonl'
        self.event_path.write_text('')
        env['TRACE_EVENTS'] = str(self.event_path)
        self.db = str(Path(self.tmp.name) / 'patrol.sqlite3')
        env['TRACE_PATROL_DB'] = self.db
        base = ['--ros-args', '-p', f'zones_file:={SHARE / "zones.yaml"}']
        coordinator = {'patrol_db_path': self.db, 'use_health_monitor': self.monitor,
                       'patrol_interval_sec': 0.0, **self.params}
        args = ['--ros-args', '--params-file', str(SHARE / 'trace_params.yaml'),
                '-p', f'zones_file:={SHARE / "zones.yaml"}']
        for key, value in coordinator.items():
            args += ['-p', f'{key}:={str(value).lower() if isinstance(value, bool) else value}']
        plan = {}
        for robot in ROBOTS:
            for kind in ('fake_nav', 'fake_perc'):
                extra = base + ['-r', f'__ns:=/{robot}']
                values = dict(self.fakes.get((kind, robot), {}))
                if kind == 'fake_nav' and robot == 'robot1':
                    values.setdefault('enable_path_validator', True)
                for key, value in values.items():
                    extra += ['-p', f'{key}:={str(value).lower() if isinstance(value, bool) else value}']
                plan[f'{kind}_{robot}'] = (kind, extra)
        plan['coordinator'] = ('coordinator', args)
        if self.monitor:
            extra = ['--ros-args', '--params-file', str(SHARE / 'trace_params.yaml')]
            for key, value in self.monitor_params.items():
                extra += ['-p', f'{key}:={value}']
            plan['monitor'] = ('monitor', extra)
        self.log = (self.out / f'{self.name}.nodes.log').open('w')
        for key, (role, extra) in plan.items():
            self.procs[key] = subprocess.Popen(
                [sys.executable, str(HERE / 'traced_node.py'), role, *extra], env=env,
                stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True,
            )
        self._driver()
        return self

    # 기능: 시험 드라이버 노드와 실행기를 준비한다.
    def _driver(self):
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node(f'qa_driver_{os.getpid()}', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(MissionUiState, '/mission/ui_state', self._on_ui, latched)
        self.clients = {
            key: self.node.create_client(cls, f'/ui/{name}') for key, cls, name in (
                ('submit', SubmitLostItem, 'submit_request'), ('decide', ConfirmCandidate, 'confirm_candidate'),
                ('depart', ConfirmDeparture, 'confirm_departure'), ('control', ControlMission, 'control_mission'))
        }
        self.param_clients = {}
        self.det_pubs = {r: self.node.create_publisher(DetectionEvent, f'/{r}/perception/detections', 10)
                         for r in ROBOTS}
        self.alert_pubs = {r: self.node.create_publisher(GuardAlert, f'/{r}/perception/guard_alert', 10)
                           for r in ROBOTS}
        self.health_pub = self.node.create_publisher(SystemHealth, '/system/health_status', latched)

    # 기능: 띄운 프로세스를 종료하고 기록을 닫는다.
    def __exit__(self, *exc):
        try:
            self.executor.shutdown()
            self.node.destroy_node()
            rclpy.try_shutdown(context=self.context)
        finally:
            self.shutdown = self.stop_all()
            self.log.close()
            self.tmp.cleanup()

    # 기능: 켠 그룹에만 SIGINT→SIGKILL 순서로 보내고 끝나지 않은 프로세스를 기록한다.
    def stop_all(self, grace=8.0):
        for proc in self.procs.values():
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        deadline = time.monotonic() + grace
        report = {}
        for key, proc in self.procs.items():
            try:
                proc.wait(max(0.1, deadline - time.monotonic()))
                report[key] = {'forced': False, 'returncode': proc.returncode}
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(5)
                report[key] = {'forced': True, 'returncode': proc.returncode}
        return report

    # ------------------------------------------------------------ 관측
    def _on_ui(self, msg):
        self.ui = msg
        key = (msg.mission_id, msg.fc_stage, msg.status_message, msg.mission_result,
               msg.has_pending_candidate, msg.waiting_departure_confirm)
        if not self.ui_log or self.ui_log[-1]['key'] != key:
            self.ui_log.append({'t': time.monotonic(), 'key': key, 'mission': msg.mission_id,
                                'fc': msg.fc_stage, 'status': msg.status_message,
                                'result': msg.mission_result})

    # 기능: 정해진 시간 동안 콜백을 처리한다.
    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.02)

    # 기능: 조건이 참이 될 때까지 제한 시간 안에서 기다린다.
    def wait(self, predicate, timeout, what):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.02)
            if self.ui is not None and predicate(self.ui):
                return self.ui
        raise TimeoutError(f'{what} 대기 초과: fc={getattr(self.ui, "fc_stage", None)} '
                           f'status={getattr(self.ui, "status_message", None)}')

    # 기능: 노드가 남긴 사건 기록을 읽는다.
    def read_events(self):
        with self.event_path.open() as stream:
            stream.seek(self.cursor)
            while True:
                line = stream.readline()
                if not line.endswith('\n'):
                    break
                self.events.append(json.loads(line))
                self.cursor = stream.tell()
        return self.events

    # 기능: 지정 시각 이후의 사건만 고른다.
    def since(self, t, kind=None):
        return [e for e in self.read_events() if e['t'] >= t and (kind is None or e['kind'] == kind)]

    # 기능: 조건에 맞는 사건을 기다린다.
    def wait_event(self, kind, since, timeout, predicate=lambda e: True):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            found = [e for e in self.since(since, kind) if predicate(e)]
            if found:
                return found[0]
            self.spin(0.05)
        raise TimeoutError(f'{kind} 사건 대기 초과')

    # ------------------------------------------------------------ 조작
    def call(self, key, request, timeout=10.0):
        client = self.clients[key]
        assert client.wait_for_service(timeout_sec=timeout), f'{key} 서비스 없음'
        future = client.call_async(request)
        self.executor.spin_until_future_complete(future, timeout_sec=timeout)
        assert future.done(), f'{key} 응답 없음'
        return future.result()

    # 기능: 신고 요청 메시지를 만든다.
    def submit_request(self, zones, item='bag', color='black'):
        req = SubmitLostItem.Request()
        req.report_id, req.item_type, req.color = f'{self.name}-{len(self.missions)}', item, color
        req.selected_zones = list(zones)
        req.user_wait_pose.header.frame_id = 'map'
        req.user_wait_pose.pose.position.x, req.user_wait_pose.pose.position.y = -0.66, -0.583
        req.user_wait_pose.pose.orientation.w = 1.0
        return req

    # 기능: 신고를 보내고 응답을 돌려준다.
    def submit(self, zones, **kw):
        res = self.call('submit', self.submit_request(zones, **kw))
        if res.accepted:
            self.missions.append(res.mission_id)
        return res

    # 기능: 후보를 수락하거나 거절한다.
    def decide(self, accept, mission=None, candidate=None):
        req = ConfirmCandidate.Request()
        req.mission_id = mission or self.ui.mission_id
        req.candidate_id = candidate or self.ui.pending_candidate.candidate_id
        req.accept = accept
        return self.call('decide', req)

    # 기능: 출발을 확인한다.
    def depart(self, mission=None):
        req = ConfirmDeparture.Request()
        req.mission_id, req.confirmed = mission or self.ui.mission_id, True
        return self.call('depart', req)

    # 기능: 미션 제어 요청을 만든다.
    def control_request(self, command, mission=None):
        req = ControlMission.Request()
        req.mission_id = mission if mission is not None else self.ui.mission_id
        req.command = {'RESUME': 0, 'ABORT': 1, 'FINISH': 2}[command]
        req.reason = self.name
        return req

    # 기능: 미션 제어 요청을 보낸다.
    def control(self, command, mission=None):
        return self.call('control', self.control_request(command, mission))

    # 기능: 가짜 노드의 파라미터를 바꾼다.
    def param(self, node, name, value):
        client = self.param_clients.setdefault(
            node, self.node.create_client(SetParameters, f'{node}/set_parameters'))
        assert client.wait_for_service(timeout_sec=10.0), f'{node} 파라미터 서비스 없음'
        pv = ParameterValue()
        if isinstance(value, bool):
            pv.type, pv.bool_value = ParameterType.PARAMETER_BOOL, value
        elif isinstance(value, int):
            pv.type, pv.integer_value = ParameterType.PARAMETER_INTEGER, value
        elif isinstance(value, float):
            pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, value
        else:
            pv.type, pv.string_value = ParameterType.PARAMETER_STRING, value
        request = SetParameters.Request(parameters=[Parameter(name=name, value=pv)])
        future = client.call_async(request)
        self.executor.spin_until_future_complete(future, timeout_sec=10.0)
        assert future.done() and future.result().results[0].successful, f'{node} {name} 설정 실패'
        return time.monotonic()

    # 기능: 가짜 주행 노드 이름을 돌려준다.
    def nav(self, robot, name, value):
        return self.param(f'/{robot}/fake_navigation_node', name, value)

    # 기능: 가짜 비전 노드 이름을 돌려준다.
    def perc(self, robot, name, value):
        return self.param(f'/{robot}/fake_perception_node', name, value)

    def item(self, robot, zone=None, after=1.0):
        """robot만 zone의 물품을 보게 한다. zone이 None이면 아무것도 보지 않는다."""
        if zone is None:
            self.perc(robot, 'has_item', False)
            return
        self.perc(robot, 'item_zone', zone)
        self.perc(robot, 'detect_after_sec', float(after))
        self.perc(robot, 'has_item', True)

    # 기능: 관제가 READY(IDLE)가 될 때까지 기다린다.
    def ready(self, timeout=40):
        self.wait(lambda m: m.fc_stage == 'FC-01' and '기다립니다' in m.status_message, timeout, 'READY')

    # 기능: 미션이 끝나고 IDLE이 될 때까지 기다린다.
    def idle(self, timeout=60):
        return self.wait(lambda m: m.mission_id == '' and m.fc_stage == 'FC-01', timeout, 'IDLE')


# ---------------------------------------------------------------- 사건 불변식
# 기능: 사건 전체에서 안전 불변식 위반을 찾는다. 출력: 위반 설명 목록.
def violations(events):
    out = []
    events = sorted(events, key=lambda e: e['t'])
    # 1) 가짜 주행이 Goal을 거절했다 = 관제가 중복 Goal을 보냈다.
    for e in events:
        if e['kind'] == 'nav_goal' and not e['accepted']:
            out.append(f"중복/거절 Goal: {e['robot']} task={e['task']}")
    # 2) 정지 확인 전(stop_batch 존재)이나 다른 미션 ID로 Goal을 보냈다.
    for e in events:
        if e['kind'] == 'goal_request' and (e['stop_batch'] or e['mission'] != e['current_mission']):
            done = next((d for d in events if d['kind'] == 'goal_request_done' and d['t'] >= e['t']
                         and d['robot'] == e['robot']), None)
            if done and done['sent']:
                out.append(f"정지 확인 전 Goal 전송: {e['robot']} task={e['task']}")
        if e['kind'] == 'return_goal' and e['stop_batch']:
            out.append(f"정지 확인 전 복귀 Goal: {e['robot']}")
    # 3) STOP을 보낸 뒤 양쪽 응답이 끝나기 전에 로봇이 Goal을 수락했다.
    open_stop = None
    for e in events:
        if e['kind'] == 'nav_send' and e['command'] == 2:
            open_stop = e['t']
        elif e['kind'] == 'stop_complete':
            open_stop = None
        elif e['kind'] == 'goal_request' and open_stop is not None and not e['stop_batch']:
            out.append(f"STOP 응답 대기 중 Goal 요청: {e['robot']}")
    return out

"""시험이 실제 로봇과 통신하지 않게 하고, 시험에 쓸 공통 도구를 준비한다."""
import os  # 통신 환경 변수를 바꾼다.
import random  # 다른 시험과 겹치지 않는 번호를 고른다.
import time  # 결과를 기다린다.

# 다른 PC의 통신 서버 설정을 지운다. ROS를 시작하기 전에 해야 한다.
for name in ('ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
    os.environ.pop(name, None)
# 같은 PC 안에서만 통신한다.
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
# 현재 쓰는 번호가 아닌 시험용 번호를 고른다.
os.environ['ROS_DOMAIN_ID'] = str(random.choice(
    [number for number in range(1, 100) if str(number) != os.environ.get('ROS_DOMAIN_ID', '0')]))

import threading  # noqa: E402  노드를 따로 실행한다.

import pytest  # noqa: E402  시험 도구다.
import rclpy  # noqa: E402  환경 변수를 정한 뒤에 불러온다.
from rclpy.executors import MultiThreadedExecutor  # noqa: E402  여러 요청을 함께 처리한다.
from rclpy.node import Node  # noqa: E402  시험용 관제 역할 노드다.
from rclpy.parameter import Parameter  # noqa: E402  노드에 시험값을 전달한다.


# 기능: 가짜 노드와 시험용 노드를 함께 실행한다.
# 입력: 없음. 출력: 시험에서 쓰는 노드 관리 도구.
class Runner:
    """시험용 노드 실행 도구다."""

    # 기능: 실행기를 별도 스레드에서 시작한다.
    # 입력: 없음. 출력: 없음.
    def __init__(self):
        self.executor = MultiThreadedExecutor(num_threads=6)  # 노드 여러 개를 함께 처리
        self.nodes = []  # 정리할 노드 목록
        self.client = self.add(Node('test_client'))  # 관제처럼 요청을 보낼 노드
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)  # 백그라운드 실행
        self.thread.start()

    # 기능: 노드를 실행 목록에 넣는다.
    # 입력: 노드. 출력: 같은 노드.
    def add(self, node):
        self.nodes.append(node)
        self.executor.add_node(node)
        return node

    # 기능: 로봇 1의 가짜 노드를 만든다.
    # 입력: 노드 클래스, 시험용 파라미터. 출력: 실행 중인 가짜 노드.
    def fake(self, node_class, **params):
        overrides = [Parameter(name, value=value) for name, value in params.items()]
        # 시험마다 번호가 달라 겹칠 서버가 없으므로 확인 시간을 줄인다.
        return self.add(node_class(check_sec=0.0, namespace='/robot1', parameter_overrides=overrides))

    # 기능: 서비스를 호출하고 응답을 기다린다.
    # 입력: 서비스 종류, 이름, 요청. 출력: 응답.
    def call(self, kind, name, request):
        client = self.client.create_client(kind, name)
        assert client.wait_for_service(5.0)
        return self.wait(client.call_async(request))

    # 기능: 비동기 작업이 끝날 때까지 기다린다.
    # 입력: future, 제한 시간(초). 출력: 작업 결과.
    def wait(self, future, timeout=10.0):
        assert wait_until(future.done, timeout)
        return future.result()

    # 기능: 노드와 실행기를 정리한다.
    # 입력: 없음. 출력: 없음.
    def close(self):
        self.executor.shutdown()
        self.thread.join(5.0)
        for node in self.nodes:
            node.destroy_node()


# 기능: 조건이 참이 될 때까지 기다린다.
# 입력: 조건 함수, 제한 시간(초). 출력: 시간 안에 참이 되면 True.
def wait_until(condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.02)
    return False


# 기능: 시험마다 ROS를 새로 시작하고 끝낸다.
# 입력: 없음. 출력: Runner.
@pytest.fixture
def runner():
    rclpy.init()
    tool = Runner()
    yield tool
    tool.close()
    rclpy.try_shutdown()

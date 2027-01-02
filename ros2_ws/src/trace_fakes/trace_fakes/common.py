"""가짜 주행 노드와 가짜 비전 노드가 함께 쓰는 기능이다."""
import os  # 파일 경로를 다룬다.
import signal  # 정리하는 동안 Ctrl+C를 막는다.
import sys  # 오류를 터미널에 출력한다.
import time  # 서버를 찾는 동안 기다린다.

from ament_index_python.packages import get_package_share_directory  # 설치 폴더를 찾는다.
import rclpy  # ROS 2를 시작하고 끝낸다.
from rclpy.action import ActionClient  # 이미 열린 액션 서버를 찾는다.
from rclpy.executors import MultiThreadedExecutor  # 콜백 여러 개를 동시에 처리한다.
from rclpy.signals import SignalHandlerOptions  # 종료 신호를 직접 처리한다.
from trace_navigation.safe_shutdown import run_until_shutdown  # 실제 주행 노드와 같은 종료 순서다.

# 이미 켜진 서버를 찾는 시간(초)이다. 같은 PC에서 21번 쟀을 때 최대 2.4초가 걸려 여유를 두었다.
# 다른 PC의 노드는 더 늦게 보일 수 있으므로 켠 뒤에도 계속 확인한다.
SERVER_CHECK_SEC = 6.0
# 켠 뒤에 같은 이름의 서버가 나타났는지 확인하는 간격(초)이다.
DUPLICATE_CHECK_SEC = 1.0


# 기능: 가짜 노드를 시작할 수 없음을 나타내는 오류다. 다른 오류와 구분해 이유만 출력하는 데 쓴다.
# 입력: 사용자에게 보여 줄 한국어 설명. 출력: 없음.
class FakeStartError(Exception):
    """가짜 노드를 시작할 수 없는 이유를 담는다."""


# 기능: 네임스페이스에서 로봇 이름을 꺼낸다.
# 입력: 노드. 출력: 'robot1' 같은 이름.
# 주의: 네임스페이스가 없으면 토픽 이름이 실제 노드와 달라지므로 오류를 낸다.
def robot_id_from_namespace(node):
    # '/robot1'에서 앞의 /를 뺀다.
    name = node.get_namespace().strip('/')
    # 로봇을 정하지 않고 켠 경우다.
    if not name:
        raise FakeStartError('로봇을 정해야 합니다. 예: --ros-args -r __ns:=/robot1')
    # 로봇 이름을 돌려준다.
    return name


# 기능: zones_file 파라미터를 선언하고 구역 파일 경로를 구한다.
# 입력: 노드. 출력: 존재하는 zones.yaml 경로.
# 주의: 파일이 없으면 오류를 낸다.
def declare_zones_file(node):
    # 따로 정하지 않으면 trace_bringup에 설치된 파일을 쓴다.
    default = os.path.join(get_package_share_directory('trace_bringup'), 'config', 'zones.yaml')
    # launch나 명령행에서 바꾼 경로를 읽는다.
    path = node.declare_parameter('zones_file', default).value
    # 없는 파일로는 시작하지 않는다.
    if not os.path.isfile(path):
        raise FakeStartError(f'zones_file 파일이 없습니다: {path}')
    # 확인한 경로를 돌려준다.
    return path


# 기능: 같은 이름의 서버가 정한 수보다 많으면 가짜 노드를 멈춘다.
# 입력: 노드, 액션과 서비스 이름 목록, 허용할 서버 수. 출력: 없음(많으면 FakeStartError 발생).
# 주의: 노드 이름이 아니라 열린 서버 수를 세므로 이름을 바꿔 켠 노드도 찾는다. 클라이언트는 세지 않는다.
def check_server_count(node, actions, services, allowed):
    # 액션 서버는 목표를 받는 숨은 서비스로, 서비스는 이름 그대로 찾는다.
    targets = {name: f'{name}/_action/send_goal' for name in actions} | {name: name for name in services}
    # 허용한 수보다 서버가 많은 이름을 모은다.
    found = [name for name, target in targets.items() if node.count_services(target) > allowed]
    # 어떤 이름이 겹치는지 알려 준다.
    if found:
        full_names = ', '.join(node.resolve_service_name(name) for name in found)
        raise FakeStartError(
            f'같은 이름의 다른 서버가 있어 가짜 노드를 끝냅니다: {full_names}. '
            '실제 로봇이나 다른 가짜 노드가 켜져 있는지 확인하세요.'
        )


# 기능: 자기가 열 이름의 서버가 이미 있는지 확인한다. 실제 로봇에 명령이 함께 가는 일을 막는다.
# 입력: 노드, 액션 {이름: 종류}, 서비스 {이름: 종류}, 확인 시간(초). 출력: 없음.
# 주의: 서버를 열기 전에 불러야 한다. 이미 있으면 오류를 낸다.
def ensure_no_server(node, actions, services, check_sec):
    # 연결 상대가 있어야 서버가 보이는 통신 설정도 있으므로 임시 클라이언트를 만든다.
    action_clients = [ActionClient(node, kind, name) for name, kind in actions.items()]
    # 서비스도 같은 이유로 임시 클라이언트를 만든다.
    service_clients = [node.create_client(kind, name) for name, kind in services.items()]
    # 확인을 마칠 시각이다.
    deadline = time.monotonic() + check_sec
    # 서버를 찾으면 바로 오류가 난다.
    try:
        # 다른 노드가 늦게 보일 수 있어 정한 시간 동안 되풀이한다.
        while True:
            # 아직 자기 서버를 열지 않았으므로 하나도 없어야 한다.
            check_server_count(node, actions, services, allowed=0)
            # 정한 시간 동안 없었으면 확인을 마친다.
            if time.monotonic() >= deadline:
                return
            # 다시 확인하기 전에 잠시 기다린다.
            time.sleep(0.1)
    # 결과와 상관없이 임시 클라이언트를 없앤다.
    finally:
        # 액션 클라이언트를 정리한다.
        for client in action_clients:
            client.destroy()
        # 서비스 클라이언트를 정리한다.
        for client in service_clients:
            node.destroy_client(client)


# 기능: 가짜 노드를 켠 뒤에도 같은 이름의 서버가 나타나는지 계속 확인한다.
# 입력: 노드, 액션과 서비스 이름 목록. 출력: 없음(나타나면 노드가 종료된다).
# 주의: 자기 서버를 모두 연 뒤에 불러야 한다.
def watch_duplicate_server(node, actions, services):
    # 자기 서버 하나만 있어야 한다. 타이머에서 난 오류는 run_node가 받아 노드를 끝낸다.
    node.create_timer(
        DUPLICATE_CHECK_SEC,  # 확인 간격
        lambda: check_server_count(node, actions, services, allowed=1),  # 확인할 내용
    )


# 기능: 가짜 노드를 만들고 종료할 때까지 실행한다.
# 입력: 노드 클래스, 명령행 인자. 출력: 종료 코드(정상 0, 시작할 수 없거나 겹치는 서버가 있으면 1, 정지 미확인 3).
# 주의: 노드에 safe_stop 함수가 있으면 종료 신호를 받은 뒤 정지를 확인하고 끝낸다.
def run_node(node_class, args=None):
    # ROS 2를 시작한다. 신호가 오자마자 통신이 닫히지 않도록 기본 신호 처리는 쓰지 않는다.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # 정상 종료 코드다.
    code = 0
    # 만들지 못했을 때를 구분하기 위해 비워 둔다.
    node = None
    # 종료 방법이 달라도 마지막 정리는 똑같이 한다.
    try:
        # 서버 확인과 준비는 노드를 만들면서 한다.
        node = node_class()
        # 주행 중에도 일시 정지 요청을 받도록 여러 스레드를 쓴다.
        executor = MultiThreadedExecutor(num_threads=4)
        # 실행할 노드를 등록한다.
        executor.add_node(node)
        # 종료 신호가 올 때까지 콜백을 처리하고, 주행 노드면 정지를 확인한다.
        code, error = run_until_shutdown(executor, getattr(node, 'safe_stop', None), node.get_logger())
        # 실행 중에 난 오류는 아래에서 종류별로 처리한다.
        if error is not None:
            raise error
    # 시작 조건이 맞지 않거나 겹치는 서버가 나타난 경우다. 이유만 한국어로 출력한다.
    except FakeStartError as error:
        print(f'오류: {error}', file=sys.stderr, flush=True)
        return 1
    # 노드를 만드는 중의 Ctrl+C는 정상 종료다.
    except KeyboardInterrupt:
        pass
    # 만든 것을 정리한다.
    finally:
        # 정리하는 중에 Ctrl+C가 한 번 더 와도 끝까지 정리한다.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        # 노드를 만들었을 때만 없앤다.
        if node is not None:
            node.destroy_node()
        # 이미 끝났으면 아무 일도 하지 않는다.
        rclpy.try_shutdown()
    # 종료 결과를 알린다.
    return code

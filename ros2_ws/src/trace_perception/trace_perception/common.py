"""두 노드(perception_node, follow_node)가 함께 쓰는 준비 코드. 같은 내용을 두 번 적지 않으려고 모았다."""
import csv
from pathlib import Path
from types import SimpleNamespace

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

# 관제가 set_perception_mode로 보내는 이용객 모드. SetPerceptionMode.srv에는 0~5만 이름이 있어 여기에 적는다.
# 관제의 perception_mode_register, perception_mode_track 설정과 같아야 한다.
MODE_REGISTER, MODE_TRACK = 6, 7

# 파이썬의 자료형을 ROS 설정의 자료형으로 바꾸는 표
ROS_TYPES = {
    str: rclpy.Parameter.Type.STRING,
    int: rclpy.Parameter.Type.INTEGER,
    float: rclpy.Parameter.Type.DOUBLE,
    bool: rclpy.Parameter.Type.BOOL,
    list: rclpy.Parameter.Type.STRING_ARRAY,
}


def read_config(node, kinds, launch_file):
    """yaml의 설정을 모두 읽는다. 읽은 값은 config.이름으로 꺼내 쓴다.

    kinds: {설정 이름: 자료형}, launch_file: 설정이 없을 때 알려 줄 launch 파일 이름
    """
    values = {}
    for name, kind in kinds.items():
        # 기본값을 주지 않는다. 숫자가 코드와 yaml 두 곳에 있으면 서로 달라질 수 있기 때문이다.
        node.declare_parameter(name, ROS_TYPES[kind])
        try:
            values[name] = node.get_parameter(name).value
        except rclpy.exceptions.ParameterUninitializedException:
            raise SystemExit(f'설정 {name}이(가) 없습니다. {launch_file}로 켜세요') from None
    return SimpleNamespace(**values)


def open_csv(name, head):
    """검증 기록 파일을 새로 만들고 첫 줄(제목)을 쓴다. (파일, 쓰는 도구)를 돌려준다."""
    path = Path(name).expanduser()  # ~를 홈 폴더로 바꾼다
    path.parent.mkdir(parents=True, exist_ok=True)  # 폴더가 없으면 만든다
    file = path.open('w', newline='', encoding='utf-8-sig')  # utf-8-sig: 엑셀에서 한글이 깨지지 않는다
    writer = csv.writer(file)
    writer.writerow(head)
    return file, writer


def number(value):
    """기록 파일에 적을 숫자를 소수 셋째 자리까지 쓴다. 값이 없으면 빈칸으로 둔다."""
    return '' if value is None else f'{value:.3f}'


def run_node(node_class, threads):
    """노드를 켜고 끌 때까지 돌린다. threads는 동시에 실행할 수 있는 콜백 수다."""
    rclpy.init()
    node = None
    executor = MultiThreadedExecutor(num_threads=threads)
    try:
        node = node_class()
        executor.add_node(node)
        executor.spin()  # Ctrl+C를 누를 때까지 여기서 콜백을 계속 실행한다
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # 사람이 끈 것이므로 오류로 보지 않는다
    finally:
        executor.shutdown()
        if node is not None:  # 켜는 도중에 실패했으면 노드가 없을 수 있다
            node.destroy_node()
        rclpy.try_shutdown()

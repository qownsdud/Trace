#!/usr/bin/env python3
"""관제처럼 상태를 발행한 직후 NavControl을 보내 응답 시간을 잰다(FAKE 주행 노드 1개, 경로 없음).

사용법: latency_probe.py 이름 횟수. 실행할 코드는 PYTHONPATH로 고른다. 측정만 하며 합격 기준은 없다.
명령은 경로가 없을 때 바로 거절되는 CMD_RESUME이라 로봇 상태를 바꾸지 않는다.
"""
import statistics
import subprocess
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from trace_interfaces.msg import MissionUiState
from trace_interfaces.srv import NavControl

proc = subprocess.Popen([
    sys.executable, '-c', 'import sys; from trace_fakes.fake_navigation_node import main; sys.exit(main())',
    '--ros-args', '-r', '__ns:=/robot1', '-p', 'robot_id:=robot1'],
    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
rclpy.init()
node = rclpy.create_node('latency_probe')
executor = SingleThreadedExecutor()
executor.add_node(node)
latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)  # 실제 관제와 같은 통신 방식
state = node.create_publisher(MissionUiState, '/mission/ui_state', latched)
control = node.create_client(NavControl, '/robot1/nav_control')
assert control.wait_for_service(20.0)
time.sleep(1.5)  # 구독 연결을 기다림
times = []
for _ in range(int(sys.argv[2])):
    state.publish(MissionUiState())
    began = time.monotonic()
    future = control.call_async(NavControl.Request(command=NavControl.Request.CMD_RESUME))
    executor.spin_until_future_complete(future, 2.0)
    times.append((time.monotonic() - began) * 1000 if future.done() else float('inf'))
    time.sleep(0.05)
proc.terminate()
code = proc.wait(12)
times.sort()
print(f'{sys.argv[1]:10} n={len(times)} 중앙={statistics.median(times):.1f} p90={times[int(0.9 * len(times))]:.1f} '
      f'최대={times[-1]:.1f} ms, 20 ms 초과={sum(t > 20 for t in times)}건, 종료 코드={code}', flush=True)
node.destroy_node()
rclpy.shutdown()

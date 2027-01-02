"""로봇으로 거리, 지도 위치, 속도를 재고 표로 남긴다(검증 기준 PER-Q01, PER-Q02).

비전 노드를 먼저 켠다: ros2 launch trace_perception perception.launch.py robots:=robot1 log:=~/trace_result/vision.csv
    ros2 run trace_perception field_test distance --robot robot1 --item backpack
    ros2 run trace_perception field_test position --robot robot1 --item wallet
    ros2 run trace_perception field_test speed --robots robot1,robot2
재는 방법: 비전 노드에 명령을 보내고, 노드가 남긴 기록 파일(log)에서 결과를 읽는다.
"""
import argparse
import csv
from math import ceil, hypot
from pathlib import Path
import time

import rclpy
from trace_interfaces.srv import SetPerceptionMode

Mode = SetPerceptionMode.Request
WAIT_SEC = 10.0  # 명령을 보낸 뒤 결과를 기다리는 시간
MIN_HZ, MAX_P95_MS = 2.85, 500  # 속도 합격 기준: 1초 3장의 95% 이상 처리, 100번 중 95번은 500ms 안


def read_log(path):
    """비전 노드가 남긴 기록을 읽는다. 쓰는 중이라 잘려 있는 마지막 줄은 뺀다."""
    with open(path, encoding='utf-8-sig') as file:
        return [row for row in csv.DictReader(file) if row['보냄'] is not None]


def percentile(values, rate):
    """작은 것부터 세어 rate 비율에 있는 값. 0.95면 100개 중 95번째 값이다."""
    return sorted(values)[ceil(len(values) * rate) - 1]


def append(path, head, row):
    """결과 한 줄을 바로 저장한다. 중간에 꺼져도 앞의 결과가 남는다."""
    new = not path.exists()
    with path.open('a', newline='', encoding='utf-8-sig') as file:
        writer = csv.writer(file)
        if new:  # 새 파일이면 제목 줄을 먼저 쓴다
            writer.writerow(head)
        writer.writerow(row)


def ask(text, count):
    """숫자 count개를 물어본다. 잘못 적으면 다시 묻고, q면 None을 돌려준다."""
    while True:
        answer = input(text).strip()
        if answer == 'q':
            return None
        try:
            values = [float(part) for part in answer.replace(',', ' ').split()]
        except ValueError:  # 숫자가 아닌 글자를 적음
            values = []
        if len(values) == count:
            return values
        print(f'숫자 {count}개를 적어 주세요. 끝내려면 q')


class Commander:
    """관제 대신 비전 노드에 모드 명령을 보낸다."""

    def __init__(self, robots):
        """로봇마다 명령을 보낼 준비를 하고, 비전 노드가 켜져 있는지 확인한다."""
        rclpy.init()
        self.node = rclpy.create_node('trace_field_test')
        self.clients = {r: self.node.create_client(SetPerceptionMode, f'/{r}/set_perception_mode') for r in robots}
        for robot, client in self.clients.items():
            if not client.wait_for_service(5.0):
                raise SystemExit(f'{robot}의 비전 노드가 안 보입니다')

    def send(self, robot, mode, names=()):
        """모드 명령을 보내고 받아들여졌는지 확인한다."""
        future = self.clients[robot].call_async(Mode(mode=mode, text_prompts=list(names)))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)  # 답이 올 때까지 기다린다
        if future.result() is None or not future.result().success:
            raise SystemExit(f'{robot}에 명령이 전달되지 않았습니다')

    def search_once(self, robot, item, log, is_answer):
        """찾기를 한 번 시키고, is_answer에 맞는 첫 기록을 돌려준다. 시간 안에 없으면 None."""
        began = time.monotonic()  # 비전 노드도 같은 노트북의 같은 시계로 기록하므로 바로 비교할 수 있다
        self.send(robot, Mode.MODE_ACTIVE_SEARCH, [item])
        found = None
        while found is None and time.monotonic() - began < WAIT_SEC:
            time.sleep(0.3)  # 노드가 1초에 3장을 처리하므로 더 자주 읽어도 새 기록이 없다
            for row in read_log(log):
                # 이번 명령을 보낸 뒤에 나온 기록만 본다.
                if float(row['받은 시각(초)']) > began and row['이름'] == item and is_answer(row):
                    found = row
                    break
        self.send(robot, Mode.MODE_IDLE)
        return found


def distance(args, commander, log):
    """줄자로 잰 깊이와 비교한다."""
    out = args.out / 'distance.csv'
    while (answer := ask('\n줄자로 잰 깊이(m), 끝내려면 q: ', 1)) is not None:
        truth = answer[0]
        input('물품을 들었다가 다시 놓고 엔터 ')
        # 관제로 보낸 기록이 아니라 깊이를 잰 기록을 쓴다. 그래야 0.7m와 2.5m 경계 밖에서도 잴 수 있다.
        row = commander.search_once(args.robot, args.item, log, lambda row: row['깊이 Z(m)'] != '')
        if row is None:
            measured = error = None
            print('못 쟀습니다(실패로 기록)')
        else:
            measured = float(row['깊이 Z(m)'])
            error = round(measured - truth, 3)
            print(f'측정 {measured:.3f}m, 오차 {error * 100:+.1f}cm')
        append(out, ['시각', '로봇', '물품', '실제 깊이(m)', '측정 깊이(m)', '오차(m)'],
               [time.strftime('%F %T'), args.robot, args.item, truth, measured, error])
    summarize(out, '평균 절대 오차', lambda errors: sum(errors) / len(errors), limit=0.10, need=25, need_ok=24)


def position(args, commander, log):
    """실제로 잰 지도 좌표와 비교한다."""
    out = args.out / 'position.csv'
    while (place := ask('\n물품의 실제 지도 좌표 x y (m), 끝내려면 q: ', 2)) is not None:
        # 같은 물품을 로봇의 방향을 바꿔 가며 여러 번 잰다.
        while (turn := input('로봇 방향 번호를 적고 엔터(다른 물품 위치로 가려면 그냥 엔터): ').strip()):
            row = commander.search_once(args.robot, args.item, log, lambda row: row['보냄'] == '1')
            if row is None:
                x = y = error = None
                print('못 쟀습니다(실패로 기록)')
            else:
                x, y = float(row['지도 x']), float(row['지도 y'])
                error = round(hypot(x - place[0], y - place[1]), 3)  # 두 점 사이의 직선거리
                print(f'측정 ({x}, {y}), 오차 {error * 100:.1f}cm')
            append(out, ['시각', '로봇', '물품', '실제 x', '실제 y', '방향', '측정 x', '측정 y', '오차(m)'],
                   [time.strftime('%F %T'), args.robot, args.item, *place, turn, x, y, error])
    summarize(out, '최대 오차', max, limit=0.25, need=30, need_ok=29)


def summarize(path, name, calculate, limit, need, need_ok):
    """지금까지 저장한 모든 줄로 합격인지 판정한다.

    calculate로 구한 오차가 limit(m) 이하이고, need회 중 need_ok회 이상 재는 데 성공해야 합격이다.
    """
    if not path.exists():
        return
    with path.open(encoding='utf-8-sig') as file:
        rows = list(csv.DictReader(file))
    errors = [abs(float(row['오차(m)'])) for row in rows if row['오차(m)']]  # 못 잰 줄은 빈칸이라 빠진다
    print(f'\n[{path}] 모두 {len(rows)}회, 성공 {len(errors)}회')
    if not errors:
        return
    value = calculate(errors)
    good = value <= limit and len(errors) / len(rows) >= need_ok / need
    print(f'{name} {value:.3f}m (기준 {limit:.2f}m 이하)')
    print('판정:', ('PASS' if good else 'FAIL') if len(rows) >= need else f'판정 보류({need}회 필요)')


def speed(args, commander, logs):
    """모든 로봇을 순찰 모드로 두고, 정해진 시간에 처리한 장수와 걸린 시간을 센다."""
    out, all_good = args.out / 'speed.csv', True
    need = ceil(MIN_HZ * args.seconds)  # 처리해야 할 장수. 60초면 171장
    for turn in range(1, args.repeat + 1):
        for robot in logs:
            commander.send(robot, Mode.MODE_PATROL)
        time.sleep(2.0)  # 모드를 바꾼 직후에는 준비하느라 느릴 수 있어 뺀다
        began = time.monotonic()
        print(f'{turn}/{args.repeat}회, {args.seconds:g}초 재는 중...')
        time.sleep(args.seconds)
        ended = time.monotonic()
        for robot, log in logs.items():
            # 한 영상에 물품이 여럿이면 기록도 여러 줄이다. 영상 번호로 묶어 한 장으로 센다.
            frames = {row['영상 번호']: float(row['지연(ms)']) for row in read_log(log)
                      if began <= float(row['받은 시각(초)']) < ended}
            delays = list(frames.values()) or [float('inf')]  # 한 장도 없으면 무한대로 두어 불합격이 되게 한다
            average, p95 = sum(delays) / len(delays), percentile(delays, 0.95)
            good = len(frames) >= need and p95 <= MAX_P95_MS
            all_good = all_good and good
            append(out, ['시각', '동시에 켠 로봇', '로봇', '회차', '시간(초)', '처리 장수', '평균(ms)', 'P95(ms)', '최대(ms)'],
                   [time.strftime('%F %T'), len(logs), robot, turn, args.seconds, len(frames),
                    f'{average:.0f}', f'{p95:.0f}', f'{max(delays):.0f}'])
            print(f'  {robot}: {len(frames)}장(기준 {need}장 이상), P95 {p95:.0f}ms(기준 {MAX_P95_MS}ms 이하) '
                  f'{"통과" if good else "미달"}')
    for robot in logs:
        commander.send(robot, Mode.MODE_IDLE)
    # 기준에 적은 조건(로봇 2대, 60초, 3회)을 채웠을 때만 합격인지 판정한다.
    formal = len(logs) == 2 and args.repeat >= 3 and args.seconds >= 60
    print('판정:', ('PASS' if all_good else 'FAIL') if formal else '판정 보류(로봇 2대, 60초, 3회가 필요)')


def main():
    """명령에 적은 시험을 실행한다."""
    parser = argparse.ArgumentParser(description='로봇으로 거리, 지도 위치, 속도 재기')
    parser.add_argument('test', choices=['distance', 'position', 'speed'])
    parser.add_argument('--robot', default='robot1', help='distance와 position에서 쓸 로봇')
    parser.add_argument('--robots', default='robot1,robot2', help='speed에서 함께 잴 로봇')
    parser.add_argument('--item', default='backpack', help='찾을 물품의 영어 이름')
    parser.add_argument('--log', default='~/trace_result/vision.csv', help='비전 노드를 켤 때 log:=로 준 이름')
    parser.add_argument('--out', type=Path, default='~/trace_result', help='결과를 남길 폴더')
    parser.add_argument('--seconds', type=float, default=60.0, help='speed에서 한 번에 잴 시간(초)')
    parser.add_argument('--repeat', type=int, default=3, help='speed를 되풀이할 횟수')
    args = parser.parse_args()
    args.out = args.out.expanduser()  # ~를 홈 폴더로 바꾼다
    args.out.mkdir(parents=True, exist_ok=True)
    # 기록 파일은 launch가 로봇 이름을 앞에 붙여 만든다(예: robot1_vision.csv).
    base = Path(args.log).expanduser()
    robots = args.robots.split(',') if args.test == 'speed' else [args.robot]
    logs = {robot: base.with_name(f'{robot}_{base.name}') for robot in robots}
    for log in logs.values():
        if not log.exists():
            raise SystemExit(f'{log}이 없습니다. 비전 노드를 log:={args.log} 로 켰는지 보세요')
    commander = Commander(robots)
    if args.test == 'distance':
        distance(args, commander, logs[args.robot])
    elif args.test == 'position':
        position(args, commander, logs[args.robot])
    else:
        speed(args, commander, logs)


if __name__ == '__main__':
    main()

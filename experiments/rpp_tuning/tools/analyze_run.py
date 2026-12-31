"""녹화한 주행 하나 또는 여러 개를 CSV와 그래프로 정리한다. 로봇에는 연결하지 않는다.

입력: record_run.sh가 만든 폴더(bag/, cpu.csv, meta.yaml)
출력: 폴더마다 timeseries.csv, drives.csv, 그래프 PNG. 여러 폴더를 넣고 --compare를 쓰면 비교표와 비교 그래프
실행: source /opt/ros/jazzy/setup.bash 후 /usr/bin/python3 analyze_run.py <폴더...> [--compare <결과 폴더>]
"""
import argparse
import csv
import math
import multiprocessing
import pathlib

import matplotlib
matplotlib.use('Agg')                                     # 화면 없이 그림 파일로 저장
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

plt.rcParams.update({'font.family': 'NanumSquareRound', 'axes.unicode_minus': False, 'figure.dpi': 110})
RATE = 20.0                                               # 모든 값을 맞출 시간 간격(Hz). 제어 주기와 같다
ROBOT_RADIUS = 0.189                                      # nav2.yaml footprint 반경(m)
RESULT = {4: '도착', 5: '취소', 6: '실패'}                 # action_msgs/GoalStatus의 끝난 상태
# 속도가 낮은 이유. 위에서부터 먼저 맞는 것 하나로 센다
REASONS = ('충돌 감시 개입', '명령 없음·정지', '제자리 회전', '도착 전 감속', '굽은 길 감속', '가속 중', '최고 속도')


def yaw_of(q):
    """쿼터니언에서 평면 회전각(rad)을 구한다."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def compose(a, b):
    """평면 위치 a 다음에 b를 이어 붙인 위치를 반환한다."""
    return (a[0] + math.cos(a[2]) * b[0] - math.sin(a[2]) * b[1],
            a[1] + math.sin(a[2]) * b[0] + math.cos(a[2]) * b[1], a[2] + b[2])


def read_bag(folder, ns):
    """bag을 읽어 {로봇 이름을 뺀 토픽: [(받은 시각, 메시지)]}로 반환한다."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    data = {}
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        # costmap은 크기가 커서 여기서는 쓰지 않는다. 필요하면 bag을 RViz로 재생해 본다
        if topic.endswith('/costmap'):
            continue
        key = topic[len(ns) + 1:] if topic.startswith(ns + '/') else topic
        data.setdefault(key, []).append((stamp / 1e9, deserialize_message(raw, types[topic])))
    return data


def hold(times, values, grid, limit=0.3):
    """grid 시각마다 가장 최근 값을 넣는다. limit초 넘게 끊기면 nan으로 둔다."""
    if not len(times):
        return np.full(len(grid), np.nan)
    index = np.searchsorted(times, grid, 'right') - 1
    result = np.asarray(values, float)[np.maximum(index, 0)]
    result[(index < 0) | (grid - np.asarray(times)[np.maximum(index, 0)] > limit)] = np.nan
    return result


def track(data):
    """TF에서 map 기준 로봇 위치를 [(시각, x, y, yaw)]로 만든다."""
    offset, poses = None, []
    for stamp, msg in data.get('tf', []):
        for t in msg.transforms:
            p = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
            if (t.header.frame_id, t.child_frame_id) == ('map', 'odom'):
                offset = p
            elif (t.header.frame_id, t.child_frame_id) == ('odom', 'base_link') and offset:
                poses.append((stamp, *compose(offset, p)))
    return np.array(poses) if poses else np.empty((0, 4))


def clearances(data):
    """LiDAR 한 바퀴마다 로봇 몸체에서 가장 가까운 물체까지의 거리(m)를 구한다."""
    mount = (0.0, 0.0, 0.0)
    for _, msg in data.get('tf_static', []):
        for t in msg.transforms:
            if t.child_frame_id == 'rplidar_link':
                mount = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
    times, gaps = [], []
    for stamp, msg in data.get('scan', []):
        r = np.asarray(msg.ranges)
        angle = msg.angle_min + np.arange(len(r)) * msg.angle_increment + mount[2]
        good = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
        if good.any():
            times.append(stamp)
            gaps.append(np.hypot(mount[0] + r[good] * np.cos(angle[good]),
                                 mount[1] + r[good] * np.sin(angle[good])).min() - ROBOT_RADIUS)
    return times, gaps


def points(path):
    """경로 메시지를 (N, 2) 좌표 배열로 바꾼다."""
    return np.array([(p.pose.position.x, p.pose.position.y) for p in path.poses]).reshape(-1, 2)


def path_gap(a, b):
    """경로 a의 각 점에서 경로 b까지 거리 중 가장 큰 값(m)."""
    return max(np.hypot(*(b - p).T).min() for p in a[::3]) if len(a) and len(b) else 0.0


def goals(data):
    """navigate_to_pose 상태에서 [(시작, 끝, 결과)]를 구한다. 끝나지 않은 목표는 마지막 시각까지로 둔다."""
    begin, found = {}, []
    for stamp, msg in data.get('navigate_to_pose/_action/status', []):
        for s in msg.status_list:
            key = bytes(s.goal_info.goal_id.uuid)
            if s.status in (1, 2, 3):
                begin.setdefault(key, stamp)
            elif s.status in RESULT and key in begin:
                found.append((begin.pop(key), stamp, RESULT[s.status]))
    last = data['odom'][-1][0] if data.get('odom') else 0
    return sorted(found + [(t, last, '끝나지 않음') for t in begin.values()])


def ripples(speed, depth=0.05):
    """속도가 depth(m/s) 넘게 떨어졌다가 다시 오른 횟수. 출발과 마지막 정지는 세지 않는다."""
    count, high, low = 0, 0.0, None
    for v in speed[~np.isnan(speed)]:
        if low is None:
            high = max(high, v)
            low = v if high - v > depth else None
        else:
            low = min(low, v)
            if v - low > depth:
                count, high, low = count + 1, v, None
    return count


def smooth(values, width=5):
    """측정 잡음을 줄이려고 앞뒤 width개를 평균 낸다."""
    filled = np.nan_to_num(values)
    return np.convolve(np.pad(filled, width // 2, 'edge'), np.ones(width) / width, 'valid')


def analyze(folder):
    """폴더 하나를 분석해 CSV와 그래프를 저장하고, 목표별 결과 목록을 반환한다."""
    meta = yaml.safe_load((folder / 'meta.yaml').read_text(encoding='utf-8'))
    data = read_bag(folder, meta['namespace'])
    if not data.get('odom'):
        raise SystemExit(f'{folder}: odom 기록이 없습니다.')
    grid = np.arange(data['odom'][0][0], data['odom'][-1][0], 1 / RATE)
    col = {'time': grid - grid[0]}
    # 속도 명령이 지나가는 순서대로 읽는다: 제어기 -> 가속 제한 -> 충돌 감시 -> 실제 움직임
    for name, topic in (('nav', 'cmd_vel_nav'), ('smooth', 'cmd_vel_smoothed'), ('final', 'cmd_vel')):
        rows = data.get(topic, [])
        col[f'v_{name}'] = hold([t for t, _ in rows], [m.twist.linear.x for _, m in rows], grid)
        col[f'w_{name}'] = hold([t for t, _ in rows], [m.twist.angular.z for _, m in rows], grid)
    rows = data['odom']
    col['v_odom'] = hold([t for t, _ in rows], [m.twist.twist.linear.x for _, m in rows], grid)
    col['w_odom'] = hold([t for t, _ in rows], [m.twist.twist.angular.z for _, m in rows], grid)
    # 가속도와 Jerk는 측정 속도를 평균 낸 뒤 시간으로 나눠 계산한다
    col['accel'] = np.gradient(smooth(col['v_odom']), 1 / RATE)
    col['jerk'] = np.gradient(smooth(col['accel']), 1 / RATE)
    col['accel_cmd'] = np.gradient(np.nan_to_num(col['v_final']), 1 / RATE)
    poses = track(data)
    for i, name in enumerate(('x', 'y', 'yaw'), 1):
        col[name] = hold(poses[:, 0], poses[:, i], grid) if len(poses) else np.full(len(grid), np.nan)
    col['gap'] = hold(*clearances(data), grid, 0.5)
    rows = data.get('is_rotating_to_heading', [])
    col['rotating'] = hold([t for t, _ in rows], [m.data for _, m in rows], grid)
    # 충돌 감시는 상태가 바뀔 때만 알려 주므로 다음 변화가 올 때까지 유지한다
    rows = data.get('collision_monitor_state', [])
    col['monitor'] = np.nan_to_num(hold([t for t, _ in rows], [m.action_type for _, m in rows], grid, np.inf))
    # 제어기에 실제로 전달된 경로에서 벗어난 거리와 경로 변화를 구한다
    raw = [(t, points(m)) for t, m in data.get('plan', []) if len(m.poses) > 1]
    used = [(t, points(m)) for t, m in data.get('plan_smoothed', []) if len(m.poses) > 1] or raw
    col['deviation'] = np.full(len(grid), np.nan)
    for i, now in enumerate(grid):
        latest = next((p for t, p in reversed(used) if t <= now), None) if used and used[0][0] <= now else None
        if latest is not None and not np.isnan(col['x'][i]):
            col['deviation'][i] = np.hypot(latest[:, 0] - col['x'][i], latest[:, 1] - col['y'][i]).min()
    with open(folder / 'timeseries.csv', 'w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(col)
        writer.writerows([['' if math.isnan(v) else round(float(v), 4) for v in row] for row in zip(*col.values())])
    logs = [(t, m) for t, m in data.get('/rosout', []) if meta['namespace'][1:] in m.name]
    results = []
    for number, (start, end, result) in enumerate(goals(data), 1):
        results.append(summarize(meta, number, start, end, result, grid, col, raw, used, poses, logs, folder))
        draw(folder, number, meta, start, end, grid, col, used)
    write(folder / 'drives.csv', results)
    return results


def summarize(meta, number, start, end, result, grid, col, raw, used, poses, logs, folder):
    """목표 하나를 달린 구간의 수치를 한 줄로 정리한다."""
    part = (grid >= start) & (grid <= end)
    cut = {k: v[part] for k, v in col.items()}
    nav, smoothed, final, odom = (np.nan_to_num(cut[k]) for k in ('v_nav', 'v_smooth', 'v_final', 'v_odom'))
    left = np.full(len(nav), 9.0)                          # 목표까지 남은 직선거리(m)
    if used:
        left = np.hypot(cut['x'] - used[-1][1][-1, 0], cut['y'] - used[-1][1][-1, 1]) if end >= grid[-1] - 5 else left
        last = [p for t, p in used if start <= t <= end]
        left = np.hypot(cut['x'] - last[-1][-1, 0], cut['y'] - last[-1][-1, 1]) if last else left
    rules = (final < smoothed - 0.02, np.isnan(cut['v_nav']), np.abs(nav) < 0.01, left < 0.45, nav < 0.25,
             smoothed < nav - 0.02, np.ones(len(nav), bool))
    reason = np.select(rules, range(len(rules)), len(rules) - 1)
    inside = [p for t, p in raw if start <= t <= end]
    changes = [path_gap(b, a) for a, b in zip(inside, inside[1:])]
    text = [m.msg for t, m in logs if start <= t <= end]
    walked = poses[(poses[:, 0] >= start) & (poses[:, 0] <= end)]
    row = {
        '자료': meta['source'], '설정': meta['label'], '시나리오': meta['scenario'], '순서': number, '결과': result,
        '시간_s': round(end - start, 1),
        '주행거리_m': round(float(np.hypot(*np.diff(walked[:, 1:3], axis=0).T).sum()), 2) if len(walked) > 1 else '',
        '출렁임_제어기': ripples(nav), '출렁임_최종명령': ripples(final), '출렁임_실제': ripples(smooth(odom)),
        '명령가속도_최대': round(float(cut['accel_cmd'].max()), 2),
        '가속도_RMS': round(float(np.sqrt(np.mean(cut['accel'] ** 2))), 3),
        'Jerk_RMS': round(float(np.sqrt(np.mean(cut['jerk'] ** 2))), 2),
        '최소간격_m': round(float(np.nanmin(cut['gap'])), 3) if not np.isnan(cut['gap']).all() else '',
        '경로이탈_최대_m': round(float(np.nanmax(cut['deviation'])), 3) if not np.isnan(cut['deviation']).all() else '',
        '재계획': len(inside), '경로변경_0.1m이상': sum(c > 0.1 for c in changes),
        '충돌감시_개입': int(((np.diff(cut['monitor']) != 0) & (cut['monitor'][1:] > 0)).sum()),
        'TF오류': sum('xtrapolation' in t or 'transform' in t.lower() for t in text),
        '제어지연': sum('missed its desired rate' in t for t in text),
        '충돌예상_정지': sum('collision ahead' in t for t in text),
        '진행실패': sum('Failed to make progress' in t for t in text)}
    row.update({f'시간_{name}_s': round(float((reason == i).sum() / RATE), 1)
                for i, name in enumerate(('충돌감시', '명령없음', '제자리회전', '도착전감속', '굽은길감속', '가속중', '최고속도'))})
    return row | cpu(folder, start, end)


def cpu(folder, start, end):
    """달리는 동안 프로그램별 평균 CPU 사용량(코어 1개 = 100%)을 반환한다."""
    if not (folder / 'cpu.csv').exists():
        return {}
    rows = [r for r in csv.DictReader(open(folder / 'cpu.csv')) if start <= float(r['time']) <= end]
    return {f'CPU_{k}_%': round(sum(float(r[k] or 0) for r in rows) / len(rows), 1)
            for k in ('controller_server', 'planner_server', 'smoother_server')} if rows else {}


def write(path, rows):
    """같은 모양의 dict 목록을 CSV로 저장한다."""
    if rows:
        with open(path, 'w', newline='', encoding='utf-8-sig') as file:
            writer = csv.DictWriter(file, max(rows, key=len).keys(), restval='')
            writer.writeheader()
            writer.writerows(rows)


def map_image(axis):
    """저장한 지도를 배경으로 그린다."""
    folder = pathlib.Path(__file__).resolve().parents[3] / 'ros2_ws/src/trace_bringup/maps'
    info = yaml.safe_load((folder / 'map.yaml').read_text())
    image, (x, y, _), res = plt.imread(folder / info['image']), info['origin'], info['resolution']
    axis.imshow(image, cmap='gray', extent=(x, x + image.shape[1] * res, y, y + image.shape[0] * res), alpha=0.6)
    axis.set(aspect='equal', xlabel='x (m)', ylabel='y (m)')


def draw(folder, number, meta, start, end, grid, col, used):
    """목표 하나의 속도, 회전, 가속도 그래프와 지도 위 궤적을 저장한다."""
    part = (grid >= start - 1) & (grid <= end + 1)
    t = grid[part] - start
    kind = '가상 주행' if meta['source'] == 'sim' else '실물 주행'
    title = f"{kind} · {meta['label']} · {meta['scenario']} · {number}번째 목표"
    figure, axes = plt.subplots(5, 1, figsize=(11, 13), sharex=True)
    axes[0].plot(t, col['v_nav'][part], color='#1f77b4', label='제어기(RPP) 원본 cmd_vel_nav')
    axes[1].plot(t, col['v_smooth'][part], color='#2ca02c', label='가속 제한 후 cmd_vel_smoothed')
    axes[2].plot(t, col['v_final'][part], color='#d62728', label='최종 명령 cmd_vel')
    axes[2].plot(t, col['v_odom'][part], color='black', lw=1, label='실제 속도 odom')
    axes[3].plot(t, col['w_nav'][part], color='#1f77b4', lw=1, label='원본')
    axes[3].plot(t, col['w_final'][part], color='#d62728', lw=1, label='최종 명령')
    axes[3].plot(t, col['w_odom'][part], color='black', lw=1, label='실제')
    axes[4].plot(t, col['accel'][part], color='#9467bd', label='가속도 (m/s²)')
    axes[4].plot(t, col['jerk'][part] / 10, color='#ff7f0e', lw=1, label='Jerk ÷ 10 (m/s³)')
    for axis, name in zip(axes, ('전진 속도 (m/s)',) * 3 + ('회전 속도 (rad/s)', '가속도, Jerk')):
        axis.fill_between(t, 0, 1, where=col['monitor'][part] > 0, transform=axis.get_xaxis_transform(),
                          color='orange', alpha=0.25, label='충돌 감시 개입')
        axis.set_ylabel(name)
        axis.grid(alpha=0.3)
        axis.legend(loc='upper right', fontsize=8)
    axes[0].set_title(title)
    axes[-1].set_xlabel('목표를 받은 뒤 시간 (s)')
    figure.tight_layout()
    figure.savefig(folder / f'speed_{number}.png')
    plt.close(figure)
    figure, axis = plt.subplots(figsize=(6, 9))
    map_image(axis)
    paths = [(s, p) for s, p in used if start <= s <= end]
    for i, (_, p) in enumerate(paths):                    # 경로를 시간 순서대로 파랑에서 노랑으로 칠한다
        axis.plot(*p.T, color=plt.cm.viridis(i / max(len(paths) - 1, 1)), lw=0.8, alpha=0.7,
                  label={0: '첫 경로', len(paths) - 1: '마지막 경로'}.get(i))
    axis.plot(col['x'][part], col['y'][part], color='red', lw=2, label='추정한 주행 궤적')
    near = np.concatenate([p for _, p in paths] + [np.c_[col['x'][part], col['y'][part]]])
    axis.set(xlim=(np.nanmin(near[:, 0]) - .7, np.nanmax(near[:, 0]) + .7),
             ylim=(np.nanmin(near[:, 1]) - .7, np.nanmax(near[:, 1]) + .7), title=title)
    axis.legend(fontsize=8)
    figure.tight_layout()
    figure.savefig(folder / f'map_{number}.png')
    plt.close(figure)


def compare(rows, out, base='A'):
    """설정마다 기준 설정(A)과 같은 주행끼리만 짝지어 비교한 표(CSV)와 막대그래프를 저장한다.

    짝: 시나리오와 목표 순서가 같고 두 설정 모두 도착한 주행. 반복한 주행은 먼저 평균한다.
    통로를 막은 blocked는 치워질 때까지 기다린 시간이 섞이므로 도착 횟수에만 넣는다. 실물과 가상은 섞지 않는다.
    """
    out.mkdir(parents=True, exist_ok=True)
    write(out / 'all_drives.csv', rows)
    items = ('시간_s', '출렁임_제어기', '출렁임_실제', 'Jerk_RMS', '최소간격_m', '경로이탈_최대_m',
             '시간_제자리회전_s', '시간_굽은길감속_s', '시간_충돌감시_s')
    for source in sorted({r['자료'] for r in rows}):
        group = [r for r in rows if r['자료'] == source]
        labels = list(dict.fromkeys(r['설정'] for r in group))
        first = base if base in labels else labels[0]      # A가 없으면 처음 넣은 설정이 기준

        def legs(label):
            """설정 하나의 도착한 주행을 {(시나리오, 순서): [주행, ...]}로 묶는다."""
            found = {}
            for r in group:
                if r['설정'] == label and r['결과'] == '도착' and r['시나리오'] != 'blocked':
                    found.setdefault((r['시나리오'], r['순서']), []).append(r)
            return found

        def value(found, keys, k):
            """짝지은 주행의 값. 간격은 가장 작은 값, 나머지는 평균."""
            means = []
            for key in keys:
                numbers = [r[k] for r in found[key] if r[k] != '']
                if numbers:
                    means.append(min(numbers) if k == '최소간격_m' else sum(numbers) / len(numbers))
            return round(min(means) if k == '최소간격_m' else sum(means) / len(means), 3) if means else ''

        table, reference = [], legs(first)
        for label in labels:
            mine, found = [r for r in group if r['설정'] == label], legs(label)
            keys = [key for key in reference if key in found]
            line = {'설정': label, '도착/시도': f"{sum(r['결과'] == '도착' for r in mine)}/{len(mine)}",
                    '짝지은 주행': len(keys)}
            for k in items:
                line[k], line[f'{first}의 {k}'] = value(found, keys, k), value(reference, keys, k)
            table.append(line)
        write(out / f'compare_{source}.csv', table)
        shown = [line for line in table if line['설정'] != first and line['짝지은 주행']]
        if not shown:                                      # 기준과 비교할 설정이 없으면 표만 남긴다
            continue
        figure, axes = plt.subplots(3, 3, figsize=(15, 11))
        x = np.arange(len(shown))
        for axis, k in zip(axes.flat, items):
            for shift, name, color, label in ((-.2, f'{first}의 {k}', '#b5b5b5', f'기준 {first} (같은 주행)'),
                                              (.2, k, '#257de0', '해당 설정')):
                bars = axis.bar(x + shift, [line[name] or 0 for line in shown], .36, color=color, label=label)
                axis.bar_label(bars, fmt='%.3g', fontsize=7, color='#666666')
            axis.set_title(k + (' (가장 작은 값)' if k == '최소간격_m' else ' (평균)'), fontsize=10)
            axis.set_xticks(x, [f"{line['설정']}\n({line['짝지은 주행']}회)" for line in shown], fontsize=7)
            axis.spines[['top', 'right']].set_visible(False)
        axes.flat[0].legend(fontsize=8)
        figure.suptitle('같은 주행끼리 비교 - ' + ('가상 주행' if source == 'sim' else '실물 주행') + ' (괄호: 짝지은 주행 수)')
        figure.tight_layout()
        figure.savefig(out / f'compare_{source}.png')
        plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folders', nargs='+', type=pathlib.Path)
    parser.add_argument('--compare', type=pathlib.Path)
    args = parser.parse_args()
    with multiprocessing.Pool(min(6, len(args.folders))) as pool:  # 폴더를 최대 6개씩 동시에 분석한다
        everything = [row for part in pool.map(analyze, args.folders) for row in part]
    for row in everything:
        print({k: v for k, v in row.items() if v not in ('', 0, 0.0)})
    if args.compare:
        compare(everything, args.compare)

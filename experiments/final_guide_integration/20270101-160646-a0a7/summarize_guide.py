"""FAKE 실행 근거에서 제어 지연과 강제 종료를 추출한다."""

import argparse
import csv
import json
from pathlib import Path
import re


# 로그와 주입 기록은 같은 호스트 단조 시계(초)를 쓴다.
def measure(folder):
    if not (folder / 'launch.log').is_file():
        return None
    content = (folder / 'launch.log').read_text(encoding='utf-8')
    event_path = folder / 'guide_events.jsonl'
    events = [json.loads(line) for line in event_path.read_text().splitlines()] if event_path.exists() else []
    loss = re.findall(r'GUIDE user_lost .*? mono=([0-9.]+)', content)
    pause = re.findall(r'GUIDE nav_control .*? command=0 .*? mono=([0-9.]+)', content)
    ack = re.findall(r"GUIDE nav_reply .*? command=0 .*? mono=([0-9.]+) error=''", content)
    resume = re.findall(r'GUIDE nav_control .*? command=1 .*? mono=([0-9.]+)', content)
    tracked = [event['monotonic_sec'] for event in events if event['mode'] == 'tracked']

    # 같은 사례의 첫 요청·응답에 대해 알려진 구간만 기록한다.
    def elapsed(start, end):
        if start and end and float(end[0]) >= float(start[0]):
            return round(float(end[0]) - float(start[0]), 6)
        return ''

    return {
        'case': folder.name, 'loss_to_pause_sec': elapsed(loss, pause),
        'pause_to_ack_sec': elapsed(pause, ack),
        'last_tracked_input_to_resume_sec': elapsed(tracked[-1:], resume),
        'pause_requests': len(pause), 'resume_requests': len(resume),
        'forced_fake_nav_exit': int(bool(re.search(r"SIGKILL.*process\[fake_navigation_node", content))),
    }


# pytest 사례 원본 디렉터리의 심볼릭 링크는 중복 집계하지 않는다.
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pytest_dir', type=Path)
    args = parser.parse_args()
    rows = []
    for folder in sorted(args.pytest_dir.iterdir()):
        if folder.is_dir() and not folder.is_symlink():
            record = measure(folder)
            if record:
                rows.append(record)
    if rows:
        import sys
        writer = csv.DictWriter(sys.stdout, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()

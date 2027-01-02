"""검증 기준 PER-Q01의 탐지와 오탐을 사진으로 잰다. 같은 사진으로 전(YOLOE만)과 후(지갑·여권 모델 추가)를 비교한다.

사진은 take_item.py로 찍어 ~/trace_photos 아래 정해진 폴더에 넣는다.
    wp_1.0m wp_1.5m wp_2.0m : 지갑과 여권      bl_1.0m bl_1.5m bl_2.0m : 가방과 노트북
    bl_edge : 노트북을 화면 끝에 걸친 사진(오탐만 잰다)      none : 물품 없음
1) ros2 run trace_perception photo_test run --item-model ~/item_result/item_model_base.pt
2) review.csv를 열어, 상자가 엉뚱한 곳에 있는 줄의 '상자 맞음'을 0으로 고친다(marked 폴더의 사진을 보고)
3) ros2 run trace_perception photo_test report
"""
import argparse
from collections import defaultdict
import csv
from math import sqrt
from pathlib import Path
import statistics
import time

import cv2

from .detector import Detector

NEED_PHOTOS = {'1.0m': 10, '1.5m': 10, '2.0m': 20}  # 거리마다 필요한 사진 수
NEED_CLEAN = 60  # 오탐을 잴 때 필요한, 그 물품이 없는 사진 수
MIN_HIT, MAX_WRONG = 0.8, 0.1  # 합격 기준: 탐지 80% 이상, 오탐 10% 이하
IMAGE_SIZE = 704  # 로봇 영상 크기. perception.yaml과 같다
FIELDS = ['방법', '폴더', '사진', '이름', '있어야 함', '찾음', '점수', '상자 맞음']
RED, GREEN = (0, 0, 255), (0, 180, 0)  # 상자 색(파랑, 초록, 빨강 순서)


def contents(folder, bag):
    """폴더 이름으로 그 안의 사진에 어떤 물품이 있는지 알아낸다. 시험 폴더가 아니면 None."""
    if folder.startswith('wp_'):
        return {'wallet', 'passport'}
    if folder.startswith('bl_'):
        return {bag, 'laptop'}
    return set() if folder == 'none' else None


def interval(hit, total):
    """성공 비율의 95% 신뢰구간(윌슨 방식). 사진이 적을수록 범위가 넓어져 결과를 얼마나 믿을지 알 수 있다."""
    p, z = hit / total, 1.96  # 1.96은 95%에 해당하는 값
    middle = p + z * z / 2 / total
    half = z * sqrt(p * (1 - p) / total + z * z / 4 / total / total)
    return (middle - half) / (1 + z * z / total), (middle + half) / (1 + z * z / total)


def draw(image, items, present):
    """찾은 물품을 사진에 그린다. 사진에 있는 물품이면 초록, 없는 물품이면 빨강."""
    for item in items:
        x1, y1, x2, y2 = item.bbox
        color = GREEN if item.label in present else RED
        cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
        cv2.putText(image, f'{item.label} {item.confidence:.2f}', (x1, max(18, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)


def run(args):
    """사진마다 두 방법으로 물품을 찾고, 결과 표(review.csv)와 상자를 그린 사진(marked)을 남긴다."""
    names = [args.bag, 'laptop', 'wallet', 'passport']
    folders = [f for f in sorted(args.photos.glob('*/')) if contents(f.name, args.bag) is not None]
    if not folders:
        raise SystemExit(f'{args.photos}에 시험 폴더(wp_1.0m 등)가 없습니다')
    if not args.item_model.is_file():
        raise SystemExit(f'모델 파일이 없습니다: {args.item_model}')
    rows = []
    # 같은 사진을 두 방법으로 돌려야 공평하게 비교된다. '전'은 지갑·여권 모델을 비워 YOLOE로만 찾는다.
    for way, mark, model in (('전', 'before', ''), ('후', 'after', str(args.item_model))):
        detector = Detector(args.yoloe, model, args.device, IMAGE_SIZE, args.conf, args.item_conf)
        times = []  # 사진마다 걸린 시간(ms)
        for folder in folders:
            present = contents(folder.name, args.bag)
            target = args.out / 'marked' / mark / folder.name
            target.mkdir(parents=True, exist_ok=True)
            for photo in sorted(p for p in folder.iterdir() if p.suffix.lower() in ('.jpg', '.png')):
                image = cv2.imread(str(photo))
                began = time.perf_counter()
                items = detector.detect(image, names)
                times.append((time.perf_counter() - began) * 1000)
                for name in names:
                    # 같은 이름이 여러 개면 점수가 가장 높은 것 하나만 본다.
                    best = max((i for i in items if i.label == name), key=lambda i: i.confidence, default=None)
                    expected = int(name in present)
                    if expected and folder.name == 'bl_edge':
                        expected = -1  # 걸쳐 놓은 노트북은 탐지에도 오탐에도 넣지 않는다
                    # 상자가 맞는지는 일단 1로 적고, 사람이 사진을 보고 고친다.
                    found = [0, '', ''] if best is None else [1, f'{best.confidence:.2f}', 1]
                    rows.append([way, folder.name, photo.name, name, expected, *found])
                draw(image, items, present)
                cv2.imwrite(str(target / photo.name), image)
        print(f'{way}: 사진 {len(times)}장, 한 장 가운데 값 {statistics.median(times):.1f}ms')
    with (args.out / 'review.csv').open('w', newline='', encoding='utf-8-sig') as file:
        csv.writer(file).writerows([FIELDS] + rows)
    print(f"{args.out}/marked의 사진을 보고 {args.out}/review.csv의 '상자 맞음'을 고친 뒤 report를 실행하세요")


def report(args):
    """사람이 고친 review.csv를 읽어 물품마다 탐지율과 오탐율을 세고 합격인지 판정한다."""
    with (args.out / 'review.csv').open(encoding='utf-8-sig') as file:
        rows = list(csv.DictReader(file))
    # 열쇠는 (방법, 이름, 거리) 또는 (방법, 이름)이다. 처음 보는 열쇠는 0에서 시작한다.
    hit, total = defaultdict(int), defaultdict(int)  # 맞게 찾은 수, 물품이 있는 사진 수
    wrong, clean = defaultdict(int), defaultdict(int)  # 없는데 찾은 수, 물품이 없는 사진 수
    for row in rows:
        key, found = (row['방법'], row['이름']), row['찾음'] == '1'
        if row['있어야 함'] == '1':
            place = (*key, row['폴더'].split('_')[-1])  # 'wp_1.0m'에서 '1.0m'만 꺼낸다
            total[place] += 1
            hit[place] += found and row['상자 맞음'] == '1'  # 이름이 맞아도 상자가 엉뚱하면 못 찾은 것이다
        elif row['있어야 함'] == '0':
            clean[key] += 1
            wrong[key] += found
    lines = ['# PER-Q01 탐지·오탐 결과', '', '전: YOLOE만, 후: 지갑·여권은 학습한 모델', '',
             '| 방법 | 물품 | 1.0m | 1.5m | 2.0m | 2.0m 95% 구간 | 오탐 | 판정 |', '|' + '---|' * 8]
    for key in dict.fromkeys((row['방법'], row['이름']) for row in rows):  # 겹치는 것을 빼고 나온 순서대로
        cells = []
        good = clean[key] > 0 and wrong[key] / clean[key] <= MAX_WRONG  # 오탐 기준을 지켰는지
        enough = clean[key] >= NEED_CLEAN  # 사진 수가 충분한지
        for where, need in NEED_PHOTOS.items():
            h, t = hit[(*key, where)], total[(*key, where)]
            cells.append(f'{h}/{t} ({h / t:.0%})' if t else '0/0')
            good = good and t > 0 and h / t >= MIN_HIT
            enough = enough and t >= need
        # 위 반복의 마지막 값(h, t)은 2.0m의 결과다. 가장 어려운 거리라 신뢰구간도 적는다.
        low, high = interval(h, t) if t else (0, 0)
        false_rate = f' ({wrong[key] / clean[key]:.0%})' if clean[key] else ''
        judge = ('PASS' if good else 'FAIL') if enough else '판정 보류(횟수 부족)'
        lines.append(f'| {key[0]} | {key[1]} | {" | ".join(cells)} | {low:.0%}~{high:.0%} '
                     f'| {wrong[key]}/{clean[key]}{false_rate} | {judge} |')
    lines += ['', '기준: 거리마다 80% 이상, 오탐 10% 이하. 횟수는 1.0m와 1.5m 10장, 2.0m 20장, 오탐 60장']
    text = '\n'.join(lines)
    (args.out / 'report.md').write_text(text + '\n', encoding='utf-8')
    print(text)


def main():
    """명령에 적은 설정을 읽고 run이나 report를 실행한다."""
    parser = argparse.ArgumentParser(description='사진으로 탐지와 오탐 재기')
    parser.add_argument('step', choices=['run', 'report'])
    parser.add_argument('--photos', type=Path, default='~/trace_photos', help='시험 사진 폴더')
    parser.add_argument('--out', type=Path, default='~/trace_result/photo', help='결과를 남길 폴더')
    parser.add_argument('--item-model', type=Path, default='~/item_result/item_model_base.pt')
    parser.add_argument('--yoloe', default='yoloe-26s-seg.pt')
    parser.add_argument('--bag', default='backpack', help='시험에 쓰는 가방의 이름')
    parser.add_argument('--conf', type=float, default=0.25, help='YOLOE 점수 기준(perception.yaml과 같다)')
    parser.add_argument('--item-conf', type=float, default=0.55, help='지갑·여권 모델 점수 기준(위와 같다)')
    parser.add_argument('--device', default='', help='비우면 GPU가 있으면 GPU, 없으면 CPU')
    args = parser.parse_args()
    # ~를 홈 폴더로 바꾼다.
    args.photos, args.out = args.photos.expanduser(), args.out.expanduser()
    args.item_model = args.item_model.expanduser()
    args.out.mkdir(parents=True, exist_ok=True)
    run(args) if args.step == 'run' else report(args)


if __name__ == '__main__':
    main()

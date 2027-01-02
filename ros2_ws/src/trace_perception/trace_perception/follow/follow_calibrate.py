"""웹캠에서 사람까지의 거리 환산값을 잰다. 로봇에 웹캠을 단 높이와 각도가 바뀌면 다시 잰다.

사용법: ros2 run trace_perception follow_calibrate --device 0
바닥에 1m, 2m, 3m를 표시하고, 화면의 안내에 따라 한 명이 차례로 선다.
"""
import argparse
import statistics
import time

import cv2
import numpy as np

from .follow_logic import MIN_INVERSE
from .person_finder import PersonFinder

RED, GREEN, WHITE = (0, 0, 255), (0, 180, 0), (255, 255, 255)  # 화면 글자와 상자 색(파랑, 초록, 빨강 순서)


def fit(ratios, distances):
    """상자 값(ratios)과 실제 거리를 잇는 직선을 구한다. 기울기, 절편, 가장 큰 오차(m)를 돌려준다."""
    # 상자 크기는 거리의 역수(1/m)와 직선 관계라서, 거리 대신 역수로 직선을 구한다.
    slope, offset = np.polyfit(ratios, [1.0 / distance for distance in distances], 1)
    # 구한 직선으로 거리를 다시 계산해 실제 거리와 비교한다.
    guesses = [1.0 / max(slope * ratio + offset, MIN_INVERSE) for ratio in ratios]
    return float(slope), float(offset), max(abs(guess - real) for guess, real in zip(guesses, distances))


def measure(camera, finder, distance, ready, seconds):
    """한 거리에서 몇 초 동안 재고, 상자 높이와 발 위치의 가운데 값을 돌려준다. 영상 높이를 1로 본 값이다."""
    heights, bottoms = [], []
    start = time.monotonic()
    while (passed := time.monotonic() - start) < ready + seconds:
        ok, image = camera.read()
        if not ok:
            raise SystemExit('웹캠 영상이 끊겼습니다')
        people = finder.find(image)
        recording = passed >= ready  # 처음 ready초는 자리로 가는 시간이라 재지 않는다
        if recording and len(people) == 1:  # 여러 명이면 누구를 재는지 알 수 없어 뺀다
            _, top, _, bottom = people[0].bbox
            heights.append((bottom - top) / image.shape[0])
            bottoms.append(bottom / image.shape[0])
        # 지금 무엇을 하는지 화면에 보여 준다.
        for person in people:
            cv2.rectangle(image, person.bbox[:2], person.bbox[2:], GREEN, 3)
        text = f'{distance:g}m  REC {len(heights)}' if recording else f'{distance:g}m  ready {ready - passed:.0f}'
        cv2.putText(image, text, (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.8, RED if recording else WHITE, 4)
        cv2.imshow('follow calibrate', image)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            raise SystemExit('그만두었습니다')
    if len(heights) < 5:  # 너무 적으면 우연히 튄 값 하나에 결과가 흔들린다
        raise SystemExit(f'{distance:g}m에서 사람 한 명이 보인 영상이 너무 적습니다({len(heights)}장)')
    # 평균 대신 가운데 값을 쓴다. 상자가 한두 번 크게 틀려도 영향이 작다.
    return statistics.median(heights), statistics.median(bottoms)


def main():
    """거리마다 재고, 오차가 더 작은 방법을 골라 follow.yaml에 넣을 값을 알려 준다."""
    parser = argparse.ArgumentParser(description='사람까지의 거리 환산값 재기')
    parser.add_argument('--device', type=int, default=0, help='웹캠 번호')
    parser.add_argument('--distances', type=float, nargs='+', default=[1.0, 2.0, 3.0], help='사람이 설 거리(m)')
    parser.add_argument('--ready', type=float, default=10.0, help='자리로 갈 시간(초)')
    parser.add_argument('--seconds', type=float, default=4.0, help='거리마다 잴 시간(초)')
    parser.add_argument('--weights', default='yolo26n.pt', help='사람 찾기 모델')
    args = parser.parse_args()

    camera = cv2.VideoCapture(args.device)
    if not camera.isOpened():
        raise SystemExit(f'{args.device}번 웹캠을 열지 못했습니다')
    # 크기 640과 점수 0.5는 follow.yaml과 같다. 누구인지는 필요 없어 특징 모델은 쓰지 않는다.
    finder = PersonFinder(args.weights, '', '', 640, 0.5, use_reid=False)
    rows = []  # 거리마다 (상자 높이, 발 위치)
    for distance in args.distances:
        print(f'{distance:g}m에 서 주세요')
        rows.append(measure(camera, finder, distance, args.ready, args.seconds))
        print(f'  상자 높이 {rows[-1][0]:.3f}, 발 위치 {rows[-1][1]:.3f} (영상 높이를 1로 본 값)')
    camera.release()
    cv2.destroyAllWindows()

    # 상자 높이와 발 위치 두 가지로 직선을 구해 본다.
    results = {}
    for name, values in zip(('height', 'bottom'), zip(*rows)):
        if max(values) - min(values) < 0.03:  # 거리가 달라도 값이 거의 같으면 구분할 수 없다
            print(f'{name}: 거리가 달라도 값이 거의 같아 쓸 수 없습니다(몸이나 발이 화면에서 잘렸을 수 있음)')
            continue
        results[name] = fit(values, args.distances)
        print(f'{name}: 가장 큰 오차 {results[name][2]:.2f}m')
    if not results:
        raise SystemExit('둘 다 쓸 수 없습니다. 웹캠을 위로 기울이거나 더 높이 달고 다시 재세요')
    # 가장 큰 오차가 더 작은 쪽을 고른다.
    best = min(results, key=lambda name: results[name][2])
    slope, offset, error = results[best]
    print('\nconfig/follow.yaml에 넣을 값:')
    print(f'    distance_by: "{best}"\n    distance_slope: {slope:.4f}\n    distance_offset: {offset:.4f}')
    if error > 0.5:  # 멈춤(3m)과 재출발(2.5m) 기준의 차이가 0.5m라서 이보다 크면 구분이 안 된다
        print('오차가 0.5m보다 큽니다. 웹캠 각도를 바꾸고 다시 재는 것이 좋습니다')


if __name__ == '__main__':
    main()

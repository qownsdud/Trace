"""영상 한 장에서 찾은 물품들의 거리와 지도 좌표를 한 번에 구한다.

순서: detections.py로 물품의 Depth 재기 → localization.py로 카메라 좌표를 지도 좌표로 옮기기
"""
import cv2

from .detections import measure_detection


def localize_batch(frame, boxes, transforms):
    """상자마다 결과 하나를 넣은 순서대로 돌려준다. 못 구한 값은 None이고 reason에 이유가 있다.

    frame: FrameBuilder가 만든 컬러·Depth 한 쌍, boxes: 원본 컬러 영상의 상자 (x1, y1, x2, y2)들
    """
    # 모든 물품이 같은 사진에 있으므로 사진을 찍은 순간의 로봇 위치는 한 번만 조회한다.
    capture_tf = transforms.at_capture(frame.metadata['frame'], frame.depth_stamp)
    results = []
    for box in boxes:
        result = {'xyz_m': None, 'distance_m': None, 'map_xyz_m': None}
        results.append(result)  # 실패해도 자리를 남겨 순서가 어긋나지 않게 한다
        try:
            xyz, distance, reason = measure_detection(frame, box)
        except (ValueError, cv2.error) as error:  # 한 물품이 잘못돼도 다음 물품은 계속한다
            result['reason'] = str(error)
            continue
        if xyz is not None:
            _, map_xyz, reason = transforms.locate(xyz, capture_tf)
            result.update(xyz_m=xyz, distance_m=distance, map_xyz_m=map_xyz)
        result['reason'] = reason
    return results

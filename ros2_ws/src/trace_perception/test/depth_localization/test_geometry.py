# 카메라·로봇 없이 픽셀, 주어진 깊이 배열, 보정값으로 중심점·거리·역투영 계산을 검증한다.
from math import floor
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from geometry import Calibration, bbox_center, measure, valid_depth


@pytest.mark.parametrize(("bbox", "center", "pixel"), [
    ((1, 2, 4, 7), (2.5, 4.5), (2, 4)),
    ((1, 2, 5, 8), (3.0, 5.0), (3, 5)),
    ((9, 7, 10, 8), (9.5, 7.5), (9, 7)),
    ((0, 0, 10, 8), (5.0, 4.0), (5, 4)),
    ((0.25, 1.5, 3.25, 4.75), (1.75, 3.125), (1, 3)),
])
def test_bbox_center_and_containing_rgb_pixel(bbox, center, pixel):
    # 홀수·짝수·한 픽셀 상자와 소수 경계에서 정확한 중심과 포함 픽셀이 나오는지 본다.
    actual = bbox_center(bbox, width=10, height=8)
    assert actual == center
    assert tuple(map(floor, actual)) == pixel


@pytest.mark.parametrize("bbox", [
    None, (0, 1, 2), (0, 1, 2, 3, 4), ("0", 0, 1, 1),
    (False, 0, 1, 1), (float("nan"), 0, 1, 1),
    (0, 0, float("inf"), 1), (0, 0, 0, 1), (0, 2, 1, 1),
    (-0.1, 0, 1, 1), (0, 0, 10.1, 8), (0, 0, 10, 8.1),
])
def test_bbox_center_rejects_invalid_boxes(bbox):
    # 경계가 뒤집히거나 영상 밖에 있는 등 잘못된 상자는 계산 전에 거부한다.
    with pytest.raises(ValueError):
        bbox_center(bbox, width=10, height=8)


@pytest.mark.parametrize(("width", "height"), [(0, 8), (10, -1), (10.0, 8), (True, 8)])
def test_bbox_center_rejects_invalid_image_dimensions(width, height):
    # 0, 음수, 실수 등 잘못된 영상 크기는 상자가 멀쩡해도 허용하지 않는다.
    with pytest.raises(ValueError):
        bbox_center((0, 0, 1, 1), width=width, height=height)


def test_center_distance_uses_median_and_millimeter_conversion():
    # 중심 픽셀 값과 주변의 대표 깊이를 구분하고, 대표 깊이가 미터로 변환되는지 확인한다.
    depth = np.array([[0, 2000, 65535], [2000, 9000, 15000], [1999, 2000, 100]])
    result = measure(depth, valid_depth(depth, 200, 10000), 1, 1, 1, (0, 0))
    assert result["pixel_mm"] == 9000
    assert result["median_mm"] == 2000
    assert result["samples"] == 5
    assert result["xyz_m"] == [0, 0, 2]
    assert result["distance_m"] == 2


def test_corner_window_and_off_axis_distance():
    # 모서리의 잘린 창을 사용하고, 광축 바깥의 직선거리가 깊이 Z보다 큰지 확인한다.
    depth = np.array([[0, 2000, 8000], [1000, 3000, 8000], [8000, 8000, 8000]])
    result = measure(depth, valid_depth(depth, 200, 10000), 0, 0, 1, (-0.3, 0.4))
    assert result["pixel_mm"] is None
    assert result["samples"] == 3
    assert result["xyz_m"] == pytest.approx([-0.6, 0.8, 2])
    assert result["distance_m"] == pytest.approx(5 ** 0.5)


def test_no_valid_samples_and_out_of_bounds():
    # 유효 깊이가 없으면 결과를 비우고, 영상 밖 클릭은 오류가 되는지 확인한다.
    depth = np.zeros((2, 2), dtype=np.uint16)
    valid = valid_depth(depth, 200, 10000)
    assert measure(depth, valid, 0, 0, 2, (0, 0))["distance_m"] is None
    with pytest.raises(ValueError):
        measure(depth, valid, -1, 0, 2, (0, 0))


@pytest.mark.parametrize("model", ["plumb_bob", "equidistant"])
def test_raw_distorted_pixel_recovers_optical_ray(model):
    # 왜곡을 넣어 만든 픽셀이 보정 후 기대한 3D 광선 방향을 되찾는지 확인한다.
    k = np.array([[564.6177368, 0, 348.7132568], [0, 564.6177368, 350.1556091], [0, 0, 1]])
    d = np.array([0.18, -0.025, 0.001, 0.002])
    point = np.array([[[0.25, -0.35, 1.0]]])
    rotation = translation = np.zeros(3)
    project = cv2.fisheye.projectPoints if model == "equidistant" else cv2.projectPoints
    image, _ = project(point, rotation, translation, k, d)
    info = SimpleNamespace(
        width=704, height=704, header=SimpleNamespace(frame_id="optical"),
        k=k.ravel(), d=d, distortion_model=model, binning_x=0, binning_y=0,
        roi=SimpleNamespace(x_offset=0, y_offset=0, width=0, height=0),
    )
    calibration = Calibration(info)
    assert calibration.ray(*image[0, 0]) == pytest.approx((0.25, -0.35), abs=1e-6)


def test_detection_bbox_and_mask_select_the_same_valid_depth():
    # 같은 영역을 BBox와 마스크로 표현해도 기존 방식의 유효 깊이가 일치해야 한다.
    from detections import measure_detection

    depth = np.array([[9000, 9000, 9000], [0, 2000, 2500], [65535, 3000, 15000]])
    valid = valid_depth(depth, 200, 10000)
    bbox = {"bbox": [0, 1, 3, 3]}
    mask = {"mask": [[0, 0, 0], [1, 1, 1], [1, 1, 1]]}
    for region in (bbox, mask):
        result = measure_detection(depth, valid, depth.shape, None, region, lambda u, v: (0, 0))
        assert result["pixel"] == [1, 1]
        assert result["samples"] == 3
        assert result["median_mm"] == 2500
        assert result["distance_m"] == 2.5


def test_bbox_depth_filters_invalid_values_and_projects_through_an_inlier():
    # 중심값이 배경이어도 유효한 물체 깊이가 우세하면 그 깊이와 픽셀로 좌표를 계산한다.
    from detections import measure_detection

    depth = np.full((7, 7), 1000.0)
    depth[3, 3] = 3000  # The geometric center is on the background.
    depth[3, 2] = 3000
    depth[2, 2:7] = [0, np.nan, np.inf, 199, 10001]
    result = measure_detection(
        depth, valid_depth(depth, 200, 10000), depth.shape, None,
        {"bbox": [0, 0, 7, 7]}, lambda u, v: (u / 10, v / 10), center_radius=2,
    )
    assert result["depth_status"] == "ok"
    assert result["valid_samples"] == 21
    assert result["samples"] == 19
    assert result["median_mm"] == 1000
    assert result["pixel"] == [4, 3]
    assert result["xyz_m"] == pytest.approx([0.4, 0.3, 1.0])


@pytest.mark.parametrize(("depths", "status"), [
    ([1000, 1005, 1010, 1015], "ok"),
    ([1000, 1010, 3000, 3010], "ambiguous_depth"),
    ([1000, 0, 1010, 0], "insufficient_samples"),
    ([0, np.nan, np.inf, 10001], "insufficient_samples"),
])
def test_bbox_depth_clips_to_small_box_at_image_boundary(depths, status):
    # 경계의 작은 상자에서 바깥 배경을 제외하고, 부족한 표본과 깊이 혼재를 구별한다.
    from detections import measure_detection

    depth = np.full((4, 4), 3000.0)
    depth[2:, 2:] = np.reshape(depths, (2, 2))
    result = measure_detection(
        depth, valid_depth(depth, 200, 10000), depth.shape, None,
        {"bbox": [2, 2, 4, 4]}, lambda u, v: (0, 0), center_radius=2,
    )
    assert result["depth_status"] == status
    if status == "ok":
        assert result["samples"] == 4
        assert result["median_mm"] == 1007.5
        assert result["pixel"] == [3, 3]
    else:
        assert all(result[key] is None for key in ("pixel", "median_mm", "xyz_m", "distance_m"))


def test_bbox_depth_uses_aligned_sampling_center_and_configured_radius():
    # 픽셀 위치를 옮기는 보정표를 넣어 정렬 후 중심과 지정 반경이 적용되는지 확인한다.
    from detections import measure_detection

    depth = np.full((7, 7), 3000)
    depth[1:4, 1:4] = 1000
    map_y, map_x = np.indices(depth.shape, dtype=np.float32)
    result = measure_detection(
        depth, valid_depth(depth, 200, 10000), depth.shape, (map_x + 1, map_y + 1),
        {"bbox": [1, 1, 6, 6]}, lambda u, v: (0, 0), center_radius=1,
    )
    assert result["pixel"] == [2, 2]
    assert result["samples"] == 9
    assert result["median_mm"] == 1000

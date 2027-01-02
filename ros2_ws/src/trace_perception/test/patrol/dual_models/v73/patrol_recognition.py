"""TRACE 순찰 물품 인식 모듈.

V7.3 탐지 및 공간 필터 재사용.
좌표 산출 노드와 로봇 주행은 통합 담당 영역이다.
"""

from pathlib import Path

import yaml
from ultralytics import YOLO, YOLOE

import verify_dual_patrol as dual

from verify_dual_patrol_v73_final import (
    infer_masks,
    filtered,
    MapGuard,
)


class PatrolRecognition:

    def __init__(
        self,
        general_weights,
        specialist_weights,
        classes=None,
        device="cpu",
    ):
        if classes is None:
            classes = (
                Path(__file__).parent
                / "classes_patrol_v7_no_robot.yaml"
            )

        self.prompts = yaml.safe_load(
            Path(classes).read_text(encoding="utf-8-sig")
        )

        self.device = device

        self.general = YOLOE(str(general_weights))
        self.general.set_classes(list(self.prompts))

        self.specialist = YOLO(str(specialist_weights))

    def detect(self, image):
        """BGR 영상에서 물품 후보와 분할 마스크를 반환한다."""

        general, _ = infer_masks(
            self.general,
            image,
            "general",
            self.device,
            self.prompts,
        )

        specialist, _ = infer_masks(
            self.specialist,
            image,
            "specialist",
            self.device,
        )

        targets = [
            item for item in general
            if item["item_key"] != "__dock__"
        ]

        fused, merges = dual.fuse(
            targets,
            specialist,
        )

        fused.extend(
            dict(item) for item in general
            if item["item_key"] == "__dock__"
        )

        return {
            "general": general,
            "specialist": specialist,
            "fused": fused,
            "merges": merges,
        }

    def apply_filters(
        self,
        detections,
        depth,
        image,
        K,
        G,
        fit,
        Tmap,
        guard,
        reference=None,
    ):
        """외부에서 전달한 RGB-D·TF·지도 정보로 공간 필터를 적용한다."""

        return filtered(
            detections["fused"],
            detections["general"],
            depth,
            image,
            K,
            G,
            fit,
            Tmap,
            guard,
            reference,
        )

"""사람을 찾고, 그 사람의 옷차림을 숫자(특징)로 바꾼다.

YOLO26n       : 영상에서 사람 찾기
yolo26n-reid  : 잘라 낸 사람 사진을 특징으로 바꾸기. 같은 사람이면 특징이 비슷하다
"""
import hashlib
from pathlib import Path
import urllib.request

import cv2
import numpy as np

from .follow_logic import Person

PERSON = 0  # YOLO가 배운 이름 가운데 사람의 번호
REID_URL = 'https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n-reid.onnx'
REID_SHA256 = '8529c383197ae4c468eda535d1b165f8b4162cf17bf5fbcff49c7cb6455bc0bb'  # 원본 파일인지 확인하는 값
REID_SIZE = 448  # 이 모델이 배운 사진 크기. 다른 크기를 넣으면 안 된다


def prepare_reid(path):
    """특징 모델 파일이 없으면 한 번 내려받고, 원본과 같은지 확인한다."""
    path = Path(path).expanduser()
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        # 다른 이름으로 받은 뒤 이름을 바꾼다. 받다가 끊긴 파일을 완성된 것으로 착각하지 않게 한다.
        part = path.with_suffix('.part')
        urllib.request.urlretrieve(REID_URL, part)
        part.replace(path)
    if hashlib.sha256(path.read_bytes()).hexdigest() != REID_SHA256:
        raise ValueError(f'{path} 파일이 원본과 다릅니다. 지우고 다시 켜세요')
    return str(path)


class PersonFinder:
    """사람 찾기 모델과 특징 모델을 함께 다룬다."""

    def __init__(self, person_weights, reid_weights, device, image_size, confidence, use_reid):
        """모델을 불러온다. use_reid가 False면 사람 찾기만 준비한다."""
        # 불러오는 데 오래 걸려서, 모델을 쓰지 않는 시험에서는 읽지 않도록 파일 맨 위가 아니라 여기에 둔다.
        from ultralytics import YOLO
        # classes: 사람만 찾는다. device가 비어 있으면 None을 넣어 GPU가 있는지 알아서 고르게 한다.
        self.options = {'classes': [PERSON], 'imgsz': image_size, 'conf': confidence,
                        'device': device or None, 'verbose': False}
        self.detector = YOLO(person_weights)
        # 첫 실행은 준비 때문에 느리다. 실제 영상이 늦지 않게 검은 그림으로 미리 한 번 돌린다.
        blank = np.zeros((image_size, image_size, 3), np.uint8)
        self.find(blank)
        if use_reid:
            import onnxruntime  # 구분을 끄면(reid:=false) 설치하지 않아도 되게 여기에 둔다
            self.session = onnxruntime.InferenceSession(prepare_reid(reid_weights),
                                                        providers=['CPUExecutionProvider'])
            self.feature(blank, (0, 0, image_size, image_size))

    def find(self, image):
        """영상에서 사람을 모두 찾아 Person 목록으로 돌려준다."""
        height, width = image.shape[:2]
        people = []
        for box in self.detector.predict(image, **self.options)[0].boxes:  # 영상이 한 장이라 첫 결과만 꺼낸다
            x1, y1, x2, y2 = (int(edge) for edge in box.xyxy[0].tolist())
            bbox = max(0, x1), max(0, y1), min(width, x2), min(height, y2)  # 영상 밖으로 나간 부분은 자른다
            if bbox[0] < bbox[2] and bbox[1] < bbox[3]:  # 넓이가 없는 상자는 버린다
                people.append(Person(bbox, float(box.conf)))
        return people

    def feature(self, image, bbox):
        """사람 한 명을 잘라 길이가 1인 특징으로 바꾼다."""
        x1, y1, x2, y2 = bbox
        crop = cv2.resize(image[y1:y2, x1:x2], (REID_SIZE, REID_SIZE))
        # 모델이 배운 모양으로 바꾼다: 색 순서는 RGB, 값은 0~1, 축은 (장수, 색, 높이, 너비)
        crop = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)
        batch = (crop.astype(np.float32) / 255).transpose(2, 0, 1)[None]
        vector = self.session.run(None, {'images': batch})[0].ravel()
        # 길이를 1로 맞추면 두 특징을 곱해서 더한 값이 닮은 정도가 된다. 1e-9는 0으로 나누는 것을 막는다.
        return vector / (np.linalg.norm(vector) + 1e-9)

"""모델 두 개를 불러오고, 찾을 이름에 맞는 모델만 실행한다.

YOLOE-26s : 이름을 글자로 넣으면 학습하지 않은 물건도 찾는다(가방, 노트북 등)
YOLO26s   : 지갑과 여권 사진으로 직접 학습했다. YOLOE가 이 두 물건을 잘 못 찾아서 더했다
"""
import numpy as np

from .mode_logic import Item


def head_word(name):
    """이름에서 물건을 뜻하는 마지막 낱말을 꺼낸다. 'black wallet'과 'black_wallet'은 'wallet'이 된다."""
    words = name.lower().replace('_', ' ').split()
    return words[-1] if words else ''


class Detector:
    """모델 두 개를 하나처럼 쓰게 해 준다. 노드는 detect()만 부르면 된다."""

    def __init__(self, yoloe_weights, finetuned_weights, device, image_size, confidence, finetuned_confidence):
        """모델 파일을 불러온다. finetuned_weights가 비어 있으면 YOLOE만 쓴다."""
        # 불러오는 데 오래 걸려서, 모델을 쓰지 않는 시험에서는 읽지 않도록 파일 맨 위가 아니라 여기에 둔다.
        from ultralytics import YOLO, YOLOE
        # 두 모델에 함께 쓰는 실행 설정. device가 비어 있으면 None을 넣어 GPU가 있는지 알아서 고르게 한다.
        self.options = {'imgsz': image_size, 'conf': confidence, 'device': device or None, 'verbose': False}
        # 같은 0.5점이라도 모델마다 뜻이 달라서 점수 기준만 따로 둔다.
        self.finetuned_options = {**self.options, 'conf': finetuned_confidence}
        self.yoloe = YOLOE(yoloe_weights)
        self.finetuned = YOLO(finetuned_weights) if finetuned_weights else None
        # 학습한 모델이 아는 물건의 낱말(wallet, passport). 모델이 없으면 비어 있어 모두 YOLOE로 간다.
        self.learned = {head_word(name) for name in self.finetuned.names.values()} if self.finetuned else set()
        self.text_features = {}  # 이름 목록마다 계산한 글자 특징. 한 번 계산하면 다시 쓴다
        self.current_names = None  # 지금 YOLOE에 넣어 둔 이름
        # 첫 실행은 준비 때문에 느리다. 실제 영상이 늦지 않게 검은 그림으로 미리 한 번 돌린다.
        blank = np.zeros((image_size, image_size, 3), np.uint8)
        self._run_yoloe(blank, ['bag'])
        if self.finetuned:
            self.finetuned.predict(blank, **self.finetuned_options)

    def detect(self, image, names):
        """영상에서 names에 있는 물품만 찾아 Item 목록으로 돌려준다. 좌표는 아직 비어 있다."""
        # 학습한 모델이 아는 물건과 모르는 물건으로 나눈다.
        special = [name for name in names if head_word(name) in self.learned]
        general = [name for name in names if head_word(name) not in self.learned]
        items = []
        # 찾을 물건이 없는 모델은 실행하지 않아 시간을 아낀다.
        if general:
            items += self._run_yoloe(image, general)
        if special:
            items += self._run_finetuned(image, special)
        return items

    def _run_yoloe(self, image, names):
        """YOLOE에 찾을 이름을 넣고 실행한다."""
        key = tuple(names)  # 목록(list)은 사전의 열쇠로 쓸 수 없어 tuple로 바꾼다
        if key != self.current_names:  # 이름이 바뀔 때만 다시 넣는다
            if key not in self.text_features:
                self.text_features[key] = self.yoloe.get_text_pe(names)  # 글자를 모델이 아는 숫자로 바꾼다
            self.yoloe.set_classes(names, self.text_features[key])
            self.current_names = key
        result = self.yoloe.predict(image, **self.options)[0]  # 영상이 한 장이라 첫 결과만 꺼낸다
        return self._to_items(result, lambda number: names[number])  # 모델이 답한 번호를 이름으로 바꾼다

    def _run_finetuned(self, image, names):
        """지갑·여권 모델을 실행한다."""
        # 모델이 답한 이름(black_wallet)을 관제가 요청한 이름(wallet)으로 바꾸는 표
        wanted = {head_word(name): name for name in names}
        result = self.finetuned.predict(image, **self.finetuned_options)[0]
        # 지갑만 찾으라고 했는데 여권이 나오면 표에 없어 None이 되고, _to_items에서 빠진다.
        return self._to_items(result, lambda number: wanted.get(head_word(self.finetuned.names[number])))

    @staticmethod
    def _to_items(result, name_of):
        """모델의 결과를 Item 목록으로 바꾼다. name_of는 번호를 이름으로 바꾸는 함수다."""
        height, width = result.orig_shape
        # YOLOE는 상자와 함께 물품의 모양(마스크)도 준다. 지갑·여권 모델은 상자만 준다.
        masks = result.masks.data.cpu().numpy() > 0 if result.masks is not None else None
        items = []
        for index, box in enumerate(result.boxes):
            label = name_of(int(box.cls))
            if label is None:  # 찾으라고 하지 않은 물건
                continue
            left, top, right, bottom = box.xyxy[0].tolist()
            # 좌표 계산 코드가 정수 상자만 받는다. 왼쪽 위는 내리고 오른쪽 아래는 올려 물품이 잘리지 않게 하고,
            # 영상 밖으로 나간 부분은 영상 끝에 맞춘다.
            bbox = (max(0, int(left)), max(0, int(top)),
                    min(width, int(np.ceil(right))), min(height, int(np.ceil(bottom))))
            if bbox[0] < bbox[2] and bbox[1] < bbox[3]:  # 넓이가 없는 상자는 버린다
                mask = None if masks is None else masks[index]
                # 모델에 넣은 크기와 영상 크기가 다르면 마스크를 버리고 상자로 대신한다.
                if mask is not None and mask.shape != (height, width):
                    mask = None
                items.append(Item(label, float(box.conf), bbox, mask=mask))
        return items

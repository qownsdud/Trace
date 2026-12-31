"""모델 두 개를 불러오고, 찾을 이름에 맞는 모델만 실행한다."""
import numpy as np

from .mode_logic import Item


def head_word(name):
    """'black wallet'이나 'black_wallet'에서 물건을 뜻하는 마지막 낱말 'wallet'을 꺼낸다."""
    words = name.lower().replace('_', ' ').split()
    return words[-1] if words else ''


class Detector:
    """YOLOE-26s(이름으로 찾기)와 YOLO26s(지갑·여권)를 함께 다룬다."""

    def __init__(self, yoloe_weights, finetuned_weights, device, image_size, confidence):
        # 불러오는 데 오래 걸려서, 모델을 쓰지 않는 시험에서는 읽지 않도록 여기서 부른다.
        from ultralytics import YOLO, YOLOE
        self.options = dict(imgsz=image_size, conf=confidence, device=device or None, verbose=False)
        self.yoloe = YOLOE(yoloe_weights)
        self.finetuned = YOLO(finetuned_weights) if finetuned_weights else None
        self.text_features = {}  # 이름 목록마다 한 번 계산한 글자 특징을 다시 쓴다
        self.current_names = None  # 지금 YOLOE에 넣어 둔 이름
        # 첫 실행은 느리므로 빈 그림으로 미리 한 번 돌린다.
        blank = np.zeros((image_size, image_size, 3), np.uint8)
        self._run_yoloe(blank, ['bag'])
        if self.finetuned:
            self.finetuned.predict(blank, **self.options)

    def detect(self, image, names):
        """영상에서 names에 있는 물품만 찾아 Item 목록으로 돌려준다."""
        # 파인튜닝 모델이 배운 물건인지 이름의 마지막 낱말로 나눈다.
        learned = {head_word(name) for name in self.finetuned.names.values()} if self.finetuned else set()
        special = [name for name in names if head_word(name) in learned]
        general = [name for name in names if head_word(name) not in learned]
        items = []
        if general:
            items += self._run_yoloe(image, general)
        if special:
            items += self._run_finetuned(image, special)
        return items

    def _run_yoloe(self, image, names):
        key = tuple(names)
        if key != self.current_names:
            if key not in self.text_features:
                self.text_features[key] = self.yoloe.get_text_pe(list(names))
            self.yoloe.set_classes(list(names), self.text_features[key])
            self.current_names = key
        result = self.yoloe.predict(image, **self.options)[0]
        return self._to_items(result, lambda class_id: names[class_id])

    def _run_finetuned(self, image, names):
        # 모델의 이름(예: black_wallet)을 요청한 이름(예: wallet)으로 바꿔 돌려준다.
        wanted = {head_word(name): name for name in names}
        result = self.finetuned.predict(image, **self.options)[0]
        return self._to_items(result, lambda class_id: wanted.get(head_word(self.finetuned.names[class_id])))

    @staticmethod
    def _to_items(result, name_of):
        height, width = result.orig_shape
        items = []
        for box in result.boxes:
            label = name_of(int(box.cls))
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            # 좌표 계산 코드가 정수 상자를 받으므로 영상 안의 정수로 맞춘다.
            bbox = (max(0, int(x1)), max(0, int(y1)), min(width, int(np.ceil(x2))), min(height, int(np.ceil(y2))))
            if label is not None and bbox[0] < bbox[2] and bbox[1] < bbox[3]:
                items.append(Item(label, float(box.conf), bbox))
        return items

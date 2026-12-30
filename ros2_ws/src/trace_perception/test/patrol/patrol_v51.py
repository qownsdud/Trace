import numpy as np


BLACKLIST = set("""
floor,wall,ceiling,dance floor,kitchen floor,
glass floor,glass wall,atrium,courtyard,
illuminate,flash,gym,warehouse,basement,
car dealership,clothing store,hardware store,
physics laboratory,server room,supermarket,
facility,modern,remove,air conditioning,
ballroom,boardwalk,airport,living space,
press room,terminal,shoe,dress shoe
""".replace("\n", "").split(","))

PERSON = {
    "person", "professional", "fashion designer",
    "man", "woman", "human", "boy", "girl",
    "child", "pedestrian", "hand", "arm", "leg"
}

BLACKLIST.update({
    "chair", "office chair", "table", "desk",
    "table leg", "chair leg", "robot",
    "mobile robot", "turtlebot", "cabinet",
    "door", "sofa", "bench", "shelf"
})

BLACKLIST.update({
    "tape", "floor tape", "marking tape",
    "adhesive tape", "masking tape", "duct tape",
    "electrical tape", "chair wheel", "caster",
    "caster wheel", "castor", "castor wheel",
    "chair caster", "office chair wheel", "wheel"
})

EDGE = {
    "carpet", "office desk", "doormat",
    "heliport", "catwalk", "yoga mat"
}


def area(box):
    x1, y1, x2, y2 = box
    return (x2 - x1) * (y2 - y1)


def overlap(a, b):
    w = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    return w * h / max(1, area(a))


def ground_state(depth, mask, K, T):
    # Depth 픽셀을 바닥 기준 3D 높이로 변환
    y, x = np.where(mask)

    if len(x) < 10:
        return "HOLD_DEPTH"

    d = depth[y, x]
    bottom = y >= np.quantile(y, 0.7)
    valid = np.isfinite(d) & (d >= 0.2) & (d <= 4.0)

    if (valid.mean() < 0.5
            or valid[bottom].mean() < 0.5
            or np.sum(valid & bottom) < 6):
        return "HOLD_DEPTH"

    x, y, d = x[valid], y[valid], d[valid]
    bottom = bottom[valid]

    X = (x - K[0, 2]) * d / K[0, 0]
    Y = (y - K[1, 2]) * d / K[1, 1]

    z = (T[2, 0] * X + T[2, 1] * Y
         + T[2, 2] * d + T[2, 3])

    low = np.quantile(z[bottom], 0.2)
    high = np.quantile(z, 0.9)

    if low > 0.10:
        return "ELEVATED"

    if low < -0.03 or low > 0.05 or high < 0.005:
        return "HOLD_HEIGHT"

    return "GROUND"


def depth_range(depth, mask):
    d = depth[mask]
    d = d[np.isfinite(d) & (d >= 0.2) & (d <= 4.0)]

    if len(d) < 10:
        return None

    return np.quantile(d, [0.1, 0.9])


def person_state(depth, obj, persons):
    h, w = depth.shape
    state = "CLEAR"

    for person in persons:
        x1, y1, x2, y2 = person["box"]
        box = (x1-w*.05, y1-h*.05, x2+w*.05, y2+h*.05)

        if overlap(obj["box"], box) < 0.05:
            continue

        a = depth_range(depth, obj["mask"])
        b = depth_range(depth, person["mask"])

        if a is None or b is None:
            return "HOLD_PERSON"

        gap = max(0, a[0]-b[1], b[0]-a[1])

        if gap <= 0.25:
            return "HOLD_PERSON"

        state = "REVIEW_PERSON"

    return state


def detect(model, rgb, depth, K, T, device="cpu", wall_check=None):
    # depth: m 단위, RGB와 정렬된 영상
    # K: 카메라 내부 파라미터
    # T: 카메라에서 바닥 기준 좌표계로 변환하는 행렬
    if rgb.shape[:2] != depth.shape:
        raise ValueError("RGB-Depth alignment required")

    result = model.predict(
        rgb, conf=0.25, imgsz=640,
        retina_masks=True, device=device, verbose=False
    )[0]

    if result.masks is None:
        return []

    masks = result.masks.data.cpu().numpy() > 0.5
    objects = []

    for box, mask in zip(result.boxes, masks):
        objects.append({
            "name": result.names[int(box.cls.item())].lower(),
            "box": tuple(box.xyxy[0].tolist()),
            "conf": float(box.conf.item()),
            "mask": mask,
            "state": "PENDING"
        })

    persons = [o for o in objects if o["name"] in PERSON]
    h, w = depth.shape
    kept = []

    for obj in sorted(objects,
                      key=lambda o: area(o["box"]), reverse=True):
        name = obj["name"]
        x1, y1, x2, y2 = obj["box"]

        if name in BLACKLIST or name in PERSON:
            obj["state"] = "BLACKLIST"
            continue

        if name in EDGE and (
                x1 <= w*.02 or x2 >= w*.98 or y2 >= h*.98):
            obj["state"] = "EDGE"
            continue

        state = ground_state(depth, obj["mask"], K, T)

        if state == "GROUND" and wall_check is not None:
            obj["wall_overlap"] = wall_check(obj["mask"])
            if obj["wall_overlap"] >= 0.8:
                state = "WALL_MAP"

        if state == "GROUND":
            state = person_state(depth, obj, persons)

        if state == "CLEAR":
            for p in kept:
                a, b, c, d = p["box"]
                expanded = (a-15, b-15, c+15, d+15)

                if (overlap(obj["box"], expanded) >= 0.8
                        and area(p["box"]) >= area(obj["box"]) * 1.5):
                    state = "CONTAINMENT"
                    break

        if state == "CLEAR":
            state = "ACCEPT"
            kept.append(obj)

        obj["state"] = state

    # 동일 물품 중복 검출 제거
    unique = []

    for obj in sorted(
        kept, key=lambda o: o["conf"], reverse=True
    ):
        for p in unique:
            both = np.count_nonzero(
                obj["mask"] & p["mask"]
            )
            union = np.count_nonzero(
                obj["mask"] | p["mask"]
            )

            if both / max(1, union) >= 0.65:
                obj["state"] = "DUPLICATE"
                break

        if obj["state"] == "ACCEPT":
            unique.append(obj)

    return objects

import csv
import math
import time
from pathlib import Path
from datetime import datetime
from collections import defaultdict, Counter
from statistics import mean

from PIL import Image
from transformers import pipeline

ROOT = Path(__file__).resolve().parent
BASE = ROOT / "results_aug/20261230_210200"
CROPS = BASE / "crops"

OUT = ROOT / "results_prompt_v4" / datetime.now().strftime(
    "%Y%m%d_%H%M%S"
)
OUT.mkdir(parents=True, exist_ok=True)

PROMPTS = {
    "bag": [
        "a photo of a bag",
        "a photo of a backpack",
        "a photo of a carrying bag"
    ],
    "wallet": [
        "a photo of a wallet",
        "a photo of a small folding wallet",
        "a photo of a pocket wallet"
    ],
    "laptop": [
        "a photo of a laptop computer",
        "a photo of a notebook computer",
        "a photo of a portable computer"
    ],
    "tumbler": [
        "a photo of an insulated travel tumbler",
        "a photo of a travel mug",
        "a photo of a reusable drink cup"
    ]
}

labels = [
    prompt
    for group in PROMPTS.values()
    for prompt in group
]

classifier = pipeline(
    "zero-shot-image-classification",
    model="google/siglip2-base-patch16-384",
    device=-1
)

def logit(p):
    p = max(1e-9, min(1 - 1e-9, p))
    return math.log(p / (1 - p))

def predict(path):
    with Image.open(path) as image:
        results = classifier(
            image.convert("RGB"),
            candidate_labels=labels,
            hypothesis_template="{}"
        )

    scores = {
        row["label"]: row["score"]
        for row in results
    }

    combined = {
        category: mean(
            logit(scores[prompt])
            for prompt in prompts
        )
        for category, prompts in PROMPTS.items()
    }

    ranked = sorted(
        combined.items(),
        key=lambda item: item[1],
        reverse=True
    )

    return ranked[0][0], ranked[0][1] - ranked[1][1]

with (BASE / "results.csv").open(
    encoding="utf-8-sig"
) as f:
    rows = list(csv.DictReader(f))

stats = defaultdict(Counter)
class_stats = defaultdict(Counter)
changes = Counter()
times = []

with (OUT / "results.csv").open(
    "w", newline="", encoding="utf-8-sig"
) as f:
    writer = csv.writer(f)

    writer.writerow([
        "source", "augmentation", "actual",
        "v1", "v4", "margin", "seconds"
    ])

    for i, row in enumerate(rows, 1):
        path = CROPS / row["source"]

        if not path.exists():
            print(f"SKIP: {path}")
            continue

        actual = row["expected"]
        old = row["siglip"]
        aug = row["augmentation"]

        start = time.perf_counter()
        new, margin = predict(path)
        elapsed = time.perf_counter() - start

        times.append(elapsed)

        for group in [stats[aug], class_stats[actual]]:
            group["total"] += 1
            group["v1"] += int(old == actual)
            group["v4"] += int(new == actual)

        changes["total"] += 1
        changes["v1"] += int(old == actual)
        changes["v4"] += int(new == actual)
        changes["fixed"] += int(
            old != actual and new == actual
        )
        changes["regressed"] += int(
            old == actual and new != actual
        )

        writer.writerow([
            row["source"], aug, actual, old, new,
            round(margin, 6), round(elapsed, 4)
        ])
        f.flush()

        print(
            f"[{i}/{len(rows)}] {aug} | "
            f"{actual} | V1:{old} V4:{new} | "
            f"{'OK' if new == actual else 'FAIL'} | "
            f"{elapsed:.3f}s",
            flush=True
        )

with (OUT / "summary.csv").open(
    "w", newline="", encoding="utf-8-sig"
) as f:
    writer = csv.writer(f)
    writer.writerow([
        "group", "name", "total", "v1_pct", "v4_pct"
    ])

    for title, groups in [
        ("augmentation", stats),
        ("category", class_stats)
    ]:
        print(f"\n===== {title} =====")

        for name, count in sorted(groups.items()):
            n = count["total"]
            v1 = count["v1"] / n * 100
            v4 = count["v4"] / n * 100

            writer.writerow([
                title, name, n,
                round(v1, 2), round(v4, 2)
            ])

            print(
                f"{name:15s} | "
                f"V1: {v1:.2f}% -> V4: {v4:.2f}%"
            )

n = changes["total"]

print("\n===== 최종 비교 =====")
print(f"전체: {n}장")

if n:
    print(f"V1: {changes['v1']/n:.2%}")
    print(f"V4: {changes['v4']/n:.2%}")
    print(f"개선된 사진: {changes['fixed']}장")
    print(f"새로 틀린 사진: {changes['regressed']}장")
    print(f"평균 처리 시간: {mean(times):.3f}s")

print(f"저장 경로: {OUT}")

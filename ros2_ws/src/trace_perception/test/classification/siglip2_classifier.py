import math
import json
import sys
from statistics import mean

from PIL import Image
from transformers import pipeline

MODEL = "google/siglip2-base-patch16-384"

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


def logit(value):
    p = max(1e-9, min(1 - 1e-9, value))
    return math.log(p / (1 - p))


class SigLIP2Classifier:
    def __init__(self, device=-1):
        self.model = pipeline(
            "zero-shot-image-classification",
            model=MODEL,
            device=device
        )
        self.labels = [
            prompt
            for prompts in PROMPTS.values()
            for prompt in prompts
        ]

    def predict(self, image):
        output = self.model(
            image.convert("RGB"),
            candidate_labels=self.labels,
            hypothesis_template="{}"
        )

        scores = {
            row["label"]: logit(row["score"])
            for row in output
        }

        combined = {
            category: mean(scores[p] for p in prompts)
            for category, prompts in PROMPTS.items()
        }

        ranked = sorted(
            combined.items(),
            key=lambda x: x[1],
            reverse=True
        )

        return {
            "category": ranked[0][0],
            "margin": ranked[0][1] - ranked[1][1],
            "scores": combined
        }


if __name__ == "__main__":
    classifier = SigLIP2Classifier()

    with Image.open(sys.argv[1]) as image:
        result = classifier.predict(image)

    print(json.dumps(result, ensure_ascii=False, indent=2))

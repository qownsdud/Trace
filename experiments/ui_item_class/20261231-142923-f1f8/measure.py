"""UIG-Q03: 여섯 언어의 물품 이름을 비전의 영문 클래스명으로 바꾸고, 영문 이름을 여섯 언어로 보여 주는지 센다.
실행: 저장소 최상위에서 ros2_ws/src/trace_ui/.venv/bin/python <이 파일>"""
import csv
from pathlib import Path
import sys
import tempfile
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "ros2_ws/src/trace_ui"))
from backend.store import ReportStore  # noqa: E402
from backend.words import LANGUAGES, NEAREST_CLASS, Words  # noqa: E402

classes = set((ROOT / "experiments/ui_design_compare/20261231-125612-27d4/vision_classes.txt").read_text().split())
words = Words(ReportStore(Path(tempfile.mkdtemp()) / "words.sqlite3").connect)
rows = []


def p95(work, count=1000):
    times = []
    for _ in range(count):
        start = time.perf_counter()
        work()
        times.append((time.perf_counter() - start) * 1000)
    return round(sorted(times)[-(-95 * count // 100) - 1], 3)


for language in LANGUAGES:
    spoken = [(name, key) for name, key in words.shown[language] if key not in words.colors and key != "chair"]
    sent = [words.to_class(name, language) for name, _ in spoken]
    right = sum(value == NEAREST_CLASS.get(key, key) for value, (_, key) in zip(sent, spoken))
    wrong = [(name, value) for value, (name, key) in zip(sent, spoken) if value != NEAREST_CLASS.get(key, key)]
    shown = sum(words.name(key, language) == words.first[language][key] for key in classes)
    rows.append([language, len(spoken), sum(value in classes for value in sent), right, f"{shown}/{len(classes)}", str(wrong or "")])
rows.append(["변환 P95 ms", "", p95(lambda: words.to_class("mochila negra", "es")), p95(lambda: words.to_class("검은 가방", "ko")),
             p95(lambda: words.name("black_bag", "es")), "신고(es), 신고(ko), 표시(es)"])
with open(HERE / "classes.csv", "w", newline="", encoding="utf-8") as file:
    csv.writer(file).writerows([["언어", "물품 이름 수", "비전 클래스로 바뀜", "뜻이 맞는 클래스", "영문을 그 언어로 표시", "다른 경우"], *rows])
for row in rows:
    print(row)

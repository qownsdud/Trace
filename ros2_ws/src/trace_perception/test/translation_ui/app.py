from pathlib import Path
from threading import Lock
from functools import lru_cache

import torch
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel
from transformers import MarianMTModel, MarianTokenizer


app = FastAPI(title="TRACE")

BASE_DIR = Path(__file__).resolve().parent
MODEL_ID = "Helsinki-NLP/opus-mt-tc-big-ko-en"

model = None
tokenizer = None

current_prompt = None
lock = Lock()


class TranslateRequest(BaseModel):
    query_text: str


class ConfirmRequest(BaseModel):
    prompt_en: str


def load_model():
    global model, tokenizer

    if model is None:
        tokenizer = MarianTokenizer.from_pretrained(
            str(BASE_DIR / "fixed_tokenizer"),
            local_files_only=True
        )

        model = MarianMTModel.from_pretrained(
            MODEL_ID,
            use_safetensors=True
        ).to("cpu").eval()


@lru_cache(maxsize=128)
def translate(text):
    load_model()

    inputs = tokenizer(
        text,
        return_tensors="pt"
    )

    with torch.inference_mode():
        outputs = model.generate(
            **inputs,
            max_new_tokens=96
        )

    return tokenizer.decode(
        outputs[0],
        skip_special_tokens=True
    ).strip().lower().rstrip(".!?")


@app.get("/")
def index():
    return FileResponse(BASE_DIR / "index.html")


@app.post("/api/prompts/normalize")
def normalize(request: TranslateRequest):

    text = request.query_text.strip()

    if not text:
        return {
            "accepted": False,
            "normalized_prompt": "",
            "message": "검색어를 입력하세요."
        }

    try:
        with lock:
            result = translate(text)

        if not result:
            raise ValueError("번역 결과가 비어 있습니다.")

        return {
            "accepted": True,
            "normalized_prompt": result + " .",
            "message": "번역 완료"
        }

    except Exception as error:
        return {
            "accepted": False,
            "normalized_prompt": "",
            "message": str(error)
        }


@app.post("/api/prompts/confirm")
def confirm(request: ConfirmRequest):
    global current_prompt

    text = request.prompt_en.strip().rstrip(".!?").strip()

    if not text:
        raise HTTPException(400, "검색어가 없습니다.")

    current_prompt = text

    return {
        "accepted": True,
        "prompt_en": current_prompt
    }


@app.get("/api/prompts/current")
def get_prompt():

    return {
        "accepted": current_prompt is not None,
        "prompt_en": current_prompt
    }
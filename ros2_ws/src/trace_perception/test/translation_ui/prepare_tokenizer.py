import json
from pathlib import Path
from transformers import MarianTokenizer

MODEL_ID = "Helsinki-NLP/opus-mt-tc-big-ko-en"
folder = Path(__file__).resolve().parent / "fixed_tokenizer"

tokenizer = MarianTokenizer.from_pretrained(MODEL_ID)
folder.mkdir(exist_ok=True)
tokenizer.save_pretrained(folder)

for spm, filename in [
    (tokenizer.spm_source, "vocab.json"),
    (tokenizer.spm_target, "target_vocab.json")
]:
    vocab = {
        spm.id_to_piece(i): i
        for i in range(spm.get_piece_size())
    }
    vocab[tokenizer.pad_token] = tokenizer.pad_token_id

    (folder / filename).write_text(
        json.dumps(vocab, ensure_ascii=False),
        encoding="utf-8"
    )

config_path = folder / "tokenizer_config.json"
config = json.loads(config_path.read_text())
config["separate_vocabs"] = True

config_path.write_text(
    json.dumps(config, indent=2),
    encoding="utf-8"
)

print("Tokenizer preparation complete")

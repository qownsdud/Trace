#!/usr/bin/env python3
"""실험 폴더와 기본 기록을 만드는 스크립트다. 측정은 하지 않으며 Python 3 표준 라이브러리만 쓴다."""

import argparse  # 명령행 옵션을 읽는다.
import hashlib  # 파일의 SHA-256을 계산한다.
import json  # metadata.json을 쓴다.
import re  # 입력 형식을 검사하고 양식의 빈칸을 찾는다.
import secrets  # 실행 ID 뒤에 붙일 무작위 값을 만든다.
import subprocess  # Git 명령을 실행한다.
import sys  # 오류 출력과 종료 코드를 다룬다.
from datetime import datetime, timedelta, timezone  # 한국 시간을 구한다.
from pathlib import Path  # 파일 경로를 다룬다.

# 이 파일은 <저장소>/experiments/tools/에 있으므로 두 단계 위가 저장소 루트다.
REPO_ROOT = Path(__file__).resolve().parents[2]
# 실험 결과를 모으는 폴더다.
EXPERIMENTS_DIR = REPO_ROOT / "experiments"
# 결과 문서 양식의 위치다.
TEMPLATE_FILE = EXPERIMENTS_DIR / "templates" / "experiment_result.md"
# 실행 ID와 생성 시각에 쓰는 한국 시간(UTC+9)이다.
KST = timezone(timedelta(hours=9))
# 공용 폴더와 겹치므로 실험명으로 쓸 수 없는 이름이다.
RESERVED_NAMES = {"criteria", "templates", "tools"}
# --part 값과 그 파트의 기준 문서를 연결한다.
CRITERIA_FILES = {
    "navigation": "experiments/criteria/01_navigation.md",  # 파트 1
    "perception": "experiments/criteria/02_perception.md",  # 파트 2
    "coordinator": "experiments/criteria/03_coordinator.md",  # 파트 3 관제
    "ui_gateway": "experiments/criteria/04_ui_gateway.md",  # 파트 3 웹
    "integration": "experiments/criteria/05_system_integration.md",  # 통합
}
# --type에 쓸 수 있는 값이다.
TEST_TYPES = ("UT", "IT")
# --mode에 쓸 수 있는 값이다.
MODES = ("fake", "hybrid", "real")


# 기능: 입력이나 준비 상태가 잘못됐음을 나타내는 오류다.
# 입력: 사용자에게 보여 줄 한국어 설명. 출력: 없음(main에서 받아 출력한다).
class ExperimentError(Exception):
    """실험 폴더를 만들 수 없는 이유를 담는다."""


# 기능: 명령행 형식 오류를 한국어 안내와 함께 알리는 파서다.
# 입력과 출력은 argparse.ArgumentParser와 같다.
class KoreanArgumentParser(argparse.ArgumentParser):
    """옵션 형식이 틀리면 ExperimentError를 낸다."""

    # 기능: argparse의 영어 종료 처리 대신 한국어 오류를 낸다.
    # 입력: argparse가 만든 설명. 출력: 없음(항상 예외 발생).
    def error(self, message):
        # 원래 설명도 함께 보여 줘 어느 옵션이 문제인지 알 수 있게 한다.
        raise ExperimentError(f"명령 옵션 형식이 잘못됐습니다. --help로 사용법을 확인하세요. ({message})")


# 기능: 명령행 옵션을 읽는다. 값 검사는 validate_args가 한다.
# 입력: 옵션 문자열 목록(None이면 실제 명령행). 출력: 옵션 값 객체.
def parse_args(argv=None):
    # 줄여 쓴 옵션을 막아 오타가 다른 옵션으로 읽히지 않게 한다.
    parser = KoreanArgumentParser(description="실험 폴더와 기본 기록을 만듭니다.", allow_abbrev=False)
    # 실험 폴더 이름이다.
    parser.add_argument("--name", help="필수. 실험명(영문 소문자로 시작, 소문자·숫자·_)")
    # 담당 파트이며 기준 문서를 고르는 데도 쓴다.
    parser.add_argument("--part", help="필수. " + ", ".join(CRITERIA_FILES))
    # 공개 저장소이므로 이름이나 이메일 대신 GitHub ID를 받는다.
    parser.add_argument("--author", help="필수. 담당자 GitHub ID")
    # 기준 문서에 적힌 시험 ID다.
    parser.add_argument("--test-id", help="필수. 시험 ID(예: NAV-Q01)")
    # 단위 시험과 통합 시험을 구분한다.
    parser.add_argument("--type", help="필수. " + ", ".join(TEST_TYPES))
    # 실행 환경을 구분한다.
    parser.add_argument("--mode", help="필수. " + ", ".join(MODES))
    # 생략하면 기준 버전을 확인하지 못한 것으로 기록한다.
    parser.add_argument("--criteria-version", help="선택. 기준 버전(예: v0.1)")
    # 여러 번 쓰면 목록에 차례로 쌓인다.
    parser.add_argument("--config", action="append", default=[], help="선택. 복사할 설정 파일(저장소 루트 기준, 반복 가능)")
    # 읽은 옵션을 돌려준다.
    return parser.parse_args(argv)


# 기능: 옵션 값의 형식을 검사한다.
# 입력: parse_args의 결과. 출력: 없음(잘못되면 ExperimentError 발생).
def validate_args(args):
    # 반드시 있어야 하는 옵션과 그 값이다.
    required = {
        "--name": args.name,  # 실험명
        "--part": args.part,  # 담당 파트
        "--author": args.author,  # 담당자
        "--test-id": args.test_id,  # 시험 ID
        "--type": args.type,  # 시험 종류
        "--mode": args.mode,  # 실행 환경
    }
    # 빠졌거나 공백뿐인 옵션을 모은다.
    missing = [option for option, value in required.items() if not (value or "").strip()]
    # 하나라도 빠졌으면 모두 알려 준다.
    if missing:
        raise ExperimentError(f"필수 옵션이 없거나 비어 있습니다: {', '.join(missing)}")
    # 경로 문자가 들어가 다른 폴더에 만들어지는 일을 막는다.
    if not re.fullmatch(r"[a-z][a-z0-9_]*", args.name):
        raise ExperimentError("--name은 영문 소문자로 시작하고 소문자, 숫자, _만 쓸 수 있습니다.")
    # 공용 폴더 안에 실험 결과가 섞이지 않게 한다.
    if args.name in RESERVED_NAMES:
        raise ExperimentError(f"--name에 공용 폴더 이름 '{args.name}'은 쓸 수 없습니다.")
    # 문서에 있는 ID인지는 검사하지 않고 글자 형식만 본다.
    if not re.fullmatch(r"[A-Z0-9-]+", args.test_id):
        raise ExperimentError("--test-id는 영문 대문자, 숫자, -만 쓸 수 있습니다.")
    # 정해진 값만 받는 옵션을 차례로 검사한다.
    for option, value, allowed in (
        ("--part", args.part, tuple(CRITERIA_FILES)),  # 파트 목록
        ("--type", args.type, TEST_TYPES),  # 시험 종류 목록
        ("--mode", args.mode, MODES),  # 실행 환경 목록
    ):
        # 목록에 없는 값이면 쓸 수 있는 값을 알려 준다.
        if value not in allowed:
            raise ExperimentError(f"{option}은 {', '.join(allowed)} 중 하나여야 합니다. 입력값: {value}")


# 기능: 파일 내용의 SHA-256을 구한다.
# 입력: 파일 내용(bytes). 출력: 16진수 문자열.
def sha256_of(content):
    # 같은 내용이면 항상 같은 값이 나온다.
    return hashlib.sha256(content).hexdigest()


# 기능: 설정 파일을 검사하고 내용을 미리 읽는다. 파일을 쓰지는 않는다.
# 입력: --config로 받은 경로 목록. 출력: (metadata에 넣을 정보, 파일 내용) 목록.
def load_configs(config_paths):
    # 검사를 통과한 설정을 모은다.
    loaded = []
    # 사본 이름이 겹치는지 확인하는 데 쓴다.
    used_names = set()
    # 받은 경로를 하나씩 검사한다.
    for raw_path in config_paths:
        # 상대 경로는 실행 위치와 상관없이 저장소 루트를 기준으로 본다.
        given = REPO_ROOT / raw_path
        # 링크와 ..을 풀어 실제 위치를 구한다.
        resolved = given.resolve()
        # 저장소 밖의 파일은 받지 않는다.
        if not resolved.is_relative_to(REPO_ROOT):
            raise ExperimentError("--config는 저장소 안의 파일만 쓸 수 있습니다.")
        # 기록에 남길 저장소 기준 상대 경로다.
        source = resolved.relative_to(REPO_ROOT)
        # Git 내부 파일에는 인증 정보가 있을 수 있어 받지 않는다.
        if ".git" in source.parts:
            raise ExperimentError("--config에 .git 내부 파일은 쓸 수 없습니다.")
        # 폴더이거나 없는 파일이면 복사할 수 없다.
        if not resolved.is_file():
            raise ExperimentError(f"--config 파일이 없거나 일반 파일이 아닙니다: {source.as_posix()}")
        # 링크 이름과 실제 이름을 모두 검사해 비밀 정보 파일을 막는다.
        for name in (given.name.lower(), resolved.name.lower()):
            # 환경 변수 파일과 키 파일을 거부한다.
            if name.startswith(".env") or name.endswith((".pem", ".key")):
                raise ExperimentError(f"비밀 정보가 있을 수 있는 파일은 복사하지 않습니다: {source.as_posix()}")
        # 같은 이름의 사본이 서로 덮어쓰지 않게 한다.
        if resolved.name in used_names:
            raise ExperimentError(f"--config 파일 이름이 겹칩니다: {resolved.name}")
        # 사용한 이름으로 등록한다.
        used_names.add(resolved.name)
        # 기록한 SHA-256과 사본이 어긋나지 않도록 내용을 한 번만 읽는다.
        content = resolved.read_bytes()
        # 원본 경로, 사본 경로, SHA-256을 정리한다.
        info = {
            "source": source.as_posix(),  # 저장소 기준 원본 경로
            "copy": f"config/{resolved.name}",  # 실험 폴더 기준 사본 경로
            "sha256": sha256_of(content),  # 내용 확인용 값
        }
        # 나중에 쓸 수 있도록 내용과 함께 보관한다.
        loaded.append((info, content))
    # 검사를 마친 설정 목록을 돌려준다.
    return loaded


# 기능: 저장소 루트에서 읽기 전용 Git 명령을 실행한다.
# 입력: git 뒤에 붙일 인자들. 출력: 표준 출력 문자열, 실패하면 None.
def run_git(*args):
    # Git이 없거나 실패해도 스크립트를 멈추지 않는다.
    try:
        # 한글 파일명을 읽을 수 있도록 UTF-8로 해석한다.
        result = subprocess.run(
            ["git", *args],  # 실행할 명령
            cwd=REPO_ROOT,  # 실행 위치
            capture_output=True,  # 화면에 출력하지 않고 받는다.
            check=True,  # 실패하면 예외를 낸다.
            encoding="utf-8",  # 출력 문자 형식
            errors="replace",  # 읽을 수 없는 글자는 대체한다.
        )
    # 명령이 없거나 오류로 끝난 경우다.
    except (OSError, subprocess.CalledProcessError):
        # 확인하지 못했음을 None으로 알린다.
        return None
    # 명령의 출력을 그대로 돌려준다.
    return result.stdout


# 기능: 현재 브랜치, 커밋, 미커밋 변경 파일을 읽는다. 새 폴더를 만들기 전에 불러야 한다.
# 입력: 없음. 출력: metadata의 git 항목(확인하지 못한 값은 None).
def read_git_info():
    # 브랜치에 있지 않으면 빈 문자열이 나오므로 None으로 바꾼다.
    branch = (run_git("branch", "--show-current") or "").strip() or None
    # 현재 커밋의 전체 SHA다.
    sha = (run_git("rev-parse", "--verify", "HEAD") or "").strip() or None
    # 파일명을 안전하게 나누기 위해 NUL 문자로 구분된 형식을 쓴다.
    status = run_git("status", "--porcelain", "-z", "--untracked-files=all")
    # 상태를 읽지 못했으면 변경이 없다고 적지 않고 None으로 둔다.
    if status is None:
        return {"branch": branch, "sha": sha, "dirty": None, "changed_files": None}
    # 변경된 파일 경로를 모은다.
    changed_files = []
    # 이름 변경 항목은 두 칸을 쓰므로 직접 넘길 수 있게 반복자를 쓴다.
    entries = iter(status.split("\0"))
    # 항목을 하나씩 읽는다.
    for entry in entries:
        # 마지막 구분자 뒤의 빈 값은 건너뛴다.
        if not entry:
            continue
        # 앞 세 글자는 상태 표시와 공백이고 그 뒤가 경로다.
        changed_files.append(entry[3:])
        # 이름 변경과 복사는 다음 칸에 이전 경로가 있다.
        if "R" in entry[:2] or "C" in entry[:2]:
            # 이전 경로도 바뀐 파일로 함께 기록한다.
            changed_files.append(next(entries, ""))
    # 읽은 결과를 정리해 돌려준다.
    return {"branch": branch, "sha": sha, "dirty": bool(changed_files), "changed_files": changed_files}


# 기능: 시험에 적용한 기준 문서의 버전 정보를 읽는다.
# 입력: 파트 이름, 기준 버전(없으면 None), 미커밋 파일 목록(모르면 None).
# 출력: metadata의 criteria 항목(확인하지 못한 값은 None).
def read_criteria_info(part, version, changed_files):
    # 확인 전에는 모두 None으로 둔다.
    info = {"version": version, "file": None, "git_sha": None, "sha256": None, "uncommitted": None}
    # 파트에 맞는 문서 경로다.
    file = CRITERIA_FILES[part]
    # 문서를 읽을 수 없으면 값을 지어내지 않는다.
    try:
        content = (REPO_ROOT / file).read_bytes()
    # 문서가 없거나 권한이 없는 경우다.
    except OSError:
        return info
    # 실제로 읽은 문서의 경로를 적는다.
    info["file"] = file
    # 문서 내용을 구분하는 값이다.
    info["sha256"] = sha256_of(content)
    # 이 문서를 마지막으로 바꾼 커밋이다. 커밋된 적이 없으면 None이다.
    info["git_sha"] = (run_git("log", "-1", "--format=%H", "--", file) or "").strip() or None
    # Git 상태를 읽었을 때만 미커밋 여부를 판단한다.
    if changed_files is not None:
        info["uncommitted"] = file in changed_files
    # 확인한 정보를 돌려준다.
    return info


# 기능: 결과 문서 양식의 {{이름}} 자리를 채운다. 파일을 쓰지는 않는다.
# 입력: metadata 내용. 출력: 완성된 README.md 문자열.
def render_readme(metadata):
    # Git 항목을 짧은 이름으로 쓴다.
    git = metadata["git"]
    # 미커밋 여부를 사람이 읽는 말로 바꾼다.
    dirty_text = {True: "있음", False: "없음", None: "미확인"}[git["dirty"]]
    # 양식의 이름과 넣을 값을 연결한다. 확인하지 못한 값은 미확인으로 적는다.
    values = {
        "experiment_name": metadata["experiment_name"],  # 실험명
        "run_id": metadata["run_id"],  # 실행 ID
        "test_id": metadata["test_id"],  # 시험 ID
        "criteria_version": metadata["criteria"]["version"] or "미확인",  # 기준 버전
        "part": metadata["part"],  # 담당 파트
        "author": metadata["author"],  # 담당자
        "test_type": metadata["test_type"],  # 시험 종류
        "mode": metadata["mode"],  # 실행 환경
        "created_at": metadata["created_at"],  # 폴더 생성 시각
        "git_branch": git["branch"] or "미확인",  # 브랜치
        "git_sha": git["sha"] or "미확인",  # 커밋
        "git_dirty": dirty_text,  # 미커밋 변경 여부
    }
    # 양식을 읽는다.
    template = TEMPLATE_FILE.read_text(encoding="utf-8")
    # 양식에 있지만 채울 값이 없는 이름을 찾는다.
    unknown = set(re.findall(r"{{(\w+)}}", template)) - set(values)
    # 빈칸이 남은 문서를 만들지 않는다.
    if unknown:
        raise ExperimentError(f"양식에 채울 수 없는 항목이 있습니다: {', '.join(sorted(unknown))}")
    # 모든 자리를 한 번에 바꾼다.
    return re.sub(r"{{(\w+)}}", lambda match: values[match.group(1)], template)


# 기능: 검사, 정보 수집, 폴더 생성을 차례로 한다.
# 입력: 옵션 문자열 목록(None이면 실제 명령행). 출력: 만든 실험 폴더의 경로(결과 안내도 출력).
def create_experiment(argv=None):
    # 옵션을 읽는다.
    args = parse_args(argv)
    # 폴더를 만들기 전에 옵션 값을 검사한다.
    validate_args(args)
    # 폴더를 만들기 전에 설정 파일도 검사하고 읽는다.
    configs = load_configs(args.config)
    # 빈 기준 버전은 입력하지 않은 것으로 본다.
    version = (args.criteria_version or "").strip() or None
    # 새 폴더가 미커밋 목록에 섞이지 않도록 먼저 읽는다.
    git = read_git_info()
    # 기준 문서의 버전 정보를 읽는다.
    criteria = read_criteria_info(args.part, version, git["changed_files"])
    # 실행 ID와 생성 시각에 같은 시각을 쓴다.
    now = datetime.now(KST)
    # 같은 시각에 만들어도 겹치지 않도록 무작위 4자리를 붙인다.
    run_id = f"{now:%Y%m%d-%H%M%S}-{secrets.token_hex(2)}"
    # metadata.json에 저장할 내용이다. 개인 PC 경로는 넣지 않는다.
    metadata = {
        "run_id": run_id,  # 실행 ID
        "experiment_name": args.name,  # 실험명
        "created_at": now.isoformat(timespec="seconds"),  # 시간대를 포함한 생성 시각
        "test_id": args.test_id,  # 시험 ID
        "criteria": criteria,  # 기준 문서 정보
        "test_type": args.type,  # 시험 종류
        "mode": args.mode,  # 실행 환경
        "part": args.part,  # 담당 파트
        "author": args.author.strip(),  # 담당자
        "git": git,  # 코드 버전 정보
        "configs": [info for info, _ in configs],  # 설정 사본 정보
    }
    # 양식에 문제가 있으면 폴더를 만들기 전에 멈춘다.
    readme = render_readme(metadata)

    # 새 실행 폴더의 위치다.
    run_dir = EXPERIMENTS_DIR / args.name / run_id
    # 같은 폴더가 이미 있으면 덮어쓰지 않고 오류를 낸다.
    run_dir.mkdir(parents=True, exist_ok=False)
    # 한글을 그대로 읽을 수 있게 실행 정보를 저장한다.
    metadata_text = json.dumps(metadata, ensure_ascii=False, indent=2) + "\n"
    # 실행 정보 파일을 만든다.
    (run_dir / "metadata.json").write_text(metadata_text, encoding="utf-8")
    # 결과를 적을 문서를 만든다.
    (run_dir / "README.md").write_text(readme, encoding="utf-8")
    # 설정 파일이 있을 때만 config 폴더를 만든다.
    if configs:
        (run_dir / "config").mkdir()
    # 미리 읽어 둔 내용을 사본으로 저장한다.
    for info, content in configs:
        (run_dir / info["copy"]).write_bytes(content)

    # 확인하지 못한 Git 정보가 있으면 알린다.
    if None in git.values():
        print("경고: Git 정보 일부를 읽지 못해 null로 저장했습니다.", file=sys.stderr)
    # 기준 문서 정보가 빠졌으면 알린다. 버전 생략은 허용된 입력이므로 제외한다.
    if None in (criteria["file"], criteria["git_sha"], criteria["uncommitted"]):
        print("경고: 기준 문서 정보 일부를 확인하지 못해 null로 저장했습니다.", file=sys.stderr)
    # 만든 위치를 저장소 기준 경로로 알려 준다.
    print(f"실험 폴더를 만들었습니다: {run_dir.relative_to(REPO_ROOT).as_posix()}")
    # 다음에 할 일을 알려 준다.
    print("시험한 뒤 이 폴더의 README.md에 조건과 결과를 적고 PR에 링크를 넣으세요.")
    # 설정 사본을 공개 저장소에 올리기 전에 확인하게 한다.
    if configs:
        print("config/ 사본에 비밀번호, 토큰, IP가 없는지 확인하세요.")
    # 다른 스크립트가 같은 폴더를 이어서 쓸 수 있게 돌려준다.
    return run_dir


# 기능: 스크립트를 실행하고 오류를 한국어로 알린다.
# 입력: 없음(명령행 사용). 출력: 종료 코드(성공 0, 실패 1).
def main():
    # 예상할 수 있는 오류를 한곳에서 처리한다.
    try:
        create_experiment()
    # 잘못된 입력이나 양식이다.
    except ExperimentError as error:
        print(f"오류: {error}", file=sys.stderr)
        return 1
    # 이미 있는 폴더를 만들려고 한 경우다.
    except FileExistsError:
        print("오류: 같은 이름의 폴더나 파일이 이미 있어 덮어쓰지 않았습니다.", file=sys.stderr)
        return 1
    # 권한이나 디스크 문제다. 절대 경로가 보이지 않도록 원인만 출력한다.
    except OSError as error:
        print(f"오류: 파일을 읽거나 쓰지 못했습니다. ({error.strerror})", file=sys.stderr)
        return 1
    # 정상 종료를 알린다.
    return 0


# 다른 파일에서 불러올 때는 실행하지 않는다.
if __name__ == "__main__":
    # 종료 코드를 셸에 전달한다.
    sys.exit(main())

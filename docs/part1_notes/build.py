"""page.html에 담당자별 노트를 합쳐 웹페이지를 만든다.

입력: page.html, members/<GitHub ID>.html
출력: 첫 번째 인자로 받은 폴더의 index.html (기본값: _site)
실행: python3 docs/part1_notes/build.py /tmp/part1_site
"""
import pathlib
import re
import sys

# 이 파일이 있는 폴더를 기준으로 입력 파일을 찾는다.
here = pathlib.Path(__file__).parent
# 결과를 저장할 폴더를 정한다.
out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else '_site')
# 페이지에 표시할 담당자와 순서이다. AGENTS.md의 담당자 목록과 같아야 한다.
MEMBERS = ('baeksewoong', 'qownsdud', 'angry-cat55')
# 공개하면 안 되는 내부 IP와 로봇 Wi-Fi 이름의 형식이다.
PRIVATE = re.compile(r'192\.168\.\d+\.\d+|\b10\.\d+\.\d+\.\d+|turtle\d{2}\b')


def read_checked(path):
    """파일 내용을 반환한다. 공개하면 안 되는 값이 있으면 빌드를 멈춘다."""
    # 한글이 깨지지 않도록 UTF-8로 읽는다.
    text = path.read_text(encoding='utf-8')
    # 줄마다 검사해 고칠 위치를 알려 준다. 값 자체는 공개 로그에 남기지 않는다.
    for number, line in enumerate(text.splitlines(), 1):
        if PRIVATE.search(line):
            sys.exit(f'{path.name} {number}행: 내부 IP 또는 Wi-Fi 이름을 지워 주세요.')
    return text


# 공통 페이지를 읽는다.
page = read_checked(here / 'page.html')
# 담당자 노트를 정해진 순서로 읽는다.
notes = [read_checked(here / 'members' / f'{m}.html') for m in MEMBERS]
# 목차에 넣을 담당자 링크를 만든다.
links = [f'  <a href="#member-{m}">{m}</a>' for m in MEMBERS]
# 표시해 둔 자리에 목차 링크와 노트를 넣는다.
for mark, parts in (('<!-- MEMBER_NAV -->', links), ('<!-- MEMBER_NOTES -->', notes)):
    # 자리 표시가 없거나 여러 개면 잘못된 페이지를 배포하지 않도록 멈춘다.
    if page.count(mark) != 1:
        sys.exit(f'page.html에 {mark} 표시가 정확히 하나 있어야 합니다.')
    page = page.replace(mark, '\n'.join(parts))
# 결과 폴더를 만들고 완성된 페이지를 저장한다.
out.mkdir(parents=True, exist_ok=True)
(out / 'index.html').write_text(page, encoding='utf-8')
print(f'완료: {out / "index.html"}')

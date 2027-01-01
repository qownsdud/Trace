"""통합 시험이 다른 ROS 프로세스와 섞이지 않도록 비어 있는 도메인 번호를 고른다."""

import random  # 동시에 시작한 시험이 같은 번호를 고를 가능성을 줄인다.
import socket  # 도메인의 UDP 포트를 쓰는 프로세스가 있는지 확인한다.

# DDS 기본 규칙에서 도메인 d는 UDP 7400 + 250*d부터 250개 포트를 쓴다.
PORT_BASE = 7400
DOMAIN_GAIN = 250
# 리눅스 기본 임시 포트(32768~60999)와 겹치지 않는 번호다. 232는 포트 수가 모자라 뺀다.
TEST_DOMAINS = range(215, 232)


# 기능: 이 PC에서 도메인을 쓰는 프로세스가 있는지 확인한다.
# 입력: 도메인 번호. 출력: 도메인의 포트가 하나라도 사용 중이면 True.
# 주의: 확인만 하고 포트를 잡아 두지 않는다. 다른 PC의 프로세스는 알 수 없다.
def domain_in_use(domain: int) -> bool:
    first = PORT_BASE + DOMAIN_GAIN * domain
    # 먼저 켜진 노드가 꺼지면 중간 번호만 남을 수 있어 모든 포트를 본다.
    for port in range(first, first + DOMAIN_GAIN):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try:
                sock.bind(('', port))  # 이미 쓰는 포트면 예외가 난다.
            except OSError:
                return True
    return False


# 기능: 사용 중이 아닌 시험용 도메인을 고른다.
# 입력: 후보 번호. 출력: ROS_DOMAIN_ID에 넣을 문자열. 빈 번호가 없으면 RuntimeError.
def pick_free_domain(candidates=TEST_DOMAINS) -> str:
    candidates = list(candidates)
    for domain in random.sample(candidates, len(candidates)):
        if not domain_in_use(domain):
            return str(domain)
    raise RuntimeError(
        f'비어 있는 시험용 ROS_DOMAIN_ID가 없습니다: {candidates}. 남은 launch를 확인해 주세요.'
    )

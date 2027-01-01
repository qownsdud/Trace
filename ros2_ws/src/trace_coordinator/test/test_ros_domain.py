"""남은 launch가 쓰는 도메인을 통합 시험이 피하는지 ROS 통신 없이 확인한다."""

import socket  # 다른 프로세스가 도메인을 쓰는 상황을 만든다.

import pytest  # 시험 프레임워크다.

from ros_domain import DOMAIN_GAIN, PORT_BASE, TEST_DOMAINS, domain_in_use, pick_free_domain


# 기능: 도메인의 포트 하나를 잡아 그 도메인에 남은 노드를 흉내 낸다.
# 입력: 도메인 번호와 포트 순번. 출력: 닫으면 포트가 풀리는 소켓.
def occupy(domain: int, offset: int) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('', PORT_BASE + DOMAIN_GAIN * domain + offset))
    return sock


# 기능: 첫 참가자(순번 10)가 사라지고 뒤 번호의 노드만 남아도 사용 중으로 본다.
@pytest.mark.parametrize('offset', [0, 10, 12, 21])
def test_leftover_node_marks_domain_in_use(offset):
    domain = int(pick_free_domain())
    with occupy(domain, offset):
        assert domain_in_use(domain)
    assert not domain_in_use(domain)  # 노드가 꺼지면 다시 쓸 수 있다.


# 기능: 남은 노드가 있는 번호를 건너뛰고 빈 번호를 고른다.
def test_pick_skips_used_domain():
    free = int(pick_free_domain())
    used = int(pick_free_domain([number for number in TEST_DOMAINS if number != free]))
    with occupy(used, 12):
        assert pick_free_domain([used, free]) == str(free)
        with pytest.raises(RuntimeError):  # 섞인 채로 시험하지 않고 바로 알린다.
            pick_free_domain([used])

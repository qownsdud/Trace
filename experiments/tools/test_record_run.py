#!/usr/bin/env python3
"""record_run.py의 단계별 시간 계산을 시험한다. ROS 2 없이 실행할 수 있다."""

import unittest  # Python 기본 시험 도구다.

import record_run  # 시험할 스크립트다.


# 기능: 관제 상태 하나를 만든다.
# 입력: 받은 시각(초), 기본값과 다른 항목. 출력: record_run이 쓰는 상태.
def state(seconds, **changes):
    # 대기 중인 상태가 기본값이다.
    values = {
        "time_ns": int(seconds * 1e9),  # 받은 시각
        "mission_id": "m1",  # 미션 ID
        "fc_stage": "FC-04",  # 단계
        "robot1_role": "SEARCH",  # 로봇 1 역할
        "robot2_role": "SEARCH",  # 로봇 2 역할
        "has_pending_candidate": False,  # 후보 대기
        "pending_candidate_id": "",  # 후보 ID
        "waiting_departure_confirm": False,  # 출발 대기
        "mission_result": "NONE",  # 결과
    }
    # 존재하지 않는 항목을 잘못 적으면 바로 알 수 있게 한다.
    assert set(changes) <= set(values)
    return {**values, **changes}


# 기능: 후보 대기 상태를 만든다.
# 입력: 받은 시각, 후보 ID. 출력: 관제 상태.
def pending(seconds, candidate="c1"):
    return state(seconds, has_pending_candidate=True, pending_candidate_id=candidate, fc_stage="FC-06")


# 기능: 로봇 1이 지키고 로봇 2가 안내하는 상태를 만든다.
# 입력: 받은 시각, 바꿀 항목. 출력: 관제 상태.
def guiding(seconds, **changes):
    return state(seconds, **{"robot1_role": "GUARD", "robot2_role": "GUIDE", "fc_stage": "FC-07", **changes})


# 신고를 받기 전의 상태다.
IDLE = state(0, mission_id="", robot1_role="IDLE", robot2_role="IDLE", fc_stage="FC-01")
# 수락부터 안내 완료까지의 상태다.
FINISH = [
    guiding(33),  # T3
    guiding(50, waiting_departure_confirm=True),  # T4
    guiding(58),  # T5
    guiding(80, mission_result="COMPLETED"),  # T6
]


# 기능: 상태 목록으로 지표를 계산해 이름으로 찾을 수 있게 한다.
# 입력: 상태 목록. 출력: {지표 이름: 행}.
def metrics(*states):
    return {row["metric"]: row for row in record_run.stage_metrics(list(states))}


# 기능: 단계별 시간 계산을 확인한다.
class StageMetricsTest(unittest.TestCase):
    """상황별 단계 시간과 측정 불가 처리를 시험한다."""

    # 기능: 구간이 비어 있고 이유가 적혔는지 확인한다.
    # 입력: 지표, 구간 이름, 이유에 들어갈 글. 출력: 없음.
    def assert_missing(self, rows, name, reason):
        self.assertNotIn("value", rows[name])
        self.assertIn("측정 불가", rows[name]["note"])
        self.assertIn(reason, rows[name]["note"])

    # 모든 시점이 차례로 나타나면 여섯 구간을 모두 계산한다.
    def test_complete(self):
        rows = metrics(IDLE, state(10), pending(20), state(32), *FINISH)
        values = [rows[f"T{i}-T{i + 1}"]["value"] for i in range(6)]
        self.assertEqual(values, ["10.000", "12.000", "1.000", "17.000", "8.000", "22.000"])
        self.assertEqual((rows["rejection_count"]["value"], rows["last_point"]["value"]), (0, "T6"))
        self.assertEqual(rows["mission_result"]["value"], "COMPLETED")
        self.assertTrue(all("근사값" in rows[f"T{i}-T{i + 1}"]["note"] for i in range(6)))

    # 거절 뒤 다시 찾으면 거절을 따로 세고 마지막 후보의 수락을 쓴다.
    def test_reject_then_complete(self):
        rows = metrics(IDLE, state(10), pending(20), state(23), pending(30, "c2"), *FINISH)
        self.assertEqual(rows["rejection_count"]["value"], 1)
        self.assertEqual(rows["T1-T2"]["value"], "13.000")
        self.assertIn("마지막 후보가 보인 뒤로는 3.000s", rows["T1-T2"]["note"])

    # 미발견은 버리지 않고 어디까지 갔는지 남긴다.
    def test_not_found(self):
        rows = metrics(IDLE, state(10), state(90, mission_result="NOT_FOUND"))
        self.assertEqual((rows["last_point"]["value"], rows["mission_result"]["value"]), ("T0", "NOT_FOUND"))
        for i in range(6):
            self.assert_missing(rows, f"T{i}-T{i + 1}", "T0까지 확인")

    # 안내 중에 녹화가 끝나면 확인한 구간만 계산한다.
    def test_recording_ends_midway(self):
        rows = metrics(IDLE, state(10), pending(20), *FINISH[:2])
        self.assertEqual(rows["T3-T4"]["value"], "17.000")
        self.assert_missing(rows, "T4-T5", "출발 대기 중에 기록이 끝남")
        self.assertEqual((rows["last_point"]["value"], rows["mission_result"]["value"]), ("T4", "NONE"))

    # 수락과 역할 표시가 같은 메시지에서 바뀌면 0이며 그 이유를 적는다.
    def test_accept_and_switch_in_same_message(self):
        rows = metrics(IDLE, state(10), pending(20), *FINISH)
        self.assertEqual(rows["T2-T3"]["value"], "0.000")
        self.assertIn("같은 메시지", rows["T2-T3"]["note"])

    # 수락 없이 중단되면 거절이나 수락으로 세지 않는다.
    def test_pending_ends_without_accept(self):
        aborted = state(26, robot1_role="IDLE", robot2_role="IDLE", mission_result="ABORTED")
        for states in ([aborted], [state(25), aborted]):
            rows = metrics(IDLE, state(10), pending(20), *states)
            self.assert_missing(rows, "T1-T2", "이유를 알 수 없음")
            self.assertEqual(rows["rejection_count"]["value"], 0)
            self.assertIn("후보 대기 1회", rows["rejection_count"]["note"])

    # 장애로 확인 창이 닫혔다가 같은 후보가 다시 보이면 거절이 아니다.
    def test_same_candidate_returns_after_fault(self):
        rows = metrics(
            IDLE, state(10), pending(20), state(22, fc_stage="FC-09"), pending(30), *FINISH)
        self.assertEqual((rows["rejection_count"]["value"], rows["T1-T2"]["value"]), (0, "13.000"))

    # 장애 단계로 바뀌며 대기가 끝났으면 나중에 역할이 나타나도 수락 시점을 추측하지 않는다.
    def test_accept_time_unknown_after_fault(self):
        rows = metrics(IDLE, state(10), pending(20), state(22, fc_stage="FC-09"), *FINISH)
        self.assert_missing(rows, "T1-T2", "장애 단계")
        self.assertEqual(rows["T3-T4"]["value"], "17.000")

    # 출발 확인 없이 대기가 끝나면 출발로 보지 않는다.
    def test_waiting_ends_without_departure(self):
        aborted = guiding(60, robot1_role="IDLE", robot2_role="IDLE", mission_result="ABORTED")
        # 바로 중단, 잠시 안내로 보인 뒤 중단, 장애 단계로 바뀐 경우를 본다.
        for states in ([aborted], [guiding(58), aborted], [guiding(58, fc_stage="FC-09")]):
            rows = metrics(IDLE, state(10), pending(20), *FINISH[:2], *states)
            self.assert_missing(rows, "T4-T5", "이유를 알 수 없음")
            self.assertEqual(rows["last_point"]["value"], "T4")

    # 녹화를 시작할 때 이미 진행 중이던 미션의 시작 시각은 알 수 없다.
    def test_recording_starts_midway(self):
        rows = metrics(state(10), pending(20), *FINISH)
        self.assert_missing(rows, "T0-T1", "녹화를 시작할 때 이미 지난 시점")
        self.assertEqual(rows["T1-T2"]["value"], "13.000")

    # 결과 없이 대기 상태로 초기화되면 거절이나 출발로 추측하지 않는다.
    def test_reset_without_result(self):
        rows = metrics(IDLE, state(10), pending(20), state(25), IDLE)
        self.assertEqual(rows["rejection_count"]["value"], 0)
        rows = metrics(IDLE, state(10), pending(20), *FINISH[:3], IDLE)
        self.assert_missing(rows, "T4-T5", "이유를 알 수 없음")

    # 미션마다 따로 계산하고, 미션이 없으면 모두 측정 불가로 남긴다.
    def test_missions(self):
        second = state(100, mission_id="m2")
        trials = {row["trial"] for row in record_run.stage_metrics([IDLE, state(10), IDLE, second])}
        self.assertEqual(trials, {"m1", "m2"})
        self.assert_missing(metrics(), "T0-T1", "받은 메시지 없음")
        self.assert_missing(metrics(IDLE), "T0-T1", "미션이 없음")


# 기능: 이동 거리와 수신 간격 계산을 확인한다.
class PoseMetricsTest(unittest.TestCase):
    """위치 지표를 시험한다."""

    # 튄 구간도 거리에 넣고 횟수를 알리며, 메시지가 없는 로봇은 0으로 채우지 않는다.
    def test_distance_and_gap(self):
        second = 10**9
        samples = [(0, 0.0, 0.0, True), (second, 0.2, 0.0, True), (3 * second, 0.2, 2.0, False)]
        rows = record_run.pose_metrics({"robot1": samples}, 8 * second)
        self.assertEqual([row.get("value") for row in rows], ["2.200", "2.000", None, None])
        self.assertIn("튄 구간 1회", rows[0]["note"])
        self.assertIn("5.000s", rows[1]["note"])
        self.assertIn("측정 불가", rows[2]["note"])

    # 오래 받지 못한 동안 정상 속도로 움직인 거리는 튄 것으로 세지 않는다.
    def test_long_gap_is_not_jump(self):
        rows = record_run.pose_metrics({"robot1": [(0, 0.0, 0.0, True), (10**10, 2.0, 0.0, True)]}, 10**10)
        self.assertIn("튄 구간 0회", rows[0]["note"])


# 파일을 직접 실행했을 때 시험을 시작한다.
if __name__ == "__main__":
    unittest.main()

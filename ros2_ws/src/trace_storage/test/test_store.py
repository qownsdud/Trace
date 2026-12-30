"""trace_storage 단위테스트. ROS와 로봇 없이 임시 DB에서 실행한다."""

from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timedelta, timezone
import sqlite3

import pytest

from trace_storage import PatrolStore, SAME_ITEM_RADIUS_M

NOW = datetime(2026, 12, 30, 6, 0, tzinfo=timezone.utc)


# 시험마다 빈 DB를 준비한다.
@pytest.fixture
def store(tmp_path):
    return PatrolStore(tmp_path / "patrol.sqlite3")


# 바꾸고 싶은 값만 넘겨 관측 1건을 기록한다.
def see(store, event="e1", **changes):
    values = {"label": "black bag", "zone_id": "zone_a", "x": -2.0, "y": 4.0,
              "confidence": 0.8, "robot_id": "robot1", "seen_at": NOW, **changes}
    return store.record_observation(event, **values)


def test_new_item_is_saved(store):
    item, result = see(store, image_uri="/snapshots/patrol/e1.jpg")
    row, = store.find_observations()
    assert result == "created" and row["observation_id"] == item
    assert (row["label"], row["zone_id"], row["x"], row["y"]) == ("black bag", "zone_a", -2.0, 4.0)
    assert row["seen_count"] == 1 and row["image_uri"].endswith("e1.jpg")


def test_same_item_is_updated(store):
    first, _ = see(store, image_uri="/old.jpg")
    later = NOW + timedelta(hours=1)
    second, result = see(store, "e2", label=" Black  BAG ", x=-1.8, robot_id="robot2", seen_at=later)
    row, = store.find_observations()
    assert (first, "updated") == (second, result)
    assert row["seen_count"] == 2 and row["x"] == -1.8 and row["robot_id"] == "robot2"
    # 새 사진이 없으면 이전 사진을 유지한다.
    assert row["image_uri"] == "/old.jpg"
    assert row["first_seen_at"] < row["last_seen_at"]


# 거리, 구역, 이름 중 하나라도 다르면 다른 물품이다.
@pytest.mark.parametrize("change", [
    {"x": -2.0 + SAME_ITEM_RADIUS_M + 0.01}, {"zone_id": "zone_b"}, {"label": "wallet"},
])
def test_different_item_is_separate(store, change):
    see(store)
    assert see(store, "e2", **change)[1] == "created"
    assert len(store.find_observations()) == 2


def test_repeated_event_is_ignored(store):
    see(store)
    assert see(store)[1] == "duplicate"
    assert store.find_observations()[0]["seen_count"] == 1


def test_late_event_keeps_latest_position(store):
    see(store)
    early = NOW - timedelta(hours=1)
    see(store, "e0", x=-2.3, seen_at=early)
    row, = store.find_observations()
    assert row["x"] == -2.0 and row["seen_count"] == 2
    assert row["first_seen_at"].startswith("2026-12-30T05") and row["last_seen_at"].startswith("2026-12-30T06")


def test_search_and_gone(store):
    bag, _ = see(store)
    see(store, "e2", label="brown wallet", zone_id="zone_b", seen_at=NOW + timedelta(minutes=1))
    assert [row["label"] for row in store.find_observations()] == ["brown wallet", "black bag"]
    assert [row["label"] for row in store.find_observations("bag black")] == ["black bag"]
    assert store.find_observations("%") == []
    assert len(store.find_observations(zone_id="zone_b")) == 1
    assert store.mark_gone(bag) and not store.mark_gone(bag)
    assert store.find_observations("bag") == []
    assert len(store.find_observations("bag", include_gone=True)) == 1
    # 없어졌던 자리에 다시 나타난 물품은 새 기록으로 둔다.
    assert see(store, "e3")[1] == "created"


# 찾아간 물품만 지우고 다른 물품은 남긴다.
def test_remove_observation(store):
    bag, _ = see(store)
    see(store, "e2")
    see(store, "e3", label="wallet")
    assert store.remove_observation(bag) and not store.remove_observation(bag)
    assert [row["label"] for row in store.find_observations(include_gone=True)] == ["wallet"]


def test_unresolved_survives_restart_and_lifecycle(store):
    assert store.add_unresolved("m1", "가방", "NOT_FOUND", "검정", "키링", ["zone_a"], NOW)
    assert not store.add_unresolved("m1", "지갑", "ABORTED")
    # 프로세스를 다시 켠 것처럼 새 객체로 연다.
    again = PatrolStore(store.path)
    row, = again.find_unresolved()
    assert (row["item_type"], row["color"], row["selected_zones"]) == ("가방", "검정", ["zone_a"])
    assert again.mark_retried("m1") and again.find_unresolved()[0]["retry_count"] == 1
    assert again.resolve("m1") and not again.resolve("m1") and not again.mark_retried("m1")
    assert again.find_unresolved() == []
    assert again.find_unresolved(include_resolved=True)[0]["resolved_at"]


def test_unresolved_is_oldest_first(store):
    store.add_unresolved("new", "지갑", "ABORTED", created_at=NOW)
    store.add_unresolved("old", "가방", "NOT_FOUND", created_at=NOW - timedelta(days=1))
    assert [row["mission_id"] for row in store.find_unresolved()] == ["old", "new"]


def test_invalid_values_are_rejected(store):
    with pytest.raises(sqlite3.IntegrityError):
        see(store, confidence=1.5)
    with pytest.raises(sqlite3.IntegrityError):
        store.add_unresolved("m1", "가방", "LOST")
    with pytest.raises(ValueError):
        see(store, seen_at=datetime(2026, 12, 30))
    assert store.find_observations() == [] and store.find_unresolved() == []


# Gateway용 연결은 조회만 가능하고, DB가 아직 없어도 오류가 나지 않는다.
def test_read_only(tmp_path, store):
    missing = PatrolStore(tmp_path / "missing.sqlite3", read_only=True)
    assert missing.find_observations() == [] and not missing.path.exists()
    see(store)
    reader = PatrolStore(store.path, read_only=True)
    assert len(reader.find_observations()) == 1
    with pytest.raises(sqlite3.OperationalError):
        see(reader, "e2")


def test_concurrent_updates_are_not_lost(store):
    with ThreadPoolExecutor(8) as pool:
        list(pool.map(lambda number: see(store, f"e{number}"), range(40)))
    row, = store.find_observations()
    assert row["seen_count"] == 40

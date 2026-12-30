"""독립 Mock과 ROS2 Fake에서 동일하게 실행하는 Gateway 왕복 검증."""

import argparse
import asyncio
import json

import httpx
import websockets


# 타임아웃 안에 기대 상태가 발행되는지 확인한다.
async def wait_state(socket, predicate, label):
    async with asyncio.timeout(10):
        while True:
            frame = json.loads(await socket.recv())
            if predicate(frame):
                print("PASS", label, flush=True)
                return frame


# 성공 HTTP 응답을 파싱하되 실제 미션 수락 여부는 응답 필드로 확인한다.
async def post(client, path, data):
    response = await client.post(path, json=data)
    response.raise_for_status()
    return response.json()


# 웹 서버와 상태를 함께 확인하는 반복 가능한 시나리오다.
async def verify(base, transport, fault):
    address = base.replace("http", "ws", 1) + "/ws/status"
    async with httpx.AsyncClient(base_url=base, timeout=8) as client:
        zones = (await client.get("/api/zones")).json()
        metadata = (await client.get("/api/map")).json()
        assert metadata["frame_id"] == "map"
        assert (await client.get(metadata["image_url"])).content.startswith(b"\x89PNG")
        assert (await client.get("/")).status_code == 200
        print("PASS zone and map routes", flush=True)
        body = {
            "item_type": "가방", "color": "검정", "features": "검증용",
            "selected_zones": [zones["zones"][0]["zone_id"]],
            "selected_points": [{"x": -2.21, "y": 2.88}],
            "user_wait_zone_id": zones["user_wait_zones"][0]["zone_id"],
        }
        invalid = await client.post("/api/missions", json={**body, "selected_zones": ["missing"]})
        assert invalid.status_code == 422
        print("PASS invalid zone blocked", flush=True)

        # 로그인 전에는 직원 데이터와 제어가 막혀야 한다.
        assert (await client.get("/api/reports")).status_code == 401
        assert (await client.post("/api/login", json={"login_id": "tester", "password": "x"})).status_code == 401
        login = await post(client, "/api/login", {"login_id": "tester", "password": "test-pw"})
        client.headers["Authorization"] = f"Bearer {login['token']}"
        print("PASS staff login required", flush=True)

        async with websockets.connect(address) as socket:
            await socket.send(login["token"])
            await wait_state(socket, lambda f: f["staff"] and f["mission"] and f["mission"]["fc_stage"] == "FC-01"
                             and set(f["health"]) == {"system", "robot1", "robot2"}
                             and f["transport"] == transport, "initial mission and health for both robots")
            result = await post(client, "/api/missions", body)
            assert result["accepted"] and result["receipt_no"]
            mission = result["mission_id"]
            assert any(row["mission_id"] == mission for row in (await client.get("/api/reports")).json())
            duplicate = await post(client, "/api/missions", body)
            assert duplicate["accepted"] is False
            print("PASS submit, SQLite lookup and single active mission", flush=True)
            assert (await post(client, f"/api/missions/{mission}/departure", {"confirmed": True}))["started"] is False

            if fault:
                await wait_state(socket, lambda f: f["mission"]["fc_stage"] == "FC-09"
                                 and f["health"].get("system", {}).get("error_code") == "ERR_COMM_LOST",
                                 "fault and health event")
                assert (await post(client, f"/api/missions/{mission}/control",
                                   {"command": "RESUME", "reason": "복구 전 확인"}))["success"] is False
                await wait_state(socket, lambda f: f["mission"]["fc_stage"] == "FC-09"
                                 and f["health"].get("system", {}).get("is_ready") is True,
                                 "health returns before manual resume")
                assert (await post(client, f"/api/missions/{mission}/control",
                                   {"command": "RESUME", "reason": "Fake 복구"}))["success"]

            frame = await wait_state(socket, lambda f: bool(f["mission"]["pending_candidate"]), "first candidate")
            candidate = frame["mission"]["pending_candidate"]
            candidate_id = candidate["candidate_id"]
            assert candidate["mission_id"] == mission
            photo = await client.get(candidate["image_uri"])
            assert photo.status_code == 200 and photo.content.startswith(b"\xff\xd8")
            print("PASS candidate JPEG", flush=True)

            async with websockets.connect(address) as reopened:
                async with asyncio.timeout(3):
                    latest = json.loads(await reopened.recv())
                assert latest["mission"]["pending_candidate"]["candidate_id"] == candidate_id
                print("PASS first WebSocket frame after reconnect restores current candidate", flush=True)

            decision = f"/api/candidates/{candidate_id}/decision"
            assert (await post(client, decision, {"mission_id": "wrong", "accept": True}))["processed"] is False
            assert (await post(client, decision, {"mission_id": mission, "accept": False}))["processed"]
            assert (await post(client, decision, {"mission_id": mission, "accept": False}))["processed"] is False
            print("PASS old, duplicate and mismatched candidate IDs", flush=True)

            frame = await wait_state(socket, lambda f: (
                (f["mission"]["pending_candidate"] or {}).get("candidate_id") not in (None, candidate_id)
            ), "reject then new candidate")
            new = frame["mission"]["pending_candidate"]
            accepted = await post(client, f"/api/candidates/{new['candidate_id']}/decision",
                                  {"mission_id": mission, "accept": True})
            assert accepted["processed"] is True
            frame = await wait_state(socket, lambda f: f["mission"]["waiting_departure_confirm"],
                                     "candidate accepted then wait for departure")
            finder = new["robot_id"]
            guide = "robot1" if finder == "robot2" else "robot2"
            assert frame["mission"][finder + "_role"] == 3 and frame["mission"][guide + "_role"] == 4

            departure = await post(client, f"/api/missions/{mission}/departure", {"confirmed": True})
            assert departure["started"] is True
            await wait_state(socket, lambda f: "안내를 완료" in f["mission"]["status_message"], "departure and escort result")
            assert (await post(client, f"/api/missions/{mission}/control", {"command": "FINISH"}))["success"]
            await wait_state(socket, lambda f: f["mission"]["mission_id"] == "", "finish and refreshed UI state")

            another = await post(client, "/api/missions", body)
            assert another["accepted"]
            assert (await post(client, f"/api/missions/{another['mission_id']}/control", {
                "command": "ABORT",
            }))["success"]
            await wait_state(socket, lambda f: f["mission"]["mission_id"] == "", "staff abort")
            print("PASS all gateway criteria", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base")
    parser.add_argument("--transport", choices=("mock", "real"), required=True)
    parser.add_argument("--fault", action="store_true")
    arguments = parser.parse_args()
    asyncio.run(verify(arguments.base, arguments.transport, arguments.fault))

#!/usr/bin/env python3
"""정적 지도 위에서 1차(고정 웨이포인트+360° 스캔)와 2차(공유 커버리지 격자)를 비교하는 시뮬레이션 기준선 도구.

주의:
- 이 도구는 정적 지도(mode: sim) 이론 기준선만 계산하며, 실물 주행 결과가 아니다.
- 실물 주행 시험 결과와 절대 섞어서 보고하지 않는다.
- 실행 전 ROS 2 환경과 ros2_ws/install/setup.bash를 source해야 한다.
- 그래프 축·범례는 한글 폰트 미설치 환경을 고려해 영문 라벨을 사용한다.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import matplotlib

# 화면 없는 환경에서도 안전하게 PNG를 저장한다.
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

# 저장소 루트와 기본 지도/구역 파일 경로(개인 절대 경로 미사용).
REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MAP_YAML = REPO_ROOT / "ros2_ws/src/trace_bringup/maps/map.yaml"
DEFAULT_ZONES_YAML = REPO_ROOT / "ros2_ws/src/trace_bringup/config/zones.yaml"


def load_static_occupancy_grid(map_yaml_path: Path):
    """map.yaml과 PGM 이미지를 읽어 nav_msgs.msg.OccupancyGrid 객체를 반환한다.

    입력: map_yaml_path(map.yaml 경로).
    출력: ROS 2 OccupancyGrid 메시지 객체.
    주의: 이미지 상하 반전(np.flipud)을 적용해 ROS 지도 좌표계와 일치시킨다.
    """
    from nav_msgs.msg import OccupancyGrid  # ROS 환경에서만 필요
    from PIL import Image  # PGM 읽기

    map_yaml_path = Path(map_yaml_path)  # 문자열 입력 허용
    meta = yaml.safe_load(map_yaml_path.read_text(encoding="utf-8"))  # 지도 메타정보
    with Image.open(map_yaml_path.parent / meta["image"]) as image:  # yaml 기준 상대 경로
        pixels = np.flipud(np.array(image.convert("L"), dtype=float))  # 아래 행이 먼저
    # negate가 0이면 어두울수록 점유 확률이 높다.
    occupancy = pixels / 255.0 if meta.get("negate", 0) else (255.0 - pixels) / 255.0
    data = np.full(pixels.shape, -1, dtype=np.int8)  # 기본값은 미지
    data[occupancy >= meta["occupied_thresh"]] = 100  # 점유
    data[occupancy <= meta["free_thresh"]] = 0  # 자유

    grid = OccupancyGrid()  # 반환 메시지
    grid.header.frame_id = "map"  # 기준 프레임
    grid.info.resolution = float(meta["resolution"])  # 셀 크기(m)
    grid.info.height, grid.info.width = data.shape  # 행·열 수
    grid.info.origin.position.x = float(meta["origin"][0])  # 원점 X
    grid.info.origin.position.y = float(meta["origin"][1])  # 원점 Y
    grid.info.origin.orientation.w = 1.0  # 회전 없음
    grid.data = data.flatten().tolist()  # 행 우선 1차원 배열
    return grid


def _summarize(grid, version: str, viewpoints: int) -> dict:
    """구역별 관측 셀/전체 자유 셀 비율(%)을 결과 dict로 정리한다."""
    stats = grid.get_zone_stats()  # 구역별 셀 수
    for stat in stats.values():  # 구역별 퍼센트 추가
        total = stat["total_cells"]  # 전체 자유 셀
        stat["pct"] = 100.0 * stat["seen_cells"] / total if total else 0.0
    rooms = [s["pct"] for s in stats.values() if not s["allow_multi_robot"]]  # 방 구역
    lobby = [s["pct"] for s in stats.values() if s["allow_multi_robot"]]  # 로비 구역
    total_cells = sum(s["total_cells"] for s in stats.values())  # 전체 분모
    seen_cells = sum(s["seen_cells"] for s in stats.values())  # 전체 분자
    return {
        "version": version,  # 1st 또는 2nd
        "mode": "sim",  # 시뮬레이션 표시
        "viewpoints": viewpoints,  # 관측 횟수
        "total_pct": 100.0 * seen_cells / total_cells if total_cells else 0.0,
        "rooms_pct": sum(rooms) / len(rooms) if rooms else 0.0,  # 방 구역 평균
        "lobby_pct": sum(lobby) / len(lobby) if lobby else 0.0,  # 로비 비율
        "zone_stats": stats,  # 구역별 상세
    }


def run_1st_integration_sim(occ_grid, zones_cfg: dict) -> dict:
    """1차 통합 방식(고정 search_waypoints 방문 + 방 마지막 지점 4방향 360° 스캔) 시뮬레이션을 실행한다.

    입력: occ_grid(OccupancyGrid), zones_cfg(zones.yaml 파싱 dict).
    출력: version, mode('sim'), viewpoints, total_pct, rooms_pct, lobby_pct, zone_stats dict.
    """
    from trace_navigation.coverage_grid import CoverageGrid  # ROS 작업 공간 필요

    grid = CoverageGrid.from_occupancy_grid(occ_grid, zones_cfg)  # 공통 평가 격자
    viewpoints = 0  # 관측 횟수
    for zone in zones_cfg.get("zones", []):  # 방 순회
        waypoints = zone.get("search_waypoints", [])  # 고정 웨이포인트
        for number, point in enumerate(waypoints):
            turns = 4 if number == len(waypoints) - 1 else 1  # 마지막 지점만 4방향
            for k in range(turns):  # 90도 간격 관측
                grid.mark_visible(
                    point["x"], point["y"], point["yaw"] + k * math.pi / 2, dt=2.0)
                viewpoints += 1
    return _summarize(grid, "1st", viewpoints)


def run_2nd_integration_sim(
    occ_grid,
    zones_cfg: dict,
    priority_zones: Sequence[str] = (),
) -> dict:
    """2차 통합 방식(공유 커버리지 격자 기반 2대 동적 탐색) 시뮬레이션을 실행한다.

    입력: occ_grid(OccupancyGrid), zones_cfg(zones.yaml 파싱 dict), priority_zones(우선 구역 목록).
    출력: version, mode('sim'), viewpoints, total_pct, rooms_pct, lobby_pct, zone_stats dict.
    """
    from trace_navigation.coverage_grid import CoverageGrid  # ROS 작업 공간 필요

    grid = CoverageGrid.from_occupancy_grid(occ_grid, zones_cfg)  # 공통 평가 격자
    poses = {  # 설정이 없을 때 쓰는 zones.yaml 도크 앞 좌표
        "robot1": (-0.714, -0.026, 0.0),
        "robot2": (-0.605, -1.140, 0.0),
    }
    for entry in zones_cfg.get("dock_approach_poses", []):  # 설정 좌표 우선
        if entry.get("robot_ns") in poses:
            pose = entry["pose"]  # 시작 자세
            poses[entry["robot_ns"]] = (pose["x"], pose["y"], pose["yaw"])
    locks = {name: "" for name in poses}  # 로봇별 잠금 방
    names = list(poses)  # 교대 순서
    idle = 0  # 연속으로 후보가 없었던 횟수
    viewpoints = 0  # 관측 횟수
    for step in range(200):  # 최대 200스텝
        name = names[step % len(names)]  # 이번 차례 로봇
        others = {n: p for n, p in poses.items() if n != name}  # 상대 로봇 자세
        batch, locks[name] = grid.select_next_batch(
            name, poses[name], others, list(priority_zones),
            current_locked_zone=locks[name])
        if not batch:  # 선택할 시점 없음
            idle += 1
            if idle >= 4:  # 두 로봇 모두 두 번 연속 없음
                break
            continue
        idle = 0  # 후보가 있으면 초기화
        for x, y, yaw, _zone in batch:  # 배치 순서대로 관측
            grid.mark_visible(x, y, yaw, 2.0)
            grid.mark_viewpoint_visited(x, y, yaw)
            poses[name] = (x, y, yaw)  # 로봇 위치 갱신
            viewpoints += 1
    return _summarize(grid, "2nd", viewpoints)


def write_sim_outputs(sim_1st: dict, sim_2nd: dict, out_dir: Path) -> dict:
    """비교 결과 CSV, 영문 라벨 PNG 막대 그래프, mode: sim 명시 README.md를 out_dir에 저장한다.

    입력: run_1st_integration_sim() 결과, run_2nd_integration_sim() 결과, 저장 폴더 Path.
    출력: 생성된 파일 경로 dict(csv, png, readme).
    """
    out_dir = Path(out_dir)  # 저장 폴더
    out_dir.mkdir(parents=True, exist_ok=True)  # 폴더 생성
    paths = {
        "csv": out_dir / "sim_coverage_compare.csv",
        "png": out_dir / "sim_coverage_compare.png",
        "readme": out_dir / "README.md",
    }
    sims = (sim_1st, sim_2nd)  # 비교 대상
    with paths["csv"].open("w", encoding="utf-8", newline="") as stream:  # 표 저장
        writer = csv.writer(stream)
        writer.writerow(["version", "mode", "zone_id", "total_cells", "seen_cells",
                         "coverage_pct", "viewpoints"])  # 헤더
        for sim in sims:
            for zone_id, stat in sim["zone_stats"].items():  # 구역별 행
                writer.writerow([sim["version"], sim["mode"], zone_id, stat["total_cells"],
                                 stat["seen_cells"], f"{stat['pct']:.1f}", sim["viewpoints"]])
            for name in ("total", "rooms", "lobby"):  # 합산 행
                writer.writerow([sim["version"], sim["mode"], name, "", "",
                                 f"{sim[name + '_pct']:.1f}", sim["viewpoints"]])

    zones = list(sim_2nd["zone_stats"])  # 구역 순서
    index = np.arange(len(zones) + 1)  # 구역 + 전체
    fig, axis = plt.subplots(figsize=(9, 5))  # 그래프 생성
    for offset, sim in zip((-0.2, 0.2), sims):
        values = [sim["zone_stats"].get(z, {}).get("pct", 0.0) for z in zones]  # 구역 비율
        values.append(sim["total_pct"])  # 전체 비율
        bars = axis.bar(index + offset, values, 0.4, label=f"{sim['version']} (sim)")
        axis.bar_label(bars, fmt="%.1f", fontsize=8)  # 막대 값 표시
    axis.set_xticks(index, zones + ["total"])  # 구역 이름
    axis.set_ylim(0, 110)  # 퍼센트 범위
    axis.set_title("Static-map coverage baseline (simulation)")  # 제목
    axis.set_xlabel("Zone")  # X축
    axis.set_ylabel("Coverage (%)")  # Y축
    axis.legend()  # 범례
    fig.tight_layout()  # 겹침 방지
    fig.savefig(paths["png"], dpi=150)  # PNG 저장
    plt.close(fig)  # 메모리 해제

    lines = [  # 설명 문서
        "# 커버리지 정적 지도 기준선", "",
        "- `mode: sim`",
        "- 정적 지도 위 이론 기준선이며 **실물 주행 결과가 아닙니다.** 실물 결과와 섞지 않습니다.",
        "- 이동 시간, AMCL 오차, 장애물, 주행 중 관측은 반영하지 않았습니다.",
        "- 커버리지율: 관측 확정 셀 / 구역의 전체 자유 셀. 방 값은 방 구역 비율의 평균입니다.", "",
        "| 방식 | 전체(%) | 방(%) | 로비(%) | 관측 횟수 |", "|---|---|---|---|---|",
    ]
    lines += [  # 방식별 결과 행
        f"| {s['version']} | {s['total_pct']:.1f} | {s['rooms_pct']:.1f} | "
        f"{s['lobby_pct']:.1f} | {s['viewpoints']} |" for s in sims]
    paths["readme"].write_text("\n".join(lines) + "\n", encoding="utf-8")  # 문서 저장
    return paths


def main(argv: Optional[Sequence[str]] = None) -> int:
    """명령행 인자(--map-yaml, --zones-yaml, --out-dir)를 받아 정적 지도 기준선 비교를 실행한다.

    입력: 인자 목록(None이면 sys.argv).
    출력: 종료 코드(0 정상).
    """
    parser = argparse.ArgumentParser(description="1차 vs 2차 커버리지 sim 비교")  # 인자 정의
    parser.add_argument("--map-yaml", type=Path, default=DEFAULT_MAP_YAML, help="지도 yaml")
    parser.add_argument("--zones-yaml", type=Path, default=DEFAULT_ZONES_YAML, help="구역 yaml")
    parser.add_argument("--out-dir", type=Path, required=True, help="결과 저장 폴더")
    args = parser.parse_args(argv)  # 인자 해석
    for source in (args.map_yaml, args.zones_yaml):  # 입력 파일 확인
        if not source.is_file():
            print(f"입력 파일이 없습니다: {source}")
            return 1
    occ_grid = load_static_occupancy_grid(args.map_yaml)  # 정적 지도
    zones_cfg = yaml.safe_load(args.zones_yaml.read_text(encoding="utf-8"))  # 구역 설정
    sim_1st = run_1st_integration_sim(occ_grid, zones_cfg)  # 1차 방식
    sim_2nd = run_2nd_integration_sim(occ_grid, zones_cfg)  # 2차 방식
    paths = write_sim_outputs(sim_1st, sim_2nd, args.out_dir)  # 결과 저장
    for sim in (sim_1st, sim_2nd):  # 요약 출력
        print(f"[sim] {sim['version']}: total {sim['total_pct']:.1f}%, "
              f"rooms {sim['rooms_pct']:.1f}%, lobby {sim['lobby_pct']:.1f}%, "
              f"viewpoints {sim['viewpoints']}")
    print("저장: " + ", ".join(p.name for p in paths.values()))  # 파일 이름만 출력
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

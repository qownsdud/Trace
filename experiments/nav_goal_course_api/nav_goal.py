#!/usr/bin/env python3
# Copyright 2022 Clearpath Robotics, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# @author Roni Kreinin (rkreinin@clearpathrobotics.com)
"""강의 자료 nav_to_pose.py의 사본. 목표 좌표를 실행할 때 입력받도록 바꿨다.

입력: 목표 x(m), y(m), 방향(도). map 좌표 기준이다.
동작: 도크에서 나온 뒤 처음 위치를 지정하고 목표까지 이동한다. 로봇이 실제로 움직인다.
주의: Ctrl+C로 이 프로그램을 꺼도 로봇은 계속 갈 수 있다. 멈출 때는 robot-stop을 쓴다.
"""
import argparse
import time

import rclpy
from rclpy.utilities import remove_ros_args
from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Navigator


def main():
    """목표를 입력받아 제공되는 TurtleBot4Navigator로 이동한다."""
    # 목표가 빠지거나 숫자가 아니면 로봇에 연결하기 전에 끝낸다.
    parser = argparse.ArgumentParser(description='도크에서 출발해 목표 좌표로 이동')
    parser.add_argument('x', type=float, help='목표 x(m)')
    parser.add_argument('y', type=float, help='목표 y(m)')
    parser.add_argument('yaw', type=float, help='도착 방향(도)')
    args = parser.parse_args(remove_ros_args()[1:])

    rclpy.init()
    navigator = TurtleBot4Navigator(namespace='robot1')

    # 도크에서 시작해야 처음 위치가 맞으므로, 나와 있으면 먼저 도킹한다.
    if not navigator.getDockedStatus():
        navigator.info('Docking before initialising pose')
        navigator.dock()
    navigator.undock()

    # LiDAR가 켜지고 데이터가 들어올 시간을 준다.
    time.sleep(5.0)

    # 도크에서 나온 직후의 위치이다. 2026-12-29에 LiDAR로 맞춘 값(-0.073, 0.013)과 약 3cm 차이다.
    navigator.setInitialPose(navigator.getPoseStamped([-0.048, 0.008], 179.4))
    time.sleep(1.0)

    # 위치 추정과 Nav2가 준비될 때까지 기다린다.
    navigator.waitUntilNav2Active()

    # 목표로 이동하고 도착, 취소, 실패 중 하나를 화면에 표시한다.
    navigator.startToPose(navigator.getPoseStamped([args.x, args.y], args.yaw))
    rclpy.shutdown()


if __name__ == '__main__':
    main()

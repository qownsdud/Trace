"""로봇에 꽂은 웹캠 영상을 ROS 토픽으로 보낸다. 비전 노트북이 아니라 로봇(라즈베리파이)에서 켠다.

받는 곳이 있을 때만 보낸다. 비전은 이용객을 안내하는 동안에만 받으므로, 그 밖에는 압축도 전송도 하지 않는다.
로봇에는 이 패키지가 없으므로 이 파일만 옮겨 바로 실행한다. 그래서 다른 파일을 불러오지 않는다.
    scp webcam_pub.py ubuntu@로봇IP:~
    python3 webcam_pub.py robot2 --device 0
보내는 토픽: /robot2/webcam/image_raw/compressed
"""
import argparse
import time

import cv2
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

MAX_FAIL = 30  # 영상을 연달아 이만큼(약 3초) 못 읽으면 선이 빠진 것으로 본다


def open_camera(device):
    """웹캠을 연다."""
    camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))  # 압축된 채로 받아 USB 부담을 줄인다
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)  # 사람 찾기 모델이 쓰는 크기와 같다
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # 밀린 옛 영상이 쌓이지 않게 한다
    if not camera.isOpened():
        raise SystemExit(f'/dev/video{device}를 열지 못했습니다. 다른 번호로 해 보세요')
    return camera


def main():
    """끌 때까지 웹캠을 읽어 정한 횟수만큼 보낸다."""
    parser = argparse.ArgumentParser(description='웹캠 영상 보내기')
    parser.add_argument('robot', help='robot1 또는 robot2')
    parser.add_argument('--device', type=int, default=0, help='/dev/video 뒤의 번호')
    parser.add_argument('--hz', type=float, default=10.0, help='1초에 보낼 장수. 받는 쪽은 1초에 5장을 쓴다')
    args = parser.parse_args()
    camera = open_camera(args.device)
    rclpy.init()
    node = rclpy.create_node('webcam_pub')
    topic = f'/{args.robot}/webcam/image_raw/compressed'
    # 늦은 영상을 다시 보내지 않는다(BEST_EFFORT). 다음 영상을 쓰면 되기 때문이다.
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(CompressedImage, topic, qos)
    print(f'{topic} 준비됨. 받는 곳이 생기면 보냅니다. 끝내려면 Ctrl+C')
    next_send, last_print = 0.0, time.monotonic()
    count = failed = 0
    sending = False  # 지금 보내는 중인지
    try:
        while rclpy.ok():
            ok, image = camera.read()  # 새 영상이 올 때까지 기다린다
            if not ok:
                failed += 1
                if failed >= MAX_FAIL:
                    raise SystemExit('웹캠 영상이 끊겼습니다. 선을 확인하고 다시 켜세요')
                time.sleep(0.1)
                continue
            failed = 0
            now = time.monotonic()
            # 쉬는 동안에도 웹캠은 계속 읽는다. 그래야 선이 빠진 것을 알고, 시작할 때 옛 영상을 보내지 않는다.
            wanted = publisher.get_subscription_count() > 0
            if wanted != sending:
                sending, count, last_print = wanted, 0, now
                print('보내기 시작' if wanted else '받는 곳이 없어 쉽니다')
            if not sending:
                continue
            if now < next_send:  # 정한 횟수보다 많이 보내지 않는다
                continue
            next_send = now + 0.9 / args.hz  # 웹캠이 영상을 주는 때와 어긋나 한 번씩 건너뛰지 않게 조금 짧게 둔다
            message = CompressedImage(format='jpeg')
            message.header.stamp = node.get_clock().now().to_msg()
            message.header.frame_id = 'webcam'
            # 품질 80: 와이파이 부담을 줄이면서 옷 색과 모양은 알아볼 수 있는 정도
            message.data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            publisher.publish(message)
            count += 1
            if now - last_print >= 5.0:  # 잘 보내고 있는지 5초마다 알려 준다
                print(f'1초에 {count / (now - last_print):.1f}장, 한 장 {len(message.data) / 1000:.0f}KB, '
                      f'{image.shape[1]}x{image.shape[0]}')
                count, last_print = 0, now
    except KeyboardInterrupt:
        pass  # 사람이 끈 것이므로 오류로 보지 않는다
    finally:
        camera.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

"""
=========================================================
 wAIld scope - 통합 주행 테스트 코드
=========================================================
구성 요소 3가지를 하나로 합쳤습니다.
  1) 조이스틱(Xbox 컨트롤러) - 수동 주행
  2) YDLIDAR X4PRO - 장애물 감지 (항상 최우선 안전장치)
  3) AprilTag(MQTT) - 자율 추종 주행

우선순위: 라이다 안전정지 > 자율(태그) 모드 > 수동(조이스틱) 모드
컨트롤러 버튼 0(보통 A버튼)을 누르면 수동/자율 모드가 전환됩니다.

실험하실 때는 아래 "튜닝 가능한 값" 구간만 건드리시면 됩니다.
=========================================================
"""

import time
import math
import threading
import json

import pygame
from gpiozero import Motor
import ydlidar
import paho.mqtt.client as mqtt


# =========================================================
# 튜닝 가능한 값 (실험할 때 여기만 바꾸면 됩니다)
# =========================================================

# ---- 모터/조향 ----
MAX_SPEED = 0.6        # 모터 최대 출력 (0.0 ~ 1.0). 급발진 방지용 상한
DEADZONE = 0.15        # 조이스틱 스틱 데드존 (이 값 이하는 0으로 무시)

# ---- 라이다 안전정지 ----
LIDAR_PORT = "/dev/ttyUSB0"
LIDAR_MIN_VALID = 0.15   # 이보다 가까운 값은 무효 포인트로 간주(노이즈 제거)
LIDAR_MAX_VALID = 8.0    # 이보다 먼 값은 장애물 회피에 필요 없어 무시
LIDAR_FRONT_ANGLE = 20   # 정면 기준 좌우 몇 도까지 볼지 (예: 20 = -20~20도)
SAFE_DISTANCE = 0.30     # 이 거리(m) 이내에 장애물이 있으면 강제 정지

# ---- AprilTag(MQTT) 자율주행 ----
MQTT_BROKER = "localhost"      # 팀 백엔드에서 브로커 주소 확인해서 바꾸기
MQTT_PORT = 1883
MQTT_TOPIC = "robot/control/apriltag"

TAG_STOP_DIST = 0.4     # 태그까지 이 거리(m) 이하면 도착으로 보고 정지
STEER_GAIN = 1.5         # 좌우 편차(x)를 조향값으로 바꿀 때 곱하는 비례상수
AUTO_THROTTLE = 0.4      # 자율모드 기본 전진 속도 (0~1)

STALE_SLOW_SEC = 0.5     # 이 시간(초) 이상 새 메시지가 없으면 서행
STALE_STOP_SEC = 1.5     # 이 시간(초) 이상 없으면 완전 정지
SEARCH_TIMEOUT_SEC = 5.0 # 이 시간 이상 태그를 못 찾으면 탐색도 포기하고 정지
SEARCH_STEER = 0.35      # 태그를 잃었을 때 제자리 탐색 회전 강도


# =========================================================
# 모터 (좌측: MOTORA+MOTORB / 우측: MOTORC+MOTORD)
# 실제로 방향이 반대로 나오면 forward=, backward= 순서만 바꾸면 됩니다.
# =========================================================
left_motor1 = Motor(forward=5, backward=6)     # MOTORA
left_motor2 = Motor(forward=12, backward=16)   # MOTORB
right_motor1 = Motor(forward=13, backward=19)  # MOTORC
right_motor2 = Motor(forward=20, backward=26)  # MOTORD


def drive(throttle, steer):
    """throttle, steer: -1.0 ~ 1.0. 스키드(탱크) 조향으로 좌/우 트랙 속도를 계산해 출력."""
    left = throttle + steer
    right = throttle - steer
    m = max(abs(left), abs(right), 1.0)
    left /= m
    right /= m
    left_val = left * MAX_SPEED
    right_val = right * MAX_SPEED
    left_motor1.value = left_val
    left_motor2.value = left_val
    right_motor1.value = right_val
    right_motor2.value = right_val


def stop_all():
    for m in (left_motor1, left_motor2, right_motor1, right_motor2):
        m.stop()


# =========================================================
# 라이다: 별도 쓰레드에서 계속 스캔, 최신 최근접 거리만 전역변수로 공유
# =========================================================
_lidar_lock = threading.Lock()
_latest_min_dist = 999.0  # 999 = "장애물 없음"으로 취급


def get_min_dist():
    with _lidar_lock:
        return _latest_min_dist


def lidar_worker():
    global _latest_min_dist
    ydlidar.os_init()
    laser = ydlidar.CYdLidar()
    laser.setlidaropt(ydlidar.LidarPropSerialPort, LIDAR_PORT)
    laser.setlidaropt(ydlidar.LidarPropSerialBaudrate, 128000)
    laser.setlidaropt(ydlidar.LidarPropLidarType, ydlidar.TYPE_TRIANGLE)
    laser.setlidaropt(ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL)
    laser.setlidaropt(ydlidar.LidarPropScanFrequency, 8.0)
    laser.setlidaropt(ydlidar.LidarPropSampleRate, 5)
    laser.setlidaropt(ydlidar.LidarPropSingleChannel, True)

    if not laser.initialize():
        print("[LIDAR] 초기화 실패 - 이 쓰레드는 계속 999(장애물없음)만 보고합니다")
        return
    if not laser.turnOn():
        print("[LIDAR] 시작 실패")
        return

    scan = ydlidar.LaserScan()
    while ydlidar.os_isOk():
        r = laser.doProcessSimple(scan)
        if r:
            pts = [
                p.range for p in scan.points
                if LIDAR_MIN_VALID < p.range < LIDAR_MAX_VALID
                and -LIDAR_FRONT_ANGLE < (p.angle * 180.0 / math.pi) < LIDAR_FRONT_ANGLE
            ]
            with _lidar_lock:
                _latest_min_dist = min(pts) if pts else 999.0
        time.sleep(0.05)

    laser.turnOff()
    laser.disconnecting()


# =========================================================
# AprilTag: MQTT로 받은 최신 태그 정보를 전역변수로 공유
# =========================================================
_tag_lock = threading.Lock()
_latest_tag = {"detected": False, "x": 0.0, "z": 0.0, "yaw": 0.0}
_latest_tag_time = 0.0  # 메시지를 "받은" 시각 (신선도 체크용)


def get_tag_state():
    with _tag_lock:
        return dict(_latest_tag), _latest_tag_time


def _on_mqtt_message(client, userdata, msg):
    global _latest_tag, _latest_tag_time
    try:
        payload = json.loads(msg.payload.decode())
    except (json.JSONDecodeError, UnicodeDecodeError):
        return
    with _tag_lock:
        _latest_tag = payload
        _latest_tag_time = time.time()


def start_mqtt():
    client = mqtt.Client()
    client.on_message = _on_mqtt_message
    client.connect(MQTT_BROKER, MQTT_PORT, keepalive=10)
    client.subscribe(MQTT_TOPIC)
    client.loop_start()
    return client


def autonomous_drive():
    """AprilTag 값으로 throttle/steer 계산. 라이다 안전장치는 메인 루프에서 별도로 덮어씌움."""
    tag, tag_time = get_tag_state()
    age = time.time() - tag_time if tag_time > 0 else 999.0

    if age > STALE_STOP_SEC:
        if age > STALE_STOP_SEC + SEARCH_TIMEOUT_SEC:
            # 오래 못 찾았으면 완전히 포기하고 정지
            return 0.0, 0.0
        # 마지막으로 본 방향(x 부호)으로 제자리 탐색 회전
        last_x = tag.get("x", 0.0)
        search_dir = 1.0 if last_x >= 0 else -1.0
        return 0.0, search_dir * SEARCH_STEER

    if age > STALE_SLOW_SEC:
        # 신호가 살짝 늦음 - 서행하며 직진 유지
        return 0.2, 0.0

    if not tag.get("detected", False):
        # 최근 메시지는 왔지만 태그 자체가 안 보임 -> 위와 동일하게 처리
        return 0.0, 0.0

    x = tag.get("x", 0.0)
    z = tag.get("z", 0.0)
    # yaw는 노이즈가 커서 조향 계산에 쓰지 않음 (명세서 참고)

    if z <= TAG_STOP_DIST:
        throttle = 0.0
    else:
        throttle = AUTO_THROTTLE

    steer = max(-1.0, min(1.0, x * STEER_GAIN))
    return throttle, steer


# =========================================================
# 메인 루프
# =========================================================
def main():
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        print("게임패드가 감지되지 않았습니다.")
        return
    joy = pygame.joystick.Joystick(0)
    joy.init()
    print(f"연결된 컨트롤러: {joy.get_name()}")

    threading.Thread(target=lidar_worker, daemon=True).start()
    start_mqtt()

    autonomous_mode = False
    prev_button_state = False

    def apply_deadzone(v, dz=DEADZONE):
        return 0.0 if abs(v) < dz else v

    try:
        while True:
            pygame.event.pump()

            # 버튼 0을 눌렀다 뗀 순간(엣지)에만 모드 전환 (누르고 있는 동안 계속 안 바뀌게)
            button_state = joy.get_button(0)
            if button_state and not prev_button_state:
                autonomous_mode = not autonomous_mode
                print(f"[모드 전환] {'자율(AprilTag)' if autonomous_mode else '수동(조이스틱)'} 모드")
            prev_button_state = button_state

            if autonomous_mode:
                throttle, steer = autonomous_drive()
            else:
                throttle = apply_deadzone(-joy.get_axis(4))  # 오른쪽 스틱 상하 -> 전후진
                steer = apply_deadzone(joy.get_axis(0))       # 왼쪽 스틱 좌우 -> 조향

            # ---- 라이다 안전장치: 모드와 무관하게 항상 최우선으로 적용 ----
            dist = get_min_dist()
            if throttle > 0 and dist < SAFE_DISTANCE:
                throttle = 0.0

            drive(throttle, steer)
            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\n종료 중...")
    finally:
        stop_all()
        pygame.quit()


if __name__ == "__main__":
    main()
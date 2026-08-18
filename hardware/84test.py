"""
=========================================================
 wAIld scope - 통합 주행 코드 (최종, LiveKit 동적 토큰 버전)
=========================================================
입력 소스 3가지, 우선순위 순:
  1) 라이다 안전정지        - 항상 최우선, 모든 모드를 덮어씀
  2) 자율(AprilTag) 모드    - MQTT(robot/control/apriltag)로 받은 x/z 사용
  3) 수동 모드              - LiveKit 데이터 채널(throttle/steer) 또는
                              로컬 조이스틱 중 하나

LiveKit 접속 흐름 (고정 토큰 아님, Pi가 스스로 발급받지 않음):
  백엔드 -> MQTT robot/JIRI-CAM-01/stream 로
      {"action":"START","token":"...","wsUrl":"...","room":"..."} 발행
  Pi는 이 메시지를 MQTT로 받아서, 그 안의 token/wsUrl/room을
  그대로 써서 LiveKit 룸에 접속함. START 메시지가 오기 전까지는
  LiveKit 연결을 시도하지 않음.

모드 전환:
  - LiveKit으로 {"mode": "auto"} / {"mode": "manual"} 메시지가 오면 그걸 따름
  - 로컬 조이스틱 버튼 0번을 눌러도 수동/자율 토글 가능 (LiveKit 안 붙어도 테스트 가능)

실험하실 때는 "튜닝 가능한 값" 구간만 건드리면 됩니다.
=========================================================
"""

import time
import math
import json
import asyncio
import threading

import pygame
from gpiozero import Motor
import ydlidar
import paho.mqtt.client as mqtt
from livekit import rtc


# =========================================================
# 튜닝 가능한 값
# =========================================================

# ---- 모터/조향 ----
MAX_SPEED = 0.6
DEADZONE = 0.15

# ---- 라이다 안전정지 ----
LIDAR_PORT = "/dev/ttyUSB0"
LIDAR_MIN_VALID = 0.15
LIDAR_MAX_VALID = 8.0
LIDAR_FRONT_ANGLE = 20
SAFE_DISTANCE = 0.30

# ---- AprilTag(MQTT) 자율주행 ----
MQTT_BROKER = "localhost"          # 팀 백엔드에서 실제 브로커 주소 확인
MQTT_PORT = 1883
MQTT_TOPIC_APRILTAG = "robot/control/apriltag"

TAG_STOP_DIST = 0.4
STEER_GAIN = 1.5
AUTO_THROTTLE = 0.4

STALE_SLOW_SEC = 0.5
STALE_STOP_SEC = 1.5
SEARCH_TIMEOUT_SEC = 5.0
SEARCH_STEER = 0.35

# ---- LiveKit(수동 조종 + 모드 전환) ----
# 토큰/room은 고정값이 아니라 START 메시지로 매번 새로 받음
DEVICE_ID = "JIRI-CAM-01"
MQTT_TOPIC_STREAM = f"robot/{DEVICE_ID}/stream"
LIVEKIT_STALE_SEC = 1.0   # 이 시간 이상 새 조종신호 없으면 정지 처리


# =========================================================
# 모터
# =========================================================
left_motor1 = Motor(forward=5, backward=6)     # MOTORA
left_motor2 = Motor(forward=12, backward=16)   # MOTORB
right_motor1 = Motor(forward=13, backward=19)  # MOTORC
right_motor2 = Motor(forward=20, backward=26)  # MOTORD


def drive(throttle, steer):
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
# 라이다: 별도 쓰레드, 최신 최근접 거리만 전역 공유
# =========================================================
_lidar_lock = threading.Lock()
_latest_min_dist = 999.0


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

    if not laser.initialize() or not laser.turnOn():
        print("[LIDAR] 초기화/시작 실패 - 이후 계속 999(장애물없음)만 보고")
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
# AprilTag: MQTT로 받은 최신 태그 정보 전역 공유
# =========================================================
_tag_lock = threading.Lock()
_latest_tag = {"detected": False, "x": 0.0, "z": 0.0}
_latest_tag_time = 0.0


def get_tag_state():
    with _tag_lock:
        return dict(_latest_tag), _latest_tag_time


def autonomous_drive():
    """태그값으로 throttle/steer 계산. yaw는 노이즈가 커서 쓰지 않음."""
    tag, tag_time = get_tag_state()
    age = time.time() - tag_time if tag_time > 0 else 999.0

    if age > STALE_STOP_SEC:
        if age > STALE_STOP_SEC + SEARCH_TIMEOUT_SEC:
            return 0.0, 0.0
        last_x = tag.get("x", 0.0)
        search_dir = 1.0 if last_x >= 0 else -1.0
        return 0.0, search_dir * SEARCH_STEER

    if age > STALE_SLOW_SEC:
        return 0.2, 0.0

    if not tag.get("detected", False):
        return 0.0, 0.0

    x = tag.get("x", 0.0)
    z = tag.get("z", 0.0)
    throttle = 0.0 if z <= TAG_STOP_DIST else AUTO_THROTTLE
    steer = max(-1.0, min(1.0, x * STEER_GAIN))
    return throttle, steer


# =========================================================
# LiveKit 수동 조종값 + 모드 전환 (전역 공유)
# =========================================================
_lk_lock = threading.Lock()
_latest_lk_control = {"throttle": 0.0, "steer": 0.0}
_latest_lk_time = 0.0
_lk_mode = None  # None(신호 없음) / "manual" / "auto"

# LiveKit 접속 정보는 START 메시지로만 채워짐
_lk_room = None
_lk_connect_pending = threading.Event()  # START 메시지 도착 시 set()
_lk_connect_info = {"token": None, "wsUrl": None, "room": None}


def get_lk_control():
    with _lk_lock:
        return dict(_latest_lk_control), _latest_lk_time


def get_lk_mode():
    with _lk_lock:
        return _lk_mode


def _handle_lk_payload(payload):
    global _latest_lk_control, _latest_lk_time, _lk_mode
    with _lk_lock:
        if "mode" in payload:
            _lk_mode = payload["mode"]
        if "throttle" in payload or "steer" in payload:
            _latest_lk_control = {
                "throttle": payload.get("throttle", 0.0),
                "steer": payload.get("steer", 0.0),
            }
            _latest_lk_time = time.time()


# =========================================================
# MQTT: AprilTag 구독 + robot/{device}/stream START 메시지 처리
# =========================================================
def _on_mqtt_message(client, userdata, msg):
    global _latest_tag, _latest_tag_time

    if msg.topic == MQTT_TOPIC_APRILTAG:
        try:
            payload = json.loads(msg.payload.decode())
        except (json.JSONDecodeError, UnicodeDecodeError):
            return
        with _tag_lock:
            _latest_tag = payload
            _latest_tag_time = time.time()

    elif msg.topic == MQTT_TOPIC_STREAM:
        try:
            payload = json.loads(msg.payload.decode())
        except (json.JSONDecodeError, UnicodeDecodeError):
            return
        if payload.get("action") == "START":
            token = payload.get("token")
            ws_url = payload.get("wsUrl")
            room = payload.get("room")
            if token and ws_url and room:
                _lk_connect_info.update(token=token, wsUrl=ws_url, room=room)
                print(f"[MQTT] START 수신 - room={room}, LiveKit 접속 시도")
                _lk_connect_pending.set()
            else:
                print(f"[MQTT] START 메시지에 필드 누락: {payload}")


def start_mqtt():
    client = mqtt.Client()
    client.on_message = _on_mqtt_message
    client.connect(MQTT_BROKER, MQTT_PORT, keepalive=10)
    client.subscribe(MQTT_TOPIC_APRILTAG)
    client.subscribe(MQTT_TOPIC_STREAM)
    client.loop_start()
    return client


# =========================================================
# LiveKit: START로 받은 token/wsUrl/room으로 접속, 데이터 채널 수신
# 연결이 끊기면 다음 START 메시지를 기다렸다가 재접속
# =========================================================
async def _livekit_main():
    while True:
        _lk_connect_pending.wait()   # START 메시지 올 때까지 대기
        _lk_connect_pending.clear()

        token = _lk_connect_info["token"]
        ws_url = _lk_connect_info["wsUrl"]
        room_name = _lk_connect_info["room"]

        room = rtc.Room()

        @room.on("data_received")
        def on_data_received(data: rtc.DataPacket):
            try:
                payload = json.loads(data.data.decode())
            except (json.JSONDecodeError, UnicodeDecodeError):
                return
            _handle_lk_payload(payload)

        try:
            await room.connect(ws_url, token)
            print(f"[LiveKit] 룸 '{room_name}' 접속 성공, 데이터 채널 수신 대기 중")
        except Exception as e:
            print(f"[LiveKit] 접속 실패: {e} - 다음 START 메시지 기다림")
            continue

        # 연결이 끊길 때까지 대기, 끊기면 다시 START 기다리는 루프로 복귀
        disconnected = asyncio.Event()

        @room.on("disconnected")
        def on_disconnected():
            print("[LiveKit] 연결 끊김 - 다음 START 메시지 기다림")
            disconnected.set()

        await disconnected.wait()


def start_livekit():
    def runner():
        while True:
            try:
                asyncio.run(_livekit_main())
            except Exception as e:
                print(f"[LiveKit] 쓰레드 오류: {e}, 5초 후 재시도")
                time.sleep(5)
    threading.Thread(target=runner, daemon=True).start()


# =========================================================
# 메인 루프
# =========================================================
def main():
    pygame.init()
    pygame.joystick.init()
    joy = None
    if pygame.joystick.get_count() > 0:
        joy = pygame.joystick.Joystick(0)
        joy.init()
        print(f"연결된 컨트롤러: {joy.get_name()}")
    else:
        print("게임패드 없음 - LiveKit 신호로만 조종 가능")

    threading.Thread(target=lidar_worker, daemon=True).start()
    start_mqtt()
    start_livekit()

    autonomous_mode = False
    prev_button_state = False

    def apply_deadzone(v, dz=DEADZONE):
        return 0.0 if abs(v) < dz else v

    try:
        while True:
            if joy:
                pygame.event.pump()

            # ---- 모드 결정: LiveKit이 명시적으로 지정하면 그걸 최우선으로 따름 ----
            lk_mode = get_lk_mode()
            if lk_mode == "auto":
                autonomous_mode = True
            elif lk_mode == "manual":
                autonomous_mode = False
            elif joy:
                button_state = joy.get_button(0)
                if button_state and not prev_button_state:
                    autonomous_mode = not autonomous_mode
                    print(f"[모드 전환] {'자율' if autonomous_mode else '수동'} (로컬 버튼)")
                prev_button_state = button_state

            # ---- 주행값 계산 ----
            if autonomous_mode:
                throttle, steer = autonomous_drive()
            else:
                lk_control, lk_time = get_lk_control()
                lk_age = time.time() - lk_time if lk_time > 0 else 999.0

                if lk_age <= LIVEKIT_STALE_SEC:
                    throttle = lk_control["throttle"]
                    steer = lk_control["steer"]
                elif joy:
                    throttle = apply_deadzone(-joy.get_axis(4))
                    steer = apply_deadzone(joy.get_axis(0))
                else:
                    throttle, steer = 0.0, 0.0

            # ---- 라이다 안전장치: 항상 최우선 ----
            dist = get_min_dist()
            if throttle > 0 and dist < SAFE_DISTANCE:
                throttle = 0.0

            drive(throttle, steer)
            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\n종료 중...")
    finally:
        stop_all()
        if joy:
            pygame.quit()


if __name__ == "__main__":
    main()
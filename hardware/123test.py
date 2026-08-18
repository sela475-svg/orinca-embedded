"""
=========================================================
 wAIld scope - LiveKit + 조이스틱 주행 테스트 (라이다/자율주행 제외)
=========================================================
서버가 LiveKit 데이터 채널로 보내주는 throttle/steer 값과,
로컬 Xbox 컨트롤러 둘 다로 조종 가능합니다.

우선순위: LiveKit 신호가 신선하면(LIVEKIT_STALE_SEC 이내) 그걸 우선 사용,
끊기면 자동으로 로컬 조이스틱으로 폴백합니다.

LiveKit 접속 흐름 (고정 토큰 아님):
  백엔드 -> MQTT robot/JIRI-CAM-01/stream 로
      {"action":"START","token":"...","wsUrl":"...","room":"..."} 발행
  Pi는 이 메시지를 받아서 그 안의 token/wsUrl/room으로 접속함.
  START가 오기 전까지는 LiveKit 연결을 시도하지 않음.
=========================================================
"""

import os
import ssl
import time
import json
import asyncio
import threading

import pygame
from gpiozero import Motor
import paho.mqtt.client as mqtt
from livekit import rtc


# =========================================================
# 튜닝 가능한 값
# =========================================================
MAX_SPEED = float(os.environ.get("MAX_SPEED", "0.6"))
DEADZONE = 0.15

# --- MQTT: 백엔드는 AWS IoT Core 로 발행한다 (로컬 mosquitto 가 아니다) ---
# client_id 와 토픽은 디바이스 ID 기준. 인증서 3종이 있어야 접속된다.
DEVICE_ID = os.environ.get("DEVICE_ID", "JIRI-CAM-01")
MQTT_BROKER = os.environ.get("MQTT_HOST", "iot.waildscope.site")
MQTT_PORT = int(os.environ.get("MQTT_PORT", "8883"))
MQTT_CLIENT_ID = os.environ.get("MQTT_CLIENT_ID", DEVICE_ID)
CERT_DIR = os.environ.get("CERT_DIR", "/home/pi/robot-comms/pi/certs")
MQTT_CA = os.environ.get("MQTT_CA", f"{CERT_DIR}/AmazonRootCA1.pem")
MQTT_CERT = os.environ.get("MQTT_CERT", f"{CERT_DIR}/iot-certificate.pem.crt")
MQTT_KEY = os.environ.get("MQTT_KEY", f"{CERT_DIR}/iot-private.pem.key")
MQTT_TOPIC_STREAM = os.environ.get("MQTT_TOPIC", f"robot/{DEVICE_ID}/stream")

LIVEKIT_STALE_SEC = 1.0   # 이 시간 이상 새 신호 없으면 조이스틱으로 폴백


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
# LiveKit 조종값 (전역 공유)
# =========================================================
_lk_lock = threading.Lock()
_latest_lk_control = {"throttle": 0.0, "steer": 0.0}
_latest_lk_time = 0.0

_lk_connect_pending = threading.Event()
_lk_connect_info = {"token": None, "wsUrl": None, "room": None}


def get_lk_control():
    with _lk_lock:
        return dict(_latest_lk_control), _latest_lk_time


def _handle_lk_payload(payload):
    global _latest_lk_control, _latest_lk_time
    with _lk_lock:
        if "throttle" in payload or "steer" in payload:
            _latest_lk_control = {
                "throttle": payload.get("throttle", 0.0),
                "steer": payload.get("steer", 0.0),
            }
            _latest_lk_time = time.time()
            print(f"[LiveKit 제어] throttle={_latest_lk_control['throttle']}  "
                  f"steer={_latest_lk_control['steer']}")


# =========================================================
# MQTT: robot/{device}/stream 의 START 메시지만 처리
# =========================================================
def _on_mqtt_message(client, userdata, msg):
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


def _on_mqtt_connect(client, userdata, flags, rc, *args):
    # 재연결 때마다 다시 구독해야 한다(구독은 연결에 종속된다).
    ok = getattr(rc, "is_failure", None) is False or rc == 0
    if ok:
        client.subscribe(MQTT_TOPIC_STREAM, qos=1)
        print(f"[MQTT] 연결됨 — 구독: {MQTT_TOPIC_STREAM} (QoS 1)")
    else:
        print(f"[MQTT] 연결 거부: {rc}")


def start_mqtt():
    # paho 2.x 는 callback_api_version 이 필수, 1.x 는 인자가 없다.
    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                             client_id=MQTT_CLIENT_ID, protocol=mqtt.MQTTv311)
    except AttributeError:
        client = mqtt.Client(client_id=MQTT_CLIENT_ID, protocol=mqtt.MQTTv311)

    # AWS IoT Core: 상호 TLS (8883). 로컬 브로커(1883)면 인증서 없이 접속.
    if MQTT_PORT == 8883:
        for label, path in (("CA", MQTT_CA), ("CERT", MQTT_CERT), ("KEY", MQTT_KEY)):
            if not os.path.isfile(path):
                raise SystemExit(f"[MQTT] {label} 인증서 없음: {path}")
        client.tls_set(ca_certs=MQTT_CA, certfile=MQTT_CERT, keyfile=MQTT_KEY,
                       tls_version=ssl.PROTOCOL_TLS_CLIENT)

    client.on_connect = _on_mqtt_connect
    client.on_message = _on_mqtt_message
    print(f"[MQTT] 접속 시도 {MQTT_BROKER}:{MQTT_PORT} (client_id={MQTT_CLIENT_ID})")
    client.connect(MQTT_BROKER, MQTT_PORT, keepalive=30)
    client.loop_start()
    return client


# =========================================================
# LiveKit: START로 받은 token/wsUrl/room으로 접속, 데이터 채널 수신
# 끊기면 다음 START 메시지를 기다렸다가 재접속
# =========================================================
async def _livekit_main():
    while True:
        _lk_connect_pending.wait()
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

    print("LiveKit + 조이스틱 주행 테스트 시작 (Ctrl+C로 종료)")
    print(f"MQTT: {MQTT_BROKER}:{MQTT_PORT}, 대기 토픽: {MQTT_TOPIC_STREAM}")

    start_mqtt()
    start_livekit()

    def apply_deadzone(v, dz=DEADZONE):
        return 0.0 if abs(v) < dz else v

    try:
        while True:
            if joy:
                pygame.event.pump()

            lk_control, lk_time = get_lk_control()
            lk_age = time.time() - lk_time if lk_time > 0 else 999.0

            if lk_age <= LIVEKIT_STALE_SEC:
                # LiveKit 신호가 신선하면 그걸 우선 사용
                throttle = lk_control["throttle"]
                steer = lk_control["steer"]
            elif joy:
                # LiveKit 신호가 끊겼으면 로컬 조이스틱으로 폴백
                throttle = apply_deadzone(-joy.get_axis(4))
                steer = apply_deadzone(joy.get_axis(0))
            else:
                throttle, steer = 0.0, 0.0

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
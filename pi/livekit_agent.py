"""
파이 LiveKit 에이전트 — MQTT 명령으로 영상 송출을 켜고 끈다.

백엔드가 MQTT 로 토큰까지 실어 보내고, 파이는 그것으로 LiveKit 에 접속한다.
파이 안에 토큰 서버를 두지 않는다(토큰 발급은 백엔드 책임).

수신 토픽 (기본): robot/{ROBOT_UID}/stream     QoS 1
페이로드:
    {"action":"START","token":"eyJ...","wsUrl":"wss://p.livekit.cloud","room":"robot-001"}
    {"action":"STOP"}

동작:
  START → token/wsUrl/room 으로 룸 접속 후 카메라 프레임 publish
          (이미 송출 중이고 room/token 이 같으면 무시, 다르면 재접속)
  STOP  → 송출 중지 + 룸 해제 (MQTT 는 계속 대기)

주행신호는 LiveKit data 채널로 수신 → 파싱 후 콘솔 로그(모의 실행).

환경변수:
    ROBOT_UID          로봇 식별자 (기본 robot-001) — 토픽에 사용
    MQTT_TOPIC         직접 지정 시 우선 (기본 robot/{ROBOT_UID}/stream)
    MQTT_HOST          AWS IoT Core 엔드포인트 (예 xxxx-ats.iot.ap-northeast-2.amazonaws.com)
    MQTT_PORT          기본 8883 (TLS). 로컬 mosquitto 테스트는 1883
    MQTT_CLIENT_ID     기본 ROBOT_UID
    MQTT_CA / MQTT_CERT / MQTT_KEY    AWS IoT 인증서 경로 (TLS 사용 시 필수)
    MQTT_USERNAME / MQTT_PASSWORD     (선택) 일반 브로커 인증
    (identity 는 백엔드 토큰에 포함 — 파이가 설정하지 않음)
    CAM_SRC            test | libcamera | v4l2 | gst  (기본 libcamera)
    CAM_DEVICE         v4l2 장치 (기본 /dev/video0)
    WIDTH HEIGHT FPS   기본 640 480 15

의존성:
    pip install "livekit>=1.0" paho-mqtt numpy

로컬 테스트(브로커 없이):
    python3 livekit_agent.py --once '{"action":"START","token":"...","wsUrl":"wss://...","room":"robot-001"}'
"""

import argparse
import asyncio
import json
import logging
import os
import signal
import ssl
import sys
import time

from livekit import rtc

from camera_source import open_source
from motor import MotorController

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)-7s %(name)s | %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("pi.agent")

# ---------------------------------------------------------------------------
# 설정
# ---------------------------------------------------------------------------
ROBOT_UID = os.environ.get("ROBOT_UID", "robot-001")
MQTT_TOPIC = os.environ.get("MQTT_TOPIC", f"robot/{ROBOT_UID}/stream")
MQTT_HOST = os.environ.get("MQTT_HOST", "")
MQTT_PORT = int(os.environ.get("MQTT_PORT", "8883"))
MQTT_CLIENT_ID = os.environ.get("MQTT_CLIENT_ID", ROBOT_UID)
MQTT_CA = os.environ.get("MQTT_CA", "")
MQTT_CERT = os.environ.get("MQTT_CERT", "")
MQTT_KEY = os.environ.get("MQTT_KEY", "")
MQTT_USERNAME = os.environ.get("MQTT_USERNAME", "")
MQTT_PASSWORD = os.environ.get("MQTT_PASSWORD", "")

# identity 는 백엔드가 발급한 토큰(JWT sub)에 들어있다. 파이는 정하지 않는다.
WIDTH = int(os.environ.get("WIDTH", "640"))
HEIGHT = int(os.environ.get("HEIGHT", "480"))
FPS = int(os.environ.get("FPS", "15"))
CAM_SRC = os.environ.get("CAM_SRC", "libcamera")
CAM_DEVICE = os.environ.get("CAM_DEVICE", "/dev/video0")
# 이 시간 동안 프레임이 한 장도 안 오면 카메라가 멈춘 것으로 보고 재시작한다.
# (gst 가 죽지 않고 파이프만 조용해지면 read() 가 영구 블로킹되므로 워치독이 필요)
FRAME_TIMEOUT = float(os.environ.get("FRAME_TIMEOUT", "5.0"))


# ---------------------------------------------------------------------------
# 주행 중재 — 모터를 부르는 지점을 하나로 좁힌다
#
#   MANUAL : 웹 data 채널 조종신호. 패킷이 오는 것 자체가 "사람이 조종 중"이라는
#            신호이므로 별도 모드 전환 메시지가 필요 없다.
#   AUTO   : autonomous.AutoPilot 이 AprilTag 를 보고 만든 값.
#
#   패킷이 MODE_RETURN_SEC 이상 끊기면 AUTO 로 돌아간다. 사용자가 "조종 종료"를
#   눌렀든 연결이 끊겼든 파이 입장에서는 같은 신호라 구분하지 않는다.
#
#   우선순위: E-STOP > 모드 중재 > 모터 워치독(motor.py)
# ---------------------------------------------------------------------------
MOTOR: MotorController | None = None   # main() 에서 초기화
AUTOPILOT = None                       # autonomous.AutoPilot
MODE_RETURN_SEC = float(os.environ.get("MODE_RETURN_SEC", "2.5"))
AUTO_ENABLED = os.environ.get("AUTO_ENABLED", "1") not in ("0", "false", "False", "")

# 로컬 제어 채널 — 파이 자신에서 명령을 넣는 경로 (AWS IoT 로는 자기 자신에게 못 보낸다)
LOCAL_CTL_ENABLED = os.environ.get("LOCAL_CTL_ENABLED", "1") not in ("0", "false", "False", "")
LOCAL_CTL_HOST = os.environ.get("LOCAL_CTL_HOST", "127.0.0.1")
LOCAL_CTL_PORT = int(os.environ.get("LOCAL_CTL_PORT", "1883"))
LOCAL_CTL_TOPIC = os.environ.get("LOCAL_CTL_TOPIC", "robot/local/cmd")
LOCAL_CTL_CLIENT_ID = os.environ.get("LOCAL_CTL_CLIENT_ID", "pi-agent-ctl")

# 부팅 직후 모드. 기본 MANUAL — 전원을 넣자마자 로봇이 제멋대로 탐색 회전하면
# 위험하다. 자율주행은 조작자가 명시적으로 켠 뒤에만 움직인다.
_mode = os.environ.get("START_MODE", "MANUAL").upper()

# 자율주행 무장 여부. False 면 AUTO 값이 와도 모터로 가지 않고,
# 조종이 끊겨도 AUTO 로 넘어가지 않는다(계속 MANUAL 정지 상태).
_auto_armed = os.environ.get("AUTO_ARMED", "0") in ("1", "true", "True")

_manual_last_at = 0.0
_estop = False
_last_logged: tuple | None = None      # 같은 값 반복 로그 억제


def current_mode() -> str:
    return _mode


def set_auto_armed(on: bool, who: str = "") -> None:
    """
    자율주행 켜기/끄기. 조작자가 명시적으로 켤 때만 로봇이 스스로 움직인다.
    끄면 즉시 MANUAL 로 내리고 모터를 세운다.
    """
    global _auto_armed, _mode
    if _auto_armed == on:
        log.info("자율주행 이미 %s (%s)", "ON" if on else "OFF", who or "?")
        return
    _auto_armed = on
    if on:
        _mode = "AUTO"
        log.warning("🤖 자율주행 ON (%s) — 로봇이 스스로 움직입니다", who or "?")
    else:
        _mode = "MANUAL"
        if MOTOR is not None:
            MOTOR.stop("자율주행 OFF")
        log.warning("🛞 자율주행 OFF (%s) — 수동조종 대기", who or "?")


def set_estop(on: bool, who: str = "") -> None:
    """모드와 무관하게 최우선. 해제하면 원래 모드로 그대로 이어간다."""
    global _estop
    if _estop == on:
        return
    _estop = on
    if on:
        log.error("🛑 E-STOP 작동 (%s) — 모터 정지", who or "?")
        if MOTOR is not None:
            MOTOR.stop("E-STOP")
    else:
        log.warning("E-STOP 해제 (%s) — 모드 %s 로 복귀", who or "?", _mode)


def apply_drive(source: str, throttle: float, steer: float) -> str:
    """
    모터를 부르는 유일한 지점. source 는 "MANUAL" 또는 "AUTO".
    지금 모드가 아닌 소스의 값은 버린다.
    """
    global _mode, _manual_last_at

    if source == "MANUAL":
        if _mode != "MANUAL":
            log.info("▶ 모드 전환 AUTO → MANUAL (조종신호 수신)")
        _mode = "MANUAL"
        _manual_last_at = time.monotonic()

    if _estop:
        if MOTOR is not None:
            MOTOR.stop()
        return "E-STOP — 무시"

    # 자율주행이 무장되지 않았으면 AUTO 값은 절대 모터로 가지 않는다.
    if source == "AUTO" and not _auto_armed:
        return "자율주행 OFF — 무시"

    if _mode != source:
        return f"{source} 값 무시 (현재 {_mode})"

    if MOTOR is None:
        return "모터 미초기화 [모의]"
    return MOTOR.drive(throttle, steer)


async def autopilot_loop(stop: asyncio.Event) -> None:
    """
    AUTO 모드 주행 루프. AprilTag 수신기와 라이다를 읽어 AutoPilot 에 넣고,
    나온 값을 단일 중재점으로 보낸다. MANUAL 중에는 계산만 하고 버린다
    (상태 머신이 계속 돌아야 조종을 놓는 순간 이어서 주행할 수 있다).
    """
    global AUTOPILOT
    if not AUTO_ENABLED:
        log.info("AUTO_ENABLED=0 — 자율주행을 쓰지 않습니다")
        return

    from apriltag_receiver import AprilTagReceiver
    from autonomous import AutoPilot
    from obstacle import ObstacleSensor

    # 설정을 명시적으로 넘긴다.
    #  · 토픽: 젯슨이 실제로 쓰는 robot/edge/apriltag (수신기 기본값은 control/…)
    #  · 브로커: 127.0.0.1 — eth0(192.168.50.1)이 빠져도 구독은 살아 있어야 한다
    #  · client_id: robot-apriltag 감시 서비스와 달라야 한다. 같으면 브로커가
    #    서로를 끊어내며 둘 다 데이터를 놓친다.
    rx = AprilTagReceiver(
        host=os.environ.get("AUTO_APRILTAG_HOST", "127.0.0.1"),
        port=int(os.environ.get("AUTO_APRILTAG_PORT", "1883")),
        topic=os.environ.get("AUTO_APRILTAG_TOPIC", "robot/edge/apriltag"),
        client_id=os.environ.get("AUTO_APRILTAG_CLIENT_ID", "pi-apriltag-auto"),
    ).start()
    sensor = ObstacleSensor()
    AUTOPILOT = AutoPilot()
    log.info("자율주행 시작 — 목표 태그 %s, 장애물 감지 %s",
             AUTOPILOT.target_tag_id if AUTOPILOT.target_tag_id is not None else "가장 가까운 태그",
             "사용" if sensor.available else "없음")

    period = 1.0 / max(float(os.environ.get("AUTO_HZ", "10")), 1.0)
    try:
        while not stop.is_set():
            try:
                await asyncio.wait_for(stop.wait(), timeout=period)
                break
            except asyncio.TimeoutError:
                pass

            throttle, steer = AUTOPILOT.step(rx.snapshot(), sensor.front_distance())
            apply_drive("AUTO", throttle, steer)
    finally:
        sensor.stop()
        rx.stop()
        log.info("자율주행 종료")


async def local_control_loop(agent, stop: asyncio.Event) -> None:
    """
    로컬 브로커에서도 명령을 받는다.

    왜 필요한가: 파이는 자기 자신에게 AWS IoT 로 명령을 보낼 수 없다.
    정책이 iot:Connect 를 client_id=JIRI-CAM-01 하나로 제한하므로 다른 ID 는
    거부되고, 같은 ID 를 쓰면 에이전트 자신의 연결이 끊긴다.
    그래서 파이 안에서 자율 시작/정지·비상정지를 하려면 로컬 경로가 있어야 한다.

    받는 명령은 MQTT 경로와 완전히 같다 (AUTO/MANUAL/ESTOP/CLEAR_ESTOP/MISSION/START/STOP).
    """
    if not LOCAL_CTL_ENABLED:
        return

    import paho.mqtt.client as mqtt

    loop = asyncio.get_running_loop()
    queue: asyncio.Queue[bytes] = asyncio.Queue()

    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                             client_id=LOCAL_CTL_CLIENT_ID, protocol=mqtt.MQTTv311)
    except AttributeError:
        client = mqtt.Client(client_id=LOCAL_CTL_CLIENT_ID, protocol=mqtt.MQTTv311)

    def on_connect(c, _u, _f, rc, *_):
        if getattr(rc, "is_failure", None) is False or rc == 0:
            c.subscribe(LOCAL_CTL_TOPIC, qos=1)
            log.info("로컬 제어 채널 대기 — %s:%d %s",
                     LOCAL_CTL_HOST, LOCAL_CTL_PORT, LOCAL_CTL_TOPIC)

    client.on_connect = on_connect
    client.on_message = lambda _c, _u, m: loop.call_soon_threadsafe(
        queue.put_nowait, m.payload)

    try:
        client.connect_async(LOCAL_CTL_HOST, LOCAL_CTL_PORT, keepalive=60)
        client.loop_start()
        while not stop.is_set():
            try:
                payload = await asyncio.wait_for(queue.get(), timeout=1.0)
            except asyncio.TimeoutError:
                continue
            log.info("⬅ 로컬 명령 (%d bytes)", len(payload))
            await agent.handle(payload)
    finally:
        client.loop_stop()
        try:
            client.disconnect()
        except Exception:
            pass


async def mode_watchdog(stop: asyncio.Event) -> None:
    """조종신호가 끊기면 AUTO 로 되돌린다. 모터 정지는 motor.py 워치독이 따로 한다."""
    global _mode
    while not stop.is_set():
        try:
            await asyncio.wait_for(stop.wait(), timeout=0.2)
            return
        except asyncio.TimeoutError:
            pass
        # 자율주행이 꺼져 있으면 조종이 끊겨도 MANUAL 에 머문다(로봇이 멋대로 안 움직임).
        if (_auto_armed and _mode == "MANUAL"
                and (time.monotonic() - _manual_last_at) > MODE_RETURN_SEC):
            log.info("◀ 모드 복귀 MANUAL → AUTO (조종신호 %.1f초 없음)", MODE_RETURN_SEC)
            _mode = "AUTO"
            if MOTOR is not None:
                MOTOR.stop("모드 전환")


def handle_drive_command(payload: bytes, who: str) -> None:
    try:
        msg = json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        log.warning("주행신호 파싱 실패 (%s): %r", type(e).__name__, payload[:80])
        return

    # E-STOP 은 조종신호보다 먼저 본다.
    if "estop" in msg:
        set_estop(bool(msg["estop"]), who)
        return

    # 웹에서 자율/수동 전환 (버튼 하나로 켜고 끌 수 있게)
    if "mode" in msg:
        want = str(msg["mode"]).upper()
        if want in ("AUTO", "MANUAL"):
            set_auto_armed(want == "AUTO", who)
        else:
            log.warning("알 수 없는 mode=%r (AUTO|MANUAL)", msg["mode"])
        return
    if "auto" in msg:
        set_auto_armed(bool(msg["auto"]), who)
        return

    # 프론트가 쓰는 두 형식을 모두 받는다.
    #   linear/angular : 초기 계약 (전후진/회전 속도)
    #   throttle/steer : 현재 프론트가 보내는 형식 (전후진/조향)
    throttle = msg.get("throttle", msg.get("linear"))
    steer = msg.get("steer", msg.get("angular"))

    if throttle is None and steer is None:
        log.info("data 수신(주행신호 아님) from=%s: %s", who, msg)
        return

    result = apply_drive("MANUAL", throttle, steer)

    # 조종은 초당 10건씩 오므로 매 건 로그를 남기면 저널이 넘친다.
    # 값이 바뀔 때만 남기고, 같은 값이 이어지면 생략한다.
    global _last_logged
    key = (throttle, steer)
    if key != _last_logged:
        _last_logged = key
        log.info("🕹  주행 from=%s  throttle=%s steer=%s → %s", who, throttle, steer, result)


# ---------------------------------------------------------------------------
# 송출 세션 — START 로 시작, STOP 으로 종료
# ---------------------------------------------------------------------------
class StreamSession:
    def __init__(self, token: str, ws_url: str, room_name: str):
        self.token = token
        self.ws_url = ws_url
        self.room_name = room_name
        self.room: rtc.Room | None = None
        self._stop = asyncio.Event()
        self._task: asyncio.Task | None = None

    def matches(self, token: str, ws_url: str, room_name: str) -> bool:
        return (self.token == token and self.ws_url == ws_url
                and self.room_name == room_name)

    async def start(self) -> None:
        self.room = rtc.Room()

        @self.room.on("data_received")
        def _on_data(data):
            try:
                payload = data.data
                who = data.participant.identity if data.participant else "?"
            except AttributeError:
                payload, who = bytes(data), "?"
            handle_drive_command(payload, who)

        @self.room.on("participant_connected")
        def _on_join(p):
            log.info("참가자 접속: %s", p.identity)

        @self.room.on("disconnected")
        def _on_disc(*_):
            log.warning("룸 연결 끊김 (room=%s) — 모터 정지", self.room_name)
            if MOTOR is not None:
                MOTOR.stop("룸 연결 끊김")
            self._stop.set()

        log.info("▶ START — 룸 접속 room=%s url=%s", self.room_name, self.ws_url)
        await self.room.connect(self.ws_url, self.token)
        # identity 는 토큰에 담겨 온 값이 그대로 쓰인다
        log.info("룸 접속 성공. identity=%s (토큰 값)",
                 self.room.local_participant.identity)

        self._task = asyncio.create_task(self._publish_loop())

    async def _publish_loop(self) -> None:
        assert self.room is not None
        source = rtc.VideoSource(WIDTH, HEIGHT)
        track = rtc.LocalVideoTrack.create_video_track("pi-camera", source)
        options = rtc.TrackPublishOptions()
        options.source = rtc.TrackSource.SOURCE_CAMERA
        pub = await self.room.local_participant.publish_track(track, options)
        log.info("영상 트랙 publish 완료 sid=%s (%dx%d @%dfps, %s)",
                 pub.sid, WIDTH, HEIGHT, FPS, CAM_SRC)

        loop = asyncio.get_running_loop()
        interval = 1.0 / max(FPS, 1)
        fs = None
        frames, t_report = 0, time.monotonic()

        try:
            while not self._stop.is_set():
                if fs is None:
                    try:
                        fs = await loop.run_in_executor(
                            None, lambda: open_source(CAM_SRC, WIDTH, HEIGHT, FPS, CAM_DEVICE))
                    except Exception as e:
                        log.error("카메라 열기 실패 (%s): %s — 3초 후 재시도",
                                  type(e).__name__, e)
                        await asyncio.sleep(3.0)
                        continue

                t0 = time.monotonic()
                try:
                    if fs.blocking:
                        # 워치독: 프레임이 멈추면 read() 가 영구 블로킹되므로 타임아웃을 둔다.
                        ok, rgba = await asyncio.wait_for(
                            loop.run_in_executor(None, fs.read), timeout=FRAME_TIMEOUT)
                    else:
                        ok, rgba = fs.read()
                except asyncio.TimeoutError:
                    log.warning("프레임 %.1f초 무응답 — 카메라 재시작", FRAME_TIMEOUT)
                    fs.release()      # gst 종료 → 블로킹된 read 가 EOF 로 풀린다
                    fs = None
                    continue

                if not ok or rgba is None:
                    log.warning("프레임 실패 — 카메라 재연결")
                    fs.release()
                    fs = None
                    await asyncio.sleep(0.5)
                    continue

                source.capture_frame(
                    rtc.VideoFrame(WIDTH, HEIGHT, rtc.VideoBufferType.RGBA, rgba.tobytes()))

                frames += 1
                now = time.monotonic()
                if now - t_report >= 5.0:
                    log.info("publish %.1f fps", frames / (now - t_report))
                    frames, t_report = 0, now

                await asyncio.sleep(max(0.0, interval - (time.monotonic() - t0)))
        finally:
            if fs is not None:
                fs.release()
            log.info("캡처 루프 종료")

    async def stop(self) -> None:
        log.info("■ STOP — 송출 중지 (room=%s)", self.room_name)
        # 영상이 끊기면 조종자가 앞을 볼 수 없으므로 모터를 먼저 세운다.
        if MOTOR is not None:
            MOTOR.stop("송출 종료")
        self._stop.set()
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
        if self.room is not None:
            await self.room.disconnect()
        log.info("룸 해제 완료")


# ---------------------------------------------------------------------------
# 명령 처리
# ---------------------------------------------------------------------------
class Agent:
    def __init__(self):
        self.session: StreamSession | None = None
        self.lock = asyncio.Lock()

    async def handle(self, payload: bytes) -> None:
        try:
            msg = json.loads(payload.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as e:
            log.error("MQTT 페이로드 파싱 실패 (%s): %r", type(e).__name__, payload[:120])
            return

        action = str(msg.get("action", "")).upper()
        if action == "START":
            await self.start(msg)
        elif action == "STOP":
            await self.stop()
        elif action == "ESTOP":
            set_estop(True, "MQTT")
        elif action == "CLEAR_ESTOP":
            set_estop(False, "MQTT")
        elif action in ("AUTO", "AUTO_ON"):
            set_auto_armed(True, "MQTT")
        elif action in ("MANUAL", "AUTO_OFF"):
            set_auto_armed(False, "MQTT")
        elif action == "MISSION":
            # 목표 태그 지정. tagId 를 비우면 '보이는 것 중 가장 가까운 태그'.
            # ※ 백엔드와 합의가 필요한 확장 (현재 계약에는 없음)
            if AUTOPILOT is None:
                log.warning("MISSION 무시 — 자율주행이 꺼져 있음")
                return
            raw = msg.get("tagId", msg.get("tag_id"))
            try:
                AUTOPILOT.set_target(int(raw) if raw is not None else None)
            except (TypeError, ValueError):
                log.error("MISSION 실패 — tagId 가 정수가 아님: %r", raw)
        else:
            log.warning("알 수 없는 action=%r (START|STOP|ESTOP|CLEAR_ESTOP|MISSION): %s",
                        action, msg)

    async def start(self, msg: dict) -> None:
        token = msg.get("token")
        # wsUrl 표준. url/livekitUrl 도 관용적으로 허용.
        ws_url = msg.get("wsUrl") or msg.get("url") or msg.get("livekitUrl")
        room_name = msg.get("room") or msg.get("roomName")

        missing = [k for k, v in (("token", token), ("wsUrl", ws_url), ("room", room_name))
                   if not v]
        if missing:
            log.error("START 실패 — 필수 필드 누락: %s", ", ".join(missing))
            return

        async with self.lock:
            if self.session is not None:
                if self.session.matches(token, ws_url, room_name):
                    log.info("이미 같은 룸으로 송출 중 — START 무시 (room=%s)", room_name)
                    return
                log.info("새 START 수신 — 기존 세션 정리 후 재접속")
                await self.session.stop()
                self.session = None

            s = StreamSession(token, ws_url, room_name)
            try:
                await s.start()
                self.session = s
            except Exception as e:
                log.error("START 실패 (%s): %s", type(e).__name__, e)
                try:
                    await s.stop()
                except Exception:
                    pass

    async def stop(self) -> None:
        async with self.lock:
            if self.session is None:
                log.info("STOP 수신 — 송출 중이 아님 (무시)")
                return
            await self.session.stop()
            self.session = None


# ---------------------------------------------------------------------------
# MQTT 수신 루프
# ---------------------------------------------------------------------------
async def mqtt_loop(agent: Agent, stop: asyncio.Event) -> None:
    import paho.mqtt.client as mqtt

    loop = asyncio.get_running_loop()
    queue: asyncio.Queue[bytes] = asyncio.Queue()

    # paho 2.x 는 callback_api_version 이 필수. 1.x 는 인자가 없다.
    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                             client_id=MQTT_CLIENT_ID, protocol=mqtt.MQTTv311)
        api_v2 = True
    except AttributeError:
        client = mqtt.Client(client_id=MQTT_CLIENT_ID, protocol=mqtt.MQTTv311)
        api_v2 = False

    if MQTT_CERT and MQTT_KEY:
        # AWS IoT Core: 상호 TLS (8883)
        missing = [p for p in (MQTT_CA, MQTT_CERT, MQTT_KEY) if p and not os.path.isfile(p)]
        if missing:
            raise SystemExit(
                "MQTT 인증서 파일을 찾을 수 없습니다:\n  " + "\n  ".join(missing) +
                "\nagent.env 의 MQTT_CA / MQTT_CERT / MQTT_KEY 경로를 확인하세요. "
                "(AWS IoT 사물 생성 시 발급받은 3개 파일)")
        client.tls_set(ca_certs=MQTT_CA or None,
                       certfile=MQTT_CERT, keyfile=MQTT_KEY,
                       tls_version=ssl.PROTOCOL_TLS_CLIENT)
    elif MQTT_PORT == 8883:
        client.tls_set(ca_certs=MQTT_CA or None, tls_version=ssl.PROTOCOL_TLS_CLIENT)
    if MQTT_USERNAME:
        client.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD or None)

    def _ok(rc) -> bool:
        # v1 은 int(0=성공), v2 는 ReasonCode(is_failure 제공)
        return getattr(rc, "is_failure", None) is False or rc == 0

    def on_connect(c, _u, _flags, rc, *args):
        if _ok(rc):
            c.subscribe(MQTT_TOPIC, qos=1)
            log.info("MQTT 연결됨 — 구독: %s (QoS 1)", MQTT_TOPIC)
        else:
            log.error("MQTT 연결 거부: %s", rc)

    if api_v2:
        def on_disconnect(_c, _u, _flags, rc, *args):
            log.warning("MQTT 연결 끊김 (%s) — 자동 재연결 대기", rc)
    else:
        def on_disconnect(_c, _u, rc, *args):
            log.warning("MQTT 연결 끊김 (rc=%s) — 자동 재연결 대기", rc)

    def on_message(_c, _u, m):
        log.info("⬅ MQTT %s (%d bytes)", m.topic, len(m.payload))
        loop.call_soon_threadsafe(queue.put_nowait, m.payload)

    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message

    log.info("MQTT 접속 시도 %s:%d (client_id=%s)", MQTT_HOST, MQTT_PORT, MQTT_CLIENT_ID)
    client.connect_async(MQTT_HOST, MQTT_PORT, keepalive=60)
    client.loop_start()

    try:
        while not stop.is_set():
            try:
                payload = await asyncio.wait_for(queue.get(), timeout=1.0)
            except asyncio.TimeoutError:
                continue
            await agent.handle(payload)
    finally:
        client.loop_stop()
        try:
            client.disconnect()
        except Exception:
            pass
        log.info("MQTT 종료")


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
async def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--once", metavar="JSON",
                    help="MQTT 없이 명령 JSON 하나를 즉시 처리(테스트용). Ctrl+C 로 종료")
    args = ap.parse_args()

    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)

    global MOTOR
    MOTOR = MotorController()
    log.warning("시작 모드=%s, 자율주행=%s  (자율은 명령으로 켜야 움직입니다)",
                _mode, "ON" if _auto_armed else "OFF")

    agent = Agent()

    # 자율주행과 모드 워치독은 영상 세션과 무관하게 계속 돈다.
    # (START 전에도 로봇은 자율주행할 수 있어야 한다)
    bg = [asyncio.create_task(autopilot_loop(stop), name="autopilot"),
          asyncio.create_task(mode_watchdog(stop), name="mode-watchdog"),
          asyncio.create_task(local_control_loop(agent, stop), name="local-ctl")]

    try:
        if args.once:
            await agent.handle(args.once.encode("utf-8"))
            log.info("--once 모드 — Ctrl+C 로 종료")
            await stop.wait()
        else:
            if not MQTT_HOST:
                log.error("MQTT_HOST 가 설정되지 않았습니다. agent.env 에 MQTT_HOST 를 넣거나 "
                          "--once 로 단독 테스트하세요.")
                sys.exit(1)
            await mqtt_loop(agent, stop)
    finally:
        stop.set()
        for t in bg:
            t.cancel()
        for t in bg:
            try:
                await t
            except (asyncio.CancelledError, Exception):
                pass
        await agent.stop()
        MOTOR.close()          # 어떤 경로로 끝나도 바퀴는 반드시 멈춘다
        log.info("에이전트 종료")


if __name__ == "__main__":
    asyncio.run(main())

"""
파이 → LiveKit Cloud 영상 publish + 웹 주행신호 수신 (라즈베리파이에서 실행)

동작:
  1) 토큰 서버(Spring Boot)에서 LiveKit 접속 토큰을 받는다.
  2) LiveKit 룸에 접속한다.
  3) 카메라(또는 테스트 패턴) 프레임을 VideoSource + LocalVideoTrack 으로 publish 한다.
  4) 웹이 data 채널로 보낸 주행신호({"linear":x,"angular":y})를 data_received 로
     받아 파싱 → 콘솔 로그(모의 실행). 실제 모터 제어는 아직 없음.

프레임 소스 (CAM_SRC):
  test       numpy 합성 패턴. 카메라/GStreamer 불필요 → LiveKit 왕복 검증용
  libcamera  Pi CSI 카메라(ov5647 등). gst-launch 서브프로세스로 RGBA 수신.
             opencv 불필요, gstreamer1.0-libcamera 플러그인 필요. (권장)
  v4l2       USB 웹캠. cv2.VideoCapture(dev, CAP_V4L2). pip opencv 로 동작.
  gst        GStreamer 파이프라인을 opencv 로. GStreamer 지원 opencv 필요(apt python3-opencv).

의존성:
    pip install "livekit>=1.0" numpy
    v4l2/gst 사용 시 opencv 필요:
      - v4l2: pip opencv-python(-headless) 로 충분
      - gst : GStreamer 지원 빌드 필요 → sudo apt install python3-opencv

환경변수:
    TOKEN_URL     예) http://127.0.0.1:8090/api/livekit/token
    LIVEKIT_URL   토큰 응답에 url 이 없을 때만 사용
    ROOM          기본 robot-room
    IDENTITY      기본 pi-01
    CAM_SRC       test | v4l2 | gst   (기본 test)
    CAM_DEVICE    v4l2 장치 (기본 /dev/video0)
    CAM_PIPELINE  gst 파이프라인 직접 지정 (없으면 libcamera 기본값)
    WIDTH HEIGHT FPS   기본 640 480 15

단독 테스트:
    python3 livekit_publisher.py
"""

import asyncio
import json
import logging
import os
import shlex
import signal
import subprocess
import time

import aiohttp
import numpy as np
from livekit import rtc

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)-7s %(name)s | %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("pi.livekit")

# ---------------------------------------------------------------------------
# 설정
# ---------------------------------------------------------------------------
TOKEN_URL = os.environ.get("TOKEN_URL", "http://127.0.0.1:8090/api/livekit/token")
LIVEKIT_URL_ENV = os.environ.get("LIVEKIT_URL", "")
ROOM = os.environ.get("ROOM", "robot-002")
IDENTITY = os.environ.get("IDENTITY", "pi-01")

WIDTH = int(os.environ.get("WIDTH", "640"))
HEIGHT = int(os.environ.get("HEIGHT", "480"))
FPS = int(os.environ.get("FPS", "15"))

CAM_SRC = os.environ.get("CAM_SRC", "test").lower()
CAM_DEVICE = os.environ.get("CAM_DEVICE", "/dev/video0")


# ---------------------------------------------------------------------------
# 프레임 소스
# ---------------------------------------------------------------------------
class FrameSource:
    """read() -> (ok, rgba_ndarray[H,W,4] uint8 | None). blocking 여부는 blocking 속성."""
    blocking = False
    def read(self): raise NotImplementedError
    def release(self): pass


class TestSource(FrameSource):
    """카메라 없이 움직이는 패턴 생성 (LiveKit 파이프라인 검증용)."""
    blocking = False

    def __init__(self, w, h):
        self.w, self.h, self.i = w, h, 0
        # 그라디언트 미리 계산
        self.gx = np.linspace(0, 255, w, dtype=np.uint8)[None, :]
        self.gy = np.linspace(0, 255, h, dtype=np.uint8)[:, None]

    def read(self):
        i = self.i
        self.i += 1
        rgba = np.empty((self.h, self.w, 4), dtype=np.uint8)
        rgba[..., 0] = (i * 3) % 256          # R: 시간에 따라 변함
        rgba[..., 1] = np.broadcast_to(self.gx, (self.h, self.w))   # G: 가로
        rgba[..., 2] = np.broadcast_to(self.gy, (self.h, self.w))   # B: 세로
        rgba[..., 3] = 255
        # 움직이는 흰 세로 막대 (라이브 여부 눈으로 확인)
        x = (i * 8) % self.w
        lo, hi = max(0, x - 4), min(self.w, x + 4)
        rgba[:, lo:hi, :3] = 255
        return True, rgba


class GstSource(FrameSource):
    """
    GStreamer(libcamera 등)에서 RGBA 프레임을 gst-launch 서브프로세스 stdout 으로 받는다.
    opencv 의존 없음(numpy 만 필요). Pi CSI 카메라(ov5647 등)에 적합.
    videoconvert 로 RGBA 를 직접 뽑으므로 색변환도 불필요.
    """
    blocking = True

    def __init__(self, w, h, fps):
        self.w, self.h = w, h
        self.frame_size = w * h * 4
        # format=NV12 를 명시해야 libcamerasrc 가 RAW 베이어가 아닌 ISP 처리 스트림을 낸다.
        pipeline = os.environ.get("CAM_PIPELINE") or (
            f"libcamerasrc ! video/x-raw,width={w},height={h},framerate={fps}/1,format=NV12 ! "
            f"videoconvert ! video/x-raw,format=RGBA ! fdsink fd=1")
        log.info("GStreamer 파이프라인: %s", pipeline)
        args = ["gst-launch-1.0", "-q"] + shlex.split(pipeline)
        self.proc = subprocess.Popen(
            args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
        # 시작 직후 즉시 죽으면(플러그인 없음 등) 원인 보고
        time.sleep(0.3)
        if self.proc.poll() is not None:
            err = self.proc.stderr.read().decode("utf-8", "replace")[-400:]
            raise RuntimeError(f"gst-launch 시작 실패: {err.strip()}")

    def read(self):
        buf = bytearray()
        while len(buf) < self.frame_size:
            chunk = self.proc.stdout.read(self.frame_size - len(buf))
            if not chunk:
                return False, None       # 파이프 종료
            buf += chunk
        rgba = np.frombuffer(bytes(buf), dtype=np.uint8).reshape(self.h, self.w, 4)
        return True, rgba

    def release(self):
        try:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        except Exception:
            pass


def _cv_has_gstreamer(cv2) -> bool:
    for line in cv2.getBuildInformation().splitlines():
        if "GStreamer" in line:
            return "YES" in line
    return False


class CvSource(FrameSource):
    """OpenCV VideoCapture 기반 (v4l2 또는 gst)."""
    blocking = True

    def __init__(self, mode, w, h, fps, device):
        import cv2
        self.cv2 = cv2
        self.mode = mode
        if mode == "v4l2":
            self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            self.cap.set(cv2.CAP_PROP_FPS, fps)
        else:  # gst
            if not _cv_has_gstreamer(cv2):
                raise RuntimeError(
                    "이 opencv 는 GStreamer 미지원. `sudo apt install python3-opencv` 로 "
                    "GStreamer 빌드 설치 후 시스템 python 또는 system-site-packages venv 로 실행하세요.")
            pipeline = os.environ.get("CAM_PIPELINE") or (
                f"libcamerasrc ! video/x-raw,width={w},height={h},framerate={fps}/1 ! "
                f"videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1")
            log.info("GStreamer 파이프라인: %s", pipeline)
            self.cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        if not self.cap.isOpened():
            raise RuntimeError(f"카메라 열기 실패 (mode={mode}, device={device})")

    def read(self):
        ok, bgr = self.cap.read()
        if not ok or bgr is None:
            return False, None
        rgba = self.cv2.cvtColor(bgr, self.cv2.COLOR_BGR2RGBA)
        if rgba.shape[1] != WIDTH or rgba.shape[0] != HEIGHT:
            rgba = self.cv2.resize(rgba, (WIDTH, HEIGHT))
        return True, rgba

    def release(self):
        try:
            self.cap.release()
        except Exception:
            pass


def open_source() -> FrameSource:
    if CAM_SRC == "test":
        log.info("프레임 소스: TEST 패턴 (카메라 불필요)")
        return TestSource(WIDTH, HEIGHT)
    if CAM_SRC == "libcamera":
        log.info("프레임 소스: libcamera (GStreamer 서브프로세스)")
        return GstSource(WIDTH, HEIGHT, FPS)
    log.info("프레임 소스: %s (device=%s)", CAM_SRC, CAM_DEVICE)
    return CvSource(CAM_SRC, WIDTH, HEIGHT, FPS, CAM_DEVICE)


# ---------------------------------------------------------------------------
# 토큰 발급
# ---------------------------------------------------------------------------
async def fetch_token(session: aiohttp.ClientSession) -> tuple[str, str]:
    # 팀 백엔드는 room, 내 참조서버는 roomName — 둘 다 보내 호환성 확보
    params = {"room": ROOM, "roomName": ROOM, "identity": IDENTITY}
    async with session.get(TOKEN_URL, params=params,
                           timeout=aiohttp.ClientTimeout(total=10)) as resp:
        resp.raise_for_status()
        data = await resp.json()
    jwt = data["token"]
    # 팀 계약은 wsUrl, 내 참조서버는 url — 둘 다 지원
    url = data.get("wsUrl") or data.get("url") or LIVEKIT_URL_ENV
    if not url:
        raise RuntimeError("LiveKit URL 을 알 수 없습니다(wsUrl/url 없음). 토큰서버 설정을 확인하세요.")
    return jwt, url


# ---------------------------------------------------------------------------
# 주행신호 수신 (웹 → 파이)
# ---------------------------------------------------------------------------
def handle_drive_command(payload: bytes, participant_identity: str) -> None:
    try:
        msg = json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        log.warning("주행신호 파싱 실패 (%s): %r", type(e).__name__, payload[:80])
        return

    linear = msg.get("linear")
    angular = msg.get("angular")
    if linear is None and angular is None:
        log.info("data 수신(주행신호 아님) from=%s: %s", participant_identity, msg)
        return

    # === 여기서 실제 모터 제어로 연결 (오늘은 로그만) ===
    log.info("🕹  주행신호 from=%s  linear=%s angular=%s  [모의 실행]",
             participant_identity, linear, angular)


# ---------------------------------------------------------------------------
# 캡처 → publish 루프
# ---------------------------------------------------------------------------
async def publish_camera(room: rtc.Room, stop: asyncio.Event) -> None:
    source = rtc.VideoSource(WIDTH, HEIGHT)
    track = rtc.LocalVideoTrack.create_video_track("pi-camera", source)
    options = rtc.TrackPublishOptions()
    options.source = rtc.TrackSource.SOURCE_CAMERA
    publication = await room.local_participant.publish_track(track, options)
    log.info("영상 트랙 publish 완료 sid=%s (%dx%d @%dfps)",
             publication.sid, WIDTH, HEIGHT, FPS)

    loop = asyncio.get_running_loop()
    frame_interval = 1.0 / max(FPS, 1)
    fs = None
    frames = 0
    t_report = time.monotonic()

    try:
        while not stop.is_set():
            if fs is None:
                try:
                    fs = await loop.run_in_executor(None, open_source)
                except Exception as e:
                    log.error("소스 열기 실패 (%s): %s — 3초 후 재시도", type(e).__name__, e)
                    await asyncio.sleep(3.0)
                    continue

            t0 = time.monotonic()
            try:
                if fs.blocking:
                    # 워치독: 카메라가 조용히 멈추면 read() 가 영구 블로킹된다.
                    ok, rgba = await asyncio.wait_for(
                        loop.run_in_executor(None, fs.read),
                        timeout=float(os.environ.get("FRAME_TIMEOUT", "5.0")))
                else:
                    ok, rgba = fs.read()
            except asyncio.TimeoutError:
                log.warning("프레임 무응답 — 카메라 재시작")
                fs.release()
                fs = None
                continue

            if not ok or rgba is None:
                log.warning("프레임 실패 — 소스 재연결")
                fs.release(); fs = None
                await asyncio.sleep(0.5)
                continue

            vframe = rtc.VideoFrame(WIDTH, HEIGHT, rtc.VideoBufferType.RGBA,
                                    rgba.tobytes())
            source.capture_frame(vframe)

            frames += 1
            now = time.monotonic()
            if now - t_report >= 5.0:
                log.info("publish %.1f fps", frames / (now - t_report))
                frames = 0
                t_report = now

            elapsed = time.monotonic() - t0
            await asyncio.sleep(max(0.0, frame_interval - elapsed))
    finally:
        if fs is not None:
            fs.release()
        log.info("캡처 루프 종료")


# ---------------------------------------------------------------------------
# 룸 접속 (재연결 포함)
# ---------------------------------------------------------------------------
async def run_once(stop: asyncio.Event) -> None:
    room = rtc.Room()

    @room.on("data_received")
    def _on_data(data):
        # livekit >=1.0: 단일 DataPacket 객체(.data, .participant). 구버전 호환 처리.
        try:
            payload = data.data
            ident = data.participant.identity if data.participant else "?"
        except AttributeError:
            payload, ident = bytes(data), "?"
        handle_drive_command(payload, ident)

    @room.on("participant_connected")
    def _on_join(p):
        log.info("참가자 접속: %s", p.identity)

    @room.on("disconnected")
    def _on_disc(*args):
        log.warning("룸 연결 끊김")
        stop.set()

    async with aiohttp.ClientSession() as session:
        jwt, url = await fetch_token(session)
        log.info("룸 접속 시도 url=%s room=%s identity=%s", url, ROOM, IDENTITY)
        await room.connect(url, jwt)
        log.info("룸 접속 성공. local=%s", room.local_participant.identity)

        cam_task = asyncio.create_task(publish_camera(room, stop))
        try:
            await stop.wait()
        finally:
            cam_task.cancel()
            try:
                await cam_task
            except asyncio.CancelledError:
                pass
            await room.disconnect()
            log.info("룸 연결 종료")


async def main() -> None:
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)

    backoff = 2.0
    while not stop.is_set():
        session_stop = asyncio.Event()

        async def link():
            await stop.wait()
            session_stop.set()
        link_task = asyncio.create_task(link())

        try:
            await run_once(session_stop)
            backoff = 2.0
        except Exception as e:
            log.error("세션 오류 (%s): %s", type(e).__name__, e)
        finally:
            link_task.cancel()

        if stop.is_set():
            break
        log.info("%.0f초 후 재접속", backoff)
        try:
            await asyncio.wait_for(stop.wait(), timeout=backoff)
        except asyncio.TimeoutError:
            pass
        backoff = min(backoff * 2, 30.0)

    log.info("종료")


if __name__ == "__main__":
    asyncio.run(main())

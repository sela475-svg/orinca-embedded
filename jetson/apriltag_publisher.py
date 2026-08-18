"""
AprilTag 탐지결과 발행 (젯슨에서 실행)

⚠️ 이 파일은 참고용이고 담당 범위 밖이다. 젯슨 AprilTag 는 apriltag-navigation
   저장소가 담당한다. 파이 담당은 수신(../pi/apriltag_receiver.py)까지다.

   검증된 것:   거리 tz (합성 태그로 오차 0.5%), bearing 부호·좌우 대칭,
                빈 목록 발행, 브로커 왕복.
   미검증:      **yaw**. 정면을 향한 평평한 태그를 화면 옆으로 옮기면 0 이어야
                하는데 ±22° 가 나온다. 재투영 오차가 6.75px 로 남아 solvePnP
                (SOLVEPNP_IPPE_SQUARE) 의 해가 잘 맞지 않는 상태이고, 원인을
                끝까지 확인하지 않았다. 도킹 정면 정렬에 yaw 를 쓰려면 이것부터
                해결해야 한다. 조향에 쓰는 bearing 과 거리 tz 는 영향 없다.

   이 파일을 실제로 쓸 사람은 --selftest 부터 돌려보고, 위 항목을 직접 확인할 것.

카메라에서 AprilTag 를 찾아 위치·거리·각도를 파이로 MQTT 발행한다.
파이 수신부는 robot-comms/pi/apriltag_receiver.py 다.

    젯슨 ──MQTT──► 파이 브로커(192.168.50.1:1883) ──► apriltag_receiver ──► 주행
              robot/edge/apriltag   QoS 0

발행 규약 (수신부와 짝):

    {"seq": 1234, "ts": 1754280000.123,
     "tags": [{"id": 3, "cx": 318.2, "cy": 240.5,
               "tx": 0.05, "ty": -0.01, "tz": 0.82,
               "bearing": 3.5, "yaw": -4.7,
               "decision_margin": 42.1}]}

    tz       카메라 광축 방향 거리 (m)
    tx / ty  카메라 기준 좌우·상하 오프셋 (m). 오른쪽·아래가 +
    bearing  화면 중심에서 태그가 어느 쪽인가 (deg, 오른쪽 +) — **조향에 쓰는 값**
    yaw      태그 평면이 얼마나 비스듬한가 (deg, 정면 0) — **정면 정렬에 쓰는 값**

    bearing 과 yaw 는 다른 값이다. 태그를 정면으로 보면서 옆에 두고 있으면
    yaw≈0, bearing≠0 이다. 도킹에서 이 둘을 바꿔 쓰면 영원히 정렬되지 않는다.

**태그를 못 봐도 매 프레임 tags:[] 를 보낸다.** 침묵으로 대신하면 파이가
"태그 없음"과 "젯슨 다운"을 구분할 수 없고, 주행은 그 둘에 다르게 반응해야 한다.

QoS 0 · retain false. 재전송하면 이미 지나간 프레임이 뒤늦게 배달되는데,
그건 제어 루프에 잘못된 위치를 먹이는 것과 같다.

거리 정확도는 두 값에만 달려 있다:
    TAG_SIZE_M    태그 검은 테두리 바깥변의 실측 길이 (m). 선형으로 영향.
                  10cm 태그를 8cm 로 적으면 모든 거리가 25% 작게 나온다.
    카메라 내부파라미터  fx, fy, cx, cy. 없으면 FOV 로 추정하지만 오차가 크다.
                  CALIB_FILE 로 실측값을 주는 것이 맞다.

실행:
    python3 apriltag_publisher.py                  카메라 열고 발행
    python3 apriltag_publisher.py --dry            발행 없이 검출만 출력
    python3 apriltag_publisher.py --source a.mp4   녹화 영상으로
    python3 apriltag_publisher.py --selftest       합성 태그로 수치 검증
    python3 apriltag_publisher.py --calib-help     캘리브레이션 방법 출력

의존성: paho-mqtt, numpy, opencv (aruco 포함) 또는 pupil-apriltags
"""

from __future__ import annotations

import json
import logging
import math
import os
import time

import numpy as np

log = logging.getLogger("jetson.apriltag")

# ---------------------------------------------------------------------------
# 설정
# ---------------------------------------------------------------------------
# 파이의 이더넷 직결 주소. 파이 eth0 프로파일이 192.168.50.1/24 고정이다.
# (wildlife 저장소의 PI_HOST 기본값 192.168.10.1 은 이 파이와 맞지 않는다)
PI_HOST = os.environ.get("PI_HOST", "192.168.50.1")
PI_PORT = int(os.environ.get("PI_PORT", "1883"))
TOPIC = os.environ.get("APRILTAG_TOPIC", "robot/edge/apriltag")
CLIENT_ID = os.environ.get("APRILTAG_CLIENT_ID", "jetson-apriltag-pub")

# 태그 검은 테두리 바깥변의 실측 길이(m). 거리에 선형으로 영향하므로 반드시 실측.
TAG_SIZE_M = float(os.environ.get("TAG_SIZE_M", "0.10"))
TAG_FAMILY = os.environ.get("TAG_FAMILY", "36h11")

# 카메라
CAM_DEVICE = os.environ.get("CAM_DEVICE", "/dev/video0")
WIDTH = int(os.environ.get("WIDTH", "640"))
HEIGHT = int(os.environ.get("HEIGHT", "480"))
FPS = float(os.environ.get("FPS", "15"))

# 내부파라미터. CALIB_FILE 이 있으면 그것을, 없으면 FX.. 환경변수, 그것도 없으면
# 수평 FOV 로 추정한다. 추정값은 거리 오차가 10% 를 넘을 수 있다.
CALIB_FILE = os.environ.get("CALIB_FILE", "")
HFOV_DEG = float(os.environ.get("HFOV_DEG", "70"))

# 이 값보다 낮은 decision_margin 은 버린다 (pupil 백엔드에서만 유효).
# 낮은 margin 은 엉뚱한 id 오검출을 낳고, 주행에서는 잘못된 방향으로 조향하는 것과 같다.
MIN_MARGIN = float(os.environ.get("MIN_MARGIN", "0"))

QOS = 0


# ---------------------------------------------------------------------------
# 내부파라미터
# ---------------------------------------------------------------------------
def load_intrinsics(w: int, h: int) -> tuple[np.ndarray, np.ndarray, str]:
    """(K, dist, 출처설명) 반환."""
    if CALIB_FILE and os.path.isfile(CALIB_FILE):
        with open(CALIB_FILE) as fp:
            c = json.load(fp)
        if "camera_matrix" in c:                 # OpenCV 캘리브레이션 저장 형식
            K = np.array(c["camera_matrix"], dtype=np.float64)
        else:
            K = np.array([[c["fx"], 0, c["cx"]],
                          [0, c["fy"], c["cy"]],
                          [0, 0, 1]], dtype=np.float64)
        d = np.array(c.get("dist_coeffs", c.get("dist", [0, 0, 0, 0, 0])),
                     dtype=np.float64).ravel()
        return K, d, f"CALIB_FILE {CALIB_FILE}"

    if os.environ.get("FX"):
        fx = float(os.environ["FX"])
        fy = float(os.environ.get("FY", fx))
        cx = float(os.environ.get("CX", w / 2))
        cy = float(os.environ.get("CY", h / 2))
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
        return K, np.zeros(5), "환경변수 FX/FY/CX/CY"

    # FOV 추정. 렌즈 왜곡을 0 으로 두고 핀홀로 근사한다.
    f = (w / 2) / math.tan(math.radians(HFOV_DEG) / 2)
    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], dtype=np.float64)
    return K, np.zeros(5), f"HFOV {HFOV_DEG}° 추정 (거리 오차 주의)"


CALIB_HELP = """
카메라 캘리브레이션 (거리를 믿으려면 필요)

1. 체스보드(9x6 등)를 인쇄해 여러 각도로 20~30장 찍는다.
2. OpenCV calibrateCamera 로 K 와 왜곡계수를 구한다.
3. 아래 형식으로 저장하고 CALIB_FILE 로 지정한다.

    {"fx": 612.3, "fy": 611.8, "cx": 318.7, "cy": 241.2,
     "dist_coeffs": [0.08, -0.15, 0.0, 0.0, 0.0]}

   (OpenCV 가 뱉은 camera_matrix / dist_coeffs 키를 그대로 써도 읽는다.)

캘리브레이션 없이 HFOV 추정으로 돌리면 거리가 10% 이상 틀어질 수 있다.
정지 위치 정밀도가 필요한 도킹에는 부족하다.

태그 실측도 같이 확인할 것 — TAG_SIZE_M 은 **검은 테두리 바깥변** 길이다.
흰 여백까지 재면 거리가 그만큼 크게 나온다.
"""


# ---------------------------------------------------------------------------
# 검출 백엔드
# ---------------------------------------------------------------------------
# pupil-apriltags 가 있으면 그쪽을 쓴다 — AprilTag 원 구현이고 decision_margin 을
# 준다. 없으면 OpenCV aruco 로 같은 36h11 를 검출한다(margin 은 없다).
class _Detection:
    __slots__ = ("id", "corners", "margin")

    def __init__(self, tag_id: int, corners: np.ndarray, margin: float | None):
        self.id, self.corners, self.margin = tag_id, corners, margin


class PupilBackend:
    name = "pupil_apriltags"

    def __init__(self, family: str = TAG_FAMILY):
        from pupil_apriltags import Detector
        self._d = Detector(families=f"tag{family}", nthreads=2,
                           quad_decimate=1.0)

    def detect(self, gray: np.ndarray) -> list[_Detection]:
        out = []
        for d in self._d.detect(gray):
            out.append(_Detection(int(d.tag_id),
                                  np.asarray(d.corners, dtype=np.float64),
                                  float(d.decision_margin)))
        return out


class ArucoBackend:
    name = "cv2.aruco"

    def __init__(self, family: str = TAG_FAMILY):
        import cv2

        key = f"DICT_APRILTAG_{family}"
        if not hasattr(cv2.aruco, key):
            raise RuntimeError(
                f"OpenCV aruco 에 {key} 가 없다. TAG_FAMILY 를 "
                "16h5/25h9/36h10/36h11 중에서 고르라")
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, key))
        self._det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())

    def detect(self, gray: np.ndarray) -> list[_Detection]:
        corners, ids, _ = self._det.detectMarkers(gray)
        if ids is None:
            return []
        # aruco 는 decision_margin 을 주지 않는다. None 으로 두면 파이의
        # MIN_MARGIN 필터가 이 태그를 그냥 통과시킨다 (필터 무력화).
        return [_Detection(int(i), np.asarray(c, dtype=np.float64).reshape(4, 2),
                           None)
                for c, i in zip(corners, ids.ravel())]


def make_backend(family: str = TAG_FAMILY):
    try:
        b = PupilBackend(family)
        log.info("검출 백엔드: %s (decision_margin 제공)", b.name)
        return b
    except Exception as e:
        log.info("pupil_apriltags 사용 불가(%s) — OpenCV aruco 로 대체",
                 type(e).__name__)
        b = ArucoBackend(family)
        log.warning("검출 백엔드: %s — decision_margin 이 없어 MIN_MARGIN 필터가"
                    " 동작하지 않는다", b.name)
        return b


# ---------------------------------------------------------------------------
# pose
# ---------------------------------------------------------------------------
def _object_points(size: float) -> np.ndarray:
    """
    태그 좌표계의 네 꼭짓점. 검출기가 주는 corner 순서(좌상→우상→우하→좌하)에
    맞춘다. 순서가 틀리면 거리는 맞고 각도만 90도씩 돌아가므로 놓치기 쉽다.
    """
    h = size / 2.0
    return np.array([[-h,  h, 0.0],
                     [ h,  h, 0.0],
                     [ h, -h, 0.0],
                     [-h, -h, 0.0]], dtype=np.float64)


def estimate_pose(corners: np.ndarray, K: np.ndarray, dist: np.ndarray,
                  size: float = TAG_SIZE_M) -> dict | None:
    """corner 4개 → tx/ty/tz/bearing/yaw. 실패하면 None."""
    import cv2

    ok, rvec, tvec = cv2.solvePnP(
        _object_points(size), corners.reshape(4, 2).astype(np.float64),
        K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None

    tx, ty, tz = (float(v) for v in tvec.ravel())
    if tz <= 0:
        # 태그가 카메라 뒤에 있다는 해. IPPE 의 부호 모호성에서 나온다.
        return None

    R, _ = cv2.Rodrigues(rvec)
    # 태그 법선(자기 z축)을 카메라 좌표로 옮겨 수직축 기준 기울기를 본다.
    yaw = math.degrees(math.atan2(R[0, 2], R[2, 2]))
    # 앞/뒤 모호성을 접어 -90~90 으로 만든다. 태그를 뒤에서 볼 일은 없다.
    if yaw > 90:
        yaw -= 180
    elif yaw < -90:
        yaw += 180

    return {"tx": round(tx, 4), "ty": round(ty, 4), "tz": round(tz, 4),
            "bearing": round(math.degrees(math.atan2(tx, tz)), 2),
            "yaw": round(yaw, 2)}


def tags_from_frame(gray: np.ndarray, backend, K: np.ndarray,
                    dist: np.ndarray, size: float = TAG_SIZE_M) -> list[dict]:
    tags = []
    for d in backend.detect(gray):
        if MIN_MARGIN and d.margin is not None and d.margin < MIN_MARGIN:
            continue
        c = d.corners.reshape(4, 2)
        t = {"id": d.id,
             "cx": round(float(c[:, 0].mean()), 2),
             "cy": round(float(c[:, 1].mean()), 2)}
        pose = estimate_pose(c, K, dist, size)
        if pose:
            t.update(pose)
        if d.margin is not None:
            t["decision_margin"] = round(d.margin, 2)
        tags.append(t)
    return tags


# ---------------------------------------------------------------------------
# 카메라
# ---------------------------------------------------------------------------
class Camera:
    """
    끊겨도 파이프라인이 죽지 않게 재연결한다.

    주의: wildlife 파이프라인이 같은 /dev/video0 을 잡고 있으면 열리지 않는다.
    두 저장소는 트리거가 배타적(정차 중 vs 주행 중)이라 동시에 돌릴 일이
    없어야 하지만, 실제로는 한쪽을 내려야 다른 쪽이 카메라를 얻는다.
    """

    def __init__(self, source=CAM_DEVICE, width=WIDTH, height=HEIGHT, fps=FPS):
        self.source, self.width, self.height, self.fps = source, width, height, fps
        self._cap = None
        self.reopens = 0

    def _open(self):
        import cv2

        src = self.source
        cap = cv2.VideoCapture(int(src) if str(src).isdigit() else src)
        if not cap.isOpened():
            return None
        # 영상 파일에는 해상도/버퍼 설정이 의미 없다.
        if not (isinstance(src, str) and os.path.isfile(src)):
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            cap.set(cv2.CAP_PROP_FPS, self.fps)
            # 버퍼를 1로 둔다. 쌓인 프레임을 읽으면 곧 지연이고, 태그 위치가
            # 과거값이 되어 조향이 뒤늦게 반응한다.
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def read(self):
        """(frame 또는 None). 실패하면 재연결을 시도하고 None 을 준다."""
        if self._cap is None:
            self._cap = self._open()
            if self._cap is None:
                return None
            log.info("카메라 열림 %s", self.source)

        ok, frame = self._cap.read()
        if not ok:
            self._cap.release()
            self._cap = None
            self.reopens += 1
            log.warning("프레임 읽기 실패 — 재연결 (%d회)", self.reopens)
            return None
        return frame

    def close(self):
        if self._cap is not None:
            self._cap.release()
            self._cap = None


# ---------------------------------------------------------------------------
# MQTT
# ---------------------------------------------------------------------------
def _new_client(client_id: str = CLIENT_ID):
    import paho.mqtt.client as mqtt

    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                        client_id=client_id, protocol=mqtt.MQTTv311)
    except AttributeError:      # paho 1.x
        c = mqtt.Client(client_id=client_id, protocol=mqtt.MQTTv311)
    c.reconnect_delay_set(min_delay=1, max_delay=5)
    return c


class Publisher:
    """
    파이 브로커로 발행한다. 파이가 없거나 재부팅 중이어도 젯슨은 계속 돈다.

    스풀을 두지 않는다 — 감지 이벤트(jetson_sender.py)와 반대다. 지난 프레임의
    태그 위치는 나중에 배달해도 쓸 수 없고, 쌓아두면 복구 순간에 옛 좌표가
    쏟아져 주행이 과거를 따라간다.
    """

    def __init__(self, host=PI_HOST, port=PI_PORT, topic=TOPIC,
                 client_id=CLIENT_ID):
        self.host, self.port, self.topic = host, port, topic
        self._c = _new_client(client_id)
        self._c.connect_async(host, port, keepalive=15)
        self._c.loop_start()
        self.seq = 0
        self.stats = {"published": 0, "dropped": 0}

    def publish(self, tags: list[dict]) -> bool:
        self.seq += 1
        payload = json.dumps({"seq": self.seq, "ts": time.time(), "tags": tags})
        info = self._c.publish(self.topic, payload, qos=QOS, retain=False)
        ok = getattr(info, "rc", 0) == 0
        self.stats["published" if ok else "dropped"] += 1
        return ok

    def close(self):
        self._c.loop_stop()
        try:
            self._c.disconnect()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# 메인 루프
# ---------------------------------------------------------------------------
def run(source=CAM_DEVICE, dry: bool = False) -> int:
    import cv2

    backend = make_backend()
    cam = Camera(source=source)

    frame = None
    for _ in range(50):            # 첫 프레임으로 실제 해상도를 확인한다
        frame = cam.read()
        if frame is not None:
            break
        time.sleep(0.1)
    if frame is None:
        log.error("카메라를 열 수 없다: %s "
                  "(wildlife 파이프라인이 잡고 있지 않은지 확인)", source)
        return 1

    h, w = frame.shape[:2]
    K, dist, origin = load_intrinsics(w, h)
    log.info("해상도 %dx%d  내부파라미터: %s", w, h, origin)
    log.info("태그 %s, 실측 %.3fm", TAG_FAMILY, TAG_SIZE_M)

    pub = None if dry else Publisher()
    if pub:
        log.info("발행 → mqtt://%s:%d %s (QoS %d)",
                 pub.host, pub.port, pub.topic, QOS)
    else:
        log.info("--dry — 발행하지 않는다")

    interval = 1.0 / FPS if FPS > 0 else 0.0
    empty_streak = 0
    try:
        while True:
            t0 = time.monotonic()
            frame = cam.read()
            if frame is None:
                # 카메라가 죽은 동안에도 빈 목록을 계속 보낸다. 발행을 멈추면
                # 파이가 젯슨 다운으로 보고 정지하는데, 실제로는 태그를 못 보는
                # 것과 구분해줄 정보가 여기 있다.
                if pub:
                    pub.publish([])
                time.sleep(0.2)
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            try:
                tags = tags_from_frame(gray, backend, K, dist)
            except Exception as e:
                # 검출 실패로 루프를 죽이지 않는다. 태그 없음으로 보고 계속.
                log.error("검출 실패 (%s): %s", type(e).__name__, e)
                tags = []

            if pub:
                pub.publish(tags)

            if tags:
                empty_streak = 0
                t = tags[0]
                print(f"\r#{t['id']}"
                      + (f" {t['tz']:.2f}m" if "tz" in t else "")
                      + (f" 방향{t['bearing']:+.1f}°" if "bearing" in t else "")
                      + (f" 기울기{t['yaw']:+.1f}°" if "yaw" in t else "")
                      + f"  ({len(tags)}개)      ", end="", flush=True)
            else:
                empty_streak += 1
                if empty_streak % 30 == 1:
                    print(f"\r태그 없음 ({empty_streak}프레임)          ",
                          end="", flush=True)

            rest = interval - (time.monotonic() - t0)
            if rest > 0:
                time.sleep(rest)
    except KeyboardInterrupt:
        print("\n종료")
    finally:
        cam.close()
        if pub:
            log.info("발행 통계 %s", pub.stats)
            pub.close()
    return 0


# ---------------------------------------------------------------------------
# 자체 테스트
# ---------------------------------------------------------------------------
def _render_tag(tag_id: int, px: int, w: int, h: int,
                offset_x: int = 0) -> np.ndarray:
    """
    합성 태그 이미지. 핀홀 관계 px = f*size/z 로 거리를 역산해 검증할 수 있다.
    태그 주변에 흰 여백을 남긴다 — 검출기가 테두리를 찾으려면 필요하다.
    """
    import cv2

    d = cv2.aruco.getPredefinedDictionary(
        getattr(cv2.aruco, f"DICT_APRILTAG_{TAG_FAMILY}"))
    marker = cv2.aruco.generateImageMarker(d, tag_id, px)
    canvas = np.full((h, w), 255, np.uint8)
    x0 = (w - px) // 2 + offset_x
    y0 = (h - px) // 2
    canvas[y0:y0 + px, x0:x0 + px] = marker
    return canvas


def _selftest() -> int:
    print("=" * 74)
    print(" AprilTag 발행기 자체 테스트")
    print("=" * 74)
    fails = 0

    def check(name, got, want):
        nonlocal fails
        ok = got == want
        if not ok:
            fails += 1
        print(f"  {'OK ' if ok else '✗  '} {name:50s} {got!r}")

    def near(name, got, want, tol):
        nonlocal fails
        ok = got is not None and abs(got - want) <= tol
        if not ok:
            fails += 1
        print(f"  {'OK ' if ok else '✗  '} {name:50s} "
              f"{got if got is None else round(got, 4)} (기대 {want}±{tol})")

    W, H = 640, 480
    F = 600.0                      # 검증용 고정 초점거리
    K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1]], dtype=np.float64)
    ZERO = np.zeros(5)
    SIZE = 0.10                    # 10cm 태그

    backend = make_backend()
    print(f"\n[1] 백엔드 {backend.name}")
    check("사용 가능", backend is not None, True)

    print("\n[2] 거리 — 핀홀 관계로 역산 검증")
    print("      px = f*size/z 이므로 z = f*size/px")
    for px, want_z in ((200, F * SIZE / 200), (120, F * SIZE / 120),
                       (300, F * SIZE / 300)):
        img = _render_tag(3, px, W, H)
        tags = tags_from_frame(img, backend, K, ZERO, SIZE)
        got = tags[0].get("tz") if tags else None
        near(f"태그 {px}px → {want_z:.3f}m", got, round(want_z, 3),
             want_z * 0.05)

    print("\n[3] 정면 태그는 기울기 0, 중앙이면 방향 0")
    img = _render_tag(3, 200, W, H)
    tags = tags_from_frame(img, backend, K, ZERO, SIZE)
    check("태그 1개", len(tags), 1)
    check("id", tags[0]["id"], 3)
    near("yaw ≈ 0", tags[0].get("yaw"), 0.0, 3.0)
    near("bearing ≈ 0", tags[0].get("bearing"), 0.0, 1.0)
    near("tx ≈ 0", tags[0].get("tx"), 0.0, 0.01)
    near("cx ≈ 화면중앙", tags[0].get("cx"), W / 2, 2.0)

    print("\n[4] 부호 — 오른쪽에 둔 태그는 bearing 이 +")
    img = _render_tag(3, 200, W, H, offset_x=+120)
    tags = tags_from_frame(img, backend, K, ZERO, SIZE)
    b = tags[0].get("bearing") if tags else None
    check("bearing > 0 (오른쪽)", b is not None and b > 0, True)
    print(f"      bearing={b}  tx={tags[0].get('tx')}  cx={tags[0].get('cx')}")
    img = _render_tag(3, 200, W, H, offset_x=-120)
    tags = tags_from_frame(img, backend, K, ZERO, SIZE)
    b2 = tags[0].get("bearing") if tags else None
    check("bearing < 0 (왼쪽)", b2 is not None and b2 < 0, True)
    print(f"      bearing={b2}  tx={tags[0].get('tx')}")
    check("좌우 대칭", b is not None and b2 is not None
          and abs(b + b2) < 0.5, True)

    print("\n[5] 태그 없는 프레임 → 빈 목록 (침묵이 아니다)")
    blank = np.full((H, W), 255, np.uint8)
    check("빈 목록", tags_from_frame(blank, backend, K, ZERO, SIZE), [])
    noise = np.random.default_rng(1).integers(0, 255, (H, W), dtype=np.uint8)
    check("노이즈에서도 안 죽는다",
          isinstance(tags_from_frame(noise, backend, K, ZERO, SIZE), list), True)

    print("\n[6] 태그 여러 개")
    img = np.full((H, W), 255, np.uint8)
    import cv2 as _cv
    d = _cv.aruco.getPredefinedDictionary(
        getattr(_cv.aruco, f"DICT_APRILTAG_{TAG_FAMILY}"))
    for i, (tid, x0) in enumerate(((3, 40), (7, 250), (11, 460))):
        img[180:300, x0:x0 + 120] = _cv.aruco.generateImageMarker(d, tid, 120)
    tags = tags_from_frame(img, backend, K, ZERO, SIZE)
    check("3개 검출", sorted(t["id"] for t in tags), [3, 7, 11])

    print("\n[7] TAG_SIZE_M 이 거리에 선형으로 영향한다")
    img = _render_tag(3, 200, W, H)
    z10 = tags_from_frame(img, backend, K, ZERO, 0.10)[0]["tz"]
    z20 = tags_from_frame(img, backend, K, ZERO, 0.20)[0]["tz"]
    near("2배 태그 → 2배 거리", z20 / z10, 2.0, 0.02)
    print("      → 실측을 틀리면 모든 거리가 그 비율로 틀어진다")

    print("\n[8] 파이 브로커로 실제 발행")
    try:
        pub = Publisher()
    except Exception as e:
        print(f"  ✗   브로커 연결 실패: {e}")
        return 1

    got: list = []
    sub = _new_client("jetson-apriltag-selftest-sub")
    sub.on_message = lambda c, u, m: got.append(json.loads(m.payload))
    sub.on_connect = lambda c, u, f, rc, p=None: c.subscribe(TOPIC, qos=QOS)
    try:
        sub.connect(PI_HOST, PI_PORT, keepalive=10)
    except OSError as e:
        print(f"  ✗   {PI_HOST}:{PI_PORT} 붙지 못함: {e}")
        print("      파이 eth0 링크와 mosquitto 를 확인하라")
        pub.close()
        return 1
    sub.loop_start()
    time.sleep(0.7)

    img = _render_tag(3, 200, W, H)
    pub.publish(tags_from_frame(img, backend, K, ZERO, SIZE))
    pub.publish([])                       # 태그 없음도 발행된다
    end = time.monotonic() + 3.0
    while len(got) < 2 and time.monotonic() < end:
        time.sleep(0.02)

    check("2건 수신", len(got), 2)
    if len(got) >= 2:
        a, b = got[0], got[1]
        check("seq 증가", (a["seq"], b["seq"]), (1, 2))
        check("ts 있음", isinstance(a["ts"], float), True)
        check("태그 1개", len(a["tags"]), 1)
        check("필드 일치", sorted(a["tags"][0]),
              ["bearing", "cx", "cy", "id", "tx", "ty", "tz", "yaw"]
              if a["tags"][0].get("decision_margin") is None else
              ["bearing", "cx", "cy", "decision_margin", "id",
               "tx", "ty", "tz", "yaw"])
        check("빈 목록도 발행된다", b["tags"], [])
        print(f"      {json.dumps(a['tags'][0], ensure_ascii=False)}")

    sub.loop_stop()
    sub.disconnect()
    print(f"\n   발행 통계 {pub.stats}")
    pub.close()

    print("=" * 74)
    print(" 전부 통과" if fails == 0 else f" 실패 {fails}건")
    print("=" * 74)
    return 1 if fails else 0


if __name__ == "__main__":
    import sys

    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(message)s",
                        datefmt="%H:%M:%S")
    argv = sys.argv[1:]

    if "--calib-help" in argv:
        print(CALIB_HELP)
        sys.exit(0)
    if "--selftest" in argv:
        sys.exit(_selftest())

    src = CAM_DEVICE
    if "--source" in argv:
        src = argv[argv.index("--source") + 1]
    sys.exit(run(source=src, dry="--dry" in argv))

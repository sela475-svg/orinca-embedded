"""
젯슨 AprilTag 탐지결과 수신 (파이에서 실행)

주행 제어 루프에 먹일 최신 태그 관측을 MQTT 로 받는다.

    젯슨 (apriltag-navigation)  ──MQTT──►  파이 브로커 ──►  이 모듈 ──►  주행 루프
                                 robot/edge/apriltag

감지 이벤트(waildscope)와 채널을 분리한 이유:
    감지 이벤트는 HTTP + 디스크 큐로 받는다. 한 건도 잃지 않는 것이 목표라
    스풀·멱등·무한재시도를 갖췄고 그래서 디스크를 거친다.
    태그 관측은 요구가 정반대다 — 최신값만 의미 있고 지난 프레임은 버려야 하며
    10~30Hz 로 계속 흐른다. 같은 경로에 태우면 감지 이벤트 큐를 태그가 밀어내고
    (MAX_QUEUE 5000), 디스크 여유 검사에 주행 데이터가 507 로 거절된다.

설계 원칙: **큐를 쌓지 않는다.**
    수신 콜백은 최신값 1칸을 덮어쓰기만 하고, 주행 루프가 필요할 때 읽는다.
    쌓아두면 지연만 늘고, 이미 지나간 태그 위치는 주행에 쓸 수 없다.

신선도는 **파이의 도착 시각** 으로 판단한다. 젯슨이 실어보낸 ts 는 두 기기 시계가
동기화돼 있지 않으면 못 믿는다(젯슨 컨테이너는 UTC 로 돈다). ts 는 젯슨 내부
지연 측정용으로만 남겨둔다.

주행 코드에서 쓰는 법:

    from apriltag_receiver import AprilTagReceiver

    rx = AprilTagReceiver()
    rx.start()                      # 백그라운드 스레드, 즉시 반환

    while driving:                  # 제어 루프
        r = rx.snapshot()
        if not r.fresh:             # 태그 로스트 — 젯슨 침묵/다운/링크 끊김
            stop_or_coast()
        elif tag := r.tag_by_id(3):
            steer_toward(tag)
        else:
            search()                # 프레임은 오는데 태그가 안 보임

    r.fresh 와 "태그 0개" 는 다른 상태다. 젯슨이 태그를 못 봐도 매 프레임
    빈 목록을 보내주므로, 침묵(fresh=False)은 통신/프로세스 이상을 뜻한다.

단독 실행:
    python3 apriltag_receiver.py --log        실시간 로그 (탐지·전달을 줄단위로)
    python3 apriltag_receiver.py --demo       젯슨 없이 지금 바로 동작 보기
    python3 apriltag_receiver.py              수신 상태 실시간 출력
    python3 apriltag_receiver.py --sniff      젯슨이 실제로 뭘 보내는지 원문 확인
    python3 apriltag_receiver.py --fake       가짜 태그 스트림만 발행 (다른 창에서)
    python3 apriltag_receiver.py --selftest   로컬 브로커로 왕복 검증

의존성: paho-mqtt (orincar-venv 에 있음. 시스템 python3 에는 없다)
    /home/pi/orincar-venv/bin/python apriltag_receiver.py
"""

from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
from dataclasses import dataclass, field

log = logging.getLogger("orincar.apriltag")

# ---------------------------------------------------------------------------
# 설정
# ---------------------------------------------------------------------------
# 브로커는 파이 자신이다 (mosquitto, /etc/mosquitto/conf.d/robot.conf 가 0.0.0.0 로
# 열어둔다). 젯슨은 이더넷 직결선으로 여기에 붙어서 발행한다.
#
# 이더넷 직결 주소를 기본값으로 쓴다 — 젯슨과 파이가 같은 주소를 보게 해서
# 설정이 한 곳에서만 어긋나지 않도록. eth0 프로파일(direct / jetson-link)이
# 192.168.50.1/24 를 고정으로 들고 있다.
# eth0 링크가 내려가 있으면 이 주소로는 붙지 못한다. 그때는 젯슨도 못 오므로
# 어차피 태그가 없는 상태(fresh=False)와 같지만, 브로커만 따로 보려면
# APRILTAG_MQTT_HOST=127.0.0.1 로 덮으면 된다.
#
# AWS IoT 는 쓰지 않는다. 서울 리전 왕복 지연을 제어 루프에 넣을 수 없고,
# 그 인증서에는 Subscribe/Receive 권한도 아직 없다.
PI_ETH_HOST = "192.168.50.1"        # 파이의 젯슨 직결 주소 (eth0)
MQTT_HOST = os.environ.get("APRILTAG_MQTT_HOST", PI_ETH_HOST)
MQTT_PORT = int(os.environ.get("APRILTAG_MQTT_PORT", "1883"))

# 젯슨이 실제로 쓰는 토픽 (2026-08-04 실측). wildlife 의
# robot/edge/observation 과 계열이 다르다 — 처음 robot/edge/apriltag 로
# 추측했다가 --sniff 로 잡아 바로잡은 값이다.
TOPIC = os.environ.get("APRILTAG_TOPIC", "robot/control/apriltag")

# --fake / --demo 가 쓰는 별도 토픽. 실제 토픽에 가짜 값을 섞으면 젯슨 스트림과
# 뒤엉켜 원인 추적이 불가능해진다. 절대 TOPIC 을 그대로 쓰지 않는다.
FAKE_TOPIC = os.environ.get("APRILTAG_FAKE_TOPIC", TOPIC + "-fake")

# 로컬 브로커는 익명 허용이라 client_id 제약이 없다.
# (AWS IoT 정책이 강제하는 JIRI-CAM-01 은 여기에 해당하지 않는다.)
CLIENT_ID = os.environ.get("APRILTAG_CLIENT_ID", "pi-apriltag-sub")

# 이 시간 넘게 아무 메시지도 안 오면 태그 로스트로 본다.
# 젯슨이 14.5fps(≈69ms) 로 도는 것을 감안해 4~5프레임 분량을 준 값이다.
STALE_S = float(os.environ.get("APRILTAG_STALE_S", "0.3"))

# decision_margin 이 이보다 낮은 태그는 버린다. 0 이면 필터 없음.
# AprilTag 는 낮은 margin 에서 엉뚱한 id 를 내놓는 오검출이 나오고,
# 주행에서 그건 잘못된 방향으로 조향하는 것과 같다.
MIN_MARGIN = float(os.environ.get("APRILTAG_MIN_MARGIN", "0"))

QOS = 0     # 재전송 금지. QoS 1 은 지나간 프레임을 뒤늦게 배달한다.


# ---------------------------------------------------------------------------
# 페이로드 해석
# ---------------------------------------------------------------------------
# apriltag-navigation 의 wire format 이 아직 공개되지 않았다. 필드명을 하나로
# 못박으면 젯슨이 다른 이름을 쓸 때 조용히 전부 None 이 되고, 주행 코드는
# "태그를 봤지만 거리를 모른다" 는 최악의 상태에 빠진다.
# 그래서 흔한 이름을 다 받아주고, 못 읽은 키는 raw 에 남겨 --sniff 로 확인한다.
_ALIASES = {
    "id":       ("id", "tag_id", "tagId", "tagID"),
    "cx":       ("cx", "px", "center_x", "u"),
    "cy":       ("cy", "py", "center_y", "v"),
    "distance": ("distance_m", "distance", "tz", "z", "range", "depth"),
    # yaw 와 bearing 은 다른 값이다. 섞으면 도킹이 조용히 틀어진다.
    #   yaw     — 태그 평면이 얼마나 비스듬한가 (정면으로 맞추는 데 쓴다)
    #   bearing — 태그가 화면 중심에서 어느 쪽인가 (조향에 쓴다)
    # 태그를 정면으로 보면서 옆에 두고 있으면 yaw≈0, bearing≠0 이다.
    "yaw":      ("yaw_deg", "yaw", "angle", "theta"),
    "bearing":  ("bearing_deg", "bearing", "azimuth", "heading"),
    "tx":       ("tx", "x"),
    "ty":       ("ty", "y"),
    "margin":   ("decision_margin", "margin", "confidence", "conf", "score"),
}

# 태그 목록이 담겨 오는 키 후보
_LIST_KEYS = ("tags", "detections", "apriltags", "results", "items")

# 태그 1개를 중첩해서 싣는 키 후보 ({"detected":true,"tag":{...}} 형태)
_NESTED_KEYS = ("tag", "detection", "apriltag", "data", "result")

# "태그를 봤는가" 를 불리언으로 알려주는 키 후보.
# 젯슨은 목록이 아니라 {"timestamp":..., "detected":false} 를 보낸다 (실측).
_FLAG_KEYS = ("detected", "found", "has_tag", "valid", "visible")

# detected=true 인데 id 가 안 실려 오는 경우에 쓸 번호. 태그를 하나만 쓰는
# 시스템에서는 id 를 생략할 수 있고, 그때 그냥 버리면 실제 검출을 조용히
# 놓친다 — 번호를 붙여 살리고 경고를 남긴다.
ASSUMED_ID = int(os.environ.get("APRILTAG_ASSUMED_ID", "0"))


def _pick(d: dict, names: tuple[str, ...]):
    for n in names:
        if n in d and d[n] is not None:
            return d[n]
    return None


def _num(v):
    if isinstance(v, bool):      # True 가 1.0 로 새는 것을 막는다
        return None
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


_warned: set[str] = set()


def _warn_once(key: str, msg: str, *args) -> None:
    """형식 관련 경고는 한 번만 남긴다 — 15Hz 로 같은 줄을 쏟으면 못 읽는다."""
    if key not in _warned:
        _warned.add(key)
        log.warning(msg, *args)


@dataclass(frozen=True)
class Tag:
    """태그 1개의 관측. 못 읽은 값은 None 이지 0 이 아니다."""

    id: int
    cx: float | None = None
    cy: float | None = None
    distance: float | None = None       # m, 카메라 광축 방향 거리
    yaw: float | None = None            # deg, 태그 평면의 기울기 (정면=0)
    bearing: float | None = None        # deg, 화면 중심 대비 방향 (오른쪽=+)
    tx: float | None = None             # m, 카메라 기준 좌우 오프셋 (오른쪽=+)
    ty: float | None = None             # m, 상하 오프셋
    margin: float | None = None
    raw: dict = field(default_factory=dict, repr=False)

    @classmethod
    def parse(cls, obj, assume_id: int | None = None) -> "Tag | None":
        """
        assume_id 를 주면 id 가 없어도 그 번호로 태그를 만든다. 발행 쪽이
        "봤다/못 봤다" 만 알려주고 번호를 생략하는 경우에 쓴다.
        """
        if not isinstance(obj, dict):
            return None

        raw_id = _pick(obj, _ALIASES["id"])
        n = _num(raw_id)
        if n is None:
            if assume_id is None:
                return None             # id 없으면 태그로 볼 수 없다
            tag_id = assume_id
            _warn_once("assumed_id",
                       "발행 쪽이 태그 id 를 안 보낸다 — #%d 으로 간주한다. "
                       "여러 태그를 구분해야 하면 APRILTAG_ASSUMED_ID 를 맞추거나 "
                       "젯슨이 id 를 싣게 해야 한다", assume_id)
        else:
            tag_id = int(n)

        cx = _num(_pick(obj, _ALIASES["cx"]))
        cy = _num(_pick(obj, _ALIASES["cy"]))
        # center: [x, y] 형태도 받는다
        if cx is None or cy is None:
            c = obj.get("center") or obj.get("centre")
            if isinstance(c, (list, tuple)) and len(c) >= 2:
                cx = cx if cx is not None else _num(c[0])
                cy = cy if cy is not None else _num(c[1])
            elif isinstance(c, dict):
                cx = cx if cx is not None else _num(_pick(c, ("x", "cx", "u")))
                cy = cy if cy is not None else _num(_pick(c, ("y", "cy", "v")))

        dist = _num(_pick(obj, _ALIASES["distance"]))
        # pose 가 중첩돼 오는 경우 (pose.translation.z 등)
        if dist is None:
            p = obj.get("pose")
            if isinstance(p, dict):
                t = p.get("translation") or p.get("t") or p
                if isinstance(t, dict):
                    dist = _num(_pick(t, ("z", "tz")))
                elif isinstance(t, (list, tuple)) and len(t) >= 3:
                    dist = _num(t[2])

        tx = _num(_pick(obj, _ALIASES["tx"]))
        bearing = _num(_pick(obj, _ALIASES["bearing"]))
        if bearing is None and tx is not None and dist is not None and dist > 0:
            # 젯슨은 bearing 을 보내지 않고 x·z 만 보낸다 (실측). 조향에 쓸 각도를
            # 여기서 만든다 — 젯슨이 계산했을 값과 같은 두 수에서 나오므로
            # 정확도 손실이 없다. cx 픽셀로 근사하는 것과는 다르다.
            bearing = round(math.degrees(math.atan2(tx, dist)), 2)

        return cls(
            id=tag_id,
            cx=cx,
            cy=cy,
            distance=dist,
            yaw=_num(_pick(obj, _ALIASES["yaw"])),
            bearing=bearing,
            tx=tx,
            ty=_num(_pick(obj, _ALIASES["ty"])),
            margin=_num(_pick(obj, _ALIASES["margin"])),
            raw=obj,
        )


@dataclass(frozen=True)
class Reading:
    """
    주행 루프가 보는 한 시점의 관측. 불변이라 루프 안에서 값이 바뀌지 않는다.

    fresh 가 False 면 tags 는 신뢰할 수 없다 (마지막으로 본 값이 남아 있을 뿐).
    """

    tags: tuple[Tag, ...] = ()
    age: float = float("inf")       # 도착 후 경과 초
    fresh: bool = False
    seq: int | None = None
    ts: float | None = None         # 젯슨이 실어보낸 시각 (참고용)
    connected: bool = False
    topic: str = ""

    def tag_by_id(self, tag_id: int) -> Tag | None:
        if not self.fresh:
            return None
        for t in self.tags:
            if t.id == tag_id:
                return t
        return None

    def nearest(self) -> Tag | None:
        """거리를 아는 태그 중 가장 가까운 것."""
        if not self.fresh:
            return None
        known = [t for t in self.tags if t.distance is not None]
        return min(known, key=lambda t: t.distance) if known else None

    def describe(self) -> str:
        if not self.connected:
            return "브로커 미연결"
        if not self.fresh:
            if self.age == float("inf"):
                return "태그 로스트 (수신 없음)"
            return f"태그 로스트 (마지막 수신 {self.age:.2f}s 전)"
        if not self.tags:
            return f"태그 없음 (수신 정상, {self.age*1000:.0f}ms 전)"
        return " ".join(
            f"#{t.id}"
            + (f" {t.distance:.2f}m" if t.distance is not None else "")
            + (f" 방향{t.bearing:+.1f}°" if t.bearing is not None else "")
            + (f" 기울기{t.yaw:+.1f}°" if t.yaw is not None else "")
            for t in self.tags)


def parse_payload(payload: bytes) -> tuple[tuple[Tag, ...], int | None, float | None]:
    """
    수신 바이트 → (태그들, seq, 젯슨 ts).

    받아주는 형태:
        {"seq":1,"ts":...,"tags":[{...}]}      명세 기본형
        {"detections":[...]} / {"results":[...]}
        [{...},{...}]                          목록만
        {"id":3,...}                           태그 1개만
    """
    doc = json.loads(payload.decode("utf-8", "replace"))

    seq = ts = None
    items = None
    assume = None       # id 없는 태그를 살릴 번호. 불리언 형식에서만 채운다.

    if isinstance(doc, list):
        items = doc
    elif isinstance(doc, dict):
        seq_v = _num(_pick(doc, ("seq", "sequence", "frame", "frame_id")))
        seq = int(seq_v) if seq_v is not None else None
        ts = _num(_pick(doc, ("ts", "timestamp", "captured_at", "t")))
        for k in _LIST_KEYS:
            v = doc.get(k)
            if isinstance(v, list):
                items = v
                break

        if items is None:
            # 젯슨은 목록 대신 불리언으로 알려준다:
            #   {"timestamp":..., "detected":false}          태그 없음
            #   {"timestamp":..., "detected":true, ...}      태그 있음
            # 이 형태에서는 detected 가 곧 "빈 목록"의 역할을 한다.
            flag, flagged = None, False
            for k in _FLAG_KEYS:
                if k in doc:
                    flag, flagged = doc[k], True
                    break

            if flagged:
                if not flag:
                    items = []              # 명시적 "태그 없음"
                else:
                    # 태그 값이 중첩돼 오는지 먼저 보고, 없으면 최상위에
                    # 평평하게 실려 있다고 본다.
                    nested = None
                    for k in _NESTED_KEYS:
                        if isinstance(doc.get(k), dict):
                            nested = doc[k]
                            break
                    items = [nested if nested is not None else doc]
                    assume = ASSUMED_ID     # id 를 생략했어도 살린다
            else:
                # 태그 1개를 그대로 실어보낸 경우. 빈 dict 와 구분해야 한다 —
                # {} 는 "태그 없음" 이고 {"id":..} 는 태그 1개다.
                items = [doc] if _pick(doc, _ALIASES["id"]) is not None else []
    else:
        raise ValueError(f"JSON 최상위가 dict/list 가 아님: {type(doc).__name__}")

    tags = []
    for it in items:
        t = Tag.parse(it, assume_id=assume)
        if t is None:
            continue
        if MIN_MARGIN and t.margin is not None and t.margin < MIN_MARGIN:
            continue
        tags.append(t)

    return tuple(tags), seq, ts


# ---------------------------------------------------------------------------
# 수신기
# ---------------------------------------------------------------------------
def _new_client(client_id: str):
    import paho.mqtt.client as mqtt

    try:
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                           client_id=client_id, protocol=mqtt.MQTTv311)
    except AttributeError:      # paho 1.x
        return mqtt.Client(client_id=client_id, protocol=mqtt.MQTTv311)


def _connect_any(client, host: str = MQTT_HOST, port: int = MQTT_PORT) -> str:
    """
    설정된 주소로 붙고 실패하면 루프백으로 한 번 더 시도한다. 실제 붙은 주소를 반환.

    기본 주소가 이더넷 직결(192.168.50.1)이라 케이블이 빠져 eth0 가 내려가 있으면
    붙지 못한다. 그래도 브로커 자체는 파이에서 돌고 있으므로, 진단·시뮬레이션
    모드에서는 루프백으로 내려가서라도 동작을 보여주는 편이 낫다.

    운영 수신기(AprilTagReceiver)는 이 fallback 을 쓰지 않는다. 주행 코드는
    링크가 죽은 것을 fresh=False 로 알아야 하고, 조용히 다른 경로로 붙으면
    "연결은 됐는데 데이터가 없다" 가 되어 그 신호가 흐려진다.
    """
    try:
        client.connect(host, port, keepalive=15)
        return host
    except OSError as e:
        if host == "127.0.0.1":
            raise
        print(f"  {host}:{port} 붙지 못함 ({e}) — eth0 링크 확인 필요."
              f" 루프백으로 계속한다")
        client.connect("127.0.0.1", port, keepalive=15)
        return "127.0.0.1"


class AprilTagReceiver:
    """
    백그라운드에서 태그 관측을 받아 최신값 1칸을 유지한다.

    스레드 경계: paho 네트워크 스레드가 쓰고 주행 루프가 읽는다. 보관하는 것이
    불변 스냅샷 한 덩어리라 락 구간이 참조 교체 한 줄로 끝난다.
    """

    def __init__(self, host: str = MQTT_HOST, port: int = MQTT_PORT,
                 topic: str = TOPIC, client_id: str = CLIENT_ID,
                 stale_s: float = STALE_S, on_update=None):
        """
        on_update(tags, gap, count) 를 주면 메시지마다 호출한다. 폴링으로는
        프레임을 놓치거나 같은 값을 두 번 찍게 되므로, 수신 로그를 정확히
        한 줄씩 남기려면 이쪽을 쓴다.

        주의: paho 네트워크 스레드에서 불린다. 블로킹하면 수신이 밀린다 —
        print 정도만 하고, 무거운 일은 큐에 넘겨라.
        """
        self.host, self.port, self.topic = host, port, topic
        self.client_id, self.stale_s = client_id, stale_s
        self.on_update = on_update

        self._lock = threading.Lock()
        self._tags: tuple[Tag, ...] = ()
        self._recv_mono = 0.0           # 도착 시각 (monotonic)
        self._seq: int | None = None
        self._ts: float | None = None
        self._connected = False
        self._client = None
        self._stopping = False

        self.stats = {"messages": 0, "parse_errors": 0, "gaps": 0,
                      "connects": 0, "disconnects": 0}

    # -- paho 콜백 -------------------------------------------------------
    def _on_connect(self, client, userdata, flags, rc, properties=None):
        ok = (getattr(rc, "value", rc) == 0)
        if ok:
            client.subscribe(self.topic, qos=QOS)
            with self._lock:
                self._connected = True
            self.stats["connects"] += 1
            log.info("브로커 연결 — 구독: %s (QoS %d)", self.topic, QOS)
        else:
            log.error("브로커 연결 거부: %s", rc)

    def _on_disconnect(self, client, userdata, *a):
        with self._lock:
            self._connected = False
        self.stats["disconnects"] += 1
        if self._stopping:
            return                  # stop() 이 부른 정상 종료. 경고할 일이 아니다.
        # paho 가 자동 재연결한다. 주행 루프는 그동안 fresh=False 를 본다.
        log.warning("브로커 연결 끊김 — 자동 재연결 대기")

    def _on_message(self, client, userdata, msg):
        now = time.monotonic()
        try:
            tags, seq, ts = parse_payload(msg.payload)
        except Exception as e:
            self.stats["parse_errors"] += 1
            if self.stats["parse_errors"] in (1, 10, 100):
                # 형식 불일치는 조용히 지나가면 안 된다. --sniff 로 원문을 보라는
                # 신호가 되도록 앞부분을 그대로 남긴다.
                log.error("페이로드 해석 실패 (%s): %r",
                          type(e).__name__, msg.payload[:200])
            return

        with self._lock:
            prev_seq = self._seq
            prev_recv = self._recv_mono
            if (seq is not None and prev_seq is not None
                    and seq > prev_seq + 1):
                self.stats["gaps"] += seq - prev_seq - 1
            self._tags, self._recv_mono = tags, now
            self._seq, self._ts = seq, ts
        self.stats["messages"] += 1

        if self.on_update is not None:
            gap = (now - prev_recv) if prev_recv else 0.0
            try:
                self.on_update(tags, gap, self.stats["messages"])
            except Exception:
                # 콜백이 터져도 수신은 계속돼야 한다.
                log.exception("on_update 콜백 실패")

    # -- 공개 API --------------------------------------------------------
    def start(self) -> "AprilTagReceiver":
        c = _new_client(self.client_id)
        c.on_connect = self._on_connect
        c.on_disconnect = self._on_disconnect
        c.on_message = self._on_message
        # 큐를 쌓지 않는 원칙과 같은 이유로 발신 큐도 최소로 둔다 (구독 전용).
        c.reconnect_delay_set(min_delay=1, max_delay=5)
        c.connect_async(self.host, self.port, keepalive=15)
        c.loop_start()
        self._client = c
        log.info("수신 시작 mqtt://%s:%d %s (stale %.0fms)",
                 self.host, self.port, self.topic, self.stale_s * 1000)
        return self

    def stop(self) -> None:
        self._stopping = True
        if self._client is not None:
            self._client.loop_stop()
            try:
                self._client.disconnect()
            except Exception:
                pass
            self._client = None

    def snapshot(self) -> Reading:
        """지금 시점의 불변 관측. 제어 루프에서 매 틱 호출하는 용도다."""
        with self._lock:
            tags, recv, seq, ts = self._tags, self._recv_mono, self._seq, self._ts
            connected = self._connected
        age = (time.monotonic() - recv) if recv else float("inf")
        return Reading(tags=tags, age=age, fresh=age <= self.stale_s,
                       seq=seq, ts=ts, connected=connected, topic=self.topic)

    def __enter__(self):
        return self.start()

    def __exit__(self, *a):
        self.stop()


# ---------------------------------------------------------------------------
# 단독 실행 모드
# ---------------------------------------------------------------------------
def _watch() -> int:
    rx = AprilTagReceiver().start()
    print(f"mqtt://{rx.host}:{rx.port}  토픽 {rx.topic}")
    print("Ctrl+C 로 종료\n")
    try:
        while True:
            r = rx.snapshot()
            print(f"\r{r.describe():<70s} "
                  f"[수신 {rx.stats['messages']} 실패 {rx.stats['parse_errors']} "
                  f"유실 {rx.stats['gaps']}]", end="", flush=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\n종료")
        rx.stop()
        return 0


def _sniff(topic: str) -> int:
    """
    젯슨이 실제로 무엇을 어떤 이름으로 보내는지 원문 그대로 본다.

    apriltag-navigation 의 wire format 이 아직 확정되지 않았으므로, 젯슨을
    켜고 이걸 먼저 돌려 필드명을 확인한 뒤 _ALIASES 나 TOPIC 을 맞추면 된다.
    """
    seen: dict[str, int] = {}
    keys: dict[str, set] = {}

    def on_msg(client, userdata, msg):
        n = seen.get(msg.topic, 0) + 1
        seen[msg.topic] = n
        head = msg.payload[:400].decode("utf-8", "replace")
        try:
            doc = json.loads(msg.payload)
        except Exception:
            doc = None
        if isinstance(doc, dict):
            ks = keys.setdefault(msg.topic, set())
            new = set(doc.keys()) - ks
            ks |= set(doc.keys())
            for k in _LIST_KEYS:
                if isinstance(doc.get(k), list) and doc[k]:
                    first = doc[k][0]
                    if isinstance(first, dict):
                        new |= {f"{k}[].{x}" for x in first if
                                f"{k}[].{x}" not in ks}
                        ks |= {f"{k}[].{x}" for x in first}
            if new:
                print(f"\n  ★ 새 필드: {sorted(new)}")
        if n <= 3 or n % 50 == 0:
            print(f"[{msg.topic}] #{n}  {head}")

    c = _new_client("pi-apriltag-sniff")
    c.on_message = on_msg
    c.on_connect = lambda cl, u, f, rc, p=None: (
        cl.subscribe(topic, qos=0),
        print(f"구독: {topic}\n젯슨을 켜고 오는 것을 지켜본다. Ctrl+C 로 종료\n"))
    _connect_any(c)
    try:
        c.loop_forever()
    except KeyboardInterrupt:
        print("\n\n요약")
        for t, n in sorted(seen.items()):
            print(f"  {t}  {n}건  필드 {sorted(keys.get(t, []))}")
        if not seen:
            print("  아무것도 오지 않았다 — 젯슨이 발행 중인지, 토픽/브로커 주소를"
                  " 확인하라 (eth0 링크 포함)")
    return 0


def _fake(hz: float = 15.0, stop: threading.Event | None = None,
          quiet: bool = False, topic: str = FAKE_TOPIC) -> int:
    """
    젯슨 없이 주행 코드를 시험하기 위한 가짜 발행기.

    태그가 다가오다가 사라지고 다시 나타나는 흐름을 만든다. 사라지는 구간에서
    주행 코드가 정지/탐색으로 넘어가는지 확인할 수 있다.

    stop 을 주면 스레드로 돌릴 수 있다 (--demo 가 그렇게 쓴다).
    """
    import math

    c = _new_client("pi-apriltag-fake")
    host = _connect_any(c)
    c.loop_start()
    if not quiet:
        print(f"가짜 태그 발행 → mqtt://{host}:{MQTT_PORT} {topic} @ {hz:.0f}Hz"
              "   Ctrl+C 로 종료")
    seq, t0 = 0, time.monotonic()
    try:
        while not (stop is not None and stop.is_set()):
            el = time.monotonic() - t0
            phase = el % 12.0
            if phase < 8.0:                     # 8초간 접근
                dist = max(0.15, 1.6 - 0.18 * phase)
                # cx 가 흔들리면 tx·bearing 도 같이 움직여야 한다 — 실제 카메라와
                # 같은 관계(f≈600px 가정)로 만들어 둔다.
                cx = 320.0 + 60.0 * math.sin(el)
                tx = (cx - 320.0) * dist / 600.0
                tags = [{"id": 3,
                         "cx": round(cx, 1), "cy": 240.0,
                         "tx": round(tx, 4), "ty": 0.0,
                         "tz": round(dist, 3),
                         "bearing": round(math.degrees(math.atan2(tx, dist)), 2),
                         # yaw 는 bearing 과 독립으로 흔든다. 둘이 다른 값이라는
                         # 것을 데모에서 눈으로 확인할 수 있게.
                         "yaw": round(-6 * math.sin(el * 0.7), 2),
                         "decision_margin": 45.0}]
            else:                               # 4초간 시야에서 사라짐
                tags = []
            seq += 1
            c.publish(topic, json.dumps(
                {"seq": seq, "ts": time.time(), "tags": tags}), qos=QOS)
            if not quiet:
                print(f"\rseq={seq} tags={len(tags)}", end="", flush=True)
            time.sleep(1.0 / hz)
    except KeyboardInterrupt:
        print("\n종료")
    finally:
        c.loop_stop()
        try:
            c.disconnect()
        except Exception:
            pass
    return 0


def _log(heartbeat: float = 2.0) -> int:
    """
    실시간 로그. 젯슨이 태그를 탐지하는지, 그것이 파이에 닿는지를 한 화면에서 본다.

    한 줄 = 수신 메시지 1건. 폴링이 아니라 수신 콜백으로 찍으므로 프레임을
    놓치거나 같은 값을 두 번 찍지 않는다.

    조용할 때는 하트비트만 남기고, 태그가 잡히면 프레임마다 값을 남긴다 —
    15Hz 로 "태그 없음"을 쏟으면 정작 검출 순간을 못 찾는다.

    각 줄의 의미
        ★ 검출     탐지 시작 (태그가 시야에 들어왔다)
        · 검출      탐지 계속 — 값이 갱신되고 있다
        ✕ 로스트    수신이 끊겼다 (젯슨/링크 이상)
        ○ 태그없음  수신은 정상, 탐지만 없음
        Δ           이전 메시지와의 간격. 젯슨 주기(≈69ms)와 비슷해야 정상
    """
    import datetime

    state = {"seen": False, "last_beat": 0.0, "empty": 0, "lost": False,
             "waiting": False, "arrivals": []}

    def stamp() -> str:
        return datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]

    def rate() -> float:
        """최근 도착만으로 실측 주기를 낸다 — 전달이 살아있다는 증거."""
        a = state["arrivals"]
        return (len(a) - 1) / (a[-1] - a[0]) if len(a) > 1 else 0.0

    def on_update(tags, gap, count):
        now = time.monotonic()
        a = state["arrivals"]
        a.append(now)
        if len(a) > 40:
            del a[0]

        if state["lost"]:
            print(f"{stamp()}  ▶ 수신 복구        {rate():.1f}Hz")
            state["lost"] = False

        if tags:
            mark = "·" if state["seen"] else "★"
            if not state["seen"]:
                state["seen"] = True
                if state["empty"]:
                    state["empty"] = 0
            for t in tags:
                bits = [f"#{t.id}"]
                bits.append(f"{t.distance:.3f}m" if t.distance is not None
                            else "거리?")
                bits.append(f"방향{t.bearing:+6.2f}°" if t.bearing is not None
                            else "방향?")
                bits.append(f"기울기{t.yaw:+6.2f}°" if t.yaw is not None
                            else "기울기?")
                if t.tx is not None:
                    bits.append(f"x={t.tx:+.4f}")
                print(f"{stamp()}  {mark} 검출  " + "  ".join(bits)
                      + f"   Δ{gap*1000:4.0f}ms  {rate():4.1f}Hz  #{count}")
        else:
            if state["seen"]:
                state["seen"] = False
                print(f"{stamp()}  ○ 태그없음        (검출 종료)  "
                      f"Δ{gap*1000:.0f}ms  {rate():.1f}Hz")
                state["last_beat"] = now
            else:
                state["empty"] += 1
                if now - state["last_beat"] >= heartbeat:
                    state["last_beat"] = now
                    print(f"{stamp()}  ○ 태그없음        수신 정상 "
                          f"{state['empty']}건  {rate():.1f}Hz  #{count}")
                    state["empty"] = 0

    rx = AprilTagReceiver(on_update=on_update)
    print(f"토픽 {rx.topic}   브로커 {rx.host}:{rx.port}   "
          f"로스트 판정 {rx.stale_s*1000:.0f}ms")
    print("젯슨 카메라 앞에 AprilTag 를 대면 ★ 검출 이 뜬다.  Ctrl+C 로 종료")
    print("-" * 96)
    rx.start()

    try:
        while True:
            time.sleep(0.05)
            r = rx.snapshot()
            # 수신 자체가 끊긴 것은 콜백이 안 오므로 여기서 잡는다.
            # 단, 아직 한 건도 못 받은 상태(age=inf)는 "끊김"이 아니라 "시작 전"이다.
            # 그걸 로스트로 찍으면 젯슨을 켜기 전부터 오류처럼 보인다.
            if (not r.fresh and not state["lost"] and r.connected
                    and rx.stats["messages"] > 0):
                state["lost"] = True
                state["seen"] = False
                print(f"{stamp()}  ✕ 로스트          "
                      f"{r.age:.2f}초 무수신 — 젯슨/링크 확인")
            elif (rx.stats["messages"] == 0 and r.connected
                    and not state["waiting"]):
                state["waiting"] = True
                print(f"{stamp()}  … 대기            브로커 연결됨, "
                      f"{rx.topic} 으로 오는 것이 아직 없다")
    except KeyboardInterrupt:
        print("-" * 96)
        print(f"수신 {rx.stats['messages']}건  파싱실패 "
              f"{rx.stats['parse_errors']}  유실 {rx.stats['gaps']}  "
              f"재연결 {rx.stats['disconnects']}")
    finally:
        rx.stop()
    return 0


def _demo(hz: float = 10.0) -> int:
    """
    젯슨 없이 지금 당장 동작을 보는 모드.

    가짜 발행기를 스레드로 띄우고 수신 상태를 그린다. 젯슨이 붙기 전에
    주행 코드가 볼 값이 무엇인지, 태그가 사라질 때 무엇이 바뀌는지 확인하는 용도.
    """
    print("=" * 72)
    print(" AprilTag 수신 데모 — 가짜 발행기 + 수신 표시를 함께 띄운다")
    print("=" * 72)

    # 전제 확인. 실패해도 루프백으로 돌아가므로 멈추지 않고 알려만 준다.
    probe = _new_client("pi-apriltag-demo-probe")
    try:
        host = _connect_any(probe)
        probe.disconnect()
        print(f"  브로커      {host}:{MQTT_PORT}  연결됨")
    except Exception as e:
        print(f"  브로커      연결 실패: {e}")
        print("              systemctl status mosquitto 를 확인하라")
        return 1
    # 실제 토픽(TOPIC)에는 손대지 않는다. 젯슨이 거기로 발행하고 있고, 가짜를
    # 섞으면 두 스트림이 뒤엉켜 어느 값이 어디서 왔는지 알 수 없게 된다.
    print(f"  토픽        {FAKE_TOPIC}  (실제 토픽 {TOPIC} 은 건드리지 않는다)")
    print(f"  태그 로스트  {STALE_S*1000:.0f}ms 무수신")
    print(f"  발행         가짜 {hz:.0f}Hz — 8초간 접근 후 4초간 시야에서 사라진다")
    print()
    print("  읽는 법")
    print("    #3 0.82m 방향+3.5° 기울기-4.7°   태그를 보고 있다")
    print("    태그 없음 (수신 정상)              젯슨은 살아있고 태그만 없다 → 탐색")
    print("    태그 로스트                        수신이 끊겼다 → 정지/코스팅")
    print()
    print("  Ctrl+C 로 종료\n")

    stop = threading.Event()
    th = threading.Thread(target=_fake, args=(hz, stop, True), daemon=True)
    th.start()
    time.sleep(0.6)

    rx = AprilTagReceiver(topic=FAKE_TOPIC).start()
    try:
        while True:
            r = rx.snapshot()
            print(f"\r{r.describe():<62s} "
                  f"[수신 {rx.stats['messages']:5d} 실패 {rx.stats['parse_errors']} "
                  f"유실 {rx.stats['gaps']}]", end="", flush=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\n\n종료")
    finally:
        stop.set()
        rx.stop()
        th.join(timeout=2.0)
    return 0


def _selftest() -> int:
    """
    실제 로컬 mosquitto 로 왕복 검증한다. 모의 객체를 쓰지 않는 이유는
    검증하려는 것이 파싱뿐 아니라 브로커 연결·구독·신선도 판정이기 때문이다.
    """
    print("=" * 72)
    print(" AprilTag 수신기 자체 테스트")
    print("=" * 72)
    fails = 0

    def check(name, got, want):
        nonlocal fails
        ok = got == want
        if not ok:
            fails += 1
        print(f"  {'OK ' if ok else '✗  '} {name:52s} {got!r}")

    # --- 1. 파싱: 젯슨이 어떤 방언으로 보내도 읽히는지 ---
    print("\n[1] 페이로드 방언")
    cases = {
        "명세 기본형 tags/tz/yaw":
            b'{"seq":7,"ts":1.5,"tags":[{"id":3,"cx":320,"cy":240,'
            b'"tz":0.82,"yaw":-4.7,"decision_margin":42.1}]}',
        "detections/distance_m/angle":
            b'{"detections":[{"tag_id":3,"distance_m":0.82,"angle":-4.7}]}',
        "목록만":
            b'[{"id":3,"center":[320,240],"z":0.82}]',
        "태그 1개를 그대로":
            b'{"id":3,"tz":0.82}',
        "pose 중첩":
            b'{"tags":[{"id":3,"pose":{"translation":{"z":0.82}}}]}',
        "pose translation 배열":
            b'{"tags":[{"id":3,"pose":{"t":[0.05,0.0,0.82]}}]}',
    }
    for name, payload in cases.items():
        tags, seq, ts = parse_payload(payload)
        got = (len(tags), tags[0].id if tags else None,
               tags[0].distance if tags else None)
        check(name, got, (1, 3, 0.82))

    print("\n[2] 빈 목록과 이상 입력의 구분")
    check("tags:[] → 태그 0개", parse_payload(b'{"tags":[]}')[0], ())
    check("{} → 태그 0개", parse_payload(b'{}')[0], ())
    check("id 없는 항목은 버림",
          parse_payload(b'{"tags":[{"cx":1},{"id":5}]}')[0][0].id, 5)
    check("bool 은 숫자로 안 봄",
          parse_payload(b'{"tags":[{"id":3,"tz":true}]}')[0][0].distance, None)
    check("seq 읽음", parse_payload(
        b'{"seq":7,"tags":[]}')[1], 7)
    for bad in (b"not json", b"[1,2,3]", b'"just a string"'):
        try:
            r = parse_payload(bad)
            ok = r[0] == ()           # 숫자 목록은 태그 0개로 떨어져야 한다
        except Exception:
            ok = True
        check(f"이상 입력 거부/무시 {bad[:14]!r}", ok, True)

    # --- 3. 브로커 왕복 ---
    print("\n[3] 로컬 브로커 왕복")
    topic = "robot/edge/apriltag-selftest"

    # 기본 주소는 이더넷 직결이지만, 케이블이 빠져 eth0 가 내려가 있어도
    # 파싱·신선도 판정은 검증할 수 있어야 한다. 그럴 때만 루프백으로 내려간다.
    pub = _new_client("pi-apriltag-selftest-pub")
    try:
        host = _connect_any(pub)
    except Exception as e:
        print(f"  ✗   브로커 연결 실패: {e}")
        print("      systemctl status mosquitto 를 확인하라")
        return 1
    print(f"      브로커 {host}:{MQTT_PORT}")
    pub.loop_start()

    rx = AprilTagReceiver(host=host, topic=topic,
                          client_id="pi-apriltag-selftest", stale_s=0.15)
    rx.start()

    deadline = time.monotonic() + 5.0
    while not rx.snapshot().connected and time.monotonic() < deadline:
        time.sleep(0.05)
    check("구독자 연결", rx.snapshot().connected, True)

    def send_and_wait(payload: bytes, want_msgs: int) -> bool:
        pub.publish(topic, payload, qos=QOS)
        end = time.monotonic() + 3.0
        while rx.stats["messages"] < want_msgs and time.monotonic() < end:
            time.sleep(0.01)
        return rx.stats["messages"] >= want_msgs

    check("1건 수신", send_and_wait(
        b'{"seq":1,"tags":[{"id":3,"tz":0.82,"yaw":-4.7,'
        b'"decision_margin":42.1}]}', 1), True)

    r = rx.snapshot()
    check("fresh", r.fresh, True)
    check("태그 1개", len(r.tags), 1)
    check("tag_by_id(3) 거리", r.tag_by_id(3).distance, 0.82)
    check("tag_by_id(9) 없음", r.tag_by_id(9), None)
    check("nearest", r.nearest().id, 3)

    print("\n[4] 신선도 — 침묵은 태그 로스트다")
    time.sleep(0.25)                        # stale_s 0.15 를 넘긴다
    r = rx.snapshot()
    check("침묵 후 fresh=False", r.fresh, False)
    check("fresh 아니면 tag_by_id None", r.tag_by_id(3), None)
    check("연결은 유지", r.connected, True)
    print(f"      → {r.describe()}")

    print("\n[5] 최신값만 남는다 (큐 없음)")
    base = rx.stats["messages"]
    for i in range(2, 12):
        pub.publish(topic, json.dumps(
            {"seq": i, "tags": [{"id": i, "tz": 0.1 * i}]}), qos=QOS)
    end = time.monotonic() + 3.0
    while rx.stats["messages"] < base + 10 and time.monotonic() < end:
        time.sleep(0.01)
    r = rx.snapshot()
    check("마지막 것만 보인다", [t.id for t in r.tags], [11])
    check("seq 최신", r.seq, 11)

    print("\n[6] 빈 목록은 '태그 없음' (침묵과 다름)")
    send_and_wait(b'{"seq":12,"tags":[]}', rx.stats["messages"] + 1)
    r = rx.snapshot()
    check("fresh 유지", r.fresh, True)
    check("태그 0개", len(r.tags), 0)
    print(f"      → {r.describe()}")

    print("\n[7] seq 유실 카운트")
    g0 = rx.stats["gaps"]
    send_and_wait(b'{"seq":20,"tags":[]}', rx.stats["messages"] + 1)
    check("12 → 20 이면 7건 유실", rx.stats["gaps"] - g0, 7)

    print("\n[8] 깨진 페이로드가 수신기를 죽이지 않는다")
    e0 = rx.stats["parse_errors"]
    pub.publish(topic, b"{broken", qos=QOS)
    end = time.monotonic() + 2.0
    while rx.stats["parse_errors"] <= e0 and time.monotonic() < end:
        time.sleep(0.01)
    check("parse_errors 증가", rx.stats["parse_errors"] > e0, True)
    check("이후 정상 수신", send_and_wait(
        b'{"seq":21,"tags":[{"id":4,"tz":0.5}]}',
        rx.stats["messages"] + 1), True)
    check("복구 후 태그", rx.snapshot().tag_by_id(4).distance, 0.5)

    pub.loop_stop()
    pub.disconnect()
    rx.stop()

    print(f"\n   통계 {rx.stats}")
    print("=" * 72)
    print(" 전부 통과" if fails == 0 else f" 실패 {fails}건")
    print("=" * 72)
    return 1 if fails else 0


if __name__ == "__main__":
    import sys

    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(message)s",
                        datefmt="%H:%M:%S")
    argv = sys.argv[1:]

    if "--selftest" in argv:
        logging.getLogger().setLevel(logging.ERROR)
        sys.exit(_selftest())
    if "--sniff" in argv:
        i = argv.index("--sniff")
        t = argv[i + 1] if len(argv) > i + 1 and not argv[i + 1].startswith("-") \
            else "robot/edge/#"
        sys.exit(_sniff(t))
    if "--fake" in argv:
        i = argv.index("--fake")
        hz = float(argv[i + 1]) if len(argv) > i + 1 and \
            not argv[i + 1].startswith("-") else 15.0
        sys.exit(_fake(hz))
    if "--log" in argv:
        logging.getLogger().setLevel(logging.WARNING)   # 로그 줄을 가리지 않게
        sys.exit(_log())
    if "--demo" in argv:
        i = argv.index("--demo")
        hz = float(argv[i + 1]) if len(argv) > i + 1 and \
            not argv[i + 1].startswith("-") else 10.0
        logging.getLogger().setLevel(logging.WARNING)   # 표시가 깨지지 않게
        sys.exit(_demo(hz))
    sys.exit(_watch())

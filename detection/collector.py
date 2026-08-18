"""
WaildScope 수집 서버 업로더

동물 감지 이벤트(이미지 + 센서 정보)를 mTLS로 수집 서버에 전송한다.
API 규격: POST /v1/detection-events (multipart/form-data)

핵심 설계: 디스크 큐 방식
  감지 즉시 로컬 디스크에 저장 → 별도 태스크가 순차 업로드 → 성공 시 삭제
  지리산 같은 환경에서는 네트워크가 수시로 끊기므로, 메모리에만 들고 있으면
  재부팅 한 번에 데이터가 사라진다. event_id를 디렉터리 이름으로 쓰기 때문에
  재부팅 후에도 같은 event_id로 재전송되어 서버 중복 판정이 정상 동작한다.

파일 배치:
    /etc/waildscope/certs/client.crt.pem   644
    /etc/waildscope/certs/client.key.pem   600
    /var/lib/waildscope/queue/             전송 대기
    /var/lib/waildscope/failed/            재전송 불가 (수동 확인용)
"""

import asyncio
import json
import logging
import os
import shutil
import ssl
import uuid
from datetime import datetime, timezone

import aiohttp

log = logging.getLogger("waildscope.collector")

# ---------------------------------------------------------------------------
# 설정
# ---------------------------------------------------------------------------
# 반드시 8443. 포트를 생략하면 443으로 가서 수집 서버에 도달하지 않는다.
BASE_URL = "https://collector.waildscope.site:8443"
UPLOAD_PATH = "/v1/detection-events"
HEALTH_PATH = "/healthz"

CERT_DIR = "/etc/waildscope/certs"
CLIENT_CRT = os.path.join(CERT_DIR, "client.crt.pem")
CLIENT_KEY = os.path.join(CERT_DIR, "client.key.pem")
CA_CRT = os.path.join(CERT_DIR, "ca.pem")  # 없으면 시스템 CA 사용

DEVICE_ID = "JIRI-CAM-01"  # 인증서 CN과 일치해야 한다

QUEUE_DIR = "/var/lib/waildscope/queue"
FAILED_DIR = "/var/lib/waildscope/failed"

UPLOAD_TIMEOUT = 30.0        # 초. 산간 지역 저속 회선을 고려해 넉넉하게
MAX_ATTEMPTS = 10            # 이 횟수를 넘기면 failed/로 격리
BACKOFF_BASE = 5.0           # 재시도 대기 = BASE * 2^(attempt-1), 상한 있음
BACKOFF_MAX = 300.0
IDLE_SLEEP = 5.0             # 큐가 비었을 때 대기

# 재시도해도 의미 없는 응답 코드 (요청 자체가 잘못된 경우)
NON_RETRYABLE = {400, 401, 403, 404, 413, 415, 422}


# ---------------------------------------------------------------------------
# TLS
# ---------------------------------------------------------------------------
def build_ssl_context() -> ssl.SSLContext:
    """클라이언트 인증서를 넣은 SSL 컨텍스트. 서버 검증은 절대 끄지 않는다."""
    for path in (CLIENT_CRT, CLIENT_KEY):
        if not os.path.exists(path):
            raise FileNotFoundError(f"인증서 없음: {path}")

    if os.path.exists(CA_CRT):
        ctx = ssl.create_default_context(ssl.Purpose.SERVER_AUTH, cafile=CA_CRT)
    else:
        # collector.waildscope.site 는 공개 도메인이므로 서버 인증서가
        # 공인 CA(Let's Encrypt 등) 발급일 가능성이 높다. 그 경우 시스템 CA로 검증된다.
        ctx = ssl.create_default_context(ssl.Purpose.SERVER_AUTH)

    ctx.load_cert_chain(certfile=CLIENT_CRT, keyfile=CLIENT_KEY)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    return ctx


def make_session_factory():
    ctx = build_ssl_context()

    def new_session() -> aiohttp.ClientSession:
        return aiohttp.ClientSession(
            connector=aiohttp.TCPConnector(ssl=ctx, limit=2),
            timeout=aiohttp.ClientTimeout(total=UPLOAD_TIMEOUT),
        )

    return new_session


# ---------------------------------------------------------------------------
# 큐 적재
# ---------------------------------------------------------------------------
def now_rfc3339() -> str:
    """RFC3339 형식. 로컬 타임존 오프셋(+09:00)이 붙는다."""
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


def make_event_id(captured_at: str) -> str:
    """
    이벤트 고유 ID.

    UUIDv5(결정론적)로 만들면 device_id + captured_at 이 같을 때 항상 같은 ID가
    나온다. 큐 파일이 유실되어도 같은 이벤트가 같은 ID로 재전송되므로
    서버의 중복 판정이 계속 유효하다. API 문서 예시도 v5 형식이었다.
    """
    return str(uuid.uuid5(uuid.NAMESPACE_URL,
                          f"urn:waildscope:{DEVICE_ID}:{captured_at}"))


def enqueue(
    image_bytes: bytes,
    *,
    detection_confidence: float,
    temperature_c: float | None = None,
    humidity_percent: float | None = None,
    latitude: float | None = None,
    longitude: float | None = None,
    captured_at: str | None = None,
    event_id: str | None = None,
) -> str:
    """
    감지 이벤트를 디스크 큐에 적재한다. 네트워크 상태와 무관하게 즉시 반환한다.

    event_id 를 넘기면 그 값을 그대로 쓴다. 젯슨이 이미 ID를 만들어 보낸 경우가
    그렇다 — 파이가 새로 만들면 젯슨의 재전송과 ID 가 어긋나 서버가 중복으로
    판정하지 못하고 같은 이미지가 두 번 저장된다.

    반환값: event_id
    """
    os.makedirs(QUEUE_DIR, exist_ok=True)
    captured_at = captured_at or now_rfc3339()
    event_id = event_id or make_event_id(captured_at)

    target = os.path.join(QUEUE_DIR, event_id)
    if os.path.exists(target):
        log.info("이미 큐에 있는 이벤트 — 건너뜀: %s", event_id)
        return event_id

    # 임시 디렉터리에 다 쓴 뒤 rename 한다.
    # 쓰는 중에 업로더가 집어가는 것을 막기 위한 원자적 처리.
    tmp = target + ".tmp"
    os.makedirs(tmp, exist_ok=True)

    with open(os.path.join(tmp, "image.jpg"), "wb") as f:
        f.write(image_bytes)
        f.flush()
        os.fsync(f.fileno())

    meta = {
        "event_id": event_id,
        "device_id": DEVICE_ID,
        "captured_at": captured_at,
        "detection_confidence": round(float(detection_confidence), 3),
        "attempts": 0,
        "next_attempt_at": 0.0,
    }
    for key, val in (
        ("temperature_c", temperature_c),
        ("humidity_percent", humidity_percent),
        ("latitude", latitude),
        ("longitude", longitude),
    ):
        if val is not None:
            meta[key] = val

    with open(os.path.join(tmp, "meta.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False)
        f.flush()
        os.fsync(f.fileno())

    os.rename(tmp, target)
    log.info("큐 적재: %s (conf=%.3f)", event_id, detection_confidence)
    return event_id


# ---------------------------------------------------------------------------
# 업로드
# ---------------------------------------------------------------------------
def _read_meta(event_dir: str) -> dict:
    with open(os.path.join(event_dir, "meta.json"), "r", encoding="utf-8") as f:
        return json.load(f)


def _write_meta(event_dir: str, meta: dict) -> None:
    path = os.path.join(event_dir, "meta.json")
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def _build_form(meta: dict, image_bytes: bytes) -> aiohttp.FormData:
    """
    API 문서(디바이스_감지_이벤트_API)의 필드 순서를 그대로 따른다.
    multipart 는 순서를 강제하지 않지만, 패킷을 뜯어 문서와 대조할 때
    같은 순서면 확인이 훨씬 빠르다.
    """
    form = aiohttp.FormData()

    # 1. image
    form.add_field(
        "image", image_bytes, filename="animal.jpg", content_type="image/jpeg"
    )

    # 2. event_id  3. device_id
    # 서버는 모든 값을 문자열로 받는다 (multipart 이므로)
    form.add_field("event_id", meta["event_id"])
    form.add_field("device_id", meta["device_id"])

    # 4~7. 센서 값. 문서 예시와 같은 자릿수로 맞춘다.
    # 값이 없으면 필드를 아예 넣지 않는다 (센서 미장착 대응).
    for key, fmt in (
        ("temperature_c", "{:.1f}"),
        ("humidity_percent", "{:.1f}"),
        ("latitude", "{:.6f}"),
        ("longitude", "{:.6f}"),
    ):
        if meta.get(key) is not None:
            form.add_field(key, fmt.format(meta[key]))

    # 8. captured_at (RFC3339)  9. detection_confidence
    form.add_field("captured_at", meta["captured_at"])
    form.add_field("detection_confidence", f"{meta['detection_confidence']:.3f}")

    return form


async def upload_one(session: aiohttp.ClientSession, event_dir: str) -> str:
    """
    한 건 업로드. 반환값: "done" | "retry" | "failed"
    """
    meta = _read_meta(event_dir)
    with open(os.path.join(event_dir, "image.jpg"), "rb") as f:
        image_bytes = f.read()

    url = BASE_URL + UPLOAD_PATH
    try:
        async with session.post(url, data=_build_form(meta, image_bytes)) as resp:
            body = await resp.text()

            if resp.status in (200, 201):
                try:
                    result = json.loads(body)
                    dup = result.get("duplicate", False)
                    key = result.get("object_key", "?")
                except Exception:
                    dup, key = False, "?"
                log.info(
                    "업로드 성공 [%d]%s %s → %s",
                    resp.status, " (중복)" if dup else "", meta["event_id"], key,
                )
                return "done"

            if resp.status in NON_RETRYABLE:
                log.error(
                    "재전송 불가 [%d] %s — %s",
                    resp.status, meta["event_id"], body[:200],
                )
                return "failed"

            # 408, 429, 5xx 등은 일시적 문제로 보고 재시도
            log.warning("일시 실패 [%d] %s — %s",
                        resp.status, meta["event_id"], body[:150])
            return "retry"

    except ssl.SSLCertVerificationError as e:
        # 서버 인증서 검증 실패. verify=False로 우회하지 않고 CA를 받아야 한다.
        log.error("서버 인증서 검증 실패: %s", e)
        log.error("→ 백엔드 담당자에게 ca.pem을 요청하세요. 검증을 끄지 마세요.")
        return "retry"
    except ssl.SSLError as e:
        log.error("TLS 오류 (클라이언트 인증서 거부 가능): %s", e)
        return "retry"
    except asyncio.TimeoutError:
        log.warning("타임아웃 %s", meta["event_id"])
        return "retry"
    except aiohttp.ClientError as e:
        log.warning("네트워크 오류 (%s) %s", type(e).__name__, meta["event_id"])
        return "retry"


# ---------------------------------------------------------------------------
# 업로더 루프
# ---------------------------------------------------------------------------
def _pending(loop_time: float) -> list[str]:
    if not os.path.isdir(QUEUE_DIR):
        return []
    out = []
    for name in sorted(os.listdir(QUEUE_DIR)):
        if name.endswith(".tmp"):
            continue
        path = os.path.join(QUEUE_DIR, name)
        if not os.path.isdir(path):
            continue
        try:
            due = _read_meta(path).get("next_attempt_at", 0)
        except Exception:
            continue

        # next_attempt_at 은 loop.time() = time.monotonic() 기준이고, 이 값은
        # 재부팅하면 0 으로 리셋된다. 반면 meta.json 은 디스크에 남는다.
        # 그래서 12시간 가동 후 재부팅하면 due 가 43200 인데 now 는 30 이 되어
        # 해당 이벤트가 12시간 동안 전송되지 않는다.
        # 대기 시간은 BACKOFF_MAX 를 넘을 수 없으므로, 그보다 먼 미래를 가리키면
        # 이전 부팅에서 남은 값으로 판단하고 즉시 전송 대상으로 삼는다.
        if due - loop_time > BACKOFF_MAX:
            log.info("이전 부팅에서 남은 예약 — 즉시 재시도: %s", name)
            out.append(path)
        elif due <= loop_time:
            out.append(path)
    return out


async def uploader_loop(stop_evt: asyncio.Event) -> None:
    """큐를 계속 비우는 백그라운드 태스크."""
    os.makedirs(QUEUE_DIR, exist_ok=True)
    os.makedirs(FAILED_DIR, exist_ok=True)
    new_session = make_session_factory()
    loop = asyncio.get_running_loop()

    while not stop_evt.is_set():
        batch = _pending(loop.time())
        if not batch:
            try:
                await asyncio.wait_for(stop_evt.wait(), timeout=IDLE_SLEEP)
            except asyncio.TimeoutError:
                pass
            continue

        async with new_session() as session:
            for event_dir in batch:
                if stop_evt.is_set():
                    break

                result = await upload_one(session, event_dir)

                if result == "done":
                    shutil.rmtree(event_dir, ignore_errors=True)
                    continue

                meta = _read_meta(event_dir)
                meta["attempts"] = meta.get("attempts", 0) + 1

                if result == "failed" or meta["attempts"] >= MAX_ATTEMPTS:
                    dest = os.path.join(FAILED_DIR, os.path.basename(event_dir))
                    shutil.rmtree(dest, ignore_errors=True)
                    shutil.move(event_dir, dest)
                    log.error("격리: %s (%d회 시도)", dest, meta["attempts"])
                    continue

                wait = min(BACKOFF_BASE * (2 ** (meta["attempts"] - 1)), BACKOFF_MAX)
                meta["next_attempt_at"] = loop.time() + wait
                _write_meta(event_dir, meta)
                log.info("%.0f초 후 재시도 (%d회차)", wait, meta["attempts"])


async def health_check() -> bool:
    new_session = make_session_factory()
    async with new_session() as session:
        async with session.get(BASE_URL + HEALTH_PATH) as resp:
            body = await resp.text()
            log.info("healthz [%d] %s", resp.status, body[:120])
            return resp.status == 200


# ---------------------------------------------------------------------------
# 단독 실행: 업로더만 돌린다
# ---------------------------------------------------------------------------
async def _main():
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)-7s %(message)s",
        datefmt="%H:%M:%S",
    )
    stop = asyncio.Event()
    try:
        await uploader_loop(stop)
    except KeyboardInterrupt:
        stop.set()


if __name__ == "__main__":
    asyncio.run(_main())
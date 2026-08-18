"""
감지 이벤트 수신 서버 (파이)

젯슨이 동물을 감지하면 이미지 1장과 메타를 보낸다.
필드 이름과 경로를 외부 수집 서버 API 와 동일하게 맞췄으므로,
파이는 센서값 4개만 얹어 그대로 중계한다.

    POST http://192.168.50.1:8080/v1/detection-events
    multipart/form-data
        image                 JPEG
        event_id              젯슨이 결정론적으로 생성
        device_id
        captured_at           RFC3339
        detection_confidence  0~1

    200 {"event_id": "...", "queued": true}      신규 접수 (INGEST_CREATED_STATUS)
    200 {"event_id": "...", "duplicate": true}   이미 받은 이벤트
    400 {"error": "..."}       재시도 무의미
    413 {"error": "too large"}
    507 {"error": "disk full"}

신규 접수와 중복이 같은 200 이라 코드로는 구분되지 않는다. 본문의
queued / duplicate 로 구분한다. 어느 쪽이든 젯슨은 스풀에서 지우면 되므로
클라이언트 입장에서는 같은 처리다.

파이가 주입하는 것: temperature_c, humidity_percent, latitude, longitude
젯슨은 센서가 없으므로 보내지 않는다.

실행
    python3 detection_ingest.py
    python3 detection_ingest.py --selftest
"""

from __future__ import annotations

import asyncio
import json
import logging
import os
import shutil
import time

from aiohttp import web

import collector
import sensors

log = logging.getLogger("orincar.ingest")

# ---------------------------------------------------------------------------
BIND_HOST = os.environ.get("INGEST_BIND", "192.168.50.1")
BIND_PORT = int(os.environ.get("INGEST_PORT", "8080"))
INGEST_PATH = os.environ.get("INGEST_PATH", "/v1/detection-events")

# 신규 접수에 쓸 응답 코드. 수집 서버 명세는 201 이지만 젯슨 클라이언트가
# 성공으로 인정하는 코드가 (200, 202) 뿐이어서(jetson_sender.py:197) 201 을 주면
# 젯슨이 실패로 보고 스풀에서 지우지 않아 같은 이벤트를 무한 재전송한다.
# 그래서 운영 기본값은 200 이다. 클라이언트가 201 을 받아들이게 되면 이 값만 바꾼다.
CREATED_STATUS = int(os.environ.get("INGEST_CREATED_STATUS", "200"))

MAX_IMAGE_BYTES = 8 * 1024 * 1024
MIN_FREE_BYTES = 200 * 1024 * 1024
MAX_QUEUE = 5000

stats = {"accepted": 0, "duplicate": 0, "rejected": 0,
         "too_large": 0, "disk_full": 0, "no_sensor": 0, "normalized": 0}


def _err(status: int, msg: str) -> web.Response:
    return web.json_response({"error": msg}, status=status)


def free_bytes() -> int:
    try:
        return shutil.disk_usage(collector.QUEUE_DIR).free
    except Exception:
        return 0


def queue_depth() -> int:
    try:
        return sum(1 for n in os.listdir(collector.QUEUE_DIR)
                   if not n.endswith(".tmp"))
    except Exception:
        return 0


def normalize_rfc3339(raw: str) -> tuple[str | None, str]:
    """
    젯슨이 보낸 시각을 수집 서버가 요구하는 RFC3339(오프셋 포함)로 맞춘다.

    파이는 중계기다. 받는 형식은 관대하게, 보내는 형식은 엄격하게 간다.
    젯슨 컨테이너가 UTC 로 돌고 있어 오프셋이 빠지거나 'Z' 로 오는 경우가 있다.

    반환: (정규화된 문자열 또는 None, 설명)
    """
    from datetime import datetime, timezone

    s = (raw or "").strip()
    if not s:
        return None, "비어 있음"

    # epoch 로 보내는 경우
    try:
        v = float(s)
        if v > 1e11:            # 밀리초로 판단
            v /= 1000.0
        dt = datetime.fromtimestamp(v, timezone.utc)
        return dt.isoformat(timespec="seconds"), "epoch → UTC 오프셋"
    except ValueError:
        pass

    # 'Z' 는 fromisoformat 이 파이썬 3.11 미만에서 못 읽는다
    iso = s.replace("Z", "+00:00").replace("z", "+00:00")
    # 'YYYY-MM-DD HH:MM:SS' 처럼 공백으로 구분된 경우
    if " " in iso and "T" not in iso:
        iso = iso.replace(" ", "T", 1)

    try:
        dt = datetime.fromisoformat(iso)
    except ValueError:
        return None, f"파싱 불가: {s!r}"

    if dt.tzinfo is None:
        # 오프셋이 없다. 젯슨 컨테이너가 UTC 로 도는 것을 전제로 UTC 로 본다.
        # 잘못 가정하면 시각이 9시간 어긋나므로 크게 남긴다.
        dt = dt.replace(tzinfo=timezone.utc)
        note = "오프셋 없음 → UTC 로 가정"
    else:
        note = "정상"

    # 오프셋이 이미 있으면 그대로 둔다. +09:00 을 +00:00 으로 바꿀 이유가 없고,
    # 파이의 타임존 설정에 따라 출력이 달라지면 재현이 어려워진다.
    # 마이크로초만 떼어낸다 (서버 예시가 초 단위).
    return dt.isoformat(timespec="seconds"), note


async def handle_event(request: web.Request) -> web.Response:
    if free_bytes() < MIN_FREE_BYTES:
        stats["disk_full"] += 1
        return _err(507, "disk full")

    depth = queue_depth()
    if depth >= MAX_QUEUE:
        # 젯슨은 자기 스풀에 보관하고 나중에 다시 보낸다. 무한 재시도라
        # 여기서 거절해도 데이터가 사라지지 않는다.
        stats["disk_full"] += 1
        return _err(507, f"queue full ({depth})")

    try:
        reader = await request.multipart()
    except Exception:
        stats["rejected"] += 1
        return _err(400, "multipart/form-data 가 아님")

    image = None
    f: dict[str, str] = {}

    while True:
        part = await reader.next()
        if part is None:
            break

        if part.name == "image":
            chunks, size = [], 0
            while True:
                chunk = await part.read_chunk()
                if not chunk:
                    break
                size += len(chunk)
                if size > MAX_IMAGE_BYTES:
                    stats["too_large"] += 1
                    return _err(413, "too large")
                chunks.append(chunk)
            image = b"".join(chunks)
        else:
            f[part.name] = (await part.read(decode=True)).decode(
                "utf-8", "replace").strip()

    # --- 검증 ---
    if not image:
        stats["rejected"] += 1
        return _err(400, "image 파트 없음")

    if not (image[:2] == b"\xff\xd8" and image[-2:] == b"\xff\xd9"):
        stats["rejected"] += 1
        return _err(400, "JPEG 이 아님 (SOI/EOI 불일치)")

    event_id = f.get("event_id")
    if not event_id:
        # 젯슨이 결정론적으로 만든 값을 그대로 쓴다. 파이가 새로 만들면
        # 젯슨의 재전송과 어긋나 같은 이미지가 두 번 저장된다.
        stats["rejected"] += 1
        return _err(400, "event_id 없음")

    raw_captured = f.get("captured_at")
    if not raw_captured:
        stats["rejected"] += 1
        return _err(400, "captured_at 없음")

    captured_at, note = normalize_rfc3339(raw_captured)
    if captured_at is None:
        stats["rejected"] += 1
        return _err(400, f"captured_at {note}")
    if note != "정상":
        stats["normalized"] += 1
        if stats["normalized"] in (1, 10, 100):
            log.warning("captured_at 정규화 (%s): %r → %r",
                        note, raw_captured, captured_at)

    raw_conf = f.get("detection_confidence")
    try:
        conf = float(raw_conf)
    except (TypeError, ValueError):
        stats["rejected"] += 1
        return _err(400, f"detection_confidence 형식 오류: {raw_conf!r}")
    if not (0.0 <= conf <= 1.0):
        stats["rejected"] += 1
        return _err(400, f"detection_confidence 범위 밖: {conf}")

    device_id = f.get("device_id") or collector.DEVICE_ID

    # --- 멱등 ---
    if os.path.exists(os.path.join(collector.QUEUE_DIR, event_id)):
        stats["duplicate"] += 1
        log.info("중복 이벤트 %s", event_id[:8])
        return web.json_response(
            {"event_id": event_id, "duplicate": True}, status=200)

    # --- 센서 주입 ---
    # 젯슨은 GPS·온습도를 보내지 않는다. 파이가 자기 센서에서 채운다.
    lat, lon = sensors.read_location()
    temp, hum = sensors.read_climate()
    missing = [n for n, v in (("temperature_c", temp),
                              ("humidity_percent", hum),
                              ("latitude", lat), ("longitude", lon))
               if v is None]
    if missing:
        # 수집 서버가 필수로 요구하는 필드다. 없으면 업로드에서 400 이 나므로
        # 여기서 미리 로그를 남겨 원인 추적을 쉽게 한다.
        stats["no_sensor"] += 1
        log.warning("센서값 없음: %s — 서버가 거부할 수 있다", ", ".join(missing))

    # --- 적재 ---
    try:
        collector.enqueue(
            image,
            event_id=event_id,
            captured_at=captured_at,
            detection_confidence=conf,
            temperature_c=temp,
            humidity_percent=hum,
            latitude=lat,
            longitude=lon,
        )
    except OSError as e:
        if getattr(e, "errno", None) == 28:
            stats["disk_full"] += 1
            return _err(507, "disk full")
        log.error("적재 실패: %s", e)
        return _err(507, f"적재 실패: {e}")

    stats["accepted"] += 1
    log.info("수신 %s (%.1fKB conf=%.3f %s) 큐=%d",
             event_id[:8], len(image) / 1024, conf,
             f"{temp:.1f}C" if temp is not None else "센서없음",
             queue_depth())

    return web.json_response({
        "event_id": event_id,
        "queued": True,
        "injected": [n for n, v in (("temperature_c", temp),
                                    ("humidity_percent", hum),
                                    ("latitude", lat), ("longitude", lon))
                     if v is not None],
    }, status=CREATED_STATUS)


async def handle_health(request: web.Request) -> web.Response:
    return web.json_response({"status": "ok", "queueDepth": queue_depth(),
                              "freeMb": int(free_bytes() / 1e6)})


async def handle_stats(request: web.Request) -> web.Response:
    failed = 0
    try:
        failed = len(os.listdir(collector.FAILED_DIR))
    except Exception:
        pass
    return web.json_response({**stats, "queueDepth": queue_depth(),
                              "failedDepth": failed,
                              "freeMb": int(free_bytes() / 1e6)})


def make_app() -> web.Application:
    app = web.Application(client_max_size=MAX_IMAGE_BYTES + 1024 * 1024)
    app.router.add_post(INGEST_PATH, handle_event)
    app.router.add_get("/healthz", handle_health)
    app.router.add_get("/stats", handle_stats)
    return app


async def start_site():
    os.makedirs(collector.QUEUE_DIR, exist_ok=True)
    os.makedirs(collector.FAILED_DIR, exist_ok=True)
    runner = web.AppRunner(make_app())
    await runner.setup()
    await web.TCPSite(runner, BIND_HOST, BIND_PORT).start()
    log.info("수신 서버 http://%s:%d%s", BIND_HOST, BIND_PORT, INGEST_PATH)
    return runner


# ---------------------------------------------------------------------------
async def _selftest() -> int:
    import base64
    import tempfile

    import aiohttp

    collector.QUEUE_DIR = tempfile.mkdtemp()
    collector.FAILED_DIR = tempfile.mkdtemp()
    # ALLOW_PLACEHOLDER 는 sensors 모듈 import 시점에 환경변수에서 읽히므로
    # 여기서는 속성을 직접 바꾼다. 실제 운영에서는 systemd EnvironmentFile 이
    # 프로세스 시작 전에 넣어주므로 문제되지 않는다.
    sensors.ALLOW_PLACEHOLDER = True
    sensors._site = {"latitude": 35.3, "longitude": 127.7, "sensor": "none"}

    print("=" * 70)
    print(" 감지 이벤트 수신 서버 자체 테스트")
    print("=" * 70)
    fails = 0

    def check(name, got, want):
        nonlocal fails
        ok = got == want
        if not ok:
            fails += 1
        print(f"  {'OK ' if ok else '✗  '} {name:48s} {got}")

    JPEG = base64.b64decode(
        "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAoHBwgHBgoICAgLCgoLDhgQDg0NDh0VFhEYIx8l"
        "JCIfIiEmKzcvJik0KSEiMEExNDk7Pj4+JS5ESUM8SDc9Pjv/wAARCAABAAEDASIAAhEBAxEB"
        "/8QAFQABAQAAAAAAAAAAAAAAAAAAAAr/xAAUEAEAAAAAAAAAAAAAAAAAAAAA/8QAFAEBAAAA"
        "AAAAAAAAAAAAAAAAAP/EABQRAQAAAAAAAAAAAAAAAAAAAAD/2gAMAwEAAhEDEQA/AKAA/9k=")

    runner = web.AppRunner(make_app())
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", 18083).start()
    url = "http://127.0.0.1:18083" + INGEST_PATH

    async with aiohttp.ClientSession() as s:
        async def post(event_id="e1", conf="0.803",
                       captured="2026-08-03T10:00:00+09:00",
                       device="JIRI-CAM-01", blob=JPEG, skip=()):
            fd = aiohttp.FormData()
            if blob is not None:
                fd.add_field("image", blob, filename="a.jpg",
                             content_type="image/jpeg")
            for k, v in (("event_id", event_id), ("device_id", device),
                         ("captured_at", captured),
                         ("detection_confidence", conf)):
                if k not in skip and v is not None:
                    fd.add_field(k, v)
            async with s.post(url, data=fd) as r:
                return r.status, await r.json()

        print("\n[1] 정상 — 젯슨이 보내는 5개 필드")
        st, b = await post()
        check(f"{CREATED_STATUS} (INGEST_CREATED_STATUS)", st, CREATED_STATUS)
        check("queued", b["queued"], True)
        check("event_id 그대로", b["event_id"], "e1")
        check("파이가 주입한 필드", sorted(b["injected"]),
              ["humidity_percent", "latitude", "longitude", "temperature_c"])
        print("      → 젯슨 5개 + 파이 4개 = 수집 서버 9개")

        print("\n[2] 멱등 — 젯슨 재전송")
        st, b = await post()
        check("200", st, 200)
        check("duplicate", b["duplicate"], True)
        check("큐에 1건만", queue_depth(), 1)
        print("      → 젯슨이 무한 재시도해도 중복 저장 안 됨")

        print("\n[3] 400 — 재시도 무의미")
        st, b = await post("e2", blob=None)
        check("image 없음", st, 400)
        st, b = await post("e3", skip=("event_id",))
        check("event_id 없음", st, 400)
        st, b = await post("e4", skip=("captured_at",))
        check("captured_at 없음", st, 400)
        st, b = await post("e5", conf="abc")
        check("conf 형식 오류", st, 400)
        st, b = await post("e6", conf="1.7")
        check("conf 범위 밖", st, 400)
        st, b = await post("e7", blob=b"notjpeg")
        check("JPEG 아님", st, 400)

        print("\n[4] 적재된 내용 확인")
        d = os.path.join(collector.QUEUE_DIR, "e1")
        meta = json.load(open(os.path.join(d, "meta.json")))
        check("event_id", meta["event_id"], "e1")
        check("captured_at 보존", meta["captured_at"],
              "2026-08-03T10:00:00+09:00")
        check("temperature_c 주입", meta["temperature_c"] is not None, True)
        check("latitude 주입", meta["latitude"], 35.3)
        check("이미지 파일", os.path.exists(os.path.join(d, "image.jpg")), True)

        print("\n[5] 통계")
        async with s.get("http://127.0.0.1:18083/stats") as r:
            js = await r.json()
        check("accepted", js["accepted"], 1)
        check("duplicate", js["duplicate"], 1)
        check("rejected", js["rejected"], 6)
        print(f"      {js}")

    await runner.cleanup()
    shutil.rmtree(collector.QUEUE_DIR, ignore_errors=True)
    shutil.rmtree(collector.FAILED_DIR, ignore_errors=True)

    print("\n" + "=" * 70)
    print(" 전부 통과" if fails == 0 else f" 실패 {fails}건")
    print("=" * 70)
    return 1 if fails else 0


async def _main() -> None:
    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(message)s",
                        datefmt="%H:%M:%S")
    stop = asyncio.Event()
    runner = await start_site()
    uploader = asyncio.create_task(collector.uploader_loop(stop))
    print(f"\n젯슨에서 POST http://{BIND_HOST}:{BIND_PORT}{INGEST_PATH}")
    print(f"큐 {collector.QUEUE_DIR}  (여유 {free_bytes()/1e6:.0f}MB)")
    print("Ctrl+C 로 종료\n")
    try:
        await stop.wait()
    finally:
        stop.set()
        uploader.cancel()
        await runner.cleanup()


if __name__ == "__main__":
    import sys

    if "--selftest" in sys.argv:
        logging.basicConfig(level=logging.ERROR)
        sys.exit(asyncio.run(_selftest()))
    try:
        asyncio.run(_main())
    except KeyboardInterrupt:
        print("\n종료")

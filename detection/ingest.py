"""
젯슨 → 파이 수신 서버 (파이에서 실행)

젯슨이 동물을 감지하면 이미지와 메타데이터를 이 서버로 보낸다.
파이는 받은 즉시 디스크 큐에 넣고 202 를 반환하고, 실제 수집 서버 업로드는
collector.uploader_loop() 가 별도로 처리한다.

설계 이유
  파이가 업로드 성공까지 기다린 뒤 응답하면, 인터넷이 끊긴 동안 젯슨의 요청이
  전부 타임아웃된다. 젯슨은 추론에 집중해야 하므로 여기서 막히면 안 된다.
  그래서 "디스크에 안전하게 적재됨" 을 기준으로 즉시 202 를 준다.

수집 서버 API 와 필드 이름을 똑같이 맞췄다. 젯슨 → 파이 구간과
파이 → 수집 서버 구간이 같은 형식이라 디버깅할 때 헷갈리지 않는다.

엔드포인트
  POST /ingest    감지 이벤트 수신 (multipart/form-data)
  GET  /healthz   젯슨이 파이 상태를 확인
  GET  /stats     큐 깊이 확인 (디버깅용)
"""

import json
import logging
import os

from aiohttp import web

import collector
import sensors

log = logging.getLogger("orincar.ingest")

# ---------------------------------------------------------------------------
# 설정
# ---------------------------------------------------------------------------
# 젯슨과 연결된 인터페이스에만 바인딩하는 것이 안전하다.
# 예: 이더넷 직결이면 파이 쪽 주소가 192.168.50.1
# 값을 모르면 일단 0.0.0.0 으로 두고, 배포 전에 좁힌다.
BIND_HOST = os.environ.get("INGEST_BIND", "0.0.0.0")
BIND_PORT = int(os.environ.get("INGEST_PORT", "8080"))

# 같은 링크에 다른 기기가 붙을 수 있으므로 간단한 공유 비밀을 둔다.
# 값이 비어 있으면 검사하지 않는다. 링크가 물리적으로 닫혀 있으면 생략 가능.
SHARED_SECRET = os.environ.get("INGEST_SECRET", "")

MAX_IMAGE_BYTES = 8 * 1024 * 1024   # 8MB. 이보다 크면 413
MAX_QUEUE = 5000                     # 큐가 이보다 쌓이면 503 으로 백프레셔


def _parse_float(raw, name, lo=None, hi=None):
    """빈 문자열이나 'null' 은 None 으로 처리한다 (센서 미탑재 대응)."""
    if raw is None:
        return None
    s = str(raw).strip()
    if s == "" or s.lower() in ("null", "none", "nan"):
        return None
    try:
        v = float(s)
    except ValueError:
        raise web.HTTPBadRequest(text=f"{name}: 숫자가 아닙니다 ({s!r})")
    if lo is not None and not (lo <= v <= hi):
        raise web.HTTPBadRequest(text=f"{name}: 범위를 벗어남 ({v}, 허용 {lo}~{hi})")
    return v


async def handle_ingest(request: web.Request) -> web.Response:
    if SHARED_SECRET:
        if request.headers.get("X-Ingest-Secret") != SHARED_SECRET:
            raise web.HTTPUnauthorized(text="공유 비밀 불일치")

    # 큐가 과도하게 쌓이면 받지 않는다. 젯슨이 자기 스풀에 보관하도록 유도한다.
    depth = queue_depth()
    if depth >= MAX_QUEUE:
        raise web.HTTPServiceUnavailable(
            text=f"큐 포화 ({depth}건). 잠시 후 재시도하세요."
        )

    try:
        reader = await request.multipart()
    except Exception:
        raise web.HTTPBadRequest(text="multipart/form-data 가 아닙니다")

    image_bytes = None
    fields = {}

    while True:
        part = await reader.next()
        if part is None:
            break

        if part.name == "image":
            chunks, total = [], 0
            while True:
                chunk = await part.read_chunk()
                if not chunk:
                    break
                total += len(chunk)
                if total > MAX_IMAGE_BYTES:
                    raise web.HTTPRequestEntityTooLarge(
                        max_size=MAX_IMAGE_BYTES, actual_size=total
                    )
                chunks.append(chunk)
            image_bytes = b"".join(chunks)
        else:
            fields[part.name] = (await part.read(decode=True)).decode("utf-8").strip()

    # --- 검증 ---
    if not image_bytes:
        raise web.HTTPBadRequest(text="image 필드가 없습니다")

    # JPEG 매직 바이트. 깨진 파일을 큐에 넣어 서버에서 거부당하는 것을 막는다.
    if not (image_bytes[:2] == b"\xff\xd8" and image_bytes[-2:] == b"\xff\xd9"):
        raise web.HTTPBadRequest(text="온전한 JPEG 이 아닙니다 (SOI/EOI 불일치)")

    event_id = fields.get("event_id") or None
    captured_at = fields.get("captured_at") or None

    conf = _parse_float(fields.get("detection_confidence"),
                        "detection_confidence", 0.0, 1.0)
    if conf is None:
        raise web.HTTPBadRequest(text="detection_confidence 는 필수입니다")

    # --- 적재 ---
    # 젯슨이 보내지 않은 센서 필드를 파이가 채운다.
    # 수집 서버가 temperature_c 등을 필수로 요구하기 때문이다.
    # 젯슨이 값을 보냈으면 그 값이 우선이다 (fill_missing 은 덮어쓰지 않는다).
    sensor_fields = sensors.fill_missing({
        "temperature_c": _parse_float(fields.get("temperature_c"),
                                      "temperature_c", -60, 90),
        "humidity_percent": _parse_float(fields.get("humidity_percent"),
                                         "humidity_percent", 0, 100),
        "latitude": _parse_float(fields.get("latitude"), "latitude", -90, 90),
        "longitude": _parse_float(fields.get("longitude"),
                                  "longitude", -180, 180),
    })

    missing = [k for k, v in sensor_fields.items() if v is None]
    if missing:
        # 서버가 거부할 것이 확실하므로 큐에 넣지 않고 지금 알린다.
        # 큐에 넣으면 업로드 실패 후 failed/ 로 격리되어 원인 파악이 늦어진다.
        log.error("필수 센서 필드 없음: %s", ", ".join(missing))

    # event_id 를 젯슨이 만들어 보냈으면 그대로 쓴다. 파이가 새로 만들면
    # 젯슨의 재전송과 ID 가 어긋나 같은 이미지가 서버에 두 번 저장된다.
    eid = collector.enqueue(
        image_bytes,
        event_id=event_id,
        captured_at=captured_at,
        detection_confidence=conf,
        **sensor_fields,
    )

    log.info("수신 %s (%.1fKB, conf=%.3f, %.1f°C) 큐=%d",
             eid, len(image_bytes) / 1024, conf,
             sensor_fields.get("temperature_c") or -99, queue_depth())

    # 202 Accepted — "받아서 저장했다", "서버에 올렸다" 가 아니다
    return web.json_response(
        {
            "event_id": eid,
            "queued": True,
            "queue_depth": queue_depth(),
            "filled_by_pi": [k for k, v in sensor_fields.items()
                             if v is not None and not fields.get(k)],
            "missing": missing,
        },
        status=202,
    )


def queue_depth() -> int:
    try:
        if not os.path.isdir(collector.QUEUE_DIR):
            return 0
        return sum(
            1 for n in os.listdir(collector.QUEUE_DIR) if not n.endswith(".tmp")
        )
    except Exception:
        return 0


def failed_depth() -> int:
    try:
        if not os.path.isdir(collector.FAILED_DIR):
            return 0
        return len(os.listdir(collector.FAILED_DIR))
    except Exception:
        return 0


async def handle_health(request: web.Request) -> web.Response:
    return web.json_response({"status": "ok", "queue_depth": queue_depth()})


async def handle_stats(request: web.Request) -> web.Response:
    return web.json_response({
        "queue_depth": queue_depth(),
        "failed_depth": failed_depth(),
        "queue_dir": collector.QUEUE_DIR,
        "max_queue": MAX_QUEUE,
    })


def make_app() -> web.Application:
    app = web.Application(client_max_size=MAX_IMAGE_BYTES + 1024 * 1024)
    app.router.add_post("/ingest", handle_ingest)
    app.router.add_get("/healthz", handle_health)
    app.router.add_get("/stats", handle_stats)
    return app


async def start_site(stop_evt=None):
    """orincar_node.py 에서 다른 태스크와 함께 띄울 때 사용."""
    runner = web.AppRunner(make_app())
    await runner.setup()
    site = web.TCPSite(runner, BIND_HOST, BIND_PORT)
    await site.start()
    log.info("수신 서버 시작 http://%s:%d/ingest", BIND_HOST, BIND_PORT)
    return runner


# ---------------------------------------------------------------------------
# 단독 실행: 수신 + 업로더만 (카메라, 모터, MQTT 없음)
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    import asyncio

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)-7s %(message)s",
        datefmt="%H:%M:%S",
    )

    async def main():
        stop = asyncio.Event()
        runner = await start_site()
        uploader = asyncio.create_task(collector.uploader_loop(stop))
        print(f"\n젯슨에서 다음 주소로 보내세요: http://<파이IP>:{BIND_PORT}/ingest")
        print("Ctrl+C 로 종료\n")
        try:
            await stop.wait()
        except asyncio.CancelledError:
            pass
        finally:
            stop.set()
            uploader.cancel()
            await runner.cleanup()

    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n종료")

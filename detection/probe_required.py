"""
[진단] 수집 서버 필수 필드 판별

서버는 400 응답에 첫 번째 오류만 담아 보내므로, 어떤 필드가 필수인지
한 번에 알 수 없다. 이 스크립트는 필드를 하나씩 빼면서 요청을 보내
필수/선택을 정확히 구분한다.

실행: python3 probe_required.py

주의: 실제 서버에 요청을 보낸다. event_id 를 매번 새로 만들므로
      성공한 요청은 S3 에 저장된다. 테스트 흔적이 남는 것이 곤란하면
      백엔드 담당자에게 미리 알리거나 이 스크립트를 쓰지 않는다.
"""

import asyncio
import base64
import json
import uuid
from datetime import datetime, timezone

import collector

# 최소 유효 JPEG (테스트용)
DUMMY = base64.b64decode(
    "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAoHBwgHBgoICAgLCgoLDhgQDg0NDh0VFhEYIx8l"
    "JCIfIiEmKzcvJik0KSEiMEExNDk7Pj4+JS5ESUM8SDc9Pjv/wAARCAABAAEDASIAAhEBAxEB"
    "/8QAFQABAQAAAAAAAAAAAAAAAAAAAAr/xAAUEAEAAAAAAAAAAAAAAAAAAAAA/8QAFAEBAAAA"
    "AAAAAAAAAAAAAAAAAP/EABQRAQAAAAAAAAAAAAAAAAAAAAD/2gAMAwEAAhEDEQA/AKAA/9k="
)

# 전체 필드 (문서에 나온 모든 값)
FULL = {
    "device_id": collector.DEVICE_ID,
    "temperature_c": "18.4",
    "humidity_percent": "81.2",
    "latitude": "35.336867",
    "longitude": "127.731810",
    "captured_at": None,          # 실행 시각으로 채운다
    "detection_confidence": "0.803",
}

# 하나씩 빼보며 필수인지 확인할 필드
CANDIDATES = [
    "temperature_c",
    "humidity_percent",
    "latitude",
    "longitude",
    "device_id",
    "detection_confidence",
    "captured_at",
]


def new_event_id() -> str:
    return str(uuid.uuid4())


def now_iso() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


async def try_request(session, fields: dict, label: str):
    import aiohttp

    form = aiohttp.FormData()
    form.add_field("image", DUMMY, filename="probe.jpg",
                   content_type="image/jpeg")
    form.add_field("event_id", new_event_id())
    for k, v in fields.items():
        if v is not None:
            form.add_field(k, str(v))

    try:
        async with session.post(collector.BASE_URL + collector.UPLOAD_PATH,
                                data=form) as resp:
            body = (await resp.text()).strip()
            return resp.status, body[:160]
    except Exception as e:
        return None, f"{type(e).__name__}: {e}"


async def main():
    import aiohttp

    base = dict(FULL)
    base["captured_at"] = now_iso()

    ctx = collector.build_ssl_context()
    connector = aiohttp.TCPConnector(ssl=ctx, limit=2)
    timeout = aiohttp.ClientTimeout(total=30)

    print("=" * 68)
    print(" 수집 서버 필수 필드 진단")
    print(f" {collector.BASE_URL}{collector.UPLOAD_PATH}")
    print("=" * 68)

    async with aiohttp.ClientSession(connector=connector,
                                     timeout=timeout) as session:

        # 1) 전체 필드로 보내 기준선을 만든다
        print("\n[기준선] 전체 필드 포함")
        status, body = await try_request(session, base, "full")
        print(f"  → {status}  {body}")
        if status not in (200, 201):
            print("\n전체 필드로도 실패했습니다. 위 응답을 확인하세요.")
            print("필드 이름이나 형식이 문서와 다를 수 있습니다.")
            return
        print("  전체 필드를 보내면 통과합니다.\n")

        # 2) 하나씩 빼며 필수 여부 확인
        required, optional, unknown = [], [], []
        print("[개별 검사] 각 필드를 하나씩 제외")
        for field in CANDIDATES:
            trimmed = {k: v for k, v in base.items() if k != field}
            status, body = await try_request(session, trimmed, field)

            if status in (200, 201):
                optional.append(field)
                mark = "선택"
            elif status == 400:
                required.append((field, body))
                mark = "필수"
            else:
                unknown.append((field, status, body))
                mark = f"?({status})"

            print(f"  {field:24s} 제외 → {status}  [{mark}]")
            await asyncio.sleep(0.3)   # 서버 부담 완화

    # 3) 정리
    print("\n" + "=" * 68)
    print(" 결과")
    print("=" * 68)
    print("\n필수 필드 (없으면 400):")
    for f, body in required:
        print(f"  - {f}")
        print(f"      {body}")
    print("\n선택 필드 (없어도 통과):")
    for f in optional or ["(없음)"]:
        print(f"  - {f}")
    if unknown:
        print("\n판정 불가:")
        for f, s, b in unknown:
            print(f"  - {f}: {s} {b}")

    sensors = [f for f, _ in required
               if f in ("temperature_c", "humidity_percent",
                        "latitude", "longitude")]
    if sensors:
        print("\n" + "-" * 68)
        print("센서 관련 필수 필드:", ", ".join(sensors))
        print("현재 차량에 해당 센서가 없다면 두 가지 방법뿐입니다.")
        print("  1) 백엔드에 선택 필드로 변경 요청")
        print("  2) 실제 센서 장착 (BME280 권장 — 온도+습도, I2C)")
        print("좌표는 고정 설치라면 측량값을 설정에 넣는 것이 정당합니다.")


if __name__ == "__main__":
    asyncio.run(main())

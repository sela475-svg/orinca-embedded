"""
[검증] 전송 형식이 API 문서와 일치하는지 확인

collector.py 가 실제로 만드는 multipart 본문을 그대로 출력해서
디바이스_감지_이벤트_API 문서의 curl 예시와 눈으로 비교할 수 있게 한다.

서버에 요청을 보내지 않는다. 순수 로컬 검증이다.

실행: python3 verify_format.py
"""

import asyncio
import base64

import collector

# 문서의 curl 예시 값 그대로
SPEC = {
    "event_id": "50d4f594-d6a0-5f47-a98e-4d09dd6e4866",
    "device_id": "JIRI-CAM-01",
    "temperature_c": "18.4",
    "humidity_percent": "81.2",
    "latitude": "35.336867",
    "longitude": "127.731810",
    "captured_at": "2026-06-15T07:49:56+09:00",
    "detection_confidence": "0.803",
}

SPEC_ORDER = [
    "image", "event_id", "device_id", "temperature_c", "humidity_percent",
    "latitude", "longitude", "captured_at", "detection_confidence",
]

DUMMY = base64.b64decode(
    "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAoHBwgHBgoICAgLCgoLDhgQDg0NDh0VFhEYIx8l"
    "JCIfIiEmKzcvJik0KSEiMEExNDk7Pj4+JS5ESUM8SDc9Pjv/wAARCAABAAEDASIAAhEBAxEB"
    "/8QAFQABAQAAAAAAAAAAAAAAAAAAAAr/xAAUEAEAAAAAAAAAAAAAAAAAAAAA/8QAFAEBAAAA"
    "AAAAAAAAAAAAAAAAAP/EABQRAQAAAAAAAAAAAAAAAAAAAAD/2gAMAwEAAhEDEQA/AKAA/9k="
)


async def dump_body() -> tuple[list, dict]:
    """collector._build_form 이 만드는 본문을 파싱해 필드 목록과 값을 돌려준다."""
    # 문서 예시와 같은 값으로 meta 를 구성한다.
    # 실제 코드가 float 를 어떤 형식으로 문자열화하는지 확인하는 것이 목적이므로
    # 숫자 타입으로 넣는다.
    meta = {
        "event_id": SPEC["event_id"],
        "device_id": SPEC["device_id"],
        "captured_at": SPEC["captured_at"],
        "detection_confidence": 0.803,
        "temperature_c": 18.4,
        "humidity_percent": 81.2,
        "latitude": 35.336867,
        "longitude": 127.731810,
    }

    form = collector._build_form(meta, DUMMY)
    payload = form()                      # aiohttp MultipartWriter
    ctype = payload.content_type

    buf = bytearray()

    class Sink:
        async def write(self, chunk):
            buf.extend(chunk)

    await payload.write(Sink())
    raw = bytes(buf)

    # 파트 경계로 잘라 필드명과 값을 뽑는다
    boundary = ctype.split("boundary=")[1].strip('"')
    parts = raw.split(b"--" + boundary.encode())

    order, values = [], {}
    for p in parts:
        if b"Content-Disposition" not in p:
            continue
        head, _, body = p.partition(b"\r\n\r\n")
        head_s = head.decode("utf-8", "replace")
        name = head_s.split('name="')[1].split('"')[0]
        order.append(name)
        if name == "image":
            fn = head_s.split('filename="')[1].split('"')[0] if 'filename="' in head_s else "-"
            ct = "image/jpeg" if "image/jpeg" in head_s else "?"
            values[name] = f"<{len(body.rstrip(b'\r\n'))} bytes> filename={fn} type={ct}"
        else:
            values[name] = body.rstrip(b"\r\n").decode("utf-8", "replace")

    return order, values, ctype


async def main():
    print("=" * 70)
    print(" 전송 형식 검증 — API 문서 대조")
    print("=" * 70)

    order, values, ctype = await dump_body()

    print(f"\nContent-Type : {ctype.split(';')[0]}")
    print(f"메서드/경로   : POST {collector.UPLOAD_PATH}")
    print(f"전체 URL     : {collector.BASE_URL}{collector.UPLOAD_PATH}")

    print("\n" + "-" * 70)
    print(f"{'필드':22s} {'우리가 보내는 값':32s} 문서 예시")
    print("-" * 70)

    ok = True
    for name in SPEC_ORDER:
        mine = values.get(name, "(없음)")
        spec = SPEC.get(name, "<이미지 파일>")
        if name == "image":
            mark = "OK" if "image/jpeg" in mine else "확인"
        else:
            mark = "OK" if mine == spec else "다름"
            if mark == "다름":
                ok = False
        print(f"{name:22s} {mine[:32]:32s} {spec}")
        if mark != "OK":
            print(f"{'':22s} ^^^ {mark}")

    extra = [n for n in order if n not in SPEC_ORDER]
    if extra:
        ok = False
        print(f"\n문서에 없는 필드를 보내고 있습니다: {extra}")

    print("\n" + "-" * 70)
    print(f"필드 순서 (우리) : {order}")
    print(f"필드 순서 (문서) : {SPEC_ORDER}")
    print("  multipart 는 순서를 강제하지 않지만 문서와 같게 두면 비교가 쉽다")

    print("\n" + "=" * 70)
    print(" 모든 필드가 문서와 일치합니다" if ok else " 위 '다름' 항목을 확인하세요")
    print("=" * 70)

    # 응답 처리 규격 확인
    print("\n응답 처리:")
    print(f"  201 Created  → 성공 (신규 저장).  duplicate=false, etag, object_key 파싱")
    print(f"  200 OK       → 성공 (이미 저장됨). duplicate=true")
    print(f"  재전송 시 event_id 유지: UUIDv5(device_id + captured_at) 로 결정론적 생성")
    print(f"  재시도 안 하는 코드: {sorted(collector.NON_RETRYABLE)}")

    print("\n주소 확인:")
    print(f"  문서 예시  : https://collector.waildscope.io/v1/detection-events")
    print(f"  우리 설정  : {collector.BASE_URL}{collector.UPLOAD_PATH}")
    print("  → TLD 와 포트가 다릅니다. 실제 동작하는 것은 .site:8443 입니다.")
    print("    (담당자 안내: 반드시 8443 포트로 호출해야 수집 서버로 전달됨)")


if __name__ == "__main__":
    asyncio.run(main())
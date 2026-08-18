"""
젯슨 → 파이 MQTT 경로 확인 (의존성 없음)

파이 브로커까지 실제로 닿는지, 파이 수신부가 받는지 확인하는 최소 도구다.
paho-mqtt 도 mosquitto-clients 도 필요 없다 — 표준 라이브러리 socket 으로
MQTT 3.1.1 의 CONNECT / PUBLISH / DISCONNECT 만 직접 만들어 보낸다.

젯슨에 패키지를 깔 수 없거나, 깔기 전에 링크만 먼저 확인하고 싶을 때 쓴다.
실제 발행 코드로 쓰기 위한 것이 아니다 (재연결·QoS·keepalive 없음).

사용법 (젯슨에서):
    python3 mqtt_smoke.py                    태그 1개짜리 예시 1건 발행
    python3 mqtt_smoke.py --stream 10         10Hz 로 접근하는 태그를 계속 발행
    python3 mqtt_smoke.py --host 192.168.50.1 --topic robot/edge/apriltag

파이에서 동시에 이걸 띄워두면 받는 것을 눈으로 볼 수 있다:
    python3 /home/pi/robot-comms/pi/apriltag_receiver.py
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import time

DEFAULT_HOST = "192.168.50.1"
DEFAULT_PORT = 1883
DEFAULT_TOPIC = "robot/edge/apriltag"


def _remaining_length(n: int) -> bytes:
    """MQTT 가변길이 정수. 128 미만이면 1바이트지만 payload 가 그보다 크다."""
    out = bytearray()
    while True:
        b = n % 128
        n //= 128
        out.append(b | (0x80 if n > 0 else 0))
        if n == 0:
            return bytes(out)


def _str(s: str) -> bytes:
    """MQTT 문자열: 길이 2바이트(빅엔디안) + UTF-8."""
    b = s.encode("utf-8")
    return len(b).to_bytes(2, "big") + b


def connect(host: str, port: int, client_id: str,
            timeout: float = 5.0) -> socket.socket:
    sock = socket.create_connection((host, port), timeout=timeout)
    sock.settimeout(timeout)

    # CONNECT: 프로토콜명 MQTT, level 4(3.1.1), flags 0x02(clean session),
    # keepalive 60초.
    body = _str("MQTT") + bytes([0x04, 0x02]) + (60).to_bytes(2, "big") \
        + _str(client_id)
    sock.sendall(bytes([0x10]) + _remaining_length(len(body)) + body)

    ack = sock.recv(4)
    if len(ack) < 4 or ack[0] != 0x20:
        raise RuntimeError(f"CONNACK 아님: {ack!r}")
    rc = ack[3]
    if rc != 0:
        reasons = {1: "프로토콜 버전 거부", 2: "client_id 거부",
                   3: "서버 이용 불가", 4: "사용자/비밀번호 오류",
                   5: "인증 실패 — 브로커가 익명을 막고 있다"}
        raise RuntimeError(f"연결 거부 rc={rc} ({reasons.get(rc, '알 수 없음')})")
    return sock


def publish(sock: socket.socket, topic: str, payload: str) -> None:
    """QoS 0 발행. 응답이 없으므로 브로커가 받았는지는 파이에서 확인한다."""
    body = _str(topic) + payload.encode("utf-8")
    sock.sendall(bytes([0x30]) + _remaining_length(len(body)) + body)


def disconnect(sock: socket.socket) -> None:
    try:
        sock.sendall(bytes([0xE0, 0x00]))
        sock.close()
    except Exception:
        pass


def sample_tags(elapsed: float) -> list[dict]:
    """
    접근하다 사라지는 태그. 파이 쪽 --fake 와 같은 흐름이라 비교하기 쉽다.
    cx·tx·bearing 이 서로 맞물려 움직이도록 만든다 (f≈600px 가정).
    """
    phase = elapsed % 12.0
    if phase >= 8.0:
        return []                       # 4초간 시야에서 사라진다
    dist = max(0.15, 1.6 - 0.18 * phase)
    cx = 320.0 + 60.0 * math.sin(elapsed)
    tx = (cx - 320.0) * dist / 600.0
    return [{"id": 3,
             "cx": round(cx, 1), "cy": 240.0,
             "tx": round(tx, 4), "ty": 0.0, "tz": round(dist, 3),
             "bearing": round(math.degrees(math.atan2(tx, dist)), 2),
             "yaw": round(-6 * math.sin(elapsed * 0.7), 2),
             "decision_margin": 45.0}]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--topic", default=DEFAULT_TOPIC)
    ap.add_argument("--client-id", default="jetson-smoke")
    ap.add_argument("--stream", type=float, metavar="HZ",
                    help="지정한 주기로 계속 발행 (기본은 1건만)")
    a = ap.parse_args()

    print(f"연결 시도 {a.host}:{a.port} ...", flush=True)
    try:
        sock = connect(a.host, a.port, a.client_id)
    except socket.timeout:
        print("실패: 응답 없음 (timeout)")
        print("  - 파이가 켜져 있고 eth0 링크가 살아있는지")
        print("  - ping 192.168.50.1 이 되는지")
        return 1
    except ConnectionRefusedError:
        print("실패: 연결 거부 — 포트는 닿았지만 브로커가 없다")
        print("  파이에서: systemctl status mosquitto")
        return 1
    except OSError as e:
        print(f"실패: {e}")
        print("  ip route 로 192.168.50.0/24 경로가 있는지 확인하라")
        return 1
    except RuntimeError as e:
        print(f"실패: {e}")
        return 1

    print(f"연결됨. 토픽 {a.topic} 으로 발행한다")

    if a.stream:
        interval = 1.0 / a.stream
        t0 = time.monotonic()
        seq = 0
        print(f"{a.stream:.0f}Hz 로 계속 발행 — Ctrl+C 로 종료")
        try:
            while True:
                el = time.monotonic() - t0
                tags = sample_tags(el)
                seq += 1
                publish(sock, a.topic, json.dumps(
                    {"seq": seq, "ts": time.time(), "tags": tags}))
                print(f"\rseq={seq} tags={len(tags)}"
                      + (f" tz={tags[0]['tz']:.2f}" if tags else "          "),
                      end="", flush=True)
                time.sleep(interval)
        except KeyboardInterrupt:
            print("\n종료")
        finally:
            disconnect(sock)
        return 0

    payload = json.dumps({"seq": 1, "ts": time.time(),
                          "tags": sample_tags(0.0)})
    publish(sock, a.topic, payload)
    print(f"발행: {payload}")
    time.sleep(0.3)             # 소켓을 닫기 전에 나갈 시간을 준다
    disconnect(sock)
    print("\n파이에서 다음이 보이면 성공이다:")
    print("  #3 1.60m 방향+0.0° 기울기-0.0°")
    return 0


if __name__ == "__main__":
    sys.exit(main())

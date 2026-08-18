"""
MQTT 연결 진단 — AWS IoT Core 접속/구독이 되는지만 빠르게 확인한다.

파이 에이전트를 띄우기 전에 인증서·엔드포인트·정책이 맞는지 가려낼 때 쓴다.
받은 메시지를 그대로 출력하므로, 백엔드가 실제로 쏘는 페이로드도 눈으로 볼 수 있다.

사용:
  python3 tools/mqtt_check.py --host xxxx-ats.iot.ap-northeast-2.amazonaws.com \
      --ca pi/certs/AmazonRootCA1.pem \
      --cert pi/certs/iot-certificate.pem.crt \
      --key pi/certs/iot-private.pem.key \
      --topic 'robot/robot-002/stream' --seconds 60

  # agent.env 값을 그대로 쓰려면
  set -a; . pi/agent.env; set +a; python3 tools/mqtt_check.py
"""
import argparse
import json
import os
import ssl
import sys
import time

import paho.mqtt.client as mqtt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=os.environ.get("MQTT_HOST", ""))
    ap.add_argument("--port", type=int, default=int(os.environ.get("MQTT_PORT", "8883")))
    ap.add_argument("--ca", default=os.environ.get("MQTT_CA", ""))
    ap.add_argument("--cert", default=os.environ.get("MQTT_CERT", ""))
    ap.add_argument("--key", default=os.environ.get("MQTT_KEY", ""))
    ap.add_argument("--client-id", default=os.environ.get("MQTT_CLIENT_ID", "robot-check"))
    ap.add_argument("--topic", default=os.environ.get(
        "MQTT_TOPIC", f"robot/{os.environ.get('ROBOT_UID', 'robot-001')}/stream"))
    ap.add_argument("--seconds", type=float, default=30.0, help="수신 대기 시간")
    a = ap.parse_args()

    if not a.host:
        print("오류: --host (또는 MQTT_HOST) 가 필요합니다.", file=sys.stderr)
        return 2

    # 파일 존재 확인 — 흔한 실패 원인부터 걸러낸다
    for label, path in (("CA", a.ca), ("CERT", a.cert), ("KEY", a.key)):
        if path and not os.path.isfile(path):
            print(f"오류: {label} 파일 없음 → {path}", file=sys.stderr)
            return 2

    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=a.client_id,
                        protocol=mqtt.MQTTv311)
        v2 = True
    except AttributeError:
        c = mqtt.Client(client_id=a.client_id, protocol=mqtt.MQTTv311)
        v2 = False

    if a.cert and a.key:
        c.tls_set(ca_certs=a.ca or None, certfile=a.cert, keyfile=a.key,
                  tls_version=ssl.PROTOCOL_TLS_CLIENT)
    elif a.port == 8883:
        c.tls_set(ca_certs=a.ca or None, tls_version=ssl.PROTOCOL_TLS_CLIENT)

    state = {"connected": False, "subscribed": False, "messages": 0}

    def ok(rc):
        return getattr(rc, "is_failure", None) is False or rc == 0

    def on_connect(client, _u, _flags, rc, *_):
        if ok(rc):
            state["connected"] = True
            print(f"✅ 연결 성공 — {a.host}:{a.port} (client_id={a.client_id})")
            client.subscribe(a.topic, qos=1)
            print(f"   구독 요청: {a.topic} (QoS 1)")
        else:
            print(f"❌ 연결 거부: {rc}")
            print("   흔한 원인: 인증서가 이 엔드포인트(계정/리전)의 것이 아님, "
                  "사물에 인증서 미연결, client_id 가 정책과 불일치")

    def on_subscribe(*_args):
        state["subscribed"] = True
        print("✅ 구독 완료 — 명령 대기 중")

    def on_message(_c, _u, m):
        state["messages"] += 1
        print(f"\n⬅ 수신 [{m.topic}] {len(m.payload)} bytes")
        try:
            d = json.loads(m.payload.decode())
            shown = dict(d)
            if isinstance(shown.get("token"), str):
                shown["token"] = shown["token"][:12] + f"...({len(d['token'])}chars)"
            print("   " + json.dumps(shown, ensure_ascii=False, indent=2).replace("\n", "\n   "))
            act = str(d.get("action", "")).upper()
            if act == "START":
                miss = [k for k in ("token", "room") if not d.get(k)]
                if not (d.get("wsUrl") or d.get("url")):
                    miss.append("wsUrl")
                print("   → " + ("✅ START 형식 정상" if not miss
                                 else f"⚠ 누락 필드: {', '.join(miss)}"))
            elif act == "STOP":
                print("   → ✅ STOP")
            else:
                print(f"   → ⚠ action 이 START/STOP 이 아님: {act!r}")
        except Exception as e:
            print(f"   ⚠ JSON 파싱 실패({type(e).__name__}): {m.payload[:120]!r}")

    def on_disconnect(*args):
        print(f"⚠ 연결 끊김 ({args[-2] if v2 else args[-1]})")

    c.on_connect = on_connect
    c.on_subscribe = on_subscribe
    c.on_message = on_message
    c.on_disconnect = on_disconnect

    print(f"접속 시도 {a.host}:{a.port} …")
    try:
        c.connect(a.host, a.port, keepalive=30)
    except Exception as e:
        print(f"❌ 접속 실패 ({type(e).__name__}): {e}")
        print("   엔드포인트 호스트명과 리전, 방화벽(8883 아웃바운드)을 확인하세요.")
        return 1

    c.loop_start()
    deadline = time.time() + a.seconds
    while time.time() < deadline:
        time.sleep(0.5)
    c.loop_stop()
    c.disconnect()

    print("\n" + "=" * 50)
    print(f"연결: {'✅' if state['connected'] else '❌'}   "
          f"구독: {'✅' if state['subscribed'] else '❌'}   "
          f"수신 메시지: {state['messages']}건")
    if state["connected"] and state["subscribed"] and state["messages"] == 0:
        print("→ 연결·구독은 정상. 메시지가 0건이면 백엔드가 아직 안 쏘거나 토픽이 다릅니다.")
    return 0 if state["connected"] else 1


if __name__ == "__main__":
    sys.exit(main())

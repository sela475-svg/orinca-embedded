"""
백엔드 역할 시뮬레이터 — MQTT 로 START/STOP 명령을 발행한다.

START 는 토큰까지 실어 보낸다(실제 백엔드가 하는 일). 테스트 편의를 위해
--token 을 주지 않으면 TOKEN_URL 에서 발급받아 채운다.

사용 예:
  # 로컬 mosquitto 로 START (토큰은 토큰서버에서 자동 발급)
  python3 tools/mqtt_send.py START --host 127.0.0.1 --port 1883 --room robot-002

  # STOP
  python3 tools/mqtt_send.py STOP --host 127.0.0.1 --port 1883

  # AWS IoT Core (상호 TLS)
  python3 tools/mqtt_send.py START --host xxx-ats.iot.ap-northeast-2.amazonaws.com \
      --port 8883 --ca certs/AmazonRootCA1.pem --cert certs/dev.crt --key certs/dev.key \
      --room robot-001 --token "eyJ..." --ws-url wss://p.livekit.cloud
"""
import argparse
import json
import os
import ssl
import sys
import urllib.parse
import urllib.request

import paho.mqtt.client as mqtt


def fetch_token(token_url, room, identity):
    q = urllib.parse.urlencode({"room": room, "roomName": room, "identity": identity})
    with urllib.request.urlopen(f"{token_url}?{q}", timeout=10) as r:
        d = json.loads(r.read().decode())
    return d["token"], (d.get("wsUrl") or d.get("url"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["START", "STOP"])
    ap.add_argument("--uid", default=os.environ.get("ROBOT_UID", "robot-001"),
                    help="토픽 robot/{uid}/stream 의 uid")
    ap.add_argument("--topic", default=os.environ.get("MQTT_TOPIC", ""),
                    help="토픽 직접 지정(우선)")
    ap.add_argument("--host", default=os.environ.get("MQTT_HOST", "127.0.0.1"))
    ap.add_argument("--port", type=int, default=int(os.environ.get("MQTT_PORT", "1883")))
    ap.add_argument("--ca", default=os.environ.get("MQTT_CA", ""))
    ap.add_argument("--cert", default=os.environ.get("MQTT_CERT", ""))
    ap.add_argument("--key", default=os.environ.get("MQTT_KEY", ""))
    ap.add_argument("--client-id", default="backend-sim")
    # START payload
    ap.add_argument("--room", default=os.environ.get("ROOM", "robot-002"))
    ap.add_argument("--identity", default=os.environ.get("IDENTITY", "pi-01"),
                    help="로봇 LiveKit identity (토큰 발급용)")
    ap.add_argument("--token", default="")
    ap.add_argument("--ws-url", default="")
    ap.add_argument("--token-url",
                    default=os.environ.get("TOKEN_URL",
                                           "http://127.0.0.1:8090/api/livekit/token"),
                    help="--token 미지정 시 여기서 발급받는다(테스트용)")
    args = ap.parse_args()

    topic = args.topic or f"robot/{args.uid}/stream"

    if args.action == "START":
        token, ws_url = args.token, args.ws_url
        if not token:
            print(f"[backend-sim] 토큰 발급 → {args.token_url} (room={args.room}, "
                  f"identity={args.identity})")
            token, ws_url = fetch_token(args.token_url, args.room, args.identity)
        if not ws_url:
            print("오류: --ws-url 이 필요합니다(또는 토큰서버가 wsUrl 을 반환해야 함)",
                  file=sys.stderr)
            return 1
        payload = {"action": "START", "token": token, "wsUrl": ws_url, "room": args.room}
        shown = dict(payload, token=f"{token[:12]}...({len(token)}chars)")
    else:
        payload = {"action": "STOP"}
        shown = payload

    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=args.client_id)
    except AttributeError:
        client = mqtt.Client(client_id=args.client_id)

    if args.cert and args.key:
        client.tls_set(ca_certs=args.ca or None, certfile=args.cert, keyfile=args.key,
                       tls_version=ssl.PROTOCOL_TLS_CLIENT)
    elif args.port == 8883:
        client.tls_set(ca_certs=args.ca or None, tls_version=ssl.PROTOCOL_TLS_CLIENT)

    print(f"[backend-sim] 접속 {args.host}:{args.port}")
    client.connect(args.host, args.port, keepalive=30)
    client.loop_start()
    info = client.publish(topic, json.dumps(payload), qos=1)
    info.wait_for_publish(timeout=10)
    client.loop_stop()
    client.disconnect()

    print(f"[backend-sim] ➡ 발행 완료  topic={topic}  QoS=1")
    print(f"              payload={json.dumps(shown, ensure_ascii=False)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

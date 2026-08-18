"""
웹 뷰어 시뮬레이터 (자동 왕복 검증용, 브라우저 대체).

  - 토큰 서버에서 토큰을 받아 룸 접속
  - 파이(pi-01)의 비디오 트랙 구독 → 수신 프레임 수 카운트 (publish/subscribe 검증)
  - 주행신호 몇 개를 data 채널로 전송 (web→pi 검증; 파이 콘솔에 로그가 떠야 함)

사용:
  TOKEN_URL=http://127.0.0.1:8090/api/livekit/token \
  ~/orincar-venv/bin/python tests/web_sim.py [실행초]
"""
import asyncio
import json
import os
import sys

import aiohttp
from livekit import rtc

TOKEN_URL = os.environ.get("TOKEN_URL", "http://127.0.0.1:8090/api/livekit/token")
LIVEKIT_URL_ENV = os.environ.get("LIVEKIT_URL", "")
ROOM = os.environ.get("ROOM", "robot-002")
IDENTITY = os.environ.get("IDENTITY", "web-sim")
DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0

frame_count = 0
video_dims = None


async def main():
    global frame_count, video_dims

    async with aiohttp.ClientSession() as session:
        async with session.get(TOKEN_URL,
                               params={"room": ROOM, "roomName": ROOM, "identity": IDENTITY}) as r:
            r.raise_for_status()
            data = await r.json()
        token = data["token"]
        url = data.get("wsUrl") or data.get("url") or LIVEKIT_URL_ENV
        print(f"[web-sim] 토큰 획득, 접속 → {url} room={ROOM}", flush=True)

        room = rtc.Room()
        stream_tasks = []

        async def consume(track):
            global frame_count, video_dims
            stream = rtc.VideoStream(track)
            async for ev in stream:
                frame_count += 1
                if video_dims is None:
                    video_dims = (ev.frame.width, ev.frame.height)
                    print(f"[web-sim] ✅ 첫 영상 프레임 수신 {video_dims}", flush=True)

        @room.on("track_subscribed")
        def on_sub(track, pub, participant):
            print(f"[web-sim] track_subscribed kind={track.kind} from={participant.identity}", flush=True)
            if isinstance(track, rtc.RemoteVideoTrack):
                stream_tasks.append(asyncio.create_task(consume(track)))

        @room.on("participant_connected")
        def on_join(p):
            print(f"[web-sim] 참가자 접속: {p.identity}", flush=True)

        await room.connect(url, token)
        print(f"[web-sim] 접속 성공 local={room.local_participant.identity}", flush=True)
        print(f"[web-sim] 기존 참가자: {[p.identity for p in room.remote_participants.values()]}", flush=True)

        # 파이가 붙고 영상이 흐를 시간을 준 뒤 주행신호 전송
        await asyncio.sleep(4.0)
        commands = [
            {"linear": 0.4, "angular": 0.0},
            {"linear": 0.0, "angular": 1.0},
            {"linear": 0.0, "angular": 0.0},
        ]
        for c in commands:
            payload = json.dumps(c).encode("utf-8")
            await room.local_participant.publish_data(payload, reliable=True)
            print(f"[web-sim] ➡ 주행신호 전송: {c}", flush=True)
            await asyncio.sleep(1.0)

        # 나머지 시간 동안 프레임 계속 수신
        await asyncio.sleep(max(0.0, DURATION - 8.0))

        for t in stream_tasks:
            t.cancel()
        await room.disconnect()

    print("=" * 50, flush=True)
    print(f"[web-sim] 결과: 수신 영상 프레임 = {frame_count}, 해상도 = {video_dims}", flush=True)
    print(f"[web-sim] 판정: {'✅ 영상 수신 OK' if frame_count > 0 else '❌ 영상 미수신'}", flush=True)


if __name__ == "__main__":
    asyncio.run(main())

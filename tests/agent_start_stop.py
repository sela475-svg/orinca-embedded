"""
MQTT 명령 구조 검증 — START → 영상 수신 → STOP → 중지 → 재START.

브로커 없이 백엔드가 보낼 페이로드를 그대로 Agent 에 주입해서,
실제 LiveKit 룸에서 뷰어가 프레임을 받는지/끊기는지 확인한다.

사용:
    TOKEN_URL=http://127.0.0.1:8090/api/livekit/token \
    ROOM=robot-002 CAM_SRC=libcamera \
    ~/orincar-venv/bin/python tests/agent_start_stop.py
"""
import asyncio
import json
import os
import sys

import aiohttp

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "pi"))
import livekit_agent as ag          # noqa: E402
from livekit import rtc             # noqa: E402

TOKEN_URL = os.environ.get("TOKEN_URL", "http://127.0.0.1:8090/api/livekit/token")
ROOM = os.environ.get("ROOM", "robot-002")
ROBOT_ID = os.environ.get("IDENTITY", "robot-001")


async def make_start_cmd(session, room, identity):
    """백엔드가 보낼 START 페이로드를 만든다 (토큰 발급 후 그대로 실어보냄)."""
    async with session.get(TOKEN_URL, params={"room": room, "identity": identity}) as r:
        r.raise_for_status()
        d = await r.json()
    return {"action": "START", "token": d["token"],
            "wsUrl": d.get("wsUrl") or d["url"], "room": d.get("room") or room}


class Viewer:
    """프론트 역할 — 로봇 트랙을 구독해 프레임을 센다."""

    def __init__(self, target_identity):
        self.room = rtc.Room()
        self.frames = 0
        self.tasks = []
        self.robot_present = False
        self.target = target_identity      # 이 identity 의 프레임만 센다

        @self.room.on("track_subscribed")
        def _on(track, pub, participant):
            if not isinstance(track, rtc.RemoteVideoTrack):
                return
            if participant.identity != self.target:
                print(f"    [viewer] 무시: 다른 참가자 트랙 ({participant.identity})")
                return
            self.robot_present = True
            self.tasks.append(asyncio.create_task(self._consume(track)))

        @self.room.on("participant_disconnected")
        def _off(p):
            print(f"    [viewer] 참가자 퇴장: {p.identity}")
            self.robot_present = False

    async def _consume(self, track):
        stream = rtc.VideoStream(track)
        try:
            async for _ev in stream:
                self.frames += 1
        except asyncio.CancelledError:
            pass

    async def connect(self, session):
        async with session.get(TOKEN_URL,
                               params={"room": ROOM, "identity": "viewer-test"}) as r:
            d = await r.json()
        await self.room.connect(d.get("wsUrl") or d["url"], d["token"])

    async def close(self):
        for t in self.tasks:
            t.cancel()
        await self.room.disconnect()


async def main():
    agent = ag.Agent()
    ok = True

    async with aiohttp.ClientSession() as session:
        viewer = Viewer(ROBOT_ID)
        await viewer.connect(session)
        print(f"[뷰어] room={ROOM} 접속 완료\n")

        # ---------- 1) START ----------
        cmd = await make_start_cmd(session, ROOM, ROBOT_ID)
        print(f"[1] START 전송 → room={cmd['room']} token={len(cmd['token'])}chars")
        await agent.handle(json.dumps(cmd).encode())
        await asyncio.sleep(7)
        f1 = viewer.frames
        print(f"    수신 프레임: {f1}  →  {'✅ 영상 옴' if f1 > 0 else '❌ 영상 없음'}")
        ok &= f1 > 0

        # ---------- 2) 중복 START (무시되어야) ----------
        print(f"[2] 같은 START 재전송 (무시 기대)")
        await agent.handle(json.dumps(cmd).encode())
        await asyncio.sleep(2)
        print(f"    세션 유지: {'✅' if agent.session is not None else '❌'}")
        ok &= agent.session is not None

        # ---------- 3) STOP ----------
        print("[3] STOP 전송")
        await agent.handle(b'{"action":"STOP"}')
        await asyncio.sleep(3)
        before = viewer.frames
        await asyncio.sleep(3)
        after = viewer.frames
        stopped = (after == before)
        print(f"    STOP 후 프레임 증가: {after - before}  →  "
              f"{'✅ 송출 멈춤' if stopped else '❌ 계속 옴'}")
        print(f"    세션 해제: {'✅' if agent.session is None else '❌'}")
        ok &= stopped and agent.session is None

        # ---------- 4) 재START ----------
        cmd2 = await make_start_cmd(session, ROOM, ROBOT_ID)
        print("[4] 재START 전송")
        await agent.handle(json.dumps(cmd2).encode())
        await asyncio.sleep(7)
        resumed = viewer.frames > after
        print(f"    추가 수신: {viewer.frames - after}  →  "
              f"{'✅ 재개됨' if resumed else '❌ 재개 안됨'}")
        ok &= resumed

        # ---------- 5) 잘못된 명령 ----------
        print("[5] 필드 누락 START (거부 기대)")
        await agent.handle(b'{"action":"START","room":"x"}')
        await asyncio.sleep(1)
        print("    (로그에 '필수 필드 누락' 이 보이면 정상)")

        await agent.stop()
        await viewer.close()

    print("\n" + "=" * 52)
    print(f"결과: {'✅ 전체 통과' if ok else '❌ 실패 항목 있음'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))

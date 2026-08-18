"""
AprilTag 관측을 주행 판단으로 옮기는 예제 (파이에서 실행)

apriltag_receiver 가 주는 값을 실제 제어 루프가 어떻게 읽는지 보여준다.
모터를 돌리지는 않고 "무슨 명령을 낼지"만 출력한다 — 주행 코드에 옮겨 붙일
골격이다.

실행:
    python3 apriltag_drive_example.py --fake    가짜 발행기까지 같이 띄운다
    python3 apriltag_drive_example.py           젯슨(또는 다른 창의 --fake)이 발행 중일 때

    --tag 7     따라갈 태그 번호 (기본 3)
    --stop 0.3  이 거리 안으로 들어오면 멈춘다 (m, 기본 0.30)

상태가 4개뿐이고, 그 구분이 이 코드의 핵심이다.

    LOST      수신이 끊겼다        → 정지. 마지막 태그 위치를 쓰면 안 된다
    SEARCH    수신 정상, 태그 없음  → 제자리 탐색
    APPROACH  태그가 멀다          → bearing 으로 조향하며 전진
    ALIGN     거리는 맞고 비스듬함  → yaw 를 줄이며 정면으로 맞춘다
    DOCKED    거리·정면 다 맞음     → 정지

LOST 와 SEARCH 를 합치면 안 된다. 젯슨이 죽었는데 탐색을 계속하면 차가 태그
없는 곳을 계속 돌고, 반대로 태그가 안 보일 뿐인데 정지하면 아무것도 못 한다.
"""

from __future__ import annotations

import argparse
import math
import sys
import threading
import time

from apriltag_receiver import (FAKE_TOPIC, STALE_S, TOPIC, AprilTagReceiver,
                               _fake)

# 조향 게인. bearing(deg) → 조향 명령(-1~1). 실제 차량에서 재조정할 값이다.
STEER_GAIN = 1.0 / 25.0
# 이보다 비스듬하면 정면 정렬이 필요하다고 본다 (deg).
ALIGN_YAW_TOL = 5.0
# 이보다 벗어나면 조향한다 (deg). 너무 작으면 좌우로 떤다.
STEER_DEADBAND = 1.5


def clamp(v: float, lo: float = -1.0, hi: float = 1.0) -> float:
    return max(lo, min(hi, v))


def decide(reading, tag_id: int, stop_dist: float) -> tuple[str, str]:
    """
    관측 → (상태, 명령 설명). 여기서 모터 값을 만들면 된다.

    reading.fresh 를 가장 먼저 본다. 이 판단을 뒤로 미루면 낡은 태그 위치로
    조향을 계산한 뒤에 버리게 되고, 실수로 그 값을 쓰는 경로가 생긴다.
    """
    if not reading.fresh:
        return "LOST", "정지 — 수신 끊김 (젯슨/링크 확인)"

    t = reading.tag_by_id(tag_id)
    if t is None:
        return "SEARCH", f"제자리 탐색 — #{tag_id} 안 보임"

    if t.distance is None:
        # 거리를 모르면 전진 속도를 정할 수 없다. 조향만 하고 서 있는다.
        steer = clamp((t.bearing or 0.0) * STEER_GAIN)
        return "APPROACH", f"조향 {steer:+.2f} 전진 0.00 — 거리 미제공"

    if t.distance > stop_dist:
        bearing = t.bearing
        if bearing is None and t.cx is not None:
            # bearing 이 없으면 화면 중심 오차로 대신한다. 각도가 아니라
            # 픽셀이라 게인이 다르므로 정밀 도킹에는 못 쓴다.
            bearing = (t.cx - 320.0) / 320.0 * 30.0
        bearing = bearing or 0.0
        steer = 0.0 if abs(bearing) < STEER_DEADBAND else clamp(bearing * STEER_GAIN)
        # 가까워지면 느리게. 거리 비례로 줄이고 하한을 둔다.
        speed = clamp(0.15 + 0.35 * min(1.0, (t.distance - stop_dist) / 1.0),
                      0.0, 0.5)
        return "APPROACH", f"조향 {steer:+.2f} 전진 {speed:.2f} ({t.distance:.2f}m)"

    if t.yaw is not None and abs(t.yaw) > ALIGN_YAW_TOL:
        # 거리는 다 왔는데 비스듬하다. 여기서 bearing 을 쓰면 영원히 안 맞는다 —
        # 태그를 화면 중앙에 두고도 비스듬할 수 있기 때문이다.
        turn = clamp(-t.yaw * STEER_GAIN)
        return "ALIGN", f"제자리 회전 {turn:+.2f} — 기울기 {t.yaw:+.1f}°"

    return "DOCKED", f"정지 — {t.distance:.2f}m 정면 정렬 완료"


def main() -> int:
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument("--fake", action="store_true",
                    help="가짜 발행기를 같이 띄운다 (젯슨 없이 시험)")
    ap.add_argument("--tag", type=int, default=3, help="따라갈 태그 id")
    ap.add_argument("--stop", type=float, default=0.30,
                    help="정지 거리 (m)")
    ap.add_argument("--hz", type=float, default=10.0,
                    help="가짜 발행기 주기")
    a = ap.parse_args()

    stop_evt = None
    # --fake 는 별도 토픽을 쓴다. 젯슨이 실제 토픽으로 발행 중이라 거기에 가짜를
    # 섞으면 두 스트림이 뒤엉킨다.
    topic = TOPIC
    if a.fake:
        topic = FAKE_TOPIC
        stop_evt = threading.Event()
        threading.Thread(target=_fake, args=(a.hz, stop_evt, True),
                         daemon=True).start()
        time.sleep(0.6)

    rx = AprilTagReceiver(topic=topic).start()
    for _ in range(40):                      # 연결 대기
        if rx.snapshot().connected:
            break
        time.sleep(0.05)
    if not rx.snapshot().connected:
        print("브로커에 붙지 못했다. systemctl status mosquitto 를 확인하라")
        rx.stop()
        return 1

    print(f"태그 #{a.tag} 추종, 정지거리 {a.stop:.2f}m, "
          f"로스트 판정 {STALE_S*1000:.0f}ms")
    print(f"토픽 {topic}" + ("  (가짜 — 실제 토픽 아님)" if a.fake else "  (실제)"))
    if not a.fake:
        print("발행 중인 쪽이 없으면 계속 LOST 로 나온다 — "
              "--fake 를 붙이거나 젯슨을 켜라")
    print("Ctrl+C 로 종료\n")
    print(f"{'상태':<10} 명령")
    print("-" * 62)

    last = None
    counts: dict[str, int] = {}
    try:
        while True:
            state, cmd = decide(rx.snapshot(), a.tag, a.stop)
            counts[state] = counts.get(state, 0) + 1
            # 상태가 바뀔 때만 줄을 새로 쓴다. 같은 상태는 제자리 갱신 —
            # 로그가 넘치면 전환 순간을 놓친다.
            end = "\n" if state != last else "\r"
            print(f"{state:<10} {cmd:<50s}", end=end, flush=True)
            last = state
            time.sleep(0.1)
    except KeyboardInterrupt:
        print(f"\n\n상태별 횟수 {counts}")
        print(f"수신 통계 {rx.stats}")
    finally:
        if stop_evt:
            stop_evt.set()
        rx.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())

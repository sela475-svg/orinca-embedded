"""
자율주행 — AprilTag 추종 상태 머신.

주행 흐름 (요구사항)
    SEARCH   태그가 안 보이면 제자리에서 오른쪽으로 회전하며 찾는다(최대 1회전).
             한 바퀴 돌아도 없으면 잠시 멈추고 다시 시도한다.
    APPROACH 목표 태그가 보이면 그쪽으로 간다. 좌우 편차로 조향, 거리로 속도.
    AVOID    가는 중 장애물이 있으면 오른쪽으로 살짝 피한 뒤 다시 APPROACH.
    ARRIVED  태그까지 도착 거리 안에 들어오면 정지하고 '도착'을 표시한다.
             이 지점이 관측 위치다.
    OBSERVE  관측 위치에서 제자리 회전하며 객체 탐지를 한다(한 바퀴).
    DONE     임무 완료. 정지 상태로 대기.

이 모듈은 모터를 직접 만지지 않는다. step() 이 (throttle, steer) 를 돌려주고,
호출자(livekit_agent) 가 단일 중재점에서 모드를 확인한 뒤 모터에 넣는다.
그래서 수동조종과 경쟁하지 않는다.

각도 규약 (motor.py 와 일치)
    steer > 0  → 오른쪽 회전 (left = throttle+steer, right = throttle-steer)
    tag.bearing > 0 → 태그가 화면 오른쪽 → steer 를 + 로 주면 태그를 향한다.

환경변수 (튜닝)
    AUTO_TARGET_TAG      목표 태그 id. 비우면 보이는 것 중 가장 가까운 태그.
    AUTO_THROTTLE        접근 기본 속도 (기본 0.40)
    AUTO_STEER_GAIN      bearing(도) → steer 변환 게인 (기본 0.020)
    AUTO_ARRIVE_DIST     이 거리(m) 이하면 도착 (기본 0.40)
    AUTO_SLOW_DIST       이 거리(m) 부터 감속 시작 (기본 1.00)
    SEARCH_STEER         탐색 회전 강도 (기본 0.35)
    SEARCH_TURN_SEC      제자리 360° 에 걸리는 시간(초). ★실측 보정 필요 (기본 6.0)
    SEARCH_PAUSE_SEC     한 바퀴 실패 후 멈춤 시간 (기본 3.0)
    OBSERVE_TURN_SEC     관측 회전 시간. 기본은 SEARCH_TURN_SEC 과 같다.
    OBSERVE_STEER        관측 회전 강도 (기본 0.30, 탐지 흔들림을 줄이려 느리게)
    AVOID_DIST           이 거리(m) 이내 장애물이면 우회 (기본 0.25)
    AVOID_STOP_DIST      이 거리(m) 이내면 안전 정지 (기본 0.15)
    AVOID_SEC            한 번 우회에 쓰는 시간 (기본 1.2)
    AVOID_STEER          우회 조향 강도 (기본 0.45)
    POSE_SLOW_SEC        pose 미수신 이 시간 넘으면 서행 (기본 0.5)
    POSE_STOP_SEC        pose 미수신 이 시간 넘으면 정지 (기본 1.5)
    POSE_SLOW_FACTOR     서행 시 속도 배율 (기본 0.5)
"""

import logging
import os
import time

log = logging.getLogger("pi.auto")


def _f(name, default):
    return float(os.environ.get(name, default))


TARGET_TAG = os.environ.get("AUTO_TARGET_TAG", "").strip()
TARGET_TAG_ID = int(TARGET_TAG) if TARGET_TAG else None

THROTTLE = _f("AUTO_THROTTLE", 0.40)
STEER_GAIN = _f("AUTO_STEER_GAIN", 0.020)     # deg → steer
ARRIVE_DIST = _f("AUTO_ARRIVE_DIST", 0.40)
SLOW_DIST = _f("AUTO_SLOW_DIST", 1.00)

SEARCH_STEER = _f("SEARCH_STEER", 0.35)
SEARCH_TURN_SEC = _f("SEARCH_TURN_SEC", 6.0)
SEARCH_PAUSE_SEC = _f("SEARCH_PAUSE_SEC", 3.0)

OBSERVE_TURN_SEC = _f("OBSERVE_TURN_SEC", SEARCH_TURN_SEC)
OBSERVE_STEER = _f("OBSERVE_STEER", 0.30)

AVOID_DIST = _f("AVOID_DIST", 0.25)
AVOID_STOP_DIST = _f("AVOID_STOP_DIST", 0.15)
AVOID_SEC = _f("AVOID_SEC", 1.2)
AVOID_STEER = _f("AVOID_STEER", 0.45)

POSE_SLOW_SEC = _f("POSE_SLOW_SEC", 0.5)
POSE_STOP_SEC = _f("POSE_STOP_SEC", 1.5)
POSE_SLOW_FACTOR = _f("POSE_SLOW_FACTOR", 0.5)

# 접근 중 태그가 잠깐 안 보여도 이 시간 동안은 직진을 유지한다.
# 젯슨이 한두 프레임 놓치거나 태그가 순간 가려질 때 곧바로 탐색회전으로
# 튕기면 로봇이 덜컹거리고 목표를 지나친다.
LOST_GRACE_SEC = _f("AUTO_LOST_GRACE_SEC", 0.6)


def _clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


class AutoPilot:
    """
    상태를 들고 있고, step() 마다 (throttle, steer) 를 돌려준다.

    reading   : apriltag_receiver.Reading (tags/age/fresh/connected)
    obstacle_m: 정면 장애물 거리(m). 모르면 inf.
    """

    STATES = ("SEARCH", "APPROACH", "AVOID", "ARRIVED", "OBSERVE", "DONE")

    def __init__(self, target_tag_id: int | None = TARGET_TAG_ID):
        self.target_tag_id = target_tag_id
        self.state = "SEARCH"
        self.reason = "시작"
        self.arrived_tag_id: int | None = None
        self.detail = ""

        now = time.monotonic()
        self._state_since = now
        self._search_started = now
        self._search_pause_until = 0.0
        self._avoid_until = 0.0
        self._observe_started = 0.0
        self._last_log = 0.0
        self._last_seen = 0.0      # 목표 태그를 마지막으로 본 시각
        self._last_state = None

    # ------------------------------------------------------------------
    def set_target(self, tag_id: int | None) -> None:
        """임무 변경 — 목표 태그를 바꾸고 처음부터 다시 시작한다."""
        self.target_tag_id = tag_id
        self.arrived_tag_id = None
        self._enter("SEARCH", f"목표 태그 변경 → {tag_id if tag_id is not None else '가장 가까운 태그'}")

    def reset(self) -> None:
        self.arrived_tag_id = None
        self._enter("SEARCH", "재시작")

    def _enter(self, state: str, reason: str) -> None:
        if state != self.state:
            log.info("▸ %s → %s (%s)", self.state, state, reason)
        self.state = state
        self.reason = reason
        now = time.monotonic()
        self._state_since = now
        if state == "SEARCH":
            self._search_started = now
        elif state == "OBSERVE":
            self._observe_started = now

    def _pick_tag(self, reading):
        """목표 태그를 고른다. 지정이 없으면 가장 가까운 것."""
        if self.target_tag_id is not None:
            return reading.tag_by_id(self.target_tag_id)
        return reading.nearest()

    # ------------------------------------------------------------------
    def step(self, reading, obstacle_m: float = float("inf")) -> tuple[float, float]:
        """이번 주기에 모터로 보낼 (throttle, steer). 정지는 (0,0)."""
        now = time.monotonic()

        # --- 0) 링크 상태 우선 판단 -------------------------------------
        # 태그가 안 보이는 것과, 젯슨/링크가 죽어 pose 가 안 오는 것은 다르다.
        # 후자는 눈을 감은 상태라 움직이면 위험하다.
        if not reading.connected:
            self.detail = "브로커 미연결"
            return self._hold("브로커 미연결")
        if reading.age > POSE_STOP_SEC:
            self.detail = f"pose {reading.age:.1f}s 미수신"
            return self._hold(f"pose {POSE_STOP_SEC}s 이상 미수신 — 안전 정지")

        slow = reading.age > POSE_SLOW_SEC      # 서행 판정 (정지는 아님)

        # --- 1) 안전 정지: 장애물이 너무 가까움 --------------------------
        if obstacle_m < AVOID_STOP_DIST:
            self.detail = f"장애물 {obstacle_m:.2f}m"
            return self._hold(f"장애물 {obstacle_m:.2f}m — 안전 정지")

        # --- 2) 상태별 동작 --------------------------------------------
        if self.state == "DONE":
            self.detail = (f"임무 완료 — 태그 #{self.arrived_tag_id} 관측 종료"
                           if self.arrived_tag_id is not None else "임무 완료")
            return 0.0, 0.0

        if self.state == "ARRIVED":
            # 도착 표시를 남기고 곧바로 관측 회전으로 넘어간다.
            self.detail = f"태그 #{self.arrived_tag_id} 도착 — 관측 위치"
            self._enter("OBSERVE", "관측 위치 도착 — 제자리 회전 탐지 시작")
            return 0.0, 0.0

        if self.state == "OBSERVE":
            elapsed = now - self._observe_started
            if elapsed >= OBSERVE_TURN_SEC:
                self._enter("DONE", "관측 회전 완료")
                return 0.0, 0.0
            self.detail = f"관측 회전 {elapsed:.1f}/{OBSERVE_TURN_SEC:.1f}s"
            return 0.0, OBSERVE_STEER          # 제자리 오른쪽 회전

        if self.state == "AVOID":
            if now < self._avoid_until:
                self.detail = f"우회 중 (장애물 {obstacle_m:.2f}m)"
                # 오른쪽으로 살짝 피하며 전진
                t = THROTTLE * (POSE_SLOW_FACTOR if slow else 1.0) * 0.6
                return t, AVOID_STEER
            self._enter("APPROACH", "우회 완료 — 접근 재개")

        tag = self._pick_tag(reading)

        # --- 3) 태그를 못 봤다 -------------------------------------------
        if tag is None or tag.distance is None:
            if self.state == "APPROACH":
                # 유예: 잠깐 놓친 것일 수 있으니 잠시 직진을 유지한다.
                lost_for = now - self._last_seen
                if lost_for < LOST_GRACE_SEC:
                    self.detail = f"태그 놓침 {lost_for:.2f}s — 직진 유지"
                    return THROTTLE * 0.5, 0.0
                self._enter("SEARCH", f"목표 태그를 {lost_for:.1f}s 잃음")
            return self._search(now, slow)

        self._last_seen = now

        # --- 4) 태그가 보인다 -------------------------------------------
        if self.state != "APPROACH":
            self._enter("APPROACH", f"태그 #{tag.id} 발견 ({tag.distance:.2f}m)")

        # 도착 판정
        if tag.distance <= ARRIVE_DIST:
            self.arrived_tag_id = tag.id
            log.info("🏁 도착 — 태그 #%d, %.2fm (관측 위치)", tag.id, tag.distance)
            self._enter("ARRIVED", f"태그 #{tag.id} 도착")
            return 0.0, 0.0

        # 장애물 우회 시작
        if obstacle_m < AVOID_DIST:
            self._avoid_until = now + AVOID_SEC
            self._enter("AVOID", f"장애물 {obstacle_m:.2f}m — 오른쪽으로 우회")
            return THROTTLE * 0.6, AVOID_STEER

        # 비례 제어: 조향은 bearing(없으면 tx), 속도는 거리
        if tag.bearing is not None:
            steer = _clamp(tag.bearing * STEER_GAIN)
        elif tag.tx is not None:
            steer = _clamp(tag.tx * 1.5)
        else:
            steer = 0.0

        throttle = THROTTLE
        if tag.distance < SLOW_DIST:
            # 도착 거리까지 선형 감속 (최소 40% 는 남겨 굴러가게 한다)
            span = max(SLOW_DIST - ARRIVE_DIST, 1e-3)
            throttle *= max(0.4, (tag.distance - ARRIVE_DIST) / span)
        if slow:
            throttle *= POSE_SLOW_FACTOR

        # 크게 돌아야 할 때는 속도를 줄여 회전 반경을 좁힌다
        throttle *= max(0.3, 1.0 - abs(steer))

        self.detail = (f"태그 #{tag.id} {tag.distance:.2f}m "
                       f"bearing={tag.bearing if tag.bearing is None else round(tag.bearing,1)}"
                       f"{' [서행]' if slow else ''}")
        self._log_periodic()
        return _clamp(throttle, 0.0, 1.0), steer

    # ------------------------------------------------------------------
    def _search(self, now: float, slow: bool) -> tuple[float, float]:
        """제자리에서 오른쪽으로 회전하며 태그를 찾는다."""
        if self.state != "SEARCH":
            self._enter("SEARCH", "태그 탐색")

        # 한 바퀴 실패 후 쉬는 중
        if now < self._search_pause_until:
            self.detail = f"탐색 대기 {self._search_pause_until - now:.1f}s"
            return 0.0, 0.0

        elapsed = now - self._search_started
        if elapsed >= SEARCH_TURN_SEC:
            # 360° 돌았는데 못 찾음 → 잠시 멈추고 다시
            self._search_pause_until = now + SEARCH_PAUSE_SEC
            self._search_started = now + SEARCH_PAUSE_SEC
            log.warning("한 바퀴 탐색했지만 태그 없음 — %.0f초 후 재시도", SEARCH_PAUSE_SEC)
            self.detail = "한 바퀴 탐색 실패"
            return 0.0, 0.0

        self.detail = f"탐색 회전 {elapsed:.1f}/{SEARCH_TURN_SEC:.1f}s"
        self._log_periodic()
        return 0.0, SEARCH_STEER * (POSE_SLOW_FACTOR if slow else 1.0)

    def _hold(self, reason: str) -> tuple[float, float]:
        """안전 정지. 상태는 유지한다(모드를 바꾸는 게 아니다)."""
        if self._last_state != ("HOLD", reason):
            log.warning("■ 자율 정지: %s", reason)
            self._last_state = ("HOLD", reason)
        return 0.0, 0.0

    def _log_periodic(self) -> None:
        now = time.monotonic()
        if now - self._last_log >= 2.0:
            self._last_log = now
            log.info("[%s] %s", self.state, self.detail)
        self._last_state = (self.state, self.detail)

    # ------------------------------------------------------------------
    def status(self) -> dict:
        """텔레메트리용 요약."""
        return {
            "state": self.state,
            "target_tag": self.target_tag_id,
            "arrived_tag": self.arrived_tag_id,
            "detail": self.detail,
        }

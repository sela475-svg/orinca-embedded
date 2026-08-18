"""
모터 제어 — 웹 조종 신호({throttle, steer})를 실제 바퀴 회전으로 변환한다.

핀 배치와 믹싱 공식은 기존 검증된 코드를 그대로 따른다:
    Motor_Driver_HAT_Code/Raspberry Pi/python/joystick_drive.py

안전장치 세 가지가 들어 있다.
  1) 데드맨(DEADMAN_MS)  : 조종 신호가 끊기면 자동 정지. 네트워크가 끊겼을 때
                           로봇이 계속 달리는 것을 막는다. 별도 스레드가 감시하므로
                           메인 루프가 멈춰도 동작한다.
  2) 정지 유예(STOP_GRACE_MS): 프론트가 이동 중에도 {0,0} 을 섞어 보내면 모터가
                           덜컹거린다. 최근에 이동 명령이 있었다면 짧은 시간 동안
                           0 을 무시해 부드럽게 만든다.
  3) 속도 제한(MAX_SPEED) : 기본값을 낮게 둔다. 처음 시험은 바퀴를 띄워서 할 것.

환경변수:
    MOTOR_ENABLED    1=실제 구동, 0=로그만(기본 1)
    MAX_SPEED        0.0~1.0 (기본 0.35 — 안전을 위해 낮게)
    DEADMAN_MS       신호 끊김 후 정지까지 (기본 600)
    STOP_GRACE_MS    0 을 무시하는 유예 (기본 200, 0=비활성)
    MOTOR_PINS_LEFT  기본 "5:6,12:16"   (forward:backward 쌍)
    MOTOR_PINS_RIGHT 기본 "13:19,20:26"

단독 시험 (바퀴를 띄우고!):
    ~/orincar-venv/bin/python motor.py
"""

import logging
import os
import threading
import time

log = logging.getLogger("pi.motor")

MOTOR_ENABLED = os.environ.get("MOTOR_ENABLED", "1") not in ("0", "false", "False", "")
MAX_SPEED = float(os.environ.get("MAX_SPEED", "0.35"))
DEADMAN_MS = float(os.environ.get("DEADMAN_MS", "600"))
STOP_GRACE_MS = float(os.environ.get("STOP_GRACE_MS", "200"))
PINS_LEFT = os.environ.get("MOTOR_PINS_LEFT", "5:6,12:16")
PINS_RIGHT = os.environ.get("MOTOR_PINS_RIGHT", "13:19,20:26")


def _parse_pins(spec: str) -> list[tuple[int, int]]:
    out = []
    for pair in spec.split(","):
        pair = pair.strip()
        if not pair:
            continue
        f, b = pair.split(":")
        out.append((int(f), int(b)))
    return out


class MotorController:
    """조종 신호를 바퀴로 보낸다. 스레드 안전."""

    def __init__(self):
        self._lock = threading.Lock()
        self._motors_left = []
        self._motors_right = []
        self._last_cmd = 0.0        # 마지막 명령 수신 시각 (monotonic)
        self._last_nonzero = 0.0    # 마지막 '움직이는' 명령 시각
        self._moving = False        # 현재 모터가 돌고 있는지
        self._closed = False
        self.available = False

        if not MOTOR_ENABLED:
            log.warning("MOTOR_ENABLED=0 — 모터를 구동하지 않고 로그만 남깁니다")
            return

        try:
            from gpiozero import Motor
            for f, b in _parse_pins(PINS_LEFT):
                self._motors_left.append(Motor(forward=f, backward=b))
            for f, b in _parse_pins(PINS_RIGHT):
                self._motors_right.append(Motor(forward=f, backward=b))
            self.available = True
            log.info("모터 준비 완료 — 좌 %s / 우 %s, MAX_SPEED=%.2f, "
                     "데드맨 %.0fms, 정지유예 %.0fms",
                     PINS_LEFT, PINS_RIGHT, MAX_SPEED, DEADMAN_MS, STOP_GRACE_MS)
        except Exception as e:
            log.error("모터 초기화 실패 (%s): %s — 로그만 남깁니다", type(e).__name__, e)
            log.error("  GPIO 를 다른 프로그램이 쓰고 있으면 그것을 먼저 종료하세요"
                      " (예: Thonny 에서 실행 중인 모터 스크립트)")
            self._motors_left = self._motors_right = []
            return

        # 데드맨 감시 스레드
        self._watchdog = threading.Thread(target=self._watch, daemon=True,
                                          name="motor-deadman")
        self._watchdog.start()

    # ------------------------------------------------------------------
    def drive(self, throttle: float, steer: float) -> str:
        """
        조종 신호 적용. 반환값은 로그용 설명 문자열.
        throttle: + 전진 / - 후진,  steer: + 우회전 / - 좌회전
        (joystick_drive.py 와 같은 규약: left = throttle+steer)
        """
        try:
            throttle = float(throttle or 0.0)
            steer = float(steer or 0.0)
        except (TypeError, ValueError):
            return "값이 숫자가 아님 — 무시"

        now = time.monotonic()
        with self._lock:
            self._last_cmd = now
            is_zero = (throttle == 0.0 and steer == 0.0)

            # 정지 유예: 방금 움직이던 중이면 잠깐 0 을 무시한다
            if is_zero and STOP_GRACE_MS > 0 and self._moving:
                if (now - self._last_nonzero) * 1000.0 < STOP_GRACE_MS:
                    return "정지 유예 — 무시"

            if not is_zero:
                self._last_nonzero = now

            left, right = self._mix(throttle, steer)
            self._apply(left, right)
            self._moving = not is_zero
            # 모터가 안 붙어 있으면 그 사실을 로그에 드러낸다.
            # (계산값만 찍으면 실제로 도는 것처럼 보여 진단이 어긋난다)
            suffix = "" if self.available else "  [모터 없음 — 값만 계산]"
            return f"좌={left:+.2f} 우={right:+.2f}{suffix}"

    @staticmethod
    def _mix(throttle: float, steer: float) -> tuple[float, float]:
        """joystick_drive.py 와 동일한 믹싱."""
        left = throttle + steer
        right = throttle - steer
        m = max(abs(left), abs(right), 1.0)
        return (left / m) * MAX_SPEED, (right / m) * MAX_SPEED

    def _apply(self, left: float, right: float) -> None:
        if not self.available:
            return
        left = max(-1.0, min(1.0, left))
        right = max(-1.0, min(1.0, right))
        try:
            for m in self._motors_left:
                m.value = left
            for m in self._motors_right:
                m.value = right
        except Exception as e:
            log.error("모터 출력 실패 (%s): %s", type(e).__name__, e)

    def stop(self, reason: str = "") -> None:
        with self._lock:
            self._moving = False
            if self.available:
                try:
                    for m in self._motors_left + self._motors_right:
                        m.stop()
                except Exception as e:
                    log.error("모터 정지 실패 (%s): %s", type(e).__name__, e)
        if reason:
            log.info("■ 모터 정지 (%s)", reason)

    # ------------------------------------------------------------------
    def _watch(self) -> None:
        """데드맨: 신호가 DEADMAN_MS 이상 끊기면 정지."""
        while not self._closed:
            time.sleep(0.1)
            with self._lock:
                moving = self._moving
                idle_ms = (time.monotonic() - self._last_cmd) * 1000.0
            if moving and idle_ms > DEADMAN_MS:
                log.warning("⚠ 조종 신호 %.0fms 끊김 — 데드맨 정지", idle_ms)
                self.stop()

    def close(self) -> None:
        self._closed = True
        self.stop("종료")
        for m in self._motors_left + self._motors_right:
            try:
                m.close()
            except Exception:
                pass


# 단독 시험 — 바퀴를 띄운 상태에서 실행할 것
if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(message)s",
                        datefmt="%H:%M:%S")
    mc = MotorController()
    if not mc.available:
        raise SystemExit("모터를 쓸 수 없습니다. 위 오류를 확인하세요.")

    seq = [("전진", 1, 0), ("정지", 0, 0), ("후진", -1, 0), ("정지", 0, 0),
           ("우회전", 0, 1), ("정지", 0, 0), ("좌회전", 0, -1), ("정지", 0, 0)]
    try:
        for name, t, s in seq:
            print(f"  {name}: throttle={t} steer={s} → {mc.drive(t, s)}")
            time.sleep(1.5)
        print("  데드맨 시험: 전진 후 신호 끊기 (자동 정지되어야 함)")
        mc.drive(1, 0)
        time.sleep(2.0)
    finally:
        mc.close()
        print("  종료")

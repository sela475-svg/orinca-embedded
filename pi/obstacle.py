"""
장애물 감지 (YDLIDAR X4PRO) — 정면 최소거리를 백그라운드로 갱신한다.

라이다가 없거나 초기화에 실패하면 "장애물 없음"(inf)을 계속 보고한다.
주행 자체는 계속되지만, 그 상태를 available 로 알 수 있으니 상위에서
경고를 남기거나 속도를 낮추는 판단을 할 수 있다.

환경변수:
    LIDAR_ENABLED     0 이면 아예 쓰지 않음 (기본 1)
    LIDAR_PORT        기본 /dev/ttyUSB0
    LIDAR_FRONT_DEG   정면 판정 범위 ±도 (기본 30 — 정면 장착 기준)
    LIDAR_MIN_VALID   이보다 가까운 값은 노이즈로 버림 (기본 0.15 m)
    LIDAR_MAX_VALID   이보다 먼 값은 무시 (기본 8.0 m)
"""

import logging
import math
import os
import threading
import time

log = logging.getLogger("pi.obstacle")

ENABLED = os.environ.get("LIDAR_ENABLED", "1") not in ("0", "false", "False", "")
PORT = os.environ.get("LIDAR_PORT", "/dev/ttyUSB0")
FRONT_DEG = float(os.environ.get("LIDAR_FRONT_DEG", "30"))
# 라이다를 로봇에 어떤 방향으로 붙였는지에 따라 "정면"의 각도가 0° 가 아니다.
# lidar_calibrate.py 로 실제 정면 각도를 재서 이 값에 넣는다.
FRONT_OFFSET = float(os.environ.get("LIDAR_FRONT_OFFSET_DEG", "0"))
MIN_VALID = float(os.environ.get("LIDAR_MIN_VALID", "0.15"))
MAX_VALID = float(os.environ.get("LIDAR_MAX_VALID", "8.0"))


class ObstacleSensor:
    """front_distance() 로 정면 최소거리(m)를 얻는다. 없으면 inf."""

    def __init__(self):
        self._lock = threading.Lock()
        self._dist = float("inf")
        self._updated = 0.0
        self._stop = False
        self.available = False
        self._thread = None

        if not ENABLED:
            log.info("LIDAR_ENABLED=0 — 장애물 감지를 쓰지 않습니다")
            return
        if not os.path.exists(PORT):
            log.warning("라이다 장치 없음 (%s) — 장애물 감지 없이 주행합니다", PORT)
            return
        try:
            import ydlidar  # noqa: F401
        except ImportError:
            log.warning("ydlidar 모듈 없음 — 장애물 감지 없이 주행합니다 "
                        "(YDLidar-SDK 파이썬 바인딩 설치 필요)")
            return

        self._thread = threading.Thread(target=self._worker, daemon=True,
                                        name="lidar")
        self._thread.start()

    # ------------------------------------------------------------------
    def front_distance(self) -> float:
        """정면 최소거리(m). 감지기가 없거나 값이 낡으면 inf."""
        with self._lock:
            if self._updated and (time.monotonic() - self._updated) > 1.0:
                return float("inf")      # 스캔이 멈췄다 — 판단 근거로 쓰지 않는다
            return self._dist

    def stop(self) -> None:
        self._stop = True

    # ------------------------------------------------------------------
    def _worker(self) -> None:
        import ydlidar
        try:
            ydlidar.os_init()
            laser = ydlidar.CYdLidar()
            laser.setlidaropt(ydlidar.LidarPropSerialPort, PORT)
            laser.setlidaropt(ydlidar.LidarPropSerialBaudrate, 128000)
            laser.setlidaropt(ydlidar.LidarPropLidarType, ydlidar.TYPE_TRIANGLE)
            laser.setlidaropt(ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL)
            laser.setlidaropt(ydlidar.LidarPropScanFrequency, 8.0)
            laser.setlidaropt(ydlidar.LidarPropSampleRate, 5)
            laser.setlidaropt(ydlidar.LidarPropSingleChannel, True)

            if not laser.initialize() or not laser.turnOn():
                log.error("라이다 시작 실패 — 장애물 감지 없이 주행합니다")
                return

            self.available = True
            log.info("라이다 준비 완료 (%s, 정면 %+.0f° ±%.0f°)", PORT, FRONT_OFFSET, FRONT_DEG)

            scan = ydlidar.LaserScan()
            while not self._stop and ydlidar.os_isOk():
                if laser.doProcessSimple(scan):
                    pts = [
                        p.range for p in scan.points
                        if MIN_VALID < p.range < MAX_VALID
                        # 장착 방향 보정 후 정면 판정. ±180° 로 정규화해야
                        # 정면이 ±180° 근처일 때도 올바르게 걸린다.
                        and abs((math.degrees(p.angle) - FRONT_OFFSET + 180) % 360 - 180) < FRONT_DEG
                    ]
                    with self._lock:
                        self._dist = min(pts) if pts else float("inf")
                        self._updated = time.monotonic()
                time.sleep(0.05)

            laser.turnOff()
            laser.disconnecting()
        except Exception as e:
            log.error("라이다 오류 (%s): %s — 장애물 감지 중단", type(e).__name__, e)
        finally:
            self.available = False

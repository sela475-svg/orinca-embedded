"""
라이다 실시간 점검 — 주행을 걸기 전에 이것으로 먼저 확인한다.

화면에 두 가지를 같이 보여준다.
  1) 360° 를 8개 섹터로 나눈 최소거리 — 라이다가 어느 방향을 보고 있는지
  2) 정면(±LIDAR_FRONT_DEG) 최소거리와 우회/정지 판정

확인 순서
  ① 손바닥을 라이다 정면 20~30cm 에 대본다 → 정면 칸에 거리가 잡혀야 한다.
     잡히지 않고 다른 섹터에 잡히면 장착 방향이 정면이 아니다
     → LIDAR_FRONT_OFFSET_DEG 에 그 섹터 각도를 넣는다.
  ② '전체 유효점' 이 한 자리 수면 라이다가 거의 아무것도 못 보는 상태다.
     렌즈가 막혔는지, 케이스 안에 갇혔는지, 전원이 부족한지 확인해야 한다.
     정상이면 실내에서 수백 점이 잡힌다.

사용:
    ~/orincar-venv/bin/python lidar_check.py
    LIDAR_FRONT_DEG=30 LIDAR_FRONT_OFFSET_DEG=157 ~/orincar-venv/bin/python lidar_check.py
"""

import logging
import math
import os
import sys
import time

logging.basicConfig(level=logging.WARNING, format="%(levelname)-7s %(message)s")

PORT = os.environ.get("LIDAR_PORT", "/dev/ttyUSB0")
FRONT_DEG = float(os.environ.get("LIDAR_FRONT_DEG", "30"))
FRONT_OFFSET = float(os.environ.get("LIDAR_FRONT_OFFSET_DEG", "0"))
MIN_VALID = float(os.environ.get("LIDAR_MIN_VALID", "0.15"))
MAX_VALID = float(os.environ.get("LIDAR_MAX_VALID", "8.0"))
AVOID = float(os.environ.get("AVOID_DIST", "0.25"))
STOP = float(os.environ.get("AVOID_STOP_DIST", "0.15"))

SECTORS = [(-180, -135), (-135, -90), (-90, -45), (-45, 0),
           (0, 45), (45, 90), (90, 135), (135, 180)]


def _norm(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def main() -> int:
    try:
        import ydlidar
    except ImportError:
        print("ydlidar 모듈이 없습니다. YDLidar-SDK 파이썬 바인딩을 설치하세요.")
        return 1

    print(f"포트 {PORT}   정면 {FRONT_OFFSET:+.0f}° ±{FRONT_DEG:.0f}°   "
          f"우회 {AVOID*100:.0f}cm   정지 {STOP*100:.0f}cm")
    print("손바닥을 라이다 정면 20~30cm 에 대보세요. Ctrl+C 로 종료\n")

    ydlidar.os_init()
    laser = ydlidar.CYdLidar()
    for k, v in [(ydlidar.LidarPropSerialPort, PORT),
                 (ydlidar.LidarPropSerialBaudrate, 128000),
                 (ydlidar.LidarPropLidarType, ydlidar.TYPE_TRIANGLE),
                 (ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL),
                 (ydlidar.LidarPropScanFrequency, 8.0),
                 (ydlidar.LidarPropSampleRate, 5),
                 (ydlidar.LidarPropSingleChannel, True)]:
        laser.setlidaropt(k, v)

    if not (laser.initialize() and laser.turnOn()):
        print("라이다 시작 실패 — 케이블/전원을 확인하세요.")
        return 1

    scan = ydlidar.LaserScan()
    try:
        while ydlidar.os_isOk():
            if not laser.doProcessSimple(scan):
                time.sleep(0.05)
                continue

            pts = [(math.degrees(p.angle), p.range) for p in scan.points
                   if MIN_VALID < p.range < MAX_VALID]
            front = [r for a, r in pts if abs(_norm(a - FRONT_OFFSET)) < FRONT_DEG]

            # 섹터별 최소거리
            cells = []
            for lo, hi in SECTORS:
                sec = [r for a, r in pts if lo <= _norm(a) < hi]
                cells.append(f"{min(sec)*100:4.0f}" if sec else "   ·")

            if front:
                d = min(front)
                tag = ("■정지" if d < STOP else "▲우회" if d < AVOID else "  통과")
                fd = f"{d*100:6.1f}cm"
            else:
                tag, fd = "  없음", "   ---  "

            print(f"\r  유효 {len(pts):4d}점 | 정면 {fd} {tag} | "
                  f"섹터 -180..180: {' '.join(cells)}  ",
                  end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n종료")
    finally:
        laser.turnOff()
        laser.disconnecting()
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""
라이다 정면 각도 보정 — 라이다를 어떤 방향으로 붙였는지 실측한다.

라이다의 0° 는 라이다 자신의 기준이고, 로봇의 정면과 다를 수 있다.
이 도구로 실제 정면 각도를 재서 LIDAR_FRONT_OFFSET_DEG 에 넣으면
장착 방향과 무관하게 정면 장애물을 올바르게 판단한다.

쓰는 법
    1) 실행한다
    2) 물체(손, 상자)를 로봇 '정면' 30~50cm 앞에 댄다
    3) 화면에 나오는 "가장 가까운 점의 각도"가 곧 정면 오프셋이다
    4) 그 값을 agent.env 의 LIDAR_FRONT_OFFSET_DEG 에 적는다

    ~/orincar-venv/bin/python lidar_calibrate.py
"""

import math
import os
import sys
import time

PORT = os.environ.get("LIDAR_PORT", "/dev/ttyUSB0")
MIN_VALID = float(os.environ.get("LIDAR_MIN_VALID", "0.15"))
MAX_VALID = float(os.environ.get("LIDAR_MAX_VALID", "8.0"))


def main() -> int:
    try:
        import ydlidar
    except ImportError:
        print("ydlidar 모듈이 없습니다. YDLidar-SDK 파이썬 바인딩을 빌드하세요.")
        return 1

    ydlidar.os_init()
    laser = ydlidar.CYdLidar()
    for k, v in ((ydlidar.LidarPropSerialPort, PORT),
                 (ydlidar.LidarPropSerialBaudrate, 128000),
                 (ydlidar.LidarPropLidarType, ydlidar.TYPE_TRIANGLE),
                 (ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL),
                 (ydlidar.LidarPropScanFrequency, 8.0),
                 (ydlidar.LidarPropSampleRate, 5),
                 (ydlidar.LidarPropSingleChannel, True)):
        laser.setlidaropt(k, v)

    if not laser.initialize() or not laser.turnOn():
        print("라이다 시작 실패")
        return 1

    print(f"\n포트 {PORT}  유효범위 {MIN_VALID*100:.0f}~{MAX_VALID*100:.0f}cm")
    print("물체를 로봇 '정면' 30~50cm 앞에 대세요. Ctrl+C 로 종료\n")
    print("  최근접점                     45° 섹터별 최소거리")
    print("  " + "-" * 74)

    scan = ydlidar.LaserScan()
    try:
        while ydlidar.os_isOk():
            if not laser.doProcessSimple(scan):
                time.sleep(0.05)
                continue

            pts = [(math.degrees(p.angle), p.range) for p in scan.points
                   if MIN_VALID < p.range < MAX_VALID]
            if not pts:
                print("\r  유효값 없음 — 물체를 더 가까이 대거나 반사면을 확인하세요"
                      + " " * 20, end="", flush=True)
                time.sleep(0.2)
                continue

            a, r = min(pts, key=lambda x: x[1])
            sect = []
            for lo in range(-180, 180, 45):
                s = [rr for aa, rr in pts if lo <= aa < lo + 45]
                sect.append(f"{lo:+4d}:{min(s)*100:4.0f}" if s else f"{lo:+4d}:  --")
            print(f"\r  {a:+7.1f}° {r*100:6.1f}cm ({len(pts)}점)   "
                  + " ".join(sect), end="", flush=True)
            time.sleep(0.15)
    except KeyboardInterrupt:
        print("\n\n측정한 '정면' 각도를 아래에 넣으세요:")
        print("  sed -i 's/^LIDAR_FRONT_OFFSET_DEG=.*/LIDAR_FRONT_OFFSET_DEG=<각도>/' "
              "~/robot-comms/pi/agent.env")
        print("  (없으면 그 줄을 새로 추가)")
    finally:
        laser.turnOff()
        laser.disconnecting()
    return 0


if __name__ == "__main__":
    sys.exit(main())

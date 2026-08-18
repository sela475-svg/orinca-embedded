import ydlidar
import time

ydlidar.os_init()
laser = ydlidar.CYdLidar()
laser.setlidaropt(ydlidar.LidarPropSerialPort, "/dev/ttyUSB0")
laser.setlidaropt(ydlidar.LidarPropSerialBaudrate, 128000)
laser.setlidaropt(ydlidar.LidarPropLidarType, ydlidar.TYPE_TRIANGLE)
laser.setlidaropt(ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL)
laser.setlidaropt(ydlidar.LidarPropScanFrequency, 8.0)
laser.setlidaropt(ydlidar.LidarPropSampleRate, 5)
laser.setlidaropt(ydlidar.LidarPropSingleChannel, True)

ret = laser.initialize()
if ret:
    ret = laser.turnOn()
    scan = ydlidar.LaserScan()
    try:
        while ret and ydlidar.os_isOk():
            r = laser.doProcessSimple(scan)
            if r:
                valid_points = [
                    (p.angle * 180.0 / 3.14159, p.range)
                    for p in scan.points
                    if p.range > 0.15
                ]  # 각도 제한 없음 - 360도 전체
                if valid_points:
                    closest_angle, closest_dist = min(valid_points, key=lambda x: x[1])
                    print(f"전체 최근접 -> 각도: {closest_angle:6.1f}   거리: {closest_dist:.2f} m")
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n종료 중...")
    finally:
        laser.turnOff()
        laser.disconnecting()
        print("라이다 정상 종료됨")
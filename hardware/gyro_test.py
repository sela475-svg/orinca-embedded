"""
=========================================================
 BNO055(자이로/9축 IMU) 테스트 코드
=========================================================
배선: VCC(ATX/SDA→GPIO2, LRX/SCL→GPIO3), GND, I2C핀은 GND에 같이 연결
라즈베리파이 하드웨어 I2C(GPIO2/3)가 클럭 스트레칭을 잘 지원 안 해서
초반에 값이 하나도 안 읽히면, 소프트웨어 I2C(i2c-gpio)로 바꿔야 할 수 있음
(config.txt에 dtoverlay=i2c-gpio 추가하고 그쪽 핀으로 재배선)
=========================================================
"""

import time
import board
import busio
import adafruit_bno055

# ---- 연결 확인 ----
i2c = busio.I2C(board.SCL, board.SDA)
sensor = adafruit_bno055.BNO055_I2C(i2c)

print("BNO055 연결 성공, 값 읽기 시작 (Ctrl+C로 종료)")
print("=" * 60)

try:
    while True:
        # 오일러 각도 (heading, roll, pitch) - 단위: 도
        heading, roll, pitch = sensor.euler if sensor.euler else (None, None, None)

        # 쿼터니언 (더 정밀한 자세 표현, 필요할 때만 사용)
        quat = sensor.quaternion

        # 가속도 (m/s^2), 자이로 각속도(rad/s), 지자기(uT)
        accel = sensor.acceleration
        gyro = sensor.gyro
        mag = sensor.magnetic

        # 센서 자체 캘리브레이션 상태 (0~3, 3이 최고)
        # (sys, gyro, accel, mag) 순서
        calib = sensor.calibration_status

        print(f"방향(heading/roll/pitch): {heading}, {roll}, {pitch}")
        print(f"가속도: {accel}  자이로: {gyro}  지자기: {mag}")
        print(f"캘리브레이션 상태(sys,gyro,accel,mag): {calib}")
        print(f"온도: {sensor.temperature}°C")
        print("-" * 60)

        time.sleep(0.5)

except KeyboardInterrupt:
    print("\n종료")
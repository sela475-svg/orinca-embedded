"""
=========================================================
 DHT-11 온습도 센서 테스트 코드
=========================================================
배선: VCC(3.3V) / GND / OUT → GPIO27
=========================================================
"""

import time
import board
import adafruit_dht

# GPIO27에 연결한 DHT-11 센서
dht = adafruit_dht.DHT11(board.D27)

print("DHT-11 온습도 테스트 시작 (Ctrl+C로 종료)")
print("=" * 40)

try:
    while True:
        try:
            temperature = dht.temperature
            humidity = dht.humidity
            print(f"온도: {temperature}°C   습도: {humidity}%")
        except RuntimeError as e:
            # DHT 센서는 읽기 실패가 흔해서 에러 나도 그냥 넘어가면 됨
            print(f"읽기 실패 (재시도): {e.args[0]}")

        time.sleep(2.0)  # DHT-11은 최소 1~2초 간격으로 읽어야 안정적

except KeyboardInterrupt:
    print("\n종료")
    dht.exit()
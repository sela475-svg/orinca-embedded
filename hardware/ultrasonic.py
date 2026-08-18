import RPi.GPIO as GPIO
import time

# GPIO 핀 설정 방식 선택 (BCM 핀 번호 기준)
GPIO.setmode(GPIO.BCM)
TRIG = 2
ECHO = 3

# 핀 모드 설정 (TRIG는 출력, ECHO는 입력)
GPIO.setup(TRIG, GPIO.OUT)
GPIO.setup(ECHO, GPIO.IN)

def measure_distance():
    # 1. 초음파 트리거 신호 전송
    GPIO.output(TRIG, False)
    time.sleep(0.1)                # 센서 안정화 시간 (기존 2초는 너무 길어서 0.1초로 단축)
    
    GPIO.output(TRIG, True)
    time.sleep(0.00001)            # 10us(마이크로초) 동안 High 유지
    GPIO.output(TRIG, False)

    # 2. ECHO 핀이 High(1)로 바뀔 때까지 대기하며 시작 시간 기록
    pulse_start = time.time()
    while GPIO.input(ECHO) == 0:
        pulse_start = time.time()

    # 3. ECHO 핀이 Low(0)로 떨어질 때까지 대기하며 종료 시간 기록
    pulse_end = time.time()
    while GPIO.input(ECHO) == 1:
        pulse_end = time.time()

    # 4. 거리 계산 (왕복 시간 * 소리 속도)
    pulse_duration = pulse_end - pulse_start
    distance = pulse_duration * 17150
    distance = round(distance, 2)
    
    return distance

# 메인 실행 루프
try:
    while True:
        dist = measure_distance()
        print(f"Distance: {dist} cm")
        time.sleep(1)
except KeyboardInterrupt:
    print("\nMeasurement stopped by user")
    GPIO.cleanup()
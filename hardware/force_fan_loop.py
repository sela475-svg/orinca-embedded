import time

def set_fan(level):
    with open('/sys/class/thermal/cooling_device0/cur_state', 'w') as f:
        f.write(str(level))

try:
    while True:
        set_fan(4)
        time.sleep(1)  # 1초마다 계속 4로 밀어넣기
except KeyboardInterrupt:
    print("종료")
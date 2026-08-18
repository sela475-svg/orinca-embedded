import pygame
import time
from PCA9685 import PCA9685

pwm = PCA9685(0x60, debug=False)
pwm.setPWMFreq(50)

class MotorDriver():
    def __init__(self):
        self.PWMA = 0
        self.AIN1 = 1
        self.AIN2 = 2
        self.PWMB = 5
        self.BIN1 = 3
        self.BIN2 = 4

    def MotorRun(self, motor, index, speed):
        if speed > 100:
            speed = 100
        if motor == 0:
            pwm.setDutycycle(self.PWMA, speed)
            if index == 'forward':
                pwm.setLevel(self.AIN1, 0)
                pwm.setLevel(self.AIN2, 1)
            else:
                pwm.setLevel(self.AIN1, 1)
                pwm.setLevel(self.AIN2, 0)
        else:
            pwm.setDutycycle(self.PWMB, speed)
            if index == 'forward':
                pwm.setLevel(self.BIN1, 0)
                pwm.setLevel(self.BIN2, 1)
            else:
                pwm.setLevel(self.BIN1, 1)
                pwm.setLevel(self.BIN2, 0)

    def MotorStop(self, motor):
        if motor == 0:
            pwm.setDutycycle(self.PWMA, 0)
        else:
            pwm.setDutycycle(self.PWMB, 0)


pygame.init()
pygame.joystick.init()

if pygame.joystick.get_count() == 0:
    print("게임패드가 감지되지 않았습니다.")
    exit()

joy = pygame.joystick.Joystick(0)
joy.init()
print(f"연결된 컨트롤러: {joy.get_name()}")

motor_driver = MotorDriver()
DEADZONE = 0.15
MOTOR_ID = 1  # DC 모터는 MB1/MB2(Motor B)에 연결됨

def apply_deadzone(v, dz=DEADZONE):
    return 0.0 if abs(v) < dz else v

try:
    while True:
        pygame.event.pump()
        throttle = apply_deadzone(-joy.get_axis(1))  # 왼쪽스틱 상하

        if throttle > 0:
            speed = int(throttle * 100)
            print(f"전진 {speed}")
            motor_driver.MotorRun(MOTOR_ID, 'forward', speed)
        elif throttle < 0:
            speed = int(-throttle * 100)
            print(f"후진 {speed}")
            motor_driver.MotorRun(MOTOR_ID, 'backward', speed)
        else:
            motor_driver.MotorStop(MOTOR_ID)

        time.sleep(0.05)

except KeyboardInterrupt:
    print("종료")
finally:
    motor_driver.MotorStop(MOTOR_ID)
    pygame.quit()
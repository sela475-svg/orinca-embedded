from gpiozero import Motor
import pygame
import time

left_motor1 = Motor(forward=5, backward=6)
left_motor2 = Motor(forward=12, backward=16)
right_motor1 = Motor(forward=13, backward=19)
right_motor2 = Motor(forward=20, backward=26)

pygame.init()
pygame.joystick.init()
joy = pygame.joystick.Joystick(0)
joy.init()

MAX_SPEED = 1.0
DEADZONE = 0.15

def apply_deadzone(v, dz=DEADZONE):
    return 0.0 if abs(v) < dz else v

def drive(throttle, steer):
    left = throttle + steer
    right = throttle - steer
    m = max(abs(left), abs(right), 1.0)
    left /= m
    right /= m
    left_val = left * MAX_SPEED
    right_val = right * MAX_SPEED
    left_motor1.value = left_val
    left_motor2.value = left_val
    right_motor1.value = right_val
    right_motor2.value = right_val

try:
    while True:
        pygame.event.pump()
        throttle = apply_deadzone(-joy.get_axis(4))
        steer = apply_deadzone(joy.get_axis(0))
        drive(throttle, steer)
        time.sleep(0.05)
except KeyboardInterrupt:
    for m in (left_motor1, left_motor2, right_motor1, right_motor2):
        m.stop()
    pygame.quit()
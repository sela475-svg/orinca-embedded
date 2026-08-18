# hardware — 모터/센서 단품 테스트 스크립트

`pi/` 의 운영 코드로 넘어가기 전에 부품 하나씩 확인하던 스크립트 모음이다.
`main.py` / `PCA9685.py` 는 Waveshare Motor Driver HAT 예제(`Motor_Driver_HAT_Code/Raspberry Pi/python`)에서 가져왔고,
나머지는 이 프로젝트에서 작성했다.

| 파일 | 용도 |
|---|---|
| `PCA9685.py`, `PCA96852.py` | PCA9685 PWM 드라이버 (HAT 벤더 코드) |
| `main.py` | HAT 모터 회전 기본 예제 (벤더 코드) |
| `joystick_drive.py` | gpiozero 4모터 + Xbox 패드 수동 주행 (**아래 경고 참고**) |
| `joystick_drive2.py` | PCA9685 HAT 버전 조이스틱 주행. 스로틀을 축 1로 사용 |
| `test.py` | 통합 주행: 조이스틱 + 라이다 안전정지 + AprilTag 자율 |
| `123test.py` | LiveKit 데이터채널 + 조이스틱 (라이다/자율 제외) |
| `84test.py` | 통합 주행 최종본. 라이다 > 자율 > 수동 우선순위, LiveKit 동적 토큰 |
| `lidar_test.py` | YDLIDAR X4PRO 스캔 확인 (`/dev/ttyUSB0`, 128000bps) |
| `gyro_test.py` | BNO055 9축 IMU |
| `dht_test.py` | DHT-11 온습도 (GPIO27) |
| `ultrasonic.py` | HC-SR04 초음파 거리 (TRIG=2, ECHO=3) |
| `force_fan_loop.py` | 팬을 최대 단계로 고정 (발열 시험용) |

## ⚠ 주행 전 안전 사항

**바퀴를 반드시 띄운 상태에서 먼저 돌린다.**

1. **실행 즉시 전속 전진** — `joystick_drive.py` 는 축 4의 마지막 값을 그대로 읽는다.
   스틱이 중앙으로 돌아오지 않은 채 `-32767` 에 남아 있으면 `throttle = +1.0` 이 되고
   `MAX_SPEED = 1.0` 이라 스틱을 만지기도 전에 좌우 +1.000 이 나간다. 3회 재현 확인.
   반대 방향(`+32767`)이면 전속 후진이다. 시험용 `MAX_SPEED` 는 0.3 이하로 둘 것.
2. **왼쪽 스틱 고장** — 이 파이에 물린 Xbox 360 유선 패드(`045e:028e`)는 축 0·축 1 이벤트를
   전혀 보내지 않는다(45초 창 편차 0.000, 오른쪽 스틱은 같은 창에서 29건).
   `joystick_drive.py` 는 조향을 축 0에 묶어놓아 조향이 구조적으로 들어올 수 없고,
   결과적으로 `left == right` 인 직진만 가능하다. 좌우 대칭 출력은 정상이 아니라 이 고장의 증상이다.
   → 살아있는 축 3(오른쪽 스틱 X)에 다시 묶거나 패드를 교체한다.
3. **GPIO 점유 충돌** — 핀 5:6, 12:16(좌) / 13:19, 20:26(우)은 `robot-livekit-agent` 서비스가
   `MOTOR_ENABLED=1` 로 이미 잡고 있다. 먼저 멈추지 않으면 pin-in-use 로 죽는다.
   `Restart=always` 라서 `kill` 로는 안 되고 서비스를 내려야 한다.

   ```bash
   sudo systemctl stop robot-livekit-agent.service
   ```

4. **정지는 반드시 SIGINT** — 평범한 `kill`(SIGTERM)은 `except KeyboardInterrupt` 정지 핸들러를
   건너뛰어 모터가 마지막 출력 상태로 남는다. `kill -INT <pid>` 를 쓴다.

# 🦌 Orinca — 야생동물 관측 자율주행 로봇 (임베디드 파트)

![Python](https://img.shields.io/badge/-Python-3776AB?style=flat-square&logo=python&logoColor=white)
![Raspberry Pi](https://img.shields.io/badge/-Raspberry_Pi_5-A22846?style=flat-square&logo=raspberrypi&logoColor=white)
![Jetson](https://img.shields.io/badge/-Jetson_Orin_Nano-76B900?style=flat-square&logo=nvidia&logoColor=white)
![MQTT](https://img.shields.io/badge/-MQTT-660066?style=flat-square&logo=mqtt&logoColor=white)
![WebRTC](https://img.shields.io/badge/-LiveKit_WebRTC-333333?style=flat-square&logo=webrtc&logoColor=white)
![AWS IoT](https://img.shields.io/badge/-AWS_IoT_Core-FF9900?style=flat-square&logo=amazonaws&logoColor=white)
![3D Printing](https://img.shields.io/badge/-3D_Printing-FF6B00?style=flat-square)

> SSAFY 15기 팀 프로젝트 **오린카(Orinca)** 에서 제가 담당한 **임베디드(라즈베리파이) 파트**만 정리한 저장소입니다.
> 전체 프로젝트는 Jetson Orin Nano(AI 추론) + Raspberry Pi 5(하드웨어 제어)를 이원화한 구조로, 젯슨이 카메라로 AprilTag·관측 대상을 탐지하면 파이가 이를 받아 실제 주행·영상 송출·센서 제어를 수행합니다.

## 실제 로봇 사진

![포트폴리오 속 오린카 무한궤도 로봇 실물](./orinca-service.png)

## 담당 역할

- 🔧 **하드웨어**: 3D 프린터로 탱크(궤도)형 차체를 직접 설계·출력. N20 모터 토크·접지력에 맞춰 인필/벽 두께/패턴 등 출력 설정을 반복 튜닝하고, PCA9685 기반 4모터 구동계·라이다·IMU·초음파 센서를 조립해 통합
- 📡 **영상 송출 + 원격 조종**: AWS IoT Core MQTT로 LiveKit 토큰을 수신해 카메라를 publish, 데이터채널 주행신호를 모터로 전달하는 파이프라인 구현
- 🛡️ **안전장치 설계**: 조종 신호 유실 시 자동 정지하는 데드맨 워치독, 순간적 0값을 걸러내는 정지 유예 로직 직접 설계
- 🧭 **자율주행 상태 머신**: AprilTag 추종 6단계 상태 머신(`SEARCH → APPROACH → AVOID → ARRIVED → OBSERVE → DONE`) 설계, 라이다 기반 장애물 회피 구현
- 📥 **감지 이벤트 수집**: 젯슨 YOLO 탐지 결과를 HTTP로 수신해 store-and-forward 방식으로 서버까지 무손실 전송

아래는 이 저장소(파이 담당분)에 대한 상세 기술 문서입니다.

---

# wAIld scope — 라즈베리파이 통신 · 주행 코드

자율주행 로봇의 **파이 담당분** 전체. 라즈베리파이 위에 흩어져 있던 코드를 한 저장소로 모은 것이다.

크게 네 갈래다.

- **영상 송출 + 원격 조종** — 백엔드가 MQTT 로 LiveKit 토큰을 실어 보내면 파이가 접속해 카메라를 publish 하고, 웹에서 온 주행 신호로 모터를 돌린다.
- **자율주행** — 젯슨이 로컬 MQTT 로 뿌리는 AprilTag 포즈를 따라가고, 라이다로 장애물 앞에서 멈춘다.
- **감지 이벤트 수집** — 젯슨의 YOLO 탐지 결과를 HTTP 로 받아 디스크 큐에 쌓고 수집 서버로 재시도 전송한다.
- **하드웨어 브링업** — 모터 HAT · 조이스틱 · 라이다 · IMU · 초음파 단품 테스트.

---

## 1. 폴더 구성

```
waildscope-pi/
├── pi/           ★ 파이에서 실제로 돌아가는 통신·주행 코어
├── server/       LiveKit 토큰 발급 API (Spring Boot). 검증용 로컬 서버
├── web/          관제 뷰어 (정적 HTML, livekit-client CDN)
├── jetson/       젯슨 쪽 참고 구현 (AprilTag 발행) — 운영은 별도 팀 레포
├── tools/        백엔드 시뮬레이터 · MQTT 진단
├── tests/        브라우저 없이 도는 왕복 검증
├── detection/    젯슨 감지 이벤트 HTTP 수집 + store-and-forward 전송
├── deploy/       systemd 유닛 · mosquitto 설정 · 설치 스크립트
├── docs/         프론트/백엔드/젯슨 인수인계 문서
└── hardware/     모터·센서 단품 테스트 (안전 경고는 hardware/README.md)
```

### `pi/` — 코어

| 파일 | 역할 |
|---|---|
| `livekit_agent.py` | **메인 프로세스.** MQTT START/STOP 수신 → LiveKit 접속 → 카메라 publish → 데이터채널 주행신호 → 모터. 자율주행 루프도 여기서 돈다 |
| `camera_source.py` | 카메라 추상화. `CAM_SRC=test\|v4l2\|gst\|libcamera` |
| `motor.py` | 4모터 구동 + 데드맨 워치독 |
| `apriltag_receiver.py` | 젯슨 AprilTag MQTT 구독. `--log` / `--sniff` / `--fake` 모드 |
| `autonomous.py` | 태그 추종 상태기계 (SEARCH → APPROACH → ARRIVED, 중간에 AVOID) |
| `obstacle.py` | 라이다 전방 섹터 판정 |
| `lidar_check.py` | 라이다 연결·스캔 확인 |
| `lidar_calibrate.py` | 전방 0° 오프셋 실측 (`LIDAR_FRONT_OFFSET_DEG` 를 여기서 구한다) |
| `livekit_publisher.py` | 토큰 API 를 직접 호출하는 초기 publisher. agent 이전 버전 |
| `apriltag_drive_example.py` | 수신값으로 주행 판단만 하는 최소 예제 |
| `ctl.sh` | 로컬에서 자율 on/off, E-STOP, 미션 태그 지정, 상태·로그 확인 |
| `run.sh` | publisher 수동 실행 래퍼 |

---

## 2. 기기 구성

| 기기 | 주소 | 역할 |
|---|---|---|
| 라즈베리파이 5 (Debian trixie) | wlan `192.168.100.224` / eth `192.168.50.1` | 이 저장소의 모든 코드. 영상 송출, 모터, 수집 |
| 젯슨 (NVIDIA) | `ssafy@192.168.50.2` (이더넷 직결) | USB 카메라 + YOLO, AprilTag 검출 |
| 백엔드 / 프론트 | 팀 레포 | MQTT 로 토큰 송출, 웹 관제 |

파이와 젯슨은 이더넷 직결이다(RTT 0.48ms). eth0 프로파일이 `direct` / `jetson-link` 두 개 있고 둘 다 `192.168.50.1/24`, autoconnect 다.

---

## 3. 통신 규약 (2026-08-04 전 구간 실측 검증)

### 3-1. 영상 송출 제어 — AWS IoT Core MQTT

백엔드가 **토큰까지 실어서** 송출을 켠다. 파이는 토큰 서버를 두지 않는다.

```jsonc
// 토픽 robot/JIRI-CAM-01/stream  (QoS 1)
{"action":"START","token":"eyJ...","wsUrl":"wss://...","room":"JIRI-CAM-01"}
{"action":"STOP"}
```

| 항목 | 값 |
|---|---|
| 엔드포인트 | `iot.waildscope.site` (→ `a2dmikcmgxbpas-ats.iot.ap-northeast-2.amazonaws.com`) |
| 검증 | Amazon Root CA 1 |
| client_id | `JIRI-CAM-01` |
| 토픽 | `robot/JIRI-CAM-01/stream` |
| LiveKit room | `JIRI-CAM-01` |
| 파이 identity | `JIRI-CAM-01-drive` |
| 젯슨 identity | `JIRI-CAM-01-vision` |

> **토픽·룸은 robotUid 가 아니라 device/client ID 기준이다.** 이걸 헷갈리면 조용히 실패한다.

**연결이 안 될 때 의심할 두 가지** (AWS IoT 정책 자체는 정상이었다):
1. client_id 가 `JIRI-CAM-01` 이 아니면 `iot:Connect` 가 거부된다.
2. 권한 없는 토픽을 구독하면 **SUBACK 없이 연결을 끊는다.** 권한 부족과 토픽 오타의 증상이 똑같으니 토픽부터 확인할 것.

**identity 규칙**: 백엔드 `DeviceType.identityOf` → 파이 `-drive`, 젯슨 `-vision`.
프론트 `RobotVideoPlayer.tsx` 가 이 identity 로 필터하고 `autoSubscribe:false` 를 쓰므로,
identity 가 어긋나면 화면이 비면서 **콘솔에 트랙 로그조차 안 남는다.** 이게 진단의 핵심 단서다.

### 3-2. AprilTag 주행 — 파이 로컬 MQTT

제어 루프에는 AWS IoT 를 쓸 수 없다(지연 + client_id 정책). 파이가 mosquitto 를 직접 띄운다.

| 항목 | 값 |
|---|---|
| 브로커 | 파이 `0.0.0.0:1883`, 익명 허용 (`deploy/mosquitto-robot.conf`) |
| 토픽 | `robot/control/apriltag` |
| 주기 | 약 14.4 Hz |
| QoS | 0 (최신값 1칸 + 도착시각 기준 staleness) |

```jsonc
{"timestamp": 1754..., "detected": false}
{"timestamp": 1754..., "detected": true, "tag_id": 1, "x": -0.0376, "z": 0.2908, "yaw": 15.696}
```

배열이 아니라 **`detected` 불리언 + 평평한 필드**다. `bearing`·`cx`·`cy`·`ty`·`decision_margin`·`seq` 는 **오지 않으므로** 파이가 `atan2(x, z)` 로 bearing 을 유도한다. 실데이터 226건 재생으로 주행 판단까지 검증했다(APPROACH 153회).

`--fake` / `--demo` 는 반드시 `FAKE_TOPIC`(기본 `<TOPIC>-fake`)을 쓴다. 실제 토픽에 가짜를 섞으면 젯슨 스트림과 뒤엉켜 어느 값이 어디서 왔는지 알 수 없어진다.

### 3-3. 로컬 제어 — `ctl.sh`

파이는 자기 자신에게 AWS IoT 로 명령을 보낼 수 없다(같은 client_id 를 쓰면 에이전트 연결이 끊긴다). 그래서 로컬 브로커 `robot/local/cmd` 를 쓴다.

```bash
./pi/ctl.sh auto        # 자율주행 시작
./pi/ctl.sh manual      # 중지 (수동 대기)
./pi/ctl.sh estop       # 비상정지  /  clear 로 해제
./pi/ctl.sh mission 7   # 목표 태그 지정 (인자 없으면 해제)
./pi/ctl.sh status      # 서비스·모드·모터 출력 요약
./pi/ctl.sh log         # 실시간 로그
```

### 3-4. 감지 이벤트 — HTTP

젯슨 → 파이 `POST http://192.168.50.1:8080/v1/detection-events`.
`detection/detection_ingest.py` 가 받아 디스크 큐에 쌓고, 멱등키 + 무한 재시도로 수집 서버에 올린다.

---

## 4. 실행

### 4-0. 사전 준비

```bash
# 파이썬 (paho-mqtt·livekit 은 시스템 python3 에 없다 — orincar-venv 를 쓴다)
~/orincar-venv/bin/pip install -r pi/requirements.txt paho-mqtt

# 로컬 MQTT 브로커
sudo apt-get install -y mosquitto mosquitto-clients
sudo cp deploy/mosquitto-robot.conf /etc/mosquitto/conf.d/robot.conf
sudo systemctl restart mosquitto

# 서버 빌드용 JDK (trixie 에는 openjdk-17 이 없다 → 21)
sudo apt-get install -y openjdk-21-jdk
```

### 4-1. 설정 파일 채우기

`.example` 만 커밋되어 있다. 복사해서 실제 값을 넣는다. **`.gitignore` 가 실 파일을 막고 있으니 절대 풀지 말 것.**

```bash
cp pi/agent.env.example      pi/agent.env        # 메인 에이전트 (systemd EnvironmentFile)
cp pi/apriltag.env.example   pi/apriltag.env     # AprilTag 수신기
cp pi/.env.example           pi/.env             # 구 publisher 용
cp server/.env.example       server/.env         # LiveKit API 키/시크릿
cp detection/site.example.json detection/site.json
```

AWS IoT 인증서(`AmazonRootCA1.pem`, `iot-certificate.pem.crt`, `iot-private.pem.key`)는 `pi/certs/` 에 따로 넣는다. **저장소에는 없다.**

### 4-2. 서비스로 상시 구동 (운영)

```bash
sudo cp deploy/robot-livekit-agent.service deploy/robot-apriltag.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now robot-livekit-agent robot-apriltag
journalctl -u robot-livekit-agent -f
```

| 유닛 | 내용 |
|---|---|
| `robot-livekit-agent.service` | 메인. MQTT START/STOP 구동 카메라 publish + 모터 |
| `robot-apriltag.service` | AprilTag 수신기(`--log` 모드). mosquitto 이후 기동 |
| `waildscope-detection.service` | 감지 이벤트 수집 |
| `robot-livekit-publisher/token/web-viewer.service` | 초기 검증 구성. 지금은 agent 로 대체됨 |

### 4-3. 손으로 돌려보기 (검증)

```bash
# 1) 토큰 서버
cd server && ./run.sh
curl "http://127.0.0.1:8090/api/livekit/healthz"

# 2) 웹 뷰어
cd web && python3 -m http.server 8000     # 브라우저에서 http://<파이IP>:8000

# 3) 백엔드 흉내 — START/STOP 을 직접 쏜다
~/orincar-venv/bin/python tools/mqtt_send.py START
~/orincar-venv/bin/python tools/mqtt_check.py      # 연결·권한 진단

# 4) 브라우저 없이 왕복 검증
~/orincar-venv/bin/python tests/web_sim.py
~/orincar-venv/bin/python tests/agent_start_stop.py

# 5) 젯슨이 뭘 보내는지 그대로 보기
~/orincar-venv/bin/python pi/apriltag_receiver.py --sniff
```

---

## 5. 알려진 문제 · 주의점

### 안전

**주행 코드를 처음 돌릴 때는 반드시 바퀴를 띄운다.** 조이스틱 드라이버의 시작 서지와 패드 고장은 [`hardware/README.md`](hardware/README.md) 에 정리했다. 모터 GPIO 는 `robot-livekit-agent` 가 점유하므로 수동 스크립트를 돌리려면 서비스를 먼저 내려야 한다.

### 미해결

- **프론트 뷰어 토큰에 `canPublishData=false`** → 웹에서 주행 신호를 보낼 수 없다. 백엔드 수정 필요.
- **젯슨 `yaw` 미검증** — `jetson/apriltag_publisher.py` 는 참고용이다. 정면 평평한 태그를 옆으로 옮기면 ±22°, solvePnP IPPE_SQUARE 재투영오차 6.75px 가 남는다. 거리·bearing 은 검증됨.
- **크로스레포 불일치** — 젯슨 wildlife README 는 `POST /crops`, `PI_HOST=192.168.10.1`, `robot/edge/observation` 을 전제하는데 파이는 `/v1/detection-events` 뿐이고 IP 는 `192.168.50.1`, observation 구독자가 없다.
- **젯슨 정차 게이트**가 파이의 차량상태 신호를 필요로 하는데 채널이 아직 정해지지 않았다. 같은 로컬 브로커에 파이가 발행하는 게 자연스럽다.
- 파이에 남아 있던 `apriltag.env` 실파일이 `APRILTAG_TOPIC=robot/edge/apriltag` 로 **낡은 값**이었다. 정본은 `robot/control/apriltag` 이고 `.example` 쪽이 맞다. 배포 시 확인할 것.

### 환경

- trixie 에는 openjdk-17 이 없다 → **openjdk-21** (`build.gradle` toolchain 21).
- pip 로 설치한 opencv 에는 GStreamer 가 없다. libcamera/gst 경로를 쓰려면 apt `python3-opencv` 가 필요하다. USB 카메라는 pip cv2 의 V4L2 로 충분하다.
- CSI 카메라(ov5647)는 리본 접촉 불량 이력이 있다. 증상은 fps 급락과 `Camera frontend has timed out`. 재점검 후 정상화(6초에 110프레임).
- RTC 배터리가 없어 부팅 직후엔 저장된 옛 시각으로 돌다가 NTP 동기화 시 시계가 점프한다. 그래서 `systemctl show ActiveEnterTimestamp` 가 `uptime -s` 보다 과거로 찍히고, 그 순간 MQTT 가 한 번 끊겼다 재연결된다. **정상이다.**
- 카메라에 태그가 없으면 `자율 정지: pose 미수신` 경고가 반복된다. `AUTO_ARMED=0` 이면 애초에 무장 안 된 상태다.

---

## 6. 담당 경계

이 저장소는 **파이 수신·주행 담당분**이다. 젯슨의 AprilTag 검출·발행은 `apriltag-navigation` 팀 몫이라 손대지 않는다. 계약 내용은 [`docs/JETSON_APRILTAG_CONTRACT.md`](docs/JETSON_APRILTAG_CONTRACT.md) 로 넘겼다.

- [`docs/FRONTEND_HANDOFF.md`](docs/FRONTEND_HANDOFF.md) — 영상 구독 + 주행신호 전송 연동
- [`docs/BACKEND_HANDOFF.md`](docs/BACKEND_HANDOFF.md) — LiveKit 토큰 발급 통합 + 운영 보안
- [`docs/AUTO_MODE_FRONTEND.md`](docs/AUTO_MODE_FRONTEND.md) — 자율주행 모드 UI 연동
- [`docs/JETSON_APRILTAG_CONTRACT.md`](docs/JETSON_APRILTAG_CONTRACT.md) — AprilTag wire format 계약

---

## 7. 라이선스 / 출처

`hardware/PCA9685.py`, `hardware/PCA96852.py`, `hardware/main.py` 는 Waveshare Motor Driver HAT 예제 코드에서 가져왔다. 나머지는 이 프로젝트에서 작성했다.

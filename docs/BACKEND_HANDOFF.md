# 백엔드 인수인계 — LiveKit 토큰 발급 API

프론트/로봇이 LiveKit 에 접속하려면 **서버가 서명한 JWT(access token)** 가 필요합니다.
이 문서는 그 발급 API 스펙과, 기존 Spring Boot 서버로 통합하는 방법입니다.
검증 완료된 참조 구현: [`server/`](../server) (Spring Boot 3.3 / Java 21, 단독 실행 가능).

---

## 1. 왜 필요한가
- LiveKit 은 **API Secret 으로 서명한 JWT** 로만 룸 접속을 허용합니다.
- **Secret 은 절대 클라이언트에 노출하면 안 됩니다.** 그래서 서버가 요청을 받아 토큰만 내려줍니다.
- 토큰 안에 "어떤 룸에, 무엇을 할 수 있는지(grant)" 가 들어갑니다.

---

## 1-b. 전송 경로 경계 (공통 아키텍처 v4, 2026-08-02 전환)

**제어 명령(cmd)만 LiveKit 으로 이동, 나머지는 MQTT(AWS IoT Core) 유지.**

| 전송 | 무엇을 | 방향 · 형식 |
|---|---|---|
| LiveKit | 실시간 영상 | 파이 `pi-01` → 웹 (video track) |
| LiveKit | 주행 제어 `cmd` | 웹 → 파이 · data 채널 `{linear,angular}` |
| MQTT | 스트림 제어 (**토큰 전달**) | `robot/{uid}/stream` · 백엔드 → 라파 · QoS 1 |
| MQTT | 센서 · AprilTag 등 | 라파 → 백엔드 (기존 유지) |

### ⭐ START 페이로드 — 백엔드가 토큰까지 실어 보낸다

파이는 **자체 토큰 서버를 두지 않습니다.** 백엔드가 발급한 토큰을 MQTT 로 그대로 받아 접속합니다.

```jsonc
// 발행: robot/{uid}/stream   QoS 1
{
  "action": "START",
  "token":  "eyJhbGciOiJIUzI1NiJ9...",   // 백엔드가 서명한 LiveKit JWT
  "wsUrl":  "wss://<프로젝트>.livekit.cloud",
  "room":   "robot-001"
}
{ "action": "STOP" }
```

| 필드 | 필수 | 설명 |
|---|---|---|
| `action` | ✅ | `START` \| `STOP` |
| `token` | START 시 ✅ | 로봇용 JWT — `identity`=로봇ID, `canPublish=true` 로 발급 |
| `wsUrl` | START 시 ✅ | LiveKit 프로젝트 WS URL (`url`/`livekitUrl` 도 허용) |
| `room` | START 시 ✅ | 접속할 룸 (`roomName` 도 허용) |

**파이 구현 동작(검증 완료)**
- `START` → 받은 토큰으로 룸 접속 후 카메라 publish
- **중복 `START`**(같은 token·wsUrl·room) → 무시. 값이 다르면 기존 세션 정리 후 재접속
- `STOP` → 룸 해제 + 카메라 반납. MQTT 는 계속 대기해 다음 `START` 즉시 처리
- 필수 필드 누락 → 거부 + 에러 로그

**주의**: 토큰 TTL 이 지나면 재접속이 실패합니다. 장시간 송출 시 TTL 을 충분히 주거나, 백엔드가 새 토큰으로 `START` 를 다시 발행하면 파이가 재접속합니다.

구현: [`pi/livekit_agent.py`](../pi/livekit_agent.py) · 검증: [`tests/agent_start_stop.py`](../tests/agent_start_stop.py)

---

## 2. API 스펙

### 토큰 발급
```
POST /api/livekit/token
Content-Type: application/json
{ "roomName": "robot-room", "identity": "web-abc123" }
```
브라우저 테스트용 GET 도 지원:
```
GET /api/livekit/token?roomName=robot-room&identity=web-abc123
```

**응답 200**
```json
{
  "token": "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9...",
  "url":   "wss://<프로젝트>.livekit.cloud",
  "roomName": "robot-room",
  "identity": "web-abc123"
}
```
| 필드 | 설명 |
|---|---|
| `token` | LiveKit 접속 JWT (클라이언트가 `room.connect(url, token)` 에 사용) |
| `url` | LiveKit 프로젝트 WS URL (환경변수 `LIVEKIT_URL`) |

**에러**
- `400` roomName/identity 누락
- `500` 서버에 LiveKit 자격증명 미설정

### 헬스체크
```
GET /api/livekit/healthz   →  200 "ok"  /  503 "livekit credentials missing"
```

### 발급되는 JWT 클레임 (참고)
```json
{
  "iss": "<API_KEY>", "sub": "web-abc123", "name": "web-abc123",
  "exp": 1785753693,
  "video": {
    "roomJoin": true, "room": "robot-room",
    "canPublish": true, "canSubscribe": true, "canPublishData": true
  }
}
```

---

## 3. 의존성 & 핵심 코드

**Gradle**
```groovy
implementation 'io.livekit:livekit-server:0.14.0'   // Kotlin/Java 서버 SDK
```

**토큰 생성 (grant 클래스는 모두 `io.livekit.server` 패키지)**
```java
import io.livekit.server.*;   // AccessToken, RoomJoin, RoomName, CanPublish, CanSubscribe, CanPublishData

AccessToken token = new AccessToken(apiKey, apiSecret);
token.setName(identity);
token.setIdentity(identity);
token.setTtl(6 * 60 * 60 * 1000L);   // ttl 은 밀리초
token.addGrants(
    new RoomJoin(true),
    new RoomName(roomName),
    new CanPublish(true),      // 파이=영상 publish, 웹=data publish
    new CanSubscribe(true),
    new CanPublishData(true)   // 웹→파이 주행신호
);
String jwt = token.toJwt();
```
전체 컨트롤러/설정: [`server/src/main/java/com/robot/token/`](../server/src/main/java/com/robot/token)
- `TokenController.java` — 위 엔드포인트
- `LiveKitProperties.java` — 설정 바인딩
- `WebConfig.java` — CORS

---

## 4. 설정 (환경변수)

`application.yml` 이 아래 환경변수를 읽습니다. **자격증명은 코드/깃에 넣지 말 것.**

| 환경변수 | 예시 | 비고 |
|---|---|---|
| `LIVEKIT_URL` | `wss://xxx.livekit.cloud` | 클라이언트에도 내려감(비밀 아님) |
| `LIVEKIT_API_KEY` | `API...` | LiveKit Cloud → Settings → Keys |
| `LIVEKIT_API_SECRET` | `***` | **비밀. 서버에만.** |
| `LIVEKIT_TOKEN_TTL` | `21600` | 토큰 유효(초), 기본 6h |
| `SERVER_PORT` | `8090` | |
| `WEB_CORS_ORIGINS` | `https://dashboard.example.com` | 대시보드 오리진 |

값은 LiveKit Cloud 대시보드 → 프로젝트 → **Settings → Keys** 에서 발급.

---

## 5. 실행 & 확인 (참조 서버 단독 실행)
```bash
cd server
cp .env.example .env        # 자격증명 채우기
./run.sh                    # = 환경변수 로드 후 ./gradlew bootRun
# 또는 빌드 산출물:  java -jar build/libs/livekit-token-server-0.0.1.jar

curl http://localhost:8090/api/livekit/healthz          # ok
curl "http://localhost:8090/api/livekit/token?roomName=robot-room&identity=web-1"
```

---

## 6. 기존 서버로 통합할 때

두 가지 방법:
1. **코드 이식**: `TokenController` / `LiveKitProperties` / `WebConfig` 3개 클래스와 `livekit-server` 의존성을 기존 프로젝트에 복사. `application.yml` 의 `livekit.*` 블록 추가.
2. **별도 서비스 유지**: 이 서버를 그대로 토큰 마이크로서비스로 띄우고 게이트웨이/프록시로 라우팅.

---

## 7. ⚠️ 운영(프로덕션) 보안 권장

현재 참조 구현은 **개발용**이라 인증이 없습니다. 운영 전 반드시:

- **토큰 엔드포인트 인증 필수화**: 로그인/세션이 검증된 사용자만 토큰을 받도록. 미인증자에게 발급 금지.
- **identity 를 서버에서 결정**: 클라이언트가 보낸 identity 를 그대로 쓰지 말고, **인증된 사용자 ID 기반**으로 서버가 발급(사칭·중복 방지).
- **grant 최소화**: 뷰어(웹)는 보통 `canPublish=false` 로 충분(영상은 구독만, 주행신호는 `canPublishData=true`). 로봇만 `canPublish=true`. → 역할별로 grant 를 분리 발급 권장.
- **room 스코프 제한**: 사용자가 접근 가능한 room 만 허용.
- **CORS 축소**: `*` 금지, 대시보드 오리진만 허용.
- **TTL 축소 + 갱신**: 짧게 발급하고 재발급 엔드포인트 제공.
- **Secret 관리**: 환경변수/시크릿 매니저. 로그·리포지토리 노출 금지.

> 예: 역할 파라미터를 받아 `role=robot` 이면 canPublish, `role=viewer` 면 canSubscribe+canPublishData 만 주도록 컨트롤러를 확장하면 됩니다.

---

## 8. 규약 요약 (프론트/로봇과 공유)

| 항목 | 값 |
|---|---|
| 룸 | `robot-room` (로봇 1대. 확장 시 `robot-<id>`) |
| 로봇 identity | `pi-01` (video publish) |
| 웹 identity | `web-<고유값>` |
| data 채널 주행신호 | `{ "linear": number, "angular": number }` (UTF-8 JSON) |
| 토큰 API | `GET/POST /api/livekit/token` → `{token,url,roomName,identity}` |

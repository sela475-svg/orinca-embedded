# 프론트엔드 인수인계 — LiveKit 로봇 관제 연동

관제 대시보드에서 **① 로봇(파이) 카메라 영상 구독 재생** + **② 주행신호 전송(data 채널)** 을 붙이기 위한 문서입니다.
검증 완료된 참조 구현: [`web/index.html`](../web/index.html) (바닐라 JS, 그대로 열어서 동작 확인 가능).

---

## 1. 전체 그림

```
[파이 로봇]  --(video publish)-->  [LiveKit Cloud]  --(subscribe)-->  [웹 대시보드]
   pi-01          카메라 트랙            robot-room         영상 렌더
      ^                                                          |
      +----------------(data: 주행신호 JSON)---------------------+
```

- 파이는 identity **`pi-01`** 로 접속해 카메라 트랙(source=`camera`)을 publish 합니다.
- 웹은 같은 룸(**`robot-room`**)에 접속해 `pi-01` 의 비디오를 구독하고, data 채널로 주행신호를 보냅니다.
- 파이는 받은 주행신호를 파싱합니다(현재는 로그, 이후 모터 제어).

> **전송 경로 경계 (공통 아키텍처 v4)**: 프론트가 다루는 것은 **LiveKit 뿐**입니다 — 영상 구독 + 주행 제어 `cmd`(data 채널). 스트림 START/STOP·센서 텔레메트리 등은 **MQTT(AWS IoT Core)** 로 백엔드/로봇이 처리하므로 프론트 관심사가 아닙니다.

---

## 2. 준비물

```bash
npm install livekit-client
```
> CDN 도 가능: `import { Room, RoomEvent, Track } from 'https://cdn.jsdelivr.net/npm/livekit-client@2/dist/livekit-client.esm.mjs'`
> 현재 참조 구현은 livekit-client **v2** 기준입니다.

---

## 3. 접속 절차

### 3-1. 토큰 발급 (백엔드 호출)
LiveKit 접속에는 서버가 발급한 JWT 가 필요합니다. 백엔드 토큰 API 를 호출하세요.

**요청**
```
GET  {API_BASE}/api/livekit/token?roomName=robot-room&identity=web-<고유값>
# 또는
POST {API_BASE}/api/livekit/token
Content-Type: application/json
{ "roomName": "robot-room", "identity": "web-<고유값>" }
```

**응답**
```json
{
  "token": "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9...",
  "url":   "wss://<프로젝트>.livekit.cloud",
  "roomName": "robot-room",
  "identity": "web-<고유값>"
}
```
- `url`, `token` 두 개를 그대로 `room.connect(url, token)` 에 씁니다.
- **`identity` 는 탭/사용자마다 고유해야 합니다.** 같은 identity 로 두 곳이 접속하면 LiveKit 이 먼저 접속한 쪽을 끊습니다. (예: `web-${crypto.randomUUID()}`)
- 개발용 토큰 API 위치: `http://<파이IP>:8090/api/livekit/token` (운영 시 백엔드 서버 주소로 교체).

### 3-2. 룸 접속 + 영상 구독 (바닐라)
```js
import { Room, RoomEvent, Track } from 'livekit-client';

async function connect(apiBase) {
  const identity = 'web-' + crypto.randomUUID();
  const res = await fetch(
    `${apiBase}/api/livekit/token?roomName=robot-room&identity=${identity}`);
  const { url, token } = await res.json();

  const room = new Room({ adaptiveStream: true, dynacast: true });

  room.on(RoomEvent.TrackSubscribed, (track, pub, participant) => {
    if (track.kind === Track.Kind.Video && participant.identity === 'pi-01') {
      const el = track.attach();          // <video> 엘리먼트 생성
      el.autoplay = true; el.playsInline = true;
      document.getElementById('videos').replaceChildren(el);
    }
  });
  room.on(RoomEvent.TrackUnsubscribed, (track) => track.detach().forEach(e => e.remove()));

  await room.connect(url, token);         // autoSubscribe 기본 on
  return room;
}
```

### 3-3. React 예시 (요지)
```jsx
// 공식 @livekit/components-react 를 써도 되고, 아래처럼 직접 써도 됩니다.
useEffect(() => {
  let room;
  (async () => {
    const { url, token } = await fetchToken(); // 위 3-1
    room = new Room({ adaptiveStream: true });
    room.on(RoomEvent.TrackSubscribed, (track, _pub, p) => {
      if (track.kind === Track.Kind.Video && p.identity === 'pi-01') {
        track.attach(videoRef.current);   // 미리 만든 <video ref>
      }
    });
    await room.connect(url, token);
  })();
  return () => room?.disconnect();
}, []);
```

---

## 4. 주행신호 전송 (data 채널) — ⭐ 계약

**파이가 받는 메시지 형식은 아래로 고정입니다.**

```jsonc
// UTF-8 로 인코딩한 JSON 을 data 채널로 전송
{ "linear": 0.4, "angular": 0.0 }
```
| 필드 | 타입 | 의미 | 부호 규약 |
|---|---|---|---|
| `linear`  | number | 전/후진 속도 (m/s 스케일) | + 전진 / − 후진 |
| `angular` | number | 회전 속도 (rad/s 스케일) | + 좌회전 / − 우회전 |

> 현재 파이는 값을 로그로 찍고 모의 실행합니다(실제 모터 매핑은 로봇팀이 이후 연결). 스케일(0.4, 1.0 등)은 임시값이라 로봇팀과 최종 합의 필요.

**전송 코드**
```js
async function sendDrive(room, linear, angular) {
  const payload = new TextEncoder().encode(JSON.stringify({ linear, angular }));
  await room.localParticipant.publishData(payload, { reliable: true });
}
```

**권장 UX / 안전 규약**
- 버튼/키를 **누르고 있는 동안 ~5–10Hz 로 반복 전송**, **떼면 즉시 `{linear:0, angular:0}` 전송**.
- 조작이 없을 때도 일정 주기로 `{0,0}` 하트비트를 보내면, 신호 유실 시 로봇이 계속 달리는 것을 방지(데드맨). 로봇팀과 타임아웃 정책 합의 권장.
- `reliable: true` 사용(순서·도달 보장). 초저지연이 필요하면 `reliable:false` 도 가능하나 유실 가능.

참조 구현의 키보드/버튼 처리: [`web/index.html`](../web/index.html) 의 `startHold/stopHold`, `keydown/keyup` 참고.

---

## 5. 규약 요약 (프론트가 지켜야 할 것)

| 항목 | 값 |
|---|---|
| 룸 이름 | `robot-room` (로봇 1대 기준. 다대면 `robot-<id>` 로 확장) |
| 로봇 identity | `pi-01` (이 identity 의 video 트랙을 구독) |
| 웹 identity | `web-<고유값>` (탭마다 유니크 필수) |
| 주행신호 | `{ "linear": number, "angular": number }` UTF-8 JSON, `publishData(reliable:true)` |
| 토큰 API | `GET/POST {API_BASE}/api/livekit/token` |

---

## 6. 자주 겪는 문제

- **영상이 안 뜸**: 브라우저 자동재생 정책. `<video muted playsinline autoplay>` 로, 필요 시 사용자 클릭 후 `videoEl.play()`.
- **접속하자마자 끊김**: identity 중복. 탭마다 유니크 identity 사용.
- **CORS 에러**: 백엔드 토큰 API 의 CORS 허용 오리진에 대시보드 도메인 추가 필요(백엔드 문서 참고).
- **토큰 만료**: 기본 TTL 6시간. 장시간 세션은 만료 전 재발급/재접속 처리.
- **`pi-01` 이 없을 때**: 로봇이 아직 접속 전. `ParticipantConnected` 이벤트로 나중에 붙는 것도 처리하세요(참조 구현은 `TrackSubscribed` 로 자동 처리).
```

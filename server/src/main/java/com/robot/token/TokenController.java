package com.robot.token;

import io.livekit.server.AccessToken;
import io.livekit.server.CanPublish;
import io.livekit.server.CanPublishData;
import io.livekit.server.CanSubscribe;
import io.livekit.server.RoomJoin;
import io.livekit.server.RoomName;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;
import org.springframework.http.HttpStatus;
import org.springframework.http.ResponseEntity;
import org.springframework.web.bind.annotation.*;
import org.springframework.web.server.ResponseStatusException;

import java.util.Map;

/**
 * LiveKit 접속 토큰 발급.
 *
 *   POST /api/livekit/token   body: {"roomName":"robot-room","identity":"pi-01"}
 *   GET  /api/livekit/token?roomName=robot-room&identity=web-01   (브라우저 테스트용)
 *
 * 응답: {"token": "...jwt...", "url": "wss://...", "roomName": "...", "identity": "..."}
 */
@RestController
@RequestMapping("/api/livekit")
public class TokenController {

    private static final Logger log = LoggerFactory.getLogger(TokenController.class);

    private final LiveKitProperties props;

    public TokenController(LiveKitProperties props) {
        this.props = props;
    }

    // room / roomName 둘 다 허용 (팀 백엔드 계약은 room 사용)
    public record TokenRequest(String room, String roomName, String identity) {}

    @PostMapping("/token")
    public Map<String, String> issuePost(@RequestBody TokenRequest req) {
        return issue(firstNonBlank(req.room(), req.roomName()), req.identity());
    }

    @GetMapping("/token")
    public Map<String, String> issueGet(
            @RequestParam(required = false) String room,
            @RequestParam(required = false) String roomName,
            @RequestParam String identity) {
        return issue(firstNonBlank(room, roomName), identity);
    }

    private static String firstNonBlank(String a, String b) {
        if (a != null && !a.isBlank()) return a;
        return b;
    }

    private Map<String, String> issue(String roomName, String identity) {
        if (roomName == null || roomName.isBlank()
                || identity == null || identity.isBlank()) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST,
                    "room(roomName) 과 identity 는 필수입니다.");
        }
        if (props.getApiKey() == null || props.getApiKey().isBlank()
                || props.getApiSecret() == null || props.getApiSecret().isBlank()) {
            log.error("LiveKit 자격증명 미설정 — LIVEKIT_API_KEY / LIVEKIT_API_SECRET 환경변수 확인");
            throw new ResponseStatusException(HttpStatus.INTERNAL_SERVER_ERROR,
                    "서버에 LiveKit 자격증명이 설정되지 않았습니다.");
        }

        AccessToken token = new AccessToken(props.getApiKey(), props.getApiSecret());
        token.setName(identity);
        token.setIdentity(identity);
        token.setTtl(props.getTokenTtlSeconds() * 1000L);   // ttl 은 밀리초
        token.addGrants(
                new RoomJoin(true),
                new RoomName(roomName),
                new CanPublish(true),      // 파이=영상 publish, 웹=데이터 publish 모두 허용
                new CanSubscribe(true),
                new CanPublishData(true)   // 웹→파이 주행신호(data 채널)
        );

        String jwt = token.toJwt();
        String wsUrl = props.getUrl() == null ? "" : props.getUrl();
        log.info("토큰 발급 room={} identity={}", roomName, identity);

        // 팀 계약(wsUrl, room)에 맞추고, 하위호환용 url/roomName 도 함께 반환
        return Map.of(
                "token", jwt,
                "wsUrl", wsUrl,
                "url", wsUrl,
                "room", roomName,
                "roomName", roomName,
                "identity", identity
        );
    }

    @GetMapping("/healthz")
    public ResponseEntity<String> health() {
        boolean ready = props.getApiKey() != null && !props.getApiKey().isBlank()
                && props.getApiSecret() != null && !props.getApiSecret().isBlank();
        return ready
                ? ResponseEntity.ok("ok")
                : ResponseEntity.status(HttpStatus.SERVICE_UNAVAILABLE).body("livekit credentials missing");
    }
}

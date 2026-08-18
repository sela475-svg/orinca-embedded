#!/usr/bin/env bash
# 로봇 제어 — 파이에서 자율주행을 켜고 끈다.
#
# 왜 이게 필요한가: 파이는 자기 자신에게 AWS IoT 로 명령을 보낼 수 없다.
# 정책이 iot:Connect 를 client_id=JIRI-CAM-01 하나로 제한하므로 다른 ID 는
# 거부되고, 같은 ID 를 쓰면 에이전트 연결이 끊긴다. 그래서 로컬 브로커를 쓴다.
#
# 사용:
#   ./ctl.sh auto            자율주행 시작
#   ./ctl.sh manual          자율주행 중지 (수동 대기)
#   ./ctl.sh stop            = manual (같은 동작)
#   ./ctl.sh estop           비상정지
#   ./ctl.sh clear           비상정지 해제
#   ./ctl.sh mission 7       목표 태그를 7번으로 지정
#   ./ctl.sh mission         목표 태그 해제 (가장 가까운 태그로)
#   ./ctl.sh status          현재 상태 보기
#   ./ctl.sh log             로그 실시간 보기
set -euo pipefail

HOST="${LOCAL_CTL_HOST:-127.0.0.1}"
PORT="${LOCAL_CTL_PORT:-1883}"
TOPIC="${LOCAL_CTL_TOPIC:-robot/local/cmd}"

send() {
  mosquitto_pub -h "$HOST" -p "$PORT" -t "$TOPIC" -q 1 -m "$1"
  echo "보냄: $1"
}

case "${1:-}" in
  auto)    send '{"action":"AUTO"}' ;;
  manual|stop) send '{"action":"MANUAL"}' ;;
  estop)   send '{"action":"ESTOP"}' ;;
  clear)   send '{"action":"CLEAR_ESTOP"}' ;;
  mission)
    if [ -n "${2:-}" ]; then send "{\"action\":\"MISSION\",\"tagId\":$2}"
    else send '{"action":"MISSION","tagId":null}'; fi ;;
  status)
    echo "── 서비스 ──"
    systemctl is-active robot-livekit-agent | sed 's/^/  /'
    echo "── 최근 모드 변화 ──"
    journalctl -u robot-livekit-agent --since "10 minutes ago" --no-pager 2>/dev/null \
      | grep -E "시작 모드|자율주행 (ON|OFF)|E-STOP|모드 전환|모드 복귀" \
      | tail -5 | sed 's/.*| /  /' || echo "  (없음)"
    echo "── 자율 상태 ──"
    journalctl -u robot-livekit-agent --since "30 seconds ago" --no-pager 2>/dev/null \
      | grep -E "pi.auto" | tail -2 | sed 's/.*| /  /' || echo "  (없음)"
    echo "── 모터 출력 (최근 1분) ──"
    n=$(journalctl -u robot-livekit-agent --since "1 minute ago" --no-pager 2>/dev/null \
        | grep -cE "좌=[+-]" || true)
    echo "  ${n}건  $([ "${n:-0}" -eq 0 ] && echo '→ 바퀴 정지' || echo '→ 구동 중')" ;;
  log)
    exec journalctl -u robot-livekit-agent -f ;;
  *)
    sed -n '8,20p' "$0" | sed 's/^# \?//' ;;
esac

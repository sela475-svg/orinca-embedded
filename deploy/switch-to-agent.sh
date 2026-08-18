#!/usr/bin/env bash
# 옛 구조(파이가 토큰서버에서 토큰을 받아 상시 송출) →
# 새 구조(백엔드가 MQTT 로 토큰과 함께 START/STOP)로 전환한다.
#
# 사용:  sudo bash ~/robot-comms/deploy/switch-to-agent.sh
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  echo "sudo 로 실행하세요: sudo bash $0" >&2
  exit 1
fi

if [ ! -f /home/pi/robot-comms/pi/agent.env ]; then
  echo "오류: /home/pi/robot-comms/pi/agent.env 가 없습니다." >&2
  echo "      agent.env.example 을 복사해 MQTT 설정을 채우세요." >&2
  exit 1
fi

# 1) 상시 송출 publisher 중지·해제 (카메라 점유 및 룸 중복 방지)
if systemctl list-unit-files | grep -q '^robot-livekit-publisher.service'; then
  systemctl disable --now robot-livekit-publisher || true
  echo "중지·해제: robot-livekit-publisher (옛 구조)"
fi

# 2) MQTT 에이전트 등록
install -m 644 /home/pi/robot-comms/deploy/robot-livekit-agent.service \
  /etc/systemd/system/robot-livekit-agent.service
systemctl daemon-reload
systemctl enable --now robot-livekit-agent
echo "등록·시작: robot-livekit-agent (새 구조)"

echo
echo "=== 상태 ==="
for u in robot-livekit-agent robot-web-viewer robot-livekit-token; do
  printf "%-30s %s\n" "$u" "$(systemctl is-active "$u" 2>/dev/null || echo -)"
done
echo
echo "로그: journalctl -u robot-livekit-agent -f"
echo
echo "참고: robot-livekit-token(파이 토큰서버)은 새 구조에서 불필요합니다."
echo "      로컬 테스트용으로 남겨두려면 그대로, 정리하려면:"
echo "      sudo systemctl disable --now robot-livekit-token"

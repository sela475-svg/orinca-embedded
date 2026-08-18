#!/usr/bin/env bash
# 로봇 통신 서비스들을 systemd 에 등록해 부팅 시 자동 시작되게 한다.
# 사용:  sudo bash ~/robot-comms/deploy/install-services.sh
set -euo pipefail

SRC=/home/pi/robot-comms/deploy
UNITS="robot-livekit-token robot-livekit-publisher robot-web-viewer"

if [ "$(id -u)" -ne 0 ]; then
  echo "sudo 로 실행하세요: sudo bash $0" >&2
  exit 1
fi

# 수동으로 띄운 인스턴스 정리 (중복 방지)
pkill -f "livekit-token-server-0.0.1.jar" 2>/dev/null || true
pkill -f "orincar-venv/bin/python livekit_publisher.py" 2>/dev/null || true
pkill -f "http.server 8000" 2>/dev/null || true
pkill -x gst-launch-1.0 2>/dev/null || true
sleep 2

for u in $UNITS; do
  install -m 644 "$SRC/$u.service" "/etc/systemd/system/$u.service"
  echo "설치: /etc/systemd/system/$u.service"
done

systemctl daemon-reload
for u in $UNITS; do
  systemctl enable --now "$u"
done

echo
echo "=== 상태 ==="
for u in $UNITS; do
  printf "%-32s %s\n" "$u" "$(systemctl is-active "$u")"
done
echo
echo "완료. 앞으로 재부팅해도 자동 기동됩니다."
echo "로그 보기:   journalctl -u robot-livekit-publisher -f"
echo "재시작:      sudo systemctl restart robot-livekit-publisher"
echo "중지/해제:   sudo systemctl disable --now robot-livekit-publisher"

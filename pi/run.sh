#!/usr/bin/env bash
# 파이 LiveKit publisher 실행 헬퍼.
# 같은 identity 로 두 개가 뜨면 LiveKit 이 서로를 끊으므로, 기존 인스턴스를 먼저 정리한다.
set -euo pipefail
cd "$(dirname "$0")"

# 기존 publisher / gst-launch 정리 (pid 로 정확히)
# 상대경로/절대경로 어느 쪽으로 떴든 잡히도록 livekit_publisher.py 로 매칭.
# 자기 자신(과 부모 셸)은 제외해야 스크립트가 스스로를 죽이지 않는다.
SELF=$$
for p in $(pgrep -f "livekit_publisher\.py" || true); do
  [ "$p" = "$SELF" ] && continue
  [ "$p" = "$PPID" ] && continue
  kill "$p" 2>/dev/null || true
done
for p in $(pgrep -x gst-launch-1.0 || true); do kill "$p" 2>/dev/null || true; done
sleep 1

if [ -f .env ]; then set -a; . ./.env; set +a; fi

echo "publisher 시작 (CAM_SRC=${CAM_SRC:-libcamera})"
exec ~/orincar-venv/bin/python livekit_publisher.py

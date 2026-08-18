#!/usr/bin/env bash
# LiveKit 토큰 서버 실행 헬퍼.
#   1) .env.example 을 .env 로 복사해 자격증명 채우기
#   2) ./run.sh
set -euo pipefail
cd "$(dirname "$0")"

if [ -f .env ]; then
  set -a; . ./.env; set +a
else
  echo "경고: .env 가 없습니다. .env.example 을 복사해 채우세요." >&2
fi

if [ -z "${LIVEKIT_API_KEY:-}" ]; then
  echo "오류: LIVEKIT_API_KEY 가 비어 있습니다." >&2
  exit 1
fi

exec ./gradlew bootRun

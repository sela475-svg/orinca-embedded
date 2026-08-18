#!/usr/bin/env bash
# 파이가 수집 서버로 무엇을 보내고 있는지 진단한다.
#
# 사용: bash diag_outbound.sh
#
# 목적: "이미지 없이 데이터가 계속 전송된다"는 보고가 파이에서 온 것인지
#       확인한다. 파이가 아니면 다른 곳을 봐야 한다.

set -u
Q=/var/lib/waildscope/queue
F=/var/lib/waildscope/failed

echo "==================================================================="
echo " 1. 현재 시각과 최근 전송 활동"
echo "==================================================================="
date '+%Y-%m-%d %H:%M:%S %Z'
echo
echo "최근 20분간 업로드 시도 (시각별):"
journalctl -u waildscope-detection --since "20 min ago" --no-pager -o short-iso 2>/dev/null \
  | grep -E "업로드 성공|재전송 불가|일시 실패" \
  | awk '{print substr($1,12,5)}' | sort | uniq -c \
  | awk '{printf "  %s  %s건\n", $2, $1}' || echo "  (없음)"

echo
echo "최근 20분간 수신 (젯슨 → 파이):"
journalctl -u waildscope-detection --since "20 min ago" --no-pager -o short-iso 2>/dev/null \
  | grep "수신 " | awk '{print substr($1,12,5)}' | sort | uniq -c \
  | awk '{printf "  %s  %s건\n", $2, $1}' || echo "  (없음)"

echo
echo "==================================================================="
echo " 2. 통계 (파이 기준 누적)"
echo "==================================================================="
curl -s http://127.0.0.1:8080/stats 2>/dev/null | tr ',' '\n' | sed 's/[{}"]//g' | sed 's/^ */  /'
echo

echo "==================================================================="
echo " 3. 큐에 이미지가 실제로 있는지"
echo "==================================================================="
for base in "$Q" "$F"; do
  n=$(ls "$base" 2>/dev/null | wc -l)
  echo "$base: ${n}건"
  missing=0
  for d in "$base"/*/; do
    [ -d "$d" ] || continue
    if [ ! -f "$d/image.jpg" ]; then
      echo "  ⚠️ image.jpg 없음: $(basename "$d")"
      ls "$d" | sed 's/^/       /'
      missing=$((missing+1))
    fi
  done
  [ "$missing" -eq 0 ] && [ "$n" -gt 0 ] && echo "  전부 image.jpg 있음"
done
echo

echo "==================================================================="
echo " 4. 8080 포트를 쓰는 프로세스 (중복 실행 확인)"
echo "==================================================================="
sudo ss -ltnp 2>/dev/null | grep 8080 || echo "  (없음)"
echo
echo "관련 파이썬 프로세스:"
ps aux | grep -E "detection_ingest|ingest\.py|observation_server|collector\.py" \
  | grep -v grep | awk '{printf "  PID %-8s %s\n", $2, substr($0, index($0,$11))}' \
  || echo "  (없음)"
echo

echo "==================================================================="
echo " 5. 수집 서버로 나가는 연결"
echo "==================================================================="
echo "collector.waildscope.site 로의 활성 연결:"
sudo ss -tnp 2>/dev/null | grep ":8443" | sed 's/^/  /' || echo "  (없음)"
echo

echo "==================================================================="
echo " 6. 최근 업로드 상세 (마지막 10건)"
echo "==================================================================="
journalctl -u waildscope-detection --no-pager -o short-iso 2>/dev/null \
  | grep -E "업로드 성공|재전송 불가" | tail -10 | sed 's/^/  /' || echo "  (없음)"
echo

echo "==================================================================="
echo " 판단"
echo "==================================================================="
recent=$(journalctl -u waildscope-detection --since "5 min ago" --no-pager 2>/dev/null \
  | grep -cE "업로드 성공|재전송 불가")
qd=$(ls "$Q" 2>/dev/null | wc -l)

if [ "$recent" -eq 0 ] && [ "$qd" -eq 0 ]; then
  cat <<'EOF'
  최근 5분간 파이는 수집 서버로 아무것도 보내지 않았고 큐도 비어 있다.
  → 보고된 전송의 출처는 파이가 아니다. 아래를 확인해야 한다.

    - 젯슨이 수집 서버로 직접 보내고 있는지 (INGEST_PATH 설정 확인)
    - 같은 device_id 로 등록된 다른 기기나 팀원의 테스트가 있는지
    - "이미지 키가 없다"가 multipart 필드 누락인지, DB 의 object_key 가
      null 인 것인지 (후자면 수집 서버 내부 문제다)
EOF
else
  cat <<EOF
  최근 5분간 파이가 ${recent}건 전송을 시도했고 큐에 ${qd}건이 있다.
  → 파이가 출처일 수 있다. 6번의 상세 로그와 3번의 이미지 유무를 확인하라.
EOF
fi

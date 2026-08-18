#!/usr/bin/env bash
# failed/ 에 격리된 이벤트를 큐로 되돌린다.
# 원인을 고친 뒤 (센서 필드 추가 등) 실행하면 재전송된다.
set -u
Q=/var/lib/waildscope/queue
F=/var/lib/waildscope/failed

n=0
for d in "$F"/*/; do
  [ -d "$d" ] || continue
  name=$(basename "$d")
  # attempts / next_attempt_at 를 초기화해 즉시 재시도되게 한다
  python3 - "$d" <<'PY'
import json, sys, os
p = os.path.join(sys.argv[1], "meta.json")
m = json.load(open(p))
m["attempts"] = 0
m["next_attempt_at"] = 0.0
json.dump(m, open(p, "w"), ensure_ascii=False)
PY
  mv "$d" "$Q/$name"
  echo "  되돌림: $name"
  n=$((n+1))
done
echo "총 $n 건을 큐로 이동했습니다."

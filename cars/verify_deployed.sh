#!/usr/bin/env bash
# Compare the code on the cars with this folder, file by file (md5). Changes nothing on the cars.
#   ./verify_deployed.sh car1 car2        # must say "all files identical" before a car is used (see docs/wiki/Roadmap.md)
# A file that differs is either old (deploy again) or a car3-debug experiment that must not be on car1/car2.
set -e
cd "$(dirname "$0")"
FILES=$(grep '^FILES=' deploy.sh | sed -E 's/^FILES="(.*)"/\1/')
[ $# -gt 0 ] || { echo "usage: $0 car1 [car2 ...]"; exit 1; }
status=0
for h in "$@"; do
  echo "== $h"
  if ! remote=$(ssh -o BatchMode=yes -o ConnectTimeout=8 "${CAR_USER:+$CAR_USER@}$h" "cd ~/cars && md5sum $FILES tracer-bench.service 2>/dev/null; true" 2>&1); then
    echo "  cannot reach $h: $remote"; status=1; continue
  fi
  bad=0
  for f in $FILES tracer-bench.service; do
    l=$(md5sum "$f" | awk '{print $1}')
    r=$(echo "$remote" | awk -v f="$f" '$2 == f {print $1}')
    if [ "$l" != "$r" ]; then echo "  DIFFERENT  $f"; bad=1; fi
  done
  if [ $bad = 0 ]; then echo "  all files identical"; else status=1; fi
done
exit $status

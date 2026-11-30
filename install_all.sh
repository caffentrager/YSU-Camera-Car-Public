#!/usr/bin/env bash
# One command for the exhibition / test-site PC: set up every car's Pi, check them against this folder, start the dashboard.
#
#   ./install_all.sh                    # the cars in showcase/cars.json
#   ./install_all.sh car1 car2          # these hosts instead
#   ./install_all.sh --check            # only look (nothing is changed on the cars), then start the dashboard
#   ./install_all.sh --no-dashboard     # set up the cars only
#
# Steps: cars/setup_pi.sh per car (packages, PWM overlay, code, service) -> cars/verify_deployed.sh -> showcase/server.py
set -u
cd "$(dirname "$0")"
CHECK=""
DASH=1
HOSTS=()
for a in "$@"; do
  case "$a" in
    --check) CHECK="--check" ;;
    --no-dashboard) DASH=0 ;;
    -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
    *) HOSTS+=("$a") ;;
  esac
done
PY=$(command -v python3 || command -v python) || { echo "python이 필요합니다 (PC에 설치)"; exit 1; }
if [ ${#HOSTS[@]} -eq 0 ]; then
  while IFS= read -r h; do HOSTS+=("$h"); done < <("$PY" -c "import json;print('\n'.join(c['host'] for c in json.load(open('showcase/cars.json',encoding='utf-8'))))" | tr -d '\r')
fi
echo "차량: ${HOSTS[*]}"

bash cars/setup_pi.sh "${HOSTS[@]}" $CHECK
echo
echo "== 파일 대조 (차량 ↔ 이 폴더)"
bash cars/verify_deployed.sh "${HOSTS[@]}"

if [ $DASH = 1 ]; then
  echo
  echo "== 대시보드 시작: http://localhost:9000  (다른 기기에서는 이 PC의 주소:9000, 중지: Ctrl+C)"
  case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*) (sleep 2; cmd //c start "" "http://localhost:9000") >/dev/null 2>&1 & ;;
    Darwin) (sleep 2; open "http://localhost:9000") >/dev/null 2>&1 & ;;
    *) (sleep 2; command -v xdg-open >/dev/null && xdg-open "http://localhost:9000") >/dev/null 2>&1 & ;;
  esac
  exec "$PY" showcase/server.py
fi

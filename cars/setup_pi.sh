#!/usr/bin/env bash
# Set up (or bring up to date) the Raspberry Pi of one or more cars, from this PC, in one go. Safe to run again.
#
#   ./setup_pi.sh car1 car2            # install what is missing, copy the code, register + start the service
#   ./setup_pi.sh car1 --check         # only look: say what would be done, change nothing
#   ./setup_pi.sh car4 --no-reboot     # do not reboot after adding the PWM overlay (reboot by hand before driving)
#   ./setup_pi.sh car3 --role overhead # the ceiling camera: no motors / PWM overlay, runs overhead.service instead of tracer-bench
#
# Needs: the Pi is on the network, has a login with your SSH key (ssh-copy-id USER@HOST; set CAR_USER=USER or a Host entry in ~/.ssh/config), and ran
# Raspberry Pi OS Lite 64-bit. Per car it does:
#   1. packages        python3-picamera2 / opencv / numpy / gpiozero / lgpio / pil           (apt, only what is missing)
#   2. PWM overlay     dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4 in /boot/firmware/config.txt (backup .bak-precars)
#   3. camera          is an OV5647 seen?
#   4. code            deploy.sh (md5-checked copy to ~/cars), params files are never touched
#   5. service         tracer-bench registered, enabled, (re)started; reboot first if the overlay was just added
#   6. report          bench answers? motor driver ok? fps, temperature, power flags
# Not done here (needs a person): Wi-Fi, Tailscale login, wiring. A car that is ARMED is skipped.
set -u
cd "$(dirname "$0")"
USER_NAME=${CAR_USER:-}          # empty = the User from ~/.ssh/config (or your PC login name)
PKGS="python3-picamera2 python3-opencv python3-numpy python3-gpiozero python3-lgpio python3-pil"
OVERLAY='dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4'
CHECK=0
REBOOT=1
ROLE=car
HOSTS=()
NEXT_ROLE=0
for a in "$@"; do
  if [ $NEXT_ROLE = 1 ]; then ROLE=$a; NEXT_ROLE=0; continue; fi
  case "$a" in
    --role) NEXT_ROLE=1 ;;
    --check) CHECK=1 ;;
    --no-reboot) REBOOT=0 ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) HOSTS+=("$a") ;;
  esac
done
[ "$ROLE" = car ] || [ "$ROLE" = overhead ] || { echo "--role car | overhead"; exit 1; }
if [ "$ROLE" = overhead ]; then SVC=overhead; OTHER=tracer-bench; else SVC=tracer-bench; OTHER=overhead; fi
[ ${#HOSTS[@]} -gt 0 ] || { echo "usage: $0 HOST [HOST ...] [--check] [--no-reboot]"; exit 1; }

say()  { echo "  $*"; }
step() { echo; echo "[$H] $*"; }
r()    { ssh -o BatchMode=yes -o ConnectTimeout=8 "${USER_NAME:+$USER_NAME@}$H" "$@"; }

wait_ssh() {          # wait until the Pi answers ssh again (after a reboot)
  local i
  for i in $(seq 1 60); do
    sleep 4
    r true >/dev/null 2>&1 && return 0
  done
  return 1
}

setup_one() {
  H=$1
  local need_reboot=0 changed=0 missing out

  step "접속 확인"
  if ! out=$(r 'echo "$(hostname) | $(. /etc/os-release; echo $PRETTY_NAME) | kernel $(uname -r)"' 2>&1); then
    say "접속 실패: $out"
    say "→ Pi가 켜져 있고 같은 네트워크인지 확인, 처음이면: ssh-copy-id $USER_NAME@$H"
    return 1
  fi
  say "$out"
  local state armed
  state=$(r 'curl -s -m 3 localhost:8090/api/state' 2>/dev/null)
  armed=$(echo "$state" | PYTHONIOENCODING=utf-8 python -c "import sys,json;print(json.load(sys.stdin).get('armed'))" 2>/dev/null)
  if [ "$armed" = "True" ]; then
    say "이 차는 지금 ARM 상태입니다. 달리는 차를 멈추지 않도록 건너뜁니다 (STOP 후 다시 실행)."
    return 2
  fi

  step "1/6 패키지"
  missing=$(r "for p in $PKGS; do dpkg -s \$p >/dev/null 2>&1 || echo \$p; done" | tr '\n' ' ')
  if [ -z "${missing// /}" ]; then say "모두 설치됨"
  elif [ $CHECK = 1 ]; then say "설치 필요: $missing"
  else
    say "설치: $missing"
    r "sudo DEBIAN_FRONTEND=noninteractive apt-get update -qq && sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -qq $missing" 2>&1 | tail -3
    changed=1
  fi

  step "2/6 PWM 오버레이 (모터 속도 제어)"
  if [ "$ROLE" = overhead ]; then say "천장 카메라는 모터를 쓰지 않아 필요 없음"
  elif r "grep -q '^dtoverlay=pwm-2chan' /boot/firmware/config.txt"; then say "이미 있음"
  elif [ $CHECK = 1 ]; then say "추가 필요 (재부팅 1회 필요)"
  else
    r "[ -f /boot/firmware/config.txt.bak-precars ] || sudo cp /boot/firmware/config.txt /boot/firmware/config.txt.bak-precars; echo '$OVERLAY' | sudo tee -a /boot/firmware/config.txt >/dev/null"
    say "추가함 (백업: config.txt.bak-precars) → 재부팅 필요"
    need_reboot=1
  fi

  step "3/6 카메라"
  # never open the camera while the bench is using it: ask the kernel log / the running bench instead
  local fps
  fps=$(echo "$state" | python -c "import sys,json;print(json.load(sys.stdin).get('fps') or 0)" 2>/dev/null)
  if [ -n "$state" ] && [ "${fps%.*}" -ge 1 ] 2>/dev/null; then say "벤치가 카메라를 쓰는 중 (제어 ${fps} fps) → 정상"
  elif [ "$(r "dmesg 2>/dev/null | grep -ci ov5647; journalctl -k -b --no-pager 2>/dev/null | grep -ci ov5647" | head -1)" -ge 1 ] 2>/dev/null; then say "OV5647 센서가 부팅 로그에 있음 (서비스는 아직 안 돔)"
  else say "카메라가 안 보입니다 → 리본 케이블 방향·꽂힘, 전원 재인가 확인 (코드 문제가 아님)"; fi

  step "4/6 코드"
  local same=1
  bash verify_deployed.sh "$H" >/dev/null 2>&1 || same=0
  if [ $same = 1 ]; then say "~/cars가 이 폴더와 같음"
  elif [ $CHECK = 1 ]; then say "다름 → 복사 필요: $(bash verify_deployed.sh "$H" 2>&1 | grep -E 'DIFFERENT|cannot' | tr -s ' ' | tr '\n' ',')"
  else
    bash deploy.sh "$H" 2>&1 | grep -E "md5|syntax|MISMATCH|rror"
    changed=1
  fi

  step "5/6 서비스"
  local enabled active
  enabled=$(r "systemctl is-enabled $SVC 2>/dev/null"); active=$(r "systemctl is-active $SVC 2>/dev/null")
  if [ $CHECK = 1 ]; then say "등록: ${enabled:-없음}, 실행: ${active:-없음}"
  else
    r "sudo systemctl disable $OTHER >/dev/null 2>&1; sed -e \"s|/home/pi|\$HOME|g\" -e \"s|^User=pi|User=\$USER|\" ~/cars/$SVC.service | sudo tee /etc/systemd/system/$SVC.service >/dev/null && sudo systemctl daemon-reload && sudo systemctl enable $SVC >/dev/null 2>&1"
    [ "$active" = active ] || r "sudo systemctl stop $OTHER >/dev/null 2>&1"             # one program owns the camera
    if [ $need_reboot = 1 ]; then
      if [ $REBOOT = 1 ]; then
        say "재부팅합니다 (PWM 오버레이 적용)…"
        r 'sudo reboot' >/dev/null 2>&1
        sleep 8
        wait_ssh && say "다시 접속됨" || { say "재부팅 후 접속 안 됨 (전원·와이파이 확인)"; return 1; }
        sleep 12
      else
        say "--no-reboot: 재부팅 전에는 모터를 쓰면 안 됩니다 (sudo reboot)"
      fi
    elif [ "$active" != "active" ] || [ $changed = 1 ]; then
      r "sudo systemctl stop $OTHER >/dev/null 2>&1; sudo systemctl restart $SVC"
      sleep 8
    fi
  fi

  step "6/6 결과"
  state=$(r 'curl -s -m 4 localhost:8090/api/state' 2>/dev/null)
  if [ -z "$state" ]; then
    say "벤치가 응답하지 않습니다 (서비스 시작 중이거나 오류) → ssh ${USER_NAME:+$USER_NAME@}$H 'journalctl -u $SVC -n 30'"
    return 1
  fi
  echo "$state" | PYTHONIOENCODING=utf-8 python -c "
import sys, json
s = json.load(sys.stdin); y = s.get('sys') or {}
if s.get('role') == 'overhead':
    c = s.get('camera') or {}
    print('  천장 카메라 응답 OK |', s.get('fps'), 'fps | 검출', s.get('detect_ms'), 'ms | 보이는 차', len(s.get('tags') or []), '대 | 보정', '됨' if c.get('calibrated') else '안 됨 (수직 하향 가정)',
          '| 온도', round(y.get('temp') or 0), 'C | 전원 플래그', y.get('throttled'))
    if y.get('undervolt'): print('  ⚠ 지금 저전압입니다: 전원 어댑터·케이블 확인')
    sys.exit(0)
print('  벤치 응답 OK | 모터 드라이버', 'OK' if s.get('drive_ok') else 'NG: ' + str(s.get('drive_error')),
      '| 제어', s.get('fps'), 'fps | 온도', round(y.get('temp') or 0), 'C | 전원 플래그', y.get('throttled'),
      '| 태그 모듈', 'OK' if not s.get('tags_error') else s.get('tags_error'), '| LED·부저', 'OK' if (s.get('ind') or {}).get('ok') else 'NG')
if y.get('undervolt'): print('  ⚠ 지금 저전압입니다: 전원 어댑터·케이블 확인')
" 2>/dev/null || say "상태를 읽지 못했습니다"
  if r 'command -v tailscale >/dev/null && tailscale status >/dev/null 2>&1'; then say "Tailscale 연결됨"
  else say "Tailscale 미설정 (필요하면: sudo tailscale up --hostname=$H, --ssh는 쓰지 않음)"; fi
  say "이 스크립트가 못 하는 것: 배선 확인(docs/wiki/New-Car-Setup.md 6~7), Wi-Fi 등록, 선 색 설정"
  return 0
}

fail=0
for h in "${HOSTS[@]}"; do
  setup_one "$h" || fail=1
done
echo
[ $fail = 0 ] && echo "완료" || echo "일부 차량에서 문제가 있었습니다 (위 메시지 확인)"
exit $fail

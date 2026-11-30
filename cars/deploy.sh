#!/usr/bin/env bash
# Copy the cars' code to one or more cars and check it arrived intact.
#   ./deploy.sh car1            # copy + verify md5
#   ./deploy.sh car1 car3 -r    # also (re)start tracer-bench on each (never while a car is armed!)
# Parameter files (params.json, tag_params.json) live on the cars and are never touched.
set -e
cd "$(dirname "$0")"
FILES="tracer.py tracer_web.py tags.py test_track.py test_tags.py test_color.py indicator.py test_indicator.py wifi.py test_wifi.py overhead.py test_overhead.py overhead.service make_tags.py"
RESTART=0
CARS=()
for a in "$@"; do
  if [ "$a" = "-r" ]; then RESTART=1; else CARS+=("$a"); fi
done
[ ${#CARS[@]} -gt 0 ] || { echo "usage: $0 car1 [car2 ...] [-r]"; exit 1; }
for h in "${CARS[@]}"; do
  T="${CAR_USER:+$CAR_USER@}$h"   # login: CAR_USER, else the User in ~/.ssh/config
  echo "== $h"
  ssh -o BatchMode=yes "$T" 'mkdir -p ~/cars'
  scp -q $FILES tracer-bench.service "$T:~/cars/"
  local_sum=$(md5sum $FILES tracer-bench.service | awk '{print $1}')
  remote_sum=$(ssh "$T" 'cd ~/cars && md5sum tracer.py tracer_web.py tags.py test_track.py test_tags.py test_color.py indicator.py test_indicator.py wifi.py test_wifi.py overhead.py test_overhead.py overhead.service make_tags.py tracer-bench.service | awk "{print \$1}"')
  if [ "$local_sum" != "$remote_sum" ]; then echo "MD5 MISMATCH on $h"; exit 1; fi
  echo "md5 ok"
  ssh "$T" 'cd ~/cars && python3 -m py_compile tracer.py tracer_web.py tags.py && echo "syntax ok"'
  if [ $RESTART = 1 ]; then
    # restart the program this Pi really runs: the ceiling camera (overhead) or the car's bench (tracer-bench)
    ssh "$T" 'if systemctl is-enabled overhead >/dev/null 2>&1; then S=overhead; else S=tracer-bench; fi; sed -e "s|/home/pi|$HOME|g" -e "s|^User=pi|User=$USER|" ~/cars/$S.service | sudo tee /etc/systemd/system/$S.service >/dev/null && sudo systemctl daemon-reload && sudo systemctl enable $S >/dev/null 2>&1; sudo systemctl restart $S; sleep 4; echo "$S: $(systemctl is-active $S)"; systemctl is-active $S'
  fi
done

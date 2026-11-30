# 운영과 배포

[← 위키 홈](Home.md) · 관련: [Pi 시스템 설정](Pi-Settings.md), [새 차량 세팅](New-Car-Setup.md), [웹 벤치](Web-Bench.md), [문제 해결](Troubleshooting.md)

## 접속

| 대상 | 명령 |
|---|---|
| av-brain | `ssh av-brain` (Tailscale, 키 인증) |
| car1~3 | `ssh car1` 등 (PC의 `~/.ssh/config` 필요) |
| 벤치 | `http://av-brain:8090`, `http://car1:8090` … |

- 벤치는 `0.0.0.0`에 묶여 Tailscale 주소와 같은 Wi-Fi(`PiCar`)의 IP 양쪽에서 열린다.
- 벤치에는 **인증이 없다.** Tailscale 같은 신뢰된 네트워크에서만 쓴다.
- `ssh av-brain`처럼 이름만 쓰려면 `~/.ssh/config`에 `Host` 항목(계정, 키)을 만든다. 배포 스크립트(`cars/*.sh`)는 그 설정을 따르고, 없으면 `CAR_USER=<계정> bash cars/deploy.sh car1`처럼 계정을 준다. Tailscale MagicDNS가 켜져 있으면 `av-brain`, `car1` 같은 이름이 그대로 주소가 된다.

```
# ~/.ssh/config
Host av-brain car1 car2 car3
    User <계정>
    IdentityFile ~/.ssh/<키 파일>
```

## 서비스

| 서비스 | 설명 |
|---|---|
| `tracer-bench` | 부팅 시 `tracer_web.py --port 8090` 실행, 실패 시 3초 뒤 재시작. av-brain은 시작 전에 `ks5023-pi`를 멈춤 |
| `ks5023-pi` (av-brain만) | 원래 있던 콘솔(포트 8000). 카메라·모터 GPIO를 점유함. ENA/ENB 점퍼를 뺐으므로 모터는 안 움직임. 향후 용도 미정 |
| `avbrain-web` (av-brain만) | 포트 8080. 중지 + 부팅 시작 비활성(파일은 `~/YSU_Gemstone_2026/pi`에 남아 있음) |
| `tailscaled` | 자동 시작 |

카메라는 **한 프로세스만** 열 수 있어서, 같은 카메라를 쓰는 다른 서비스가 있으면 벤치가 시작하지 못한다.

서비스 파일의 `User=pi`, `/home/pi`는 **자리표시**다. `cars/deploy.sh -r`과 `cars/setup_pi.sh`는 설치할 때 차량의 실제 계정과 홈 폴더로 바꿔 넣는다. av-brain은 손으로 설치한다:

```bash
scp av-brain/tracer-bench.service av-brain:~/
ssh av-brain 'sed -e "s|/home/pi|$HOME|g" -e "s|^User=pi|User=$USER|" ~/tracer-bench.service | sudo tee /etc/systemd/system/tracer-bench.service >/dev/null && sudo systemctl daemon-reload && sudo systemctl enable --now tracer-bench'
```

## 자주 쓰는 명령

```bash
# 벤치 재시작 / 로그
ssh av-brain "sudo systemctl restart tracer-bench"
ssh av-brain "journalctl -u tracer-bench -n 30 --no-pager"

# av-brain에 코드 올리기 (저장소 루트에서. 앞의 av-brain/은 폴더, 뒤의 av-brain:은 차량)
scp av-brain/tracer.py av-brain/tracer_web.py av-brain/signs.py av-brain:~/
ssh av-brain "sudo systemctl restart tracer-bench"

# car1~3에 올리기 (md5 비교, -r이면 재시작; ARM 중에는 쓰지 말 것)
bash cars/deploy.sh car1 -r

# 전원 상태: 0x0 정상, 0x5 비트가 있으면 저전압/속도 제한 중
ssh av-brain "vcgencmd get_throttled; journalctl -k --no-pager | grep -i undervolt | tail -3"

# 8080 서비스를 다시 켤 때
ssh av-brain "sudo systemctl enable --now avbrain-web"

# 안전하게 끄기
ssh av-brain "sudo poweroff"
```

## 배포 절차 (이 순서를 지킨다)

1. **ARM 상태가 아닌지** 확인(`GET /api/state`의 `armed`). 달리는 중에는 재시작 금지.
2. **현재 파라미터를 읽어 둔다**: `GET /api/state`의 `params`.
3. 이전 파일을 `~/tracer.py.bak-<이유>` 식으로 백업.
4. `py_compile`로 문법 확인 → `scp` → `md5sum`으로 PC와 Pi 파일 비교(CRLF가 섞이지 않았는지 `grep -c $'\r'`).
5. `sudo systemctl restart tracer-bench` 후 12초쯤 기다려 `/api/state`가 응답하고 fps 약 60인지 확인.
6. 슬라이더 값이 `params.json`에서 그대로 복원됐는지 비교, 달라졌으면 `POST /api/params`로 다시 넣는다.
7. 표지판 인식·교차로 사용 체크는 재시작하면 꺼진다. 필요하면 다시 켠다.

### 알아 둘 것
- 슬라이더 값은 바꾸면 **0.8초 뒤 자동 저장**된다(`params.json`, 표지판은 `sign_params.json`). 이전(10/30~11/06 초)에는 수동 저장이라 재시작·정전 때 값이 자주 날아갔다.
- 다른 사람이 같은 차량을 튜닝 중이면 서로 덮어쓴다. 한 번에 한 명만.
- ssh 안에서 `pkill -f`는 `pkill -f "^python3 tracer_web"`처럼 패턴 앞을 고정한다(아니면 ssh 세션이 같이 죽음).
- 무엇을 올릴지 모를 때 PC·Pi 파일 md5 비교가 가장 빠르다.
- 전원을 갑자기 끊으면 파일이 0바이트로 깨진다 → 항상 `sudo poweroff`([문제 해결](Troubleshooting.md#전원)).

## API 요약

| 엔드포인트 | 용도 |
|---|---|
| `GET /api/state` | fps, err, 바퀴 명령, `armed`, `params`, 표지판/태그 상태 |
| `POST /api/params` | 파라미터 변경 (JSON) |
| `POST /api/signs` | 표지판 인식 켜기/끄기 `{"enabled":true}` (av-brain) |
| `POST /api/drive` | 수동 조종(명령 하나가 0.3초만 유효, 서버 최대 0.6초) |
| `POST /api/stop` | 정지·ARM 해제 |
| `POST /api/capture` | 컬러 사진 저장 `dataset/<클래스>/`, ARM 중 거부 (av-brain) |

자세한 화면 기능은 [웹 벤치](Web-Bench.md).

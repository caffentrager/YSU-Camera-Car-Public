# Pi 시스템 설정

[← 위키 홈](Home.md) · 관련: [운영과 배포](Operations.md), [새 차량 세팅](New-Car-Setup.md), [차량 목록](Vehicles.md)

av-brain과 car1~3의 Raspberry Pi에 해 둔 설정. 2026-10-30 ~ 11-20 작업 세션에서 차량에 직접 실행·확인한 결과를 모았다. 비밀번호, 인증키, 실제 IP는 적지 않았다.

## 한눈에

| 항목 | 값 | 확인 |
|---|---|---|
| OS | Raspberry Pi OS Lite 64비트, Debian 13 (trixie), Python 3.13 (av-brain 커널 6.18) | 4대 |
| SD카드 굽기 | Raspberry Pi Imager의 "OS 사용자 지정": 호스트명, 계정, Wi-Fi(`PiCar`), SSH 공개키, 국가 KR | car1~3 |
| 계정 | 네 대 같은 이름 하나(uid 1000) | 4대 |
| sudo | **비밀번호 없이** 동작(`sudo -n true` 성공) | 4대 |
| SSH | OpenSSH 키 인증, 포트 22 | 4대 |
| 원격 접속 | Tailscale(MagicDNS 이름 = 호스트명), `tailscaled` 부팅 시 자동 시작 | 4대 |
| 시간대 / Wi-Fi 국가 | `Asia/Seoul` / `KR` | car1~3 |
| 차량 프로그램 | systemd `tracer-bench`(:8090), 부팅 시 자동 시작 | 4대 |

## 계정과 비밀번호 없는 sudo

- Imager가 만든 첫 계정에 비밀번호 없는 sudo가 기본으로 들어 있다. 네 대 모두 `sudo -n true`로 확인했다(2026-11-13, 11-17).
- 없을 때 만드는 법: `/etc/sudoers.d/`에 `<계정> ALL=(ALL) NOPASSWD:ALL` 한 줄짜리 파일, `sudo visudo -c`로 문법 확인.
- 이것을 쓰는 곳:
  - `cars/setup_pi.sh`, `cars/deploy.sh -r`: ssh `BatchMode`로 `sudo apt-get`, `sudo tee /etc/systemd/system/...`, `sudo systemctl ...`를 실행한다. 비밀번호를 물으면 멈춘다.
  - 벤치의 Wi-Fi 바꾸기(`cars/wifi.py`): `sudo -n nmcli ...`. NetworkManager가 일반 계정에는 `network-control`, `settings.modify.system` 권한을 `auth`(비밀번호 필요)로 준다.
  - av-brain 서비스의 `ExecStartPre=+/bin/systemctl stop ks5023-pi`(`+` = root로 실행, sudo와 무관).
- 그룹: `adm dialout cdrom sudo audio video plugdev games users netdev gpio i2c spi render input`(Imager 기본). `video`는 카메라, `gpio`는 GPIO·PWM에 쓰인다.

## SSH

- 키 인증. Imager 사용자 지정에 공개키를 넣어 첫 부팅부터 키로 들어간다(비밀번호 로그인도 처음엔 같이 허용).
- PC 쪽 `~/.ssh/config`:

  ```
  Host av-brain car1 car2 car3
      User <계정>
      IdentityFile ~/.ssh/<차량용 키>      # car1~3용으로 ed25519 키를 따로 만들었다
      IdentitiesOnly yes
  ```

- SD카드를 다시 구우면 호스트 키가 바뀌어 `REMOTE HOST IDENTIFICATION HAS CHANGED` 경고가 난다 → `ssh-keygen -R car1`(Tailscale IP로 접속했다면 그 IP도). 첫 접속은 `-o StrictHostKeyChecking=accept-new`.
- 스크립트는 `ssh -o BatchMode=yes -o ConnectTimeout=8`로 접속한다(비밀번호 대화 없이 실패하면 바로 끝남).
- 호스트명은 Imager가 대문자로 넣어 `hostname`이 `Car1`처럼 나온다. Tailscale 이름과 `.local` 이름은 `car1`.

## Wi-Fi (NetworkManager)

- `nmcli` 1.52. 프로필 파일은 `/etc/NetworkManager/system-connections/`(root, 600). Imager가 만든 `PiCar` 프로필은 netplan이 관리하는 `netplan-wlan0-PiCar`이고 설정은 `/etc/netplan/90-NM-*.yaml`에 저장된다.
- 저장된 프로필과 부팅 시 연결 우선순위(숫자가 클수록 먼저). car1~3은 av-brain의 프로필을 PC를 거치는 ssh 파이프로 복사했다(2026-11-13).

  | 우선순위 | 프로필 | 보안 | 만든 방법 |
  |---|---|---|---|
  | 100 | (개인 핫스폿) | WPA-PSK | av-brain에서 복사 |
  | 99 | (연구실 AP) | WPA-PSK | av-brain에서 복사 |
  | 70 | `netplan-wlan0-PiCar` (SSID `PiCar`) | WPA-PSK | Imager, 우선순위는 `nmcli connection modify netplan-wlan0-PiCar connection.autoconnect-priority 70` |
  | 51 | `Yeonsung University (open)` | 없음 | `nmcli con add type wifi ifname wlan0 con-name "Yeonsung University (open)" ssid "Yeonsung University" ...` (2026-11-10, av-brain) |
  | 50 | `Yeonsung University` | WPA-EAP(PEAP, 내부 GTC, `system-ca-certs=false`), 개인 학교 계정 | av-brain에서 복사 |

- 복사할 때: 파일 이름에 공백·괄호가 있어 따옴표 필수, `mac-address=` 줄 삭제, `chown root:root`, `chmod 600`, `sudo nmcli connection reload`. 비밀번호는 화면·디스크에 남기지 않았다(`sudo cat` → ssh 파이프 → `sudo tee`).
- 같은 SSID(`Yeonsung University`)가 open(51)과 EAP(50) 두 프로필로 있다. 학교 AP는 실제로 오픈망이었다(2026-11-10 조사). 연결되면 172.17.x 대역 주소를 받는다.
- `PiCar`에 붙으면 192.168.137.x 대역(게이트웨이 .1)을 받는다. Windows 모바일 핫스팟의 기본 대역과 같다.
- 벤치의 Wi-Fi 카드(`cars/wifi.py`)로 네트워크를 바꾸면 60초 안에 "확인"을 누르지 않을 때 원래 네트워크로 돌아간다. 새 네트워크 비밀번호는 `nmcli --ask`의 표준 입력으로만 넘긴다.
- 유선 프로필 `netplan-eth0`도 있다(자동 연결, 시험 안 함).

## Tailscale

- 공식 저장소로 설치, `sudo systemctl enable --now tailscaled`, `sudo tailscale up --hostname=carN`. **`--ssh`는 쓰지 않는다**(OpenSSH 키 인증 그대로).
- 기기 이름: `av-brain`, `car1`, `car2`, `car3`. MagicDNS로 `ssh car1`, `http://car1:8090`이 된다.
- SD카드를 다시 구우면 새 기기로 등록되어 `car1-1`처럼 이름이 붙는다 → 관리 콘솔에서 옛 기기 삭제. 기기마다 **Disable key expiry**(안 하면 약 6개월 뒤 끊김).
- PC와 차가 다른 네트워크에 있을 때는 직접 연결이 안 되고 DERP 중계(`tok`)를 거쳤고, 응답 시간이 38~322ms로 흔들렸다(2026-11-13, 11-16). 같은 네트워크(`PiCar`)에 PC를 붙이면 직접 연결된다.

## 부팅 설정 (`/boot/firmware/config.txt`)

| 설정 | 차량 | 목적 | 백업 |
|---|---|---|---|
| `dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4` | 4대 | 모터 ENA/ENB 하드웨어 PWM | av-brain `config.txt.bak-pretracer`, car1~3 `config.txt.bak-precars` |
| `enable_uart=1`, `dtoverlay=disable-bt` | av-brain | 이 프로젝트에서 넣은 것이 아님(작업 기록에 없음) | — |
| `dtparam=i2c_arm=on` + `/etc/modules`에 `i2c-dev`, `i2c-tools` | car3 | I2C 보드 시험(2026-11-20) | `config.txt.bak-pre-i2c` |
| `enable_uart=1`, `dtoverlay=miniuart-bt`, `cmdline.txt`에서 시리얼 콘솔 제거 | car3 | UART 시험(2026-11-20) | `config.txt.bak-pre-uart`, `cmdline.txt.bak-pre-uart` |
| `camera_auto_detect=1` | av-brain에서 확인 | OS 기본. OV5647 자동 인식 | — |

- USB 가젯 접속용 `dtoverlay=dwc2`(config.txt), `modules-load=dwc2,g_ether`(cmdline.txt, 한 줄 파일)는 Wi-Fi가 안 잡힐 때 첫 접속에만 썼다([새 차량 세팅](New-Car-Setup.md#2-첫-접속)).

## 권한 (GPIO, PWM, 카메라)

- PWM: 오버레이를 켜면 `/sys/class/pwm/pwmchip0`가 생기고 `export` 등이 `root:gpio` 그룹 쓰기 권한이다. 계정이 `gpio` 그룹이라 **sudo 없이** 듀티를 쓴다. 따로 만든 udev 규칙은 없다.
- GPIO 방향 핀(17, 27, 22, 23)과 LED·부저(16, 20, 21, 26)는 gpiozero(lgpio)로 sudo 없이 쓴다. 핀 상태는 `pinctrl get 12,13,17,27,22,23`.
- 카메라는 한 프로세스만 연다. av-brain의 `ks5023-pi`가 카메라와 GPIO를 잡고 있어서 `tracer-bench`가 시작할 때 멈춘다.
- 카메라 확인: `rpicam-hello --list-cameras`(새 libcamera 스택에서는 `vcgencmd get_camera`가 `detected=0`으로 나와 맞지 않는다).

## 패키지

- apt만 쓴다(Debian 13에 `pip` 없음): `python3-picamera2 python3-opencv python3-numpy python3-gpiozero python3-lgpio python3-pil`. car3에는 `i2c-tools`, `python3-serial`이 추가.
- 버전(av-brain, 2026-11-13): OpenCV 4.10.0(`cv2.aruco`에 `DICT_APRILTAG_36h11`, `ArucoDetector` 있음), numpy 2.2.4, picamera2 0.3.37, gpiozero 2.0.1.
- 가상환경이 필요하면 `--system-site-packages`(picamera2가 apt 패키지라서).

## 서비스와 포트

| 서비스 | 포트 | 차량 | 상태 |
|---|---|---|---|
| `ssh` | 22 | 4대 | 켜짐 |
| `tracer-bench` | 8090 (`0.0.0.0`, 인증 없음) | 4대 | 부팅 시 시작, 실패 시 3초 뒤 재시작 |
| `overhead` | 8090 | car3 | 천장 카메라 역할일 때 `tracer-bench` 대신(`Conflicts=`) |
| `tailscaled` | — | 4대 | 부팅 시 시작 |
| `ks5023-pi` | 8000 | av-brain | 원래 있던 콘솔. `tracer-bench` 시작 시 멈춤 |
| `avbrain-web` | 8080 | av-brain | 부팅 시작 비활성(2026-10-30) |

- 서비스 파일의 `User=`·경로는 차량 계정에 맞춰 설치된다([운영과 배포](Operations.md#서비스)).
- 로그: `journalctl -u tracer-bench -n 30 --no-pager`.

## 차량에 남아 있는 파일

| 위치 | 내용 |
|---|---|
| av-brain `~/` | `tracer.py`, `tracer_web.py`, `signs.py`, `params.json`, `sign_params.json`, `models/tsd_256x320.onnx`, `dataset/`, 수정 전 백업 `*.bak-pre*`, 벤치마크용 `~/bench/` |
| car1~3 `~/cars/` | `cars/`의 파일, `params.json`, `tag_params.json`(있으면) |
| car2 `~/cars/hw.json.bak-swapped` | 배선을 고치기 전 좌우 바꿈 설정(사용 안 함) |
| car3 `~/cars/*.bak-car3-experiments` | car3 디버깅 실험 전으로 되돌릴 때 만든 백업 |

## 확인 명령

```bash
ssh car1 'hostname; whoami; sudo -n true && echo sudo-ok; vcgencmd get_throttled; tailscale ip -4; nmcli -t -f ACTIVE,SSID,SIGNAL dev wifi | grep ^yes; systemctl is-active tracer-bench'
ssh car1 'nmcli -t -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY connection show'
ssh car1 'grep -v "^#" /boot/firmware/config.txt | grep -E "dtoverlay|dtparam|uart"'
bash cars/setup_pi.sh car1 --check     # 패키지·오버레이·카메라·코드·서비스를 보기만 한다
```

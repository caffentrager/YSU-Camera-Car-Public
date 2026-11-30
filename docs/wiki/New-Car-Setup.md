# 새 차량 세팅

[← 위키 홈](Home.md) · 관련: [Pi 시스템 설정](Pi-Settings.md), [하드웨어](Hardware.md), [운영과 배포](Operations.md), [안전 수칙](Safety.md)

car1~3을 만든 과정에서 정리한 순서. car4 등을 추가할 때 그대로 따른다.

## 1. SD카드 굽기

- Raspberry Pi Imager, **Raspberry Pi OS Lite 64비트**(Debian 13).
- "OS 사용자 지정": 호스트명 `carN`, 사용자(이름은 자유, 네 대를 같게 두면 편하다), Wi-Fi, 국가 `KR`, SSH 켜고 공개키 등록(비밀번호 로그인도 처음엔 같이 허용 — 키를 잃으면 접속 수단이 USB 가젯/카드 수정뿐).
- 같은 카드를 **복제하지 않는다**(Tailscale 노드 충돌). 카드마다 따로 굽는다.
- 용량 32GB 이상 권장(av-brain은 여유 1.5GB뿐이라 고생).
- 카드를 다시 구우면 SSH 호스트 키와 Tailscale 기기 정보가 바뀐다 → [문제 해결](Troubleshooting.md#접속).

## 2. 첫 접속

Wi-Fi가 안 잡히면 **USB 가젯 모드**로 접속한다.

1. SD카드를 PC에 꽂고 `bootfs`를 연다.
2. `config.txt` 맨 아래에 `dtoverlay=dwc2` 추가.
3. `cmdline.txt`는 **한 줄짜리 파일**이다. 줄바꿈 없이 `rootwait` 뒤에 ` modules-load=dwc2,g_ether`를 이어 붙인다.
4. 카드를 Pi에 꽂고 **데이터 케이블**로 Pi의 USB-C와 PC를 직접 연결(전원도 이 케이블, 모터 배선은 연결하지 않음).
5. 1~3분 뒤 `ssh <계정>@<호스트명>.local`. 안 풀리면 `ipconfig`로 RNDIS 어댑터의 `169.254.x.x` 대역을 보고 `arp -a`로 찾는다. Windows에서 RNDIS 드라이버를 수동 지정해야 할 수 있다.

## 3. Wi-Fi·Tailscale

- Wi-Fi 프로필은 av-brain에서 읽기 전용으로 복사한다(비밀번호는 화면·디스크에 남기지 않고 PC를 거치는 ssh 파이프로). 목록은 [차량 목록](Vehicles.md#wi-fi-프로필-av-brain과-car13-공통-2026-11-13).
- Tailscale: 공식 설치 후 `tailscale up --hostname=carN`. **`--ssh`는 쓰지 않는다**(OpenSSH 키 인증 유지). `tailscaled` 자동 시작 확인.
- Wi-Fi 프로필 파일은 `/etc/NetworkManager/system-connections/`(root, 600). 복사한 뒤 `mac-address=` 줄은 지우고 `sudo nmcli connection reload`. 설치 전에 `/var/lib/tailscale/tailscaled.state`가 이미 있으면 복제된 카드다.
- Tailscale 콘솔에서 옛 기기를 지우고(이름 충돌 방지), **Disable key expiry**를 켠다.

## 4. 패키지와 PWM 오버레이

```bash
sudo apt install python3-picamera2 python3-opencv python3-numpy   # pip 없음
sudo cp /boot/firmware/config.txt /boot/firmware/config.txt.bak-precars
echo 'dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4' | sudo tee -a /boot/firmware/config.txt
sudo reboot
```

재부팅 후 `ls /sys/class/pwm/pwmchip0`가 있는지 확인한다.

## 5. 코드 배포와 서비스

```bash
bash cars/setup_pi.sh carN     # 4~5단계를 한 번에: 패키지, PWM 오버레이, 코드, 서비스, 결과 보고 (--check는 보기만)
bash cars/deploy.sh carN -r    # 코드만: md5 비교 후 ~/cars/에 복사, -r이면 서비스 재시작
```

- `tracer-bench.service`를 등록·활성화한다. 파일의 `User=pi`, `/home/pi`는 자리표시이고 `deploy.sh -r`·`setup_pi.sh`가 실제 계정으로 바꿔 설치한다.
- `http://carN:8090`에서 영상이 나오고, `drive_ok`가 true, fps 약 60, `vcgencmd get_throttled`가 `0x0`이어야 한다.

## 6. 배선 확인 (전원 모두 분리 후)

1. ENA/ENB **점퍼 제거**, ENA→핀 32, ENB→핀 33, IN1~IN4→핀 11/13/15/16, GND→핀 14.
2. Pi 5V ← 드라이버의 5V 출력, GND 공통.
3. 전원을 넣기 **전에** 선이 알맞은 핀에 꽂혔는지 한 번 더 본다.

## 7. 핀 4개 직접 시험

바퀴를 띄우고 한 핀씩 70% 듀티로 2초 구동해 기대 결과와 비교한다.

| 핀 | 기대 |
|---|---|
| GPIO27 (IN2) | 오른쪽 후진 |
| GPIO17 (IN1) | 오른쪽 전진 |
| GPIO22 (IN3) | 왼쪽 후진 |
| GPIO23 (IN4) | 왼쪽 전진 |

결과가 다르면 **코드를 고치기 전에 배선을 먼저 의심**한다. car2가 실제로 좌우 채널이 바뀌고 IN1이 끊겨 있었고, 선을 고쳐서 av-brain과 같게 만들었다. 시험이 맞으면 반전 기본값(둘 다 켬)에서 양쪽 전진/후진이 같은 방향으로 도는지 확인한다.

## 8. 선 추적 확인과 튜닝

밝은 곳에서 흰 종이에 검은 선을 놓고, 바퀴를 띄운 채 선을 좌/중/우로 옮겨 `err`와 좌우 바퀴 명령 부호가 맞는지 본다. 이후 [튜닝 가이드](Tuning.md).

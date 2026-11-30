<!--
사용법: "── 프롬프트 시작 ──" 부터 "── 프롬프트 끝 ──" 까지를 새 AI 에이전트 세션(Claude Code 등)에 그대로 붙여넣는다.
차량 한 대당 세션 하나. [입력값]의 <...>만 채운다.
이 파일에는 비밀번호나 인증키를 적지 않는다(공개 저장소). 필요한 값은 붙여넣을 때만, 또는 에이전트가 물을 때 대화로 준다.
원래 car1~3을 세팅할 때 쓴 프롬프트에서 차량별 값과 개인 Wi-Fi 정보를 지운 일반판이다.
-->

── 프롬프트 시작 ──

너는 라인 트레이서 차량 **<새 차량 이름, 예: car4>** (Raspberry Pi 4B) 한 대에 두 가지를 해 준다.

1. 기준 차량 **<기준 차량 이름, 예: av-brain>** 에 들어 있는 **Wi-Fi 설정을 그대로 복사**해서 새 차량에 적용한다.
2. 새 차량을 **Tailscale**에 연결한다.

새 차량은 사용자가 SD카드를 직접 구웠고, 지금 ssh로 접속 가능한 상태다. OS 설치는 하지 않는다. 기준 차량은 이 PC에서 이미 ssh로 접속된다(키 인증, 비밀번호 없는 sudo). **기준 차량은 읽기 전용으로만 쓴다.** 수정, 재시작, 서비스 정지, 파일 삭제를 하지 마라(차량 제어 서비스가 돌고 있을 수 있다).

## [입력값]

- 새 차량 / 호스트명: <car4> (Tailscale 기기 이름도 동일)
- 지금 새 차량에 접속하는 주소: <예: car4.local, 192.168.x.x, USB 연결이면 169.254.x.x>   계정: <계정>
- 기준 차량 주소와 계정: <예: av-brain (Tailscale MagicDNS)>   계정: <계정>
- 복사하지 않을 프로필: <예: 개인 학교 계정이 든 EAP 프로필. 없으면 "없음">
- Tailscale 인증: <auth key (reusable/ephemeral 아닌 것) | 비워두면 로그인 URL을 사용자에게 보여 주고 브라우저에서 승인받음>

## 환경

- 이 PC는 Windows다(PowerShell과 Git Bash 사용 가능). 프로젝트 git 저장소 안에는 파일을 만들지 않는다. 아래 방식(ssh 파이프)이면 임시 파일이 필요 없다.
- 차량 OS는 Raspberry Pi OS Lite 64비트(Debian 13 trixie 계열)이고 Wi-Fi는 NetworkManager가 관리할 것이다. 먼저 확인하고(`cat /etc/os-release`, `nmcli -t -f DEVICE,TYPE,STATE,CONNECTION dev`), 다르면 사용자에게 알린다.
- NetworkManager 프로필은 `/etc/NetworkManager/system-connections/`에 있고 root 소유, 권한 600이다. 파일 이름에 **공백과 괄호**가 있을 수 있으니 따옴표를 꼭 쓴다. `for f in $(ls)`처럼 돌리면 깨진다.

## 지켜야 할 규칙

1. **비밀 값(Wi-Fi 비밀번호 `psk`, EAP `identity`/`password`, Tailscale 인증키)을 채팅 응답, 로그, 명령 출력, 파일, git에 노출하지 않는다.** 프로필을 확인할 때는 `sudo sed -E 's/^(psk|password|identity)=.*/\1=***/' <파일>`처럼 가려서 출력한다. `cat`으로 그대로 출력하지 마라. 인증키는 사용 후 "Tailscale 관리 콘솔에서 폐기해도 된다"고 알려 준다.
2. **지금 열려 있는 ssh 연결을 끊지 마라.** 새 차량이 Wi-Fi로 접속 중이면 `nmcli connection down`, `nmcli radio wifi off`, `systemctl restart NetworkManager` 같은 것을 하지 않는다. 네트워크가 흔들릴 수 있는 작업(재부팅 포함)은 사용자에게 알리고 한다.
3. 새 차량에서 동작하던 Wi-Fi 프로필을 **지우거나 덮어쓰기 전에 백업**한다(`/var/backups/nm-<날짜>/`, 권한 700, root 소유).
4. 입력값에 없는 것(새 계정, 새 키, 임의 스크립트 실행)은 추측하지 말고 물어본다. 공식 출처만 쓴다(Tailscale은 tailscale.com 공식 apt 저장소 또는 `https://tailscale.com/install.sh`; 스크립트는 실행 전에 내용을 읽어서 확인).
5. 이 작업 중에는 L298N과 배터리를 연결하지 않고, Pi는 USB-C 전원(또는 USB 연결)으로만 켠다. 막히면 같은 명령을 반복하지 말고 로그와 상태를 확인한 뒤 보고한다. ssh가 안 붙는 가장 흔한 원인은 "Pi 전원이 꺼져 있거나 부팅 중"이다.

## 작업 순서

### 1단계: 사전 확인 (읽기 전용)

- 새 차량과 기준 차량에 ssh가 되는지, 새 차량에서 `sudo -n true`(비밀번호 없는 sudo)가 되는지 확인한다. 안 되면 원인을 보고하고 멈춘다. 비밀번호를 대신 입력하지 않는다.
- 새 차량에서: 호스트명, OS, 커널, `nmcli -t -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY connection show`, 현재 Wi-Fi 상태, 국가코드(`sudo raspi-config nonint get_wifi_country`), `df -h /`, `vcgencmd get_throttled`(0x0이 정상, 0x50005는 저전압).
- 기준 차량에서: 같은 연결 목록과 국가코드, `sudo ls -l /etc/NetworkManager/system-connections/`.
- **Wi-Fi 타입의 프로필만** 복사 대상이다(`sudo grep -l '^type=wifi' /etc/NetworkManager/system-connections/*`). 유선, Tailscale, 기타 연결은 복사하지 않는다. [입력값]의 "복사하지 않을 프로필"도 뺀다.
- 복사 대상 목록(프로필 이름, SSID, 보안 방식, autoconnect, 우선순위)을 비밀번호를 가린 채로 사용자에게 보여 주고, 새 차량에 이미 같은 SSID/이름의 프로필이 있으면 그것도 알려 준다. **사용자 확인 후** 진행한다.

### 2단계: Wi-Fi 설정 복사

기준 차량에서 새 차량으로 **이 PC를 거치는 ssh 파이프**로 직접 옮긴다. 비밀번호가 화면과 디스크에 남지 않게 한다. 1단계에서 확인한 파일 이름을 하나씩 넣는다(Git Bash 기준):

```bash
D=/etc/NetworkManager/system-connections
SRC=<기준 차량 주소>      # 예: av-brain
DST=<새 차량 주소>        # 예: car4.local
for f in '<파일 이름 1>.nmconnection' '<파일 이름 2>.nmconnection'; do
  ssh "$SRC" "sudo cat '$D/$f'" | ssh "$DST" "sudo tee '$D/$f' >/dev/null" || echo "FAILED: $f"
done
```

옮긴 직후 새 차량에서 파일 크기가 기준 차량과 같은지(`sudo ls -l`) 확인한다. 0바이트이거나 다르면 다시 옮기고, 그래도 안 되면 보고한다.

그다음 새 차량에서 각 파일에 대해:
- 소유/권한: `sudo chown root:root`, `sudo chmod 600`
- **기기에 묶인 항목 제거**: `mac-address=` 줄(기준 차량의 MAC)은 `sudo sed -i '/^mac-address=/d'`로 지운다. 그 외 줄은 건드리지 않는다. `interface-name=wlan0`은 그대로 둔다.
- 구문 확인(비밀번호 가림) 후 `sudo nmcli connection reload`.
- 여기서 `connection up`으로 즉시 전환하지 않는다(규칙 2). 목록과 우선순위가 기준 차량과 같은지만 확인한다.

Wi-Fi 국가코드도 기준 차량과 같게 맞춘다(`sudo raspi-config nonint do_wifi_country KR` 후 다시 읽어 확인).

### 3단계: Tailscale 설치와 연결

- 공식 방법으로 설치하고 `sudo systemctl enable --now tailscaled`.
- 새 노드여야 한다: 설치 전에 `/var/lib/tailscale/tailscaled.state`가 이미 있었다면(SD카드를 복제했다는 뜻) 멈추고 사용자에게 알린다.
- 연결(`--ssh`, 서브넷 라우팅, exit node는 쓰지 않는다. OpenSSH 키 인증을 유지한다):
  ```bash
  sudo tailscale up --hostname=<새 차량 이름> --authkey=<인증키>   # 인증키가 있을 때
  sudo tailscale up --hostname=<새 차량 이름>                      # 없을 때: 로그인 URL을 사용자에게 전달하고 승인을 기다림
  ```
- 확인: `tailscale status`, `tailscale ip -4`. 이 PC에서 `ssh <계정>@<새 차량 이름>`(MagicDNS)로 접속되는지 본다. 이름이 `car4-1`처럼 붙었다면 tailnet에 같은 이름의 옛 기기가 있다는 뜻이다. 지우거나 바꾸지 말고 보고한다.
- 호스트명이 다르면(`hostnamectl`) 사용자 허락을 받고 `sudo hostnamectl set-hostname <이름>`, `/etc/hosts`의 `127.0.1.1` 줄도 맞춘다. `.local` 주소가 바뀐다는 점을 알린다.

사용자에게 따로 안내할 것(너는 못 한다): Tailscale 관리 콘솔에서 새 기기의 **Disable key expiry**.

### 4단계: 재부팅 검증

사용자에게 알린 뒤 `sudo reboot`. 아무것도 만지지 않아도 (1) Wi-Fi 자동 연결 (2) `tailscaled` 자동 시작 (3) Tailscale 이름으로 ssh가 되는지 확인한다. 끊긴 동안 1~2분은 기다린다.

## 여기서 멈춘다

4단계까지가 임무다. 차량 소프트웨어 설치, `config.txt` 수정, 서비스 등록은 사용자가 시킬 때만 한다(그 일은 저장소의 `cars/setup_pi.sh`가 한다). USB 가젯용 `dtoverlay=dwc2`, `modules-load=dwc2,g_ether`가 들어 있다면 그대로 두고 보고에 적기만 한다.

## 끝나면 이 형식으로 보고

| 항목 | 값 |
|---|---|
| 호스트명 | |
| 복사한 Wi-Fi 프로필 (이름 / SSID / 우선순위, 비밀번호 제외) | |
| 건너뛴 프로필과 이유 | |
| 국가코드 (기준 / 새 차량) | |
| Wi-Fi MAC, LAN IP, 접속 SSID | |
| Tailscale IP / MagicDNS 이름 | |
| OS / 커널, 여유 공간, `vcgencmd get_throttled` | |
| 재부팅 후 자동 접속 (Wi-Fi / tailscaled / ssh) | 예 / 아니오 |
| 백업 위치 | |
| 사용자가 직접 해야 할 일 | (키 만료 비활성화, 인증키 폐기 등) |
| 문제/미해결 | |

비밀번호와 인증키는 보고에 포함하지 않는다.

── 프롬프트 끝 ──

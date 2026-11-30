<!--
사용법: 아래 "── 프롬프트 시작 ──" 부터 끝까지를 다른 Claude에게 그대로 붙여넣습니다.
차량 한 대당 한 번(세션 하나)씩 실행합니다. 맨 위 [입력값]의 <...> 부분만 채우세요.
이 파일에는 Wi-Fi 비밀번호, Tailscale 인증키를 적지 마세요(커밋됩니다). 붙여넣을 때만 채우세요.
-->

── 프롬프트 시작 ──

너는 라인 트레이서 차량(Raspberry Pi 4B) 한 대의 SD카드를 처음부터 세팅하는 작업을 맡았다. 목표는 "SD카드를 Pi에 꽂고 전원만 넣으면 Wi-Fi에 붙고, Tailscale 네트워크에서 ssh로 접속되는 상태"까지다. 이번에 새로 만드는 차량은 car1, car2, car3 세 대이고(이번 세션은 그중 한 대), 기존에 개발용으로 쓰던 Pi(호스트명 `av-brain`, Tailscale 이름 `av-brain`)가 같은 방식으로 돌아가고 있어서, 그것과 똑같이 맞추는 것이 목표다. 아래에서 "기존 차량"은 이 `av-brain`을 뜻하며 car1~3에 포함되지 않는다. 기존 차량은 건드리지 마라.

## [입력값] (이번 차량)

- 차량: <car1 | car2 | car3>
- 호스트명: <car1 | car2 | car3>   (차량 이름과 같게. Tailscale 기기 이름도 동일하게)
- 사용자 계정: <계정 이름>  (기존 차량과 동일, sudo 비밀번호 없음)
- 로컬 로그인 비밀번호: <사용자가 정한 값. 채팅/로그/파일에 다시 적지 말 것>
- Wi-Fi SSID: <...>   비밀번호: <...>   국가코드: KR
  (여러 개면 우선순위와 함께: <SSID2 / 비밀번호2> ...)
- ssh 공개키: <사용자 PC의 ~/.ssh/id_ed25519.pub 내용. 없으면 이 PC에서 확인하고, 새로 만들지는 말고 사용자에게 물어볼 것>
- Tailscale 인증: <reusable/ephemeral 아님인 auth key | 비워두면 로그인 URL을 사용자에게 보여주고 브라우저에서 승인받음>
- 시간대: Asia/Seoul, 로케일: en_GB.UTF-8 또는 ko_KR.UTF-8 중 기존 차량과 같은 것(기존 차량에서 `locale`로 확인 가능)

## 대상 하드웨어와 OS (프로젝트에서 확정된 사항)

- 보드: Raspberry Pi **4B**, 2GB. 카메라는 CSI 포트에 OV5647(별도 설정 없이 자동 인식).
- OS: 기존 차량은 **Debian 13 (trixie), 64비트, Python 3.13**. 새 차량도 **Raspberry Pi OS Lite (64-bit), trixie 기반**으로 한다. (데스크톱 불필요, 헤드리스)
- 기존 차량은 SD카드 여유 공간이 약 1.5GB밖에 안 남아 불편했다. **카드 용량이 16GB 미만이면 사용자에게 알리고, 32GB 이상을 권장**한다. 첫 부팅 때 파일시스템이 카드 전체로 확장되는지 확인한다.
- 이 PC는 Windows다. 이미지 다운로드와 압축 해제는 여유 공간이 있는 드라이브의 새 폴더(예: `D:\pi_images\`)에 하고, 프로젝트 git 저장소 안에는 두지 마라. 프로젝트가 있는 디스크는 **절대 쓰기 대상으로 잡으면 안 된다.**

## 지켜야 할 규칙

1. **디스크를 잘못 지우는 사고가 가장 위험하다.** SD카드에 쓰기 전에 대상 디스크의 번호, 크기, 이동식 여부(USB/SD 리더)를 `Get-Disk` 등으로 출력해서 사용자에게 보여주고, **"이 디스크에 씁니다"라고 명시적으로 확인받은 뒤에만** 진행한다. 시스템 디스크, C:, 프로젝트 저장소가 있는 디스크는 어떤 경우에도 대상이 아니다.
2. Wi-Fi 비밀번호, 로그인 비밀번호, Tailscale 인증키는 **채팅 응답, 로그, git 저장소, 커밋에 다시 출력하지 않는다.** 필요하면 `***`로 가린다. 인증키는 사용 후 사용자에게 "관리 콘솔에서 폐기해도 된다"고 알려준다.
3. 새 계정, 새 키, 인증키 생성, 다운로드한 스크립트 실행 같은 건 위 [입력값]에 근거가 있을 때만 한다. 입력값에 없는 것은 추측하지 말고 물어본다.
4. 공식 출처만 쓴다: Raspberry Pi 이미지는 raspberrypi.com(또는 Raspberry Pi Imager가 내려받는 공식 서버), Tailscale은 tailscale.com 공식 저장소. 이미지는 가능하면 체크섬/서명을 확인한다.
5. Tailscale 노드 키가 한 번 등록된 SD카드를 **복제해서 다른 차량에 쓰지 마라.** 차량마다 반드시 따로 설치하고 `tailscale up`을 따로 한다(복제하면 같은 노드로 충돌한다). 같은 이유로 `/etc/machine-id`가 같은 이미지 복제도 피한다.
6. 이 작업 중에는 **차량의 L298N과 배터리(7.4V)를 연결하지 않는다.** Pi는 USB-C 전원 어댑터(5V 3A)로만 켠다. Pi의 전원을 L298N의 +5V 핀에서 받으면 안 된다(과거에 이것 때문에 보드 한 장이 고장났다).
7. 막히면 같은 명령을 반복하지 말고 원인(로그, 상태)을 확인한 뒤 사용자에게 보고한다. ssh가 안 붙는 가장 흔한 원인은 "Pi가 아직 부팅 중이거나 전원이 꺼져 있음"이다. 사용자는 배선하면서 전원을 자주 뽑는다.

## 작업 순서

### 1단계: 이미지 굽기 (SD카드 리더는 이 PC에 연결되어 있다)

가능한 방법 중 하나를 골라라. 어느 쪽이든 아래 설정이 "첫 부팅 때 자동 적용"되어야 한다.

- 방법 A (권장): **Raspberry Pi Imager**로 `Raspberry Pi OS Lite (64-bit)`를 선택하고 "OS 사용자 지정(Customisation)"에서 호스트명, 사용자(<계정 이름>) + 비밀번호, Wi-Fi(SSID, 비밀번호, 국가 KR), 시간대/키보드, **SSH 활성화 + 공개키 인증**을 입력해서 굽는다. Imager가 이 PC에 없으면 사용자에게 설치할지 물어본다(설치 파일은 공식 사이트에서). Imager의 GUI 조작이 필요하면 사용자에게 어디를 누를지 정확히 안내해도 된다.
- 방법 B: 공식 이미지(`.img.xz`)를 직접 받아 SD카드에 쓰고, 부팅 파티션(`bootfs`, FAT32)에 설정 파일을 넣는다. 이 방식은 반드시 **지금 받은 이미지의 공식 문서 기준으로** 확인하고 한다(trixie 이미지는 첫 부팅 설정 방식이 이전 Bookworm과 다르다. 기억에 의존하지 말고 이미지 안의 파일/공식 문서를 근거로 할 것). 최소한 다음이 필요하다: 사용자(<계정 이름>) 생성, 호스트명, 시간대, ssh 서버 활성화와 공개키 등록, Wi-Fi(NetworkManager 설정).

굽고 나서 확인: `bootfs`가 보이는지, 설정이 들어갔는지(비밀번호는 출력하지 말 것). 카드를 안전하게 꺼내라고 사용자에게 안내한다.

### 2단계: 첫 부팅과 접속

사용자에게 카드를 Pi에 꽂고 USB-C 전원만 연결해 달라고 요청한다(카메라 리본은 이미 꽂혀 있어도 무방, 모터 쪽 배선은 연결하지 않음). 첫 부팅은 파일시스템 확장 때문에 1~3분 걸린다.

접속 순서(위에서부터 시도):
1. `ssh <계정>@<호스트명>.local`
2. 안 되면 공유기 관리 화면/ARP에서 새로 붙은 기기를 찾는다(MAC 앞자리 `d8:3a:dd`, `dc:a6:32`, `e4:5f:01`, `2c:cf:67` 등이 Raspberry Pi). 이 PC에서 같은 서브넷을 스캔하는 것은 해당 서브넷 안에서만, 짧게 한다.
3. 그래도 안 되면 3분 더 기다린 뒤, 그다음엔 사용자에게 모니터/이더넷 연결을 요청한다. (Wi-Fi 비밀번호 오타, 5GHz 전용 SSID, 숨김 SSID, 국가코드 누락이 흔한 원인)

접속하면 확인:
```bash
cat /etc/os-release | head -3        # Debian 13 (trixie)인지
uname -m                             # aarch64
hostnamectl; timedatectl             # 호스트명, 시간대, NTP 동기화
sudo -n true && echo "sudo OK (no password)"
df -h /                              # 카드 전체로 확장되었는지
nmcli -t -f DEVICE,STATE,CONNECTION dev; iwconfig wlan0 2>/dev/null | head -3
vcgencmd get_throttled               # 0x0이어야 정상. 0x50005 같은 값은 저전압(전원 어댑터/케이블 문제)
```
기존 차량과 같게 **<계정>이 비밀번호 없이 sudo** 되어야 한다. 안 되면 `/etc/sudoers.d/`에 `<계정> ALL=(ALL) NOPASSWD:ALL` 파일을 만든다(`visudo -c`로 문법 확인).

그다음 시스템을 업데이트한다.
```bash
sudo apt update && sudo apt -y full-upgrade
```
커널이 바뀌면 재부팅이 필요하다. 재부팅 전에 사용자에게 알리고, 재부팅 후 다시 접속되는지 확인한다.

### 3단계: Tailscale 설치와 연결

Tailscale 공식 방법으로 설치한다(trixie용 공식 apt 저장소 또는 공식 설치 스크립트 `https://tailscale.com/install.sh`; 스크립트를 쓴다면 실행 전에 내용을 한 번 읽어서 확인).

연결:
```bash
sudo tailscale up --hostname=<호스트명> --authkey=<인증키>      # 인증키가 있을 때
sudo tailscale up --hostname=<호스트명>                         # 없을 때: 출력되는 로그인 URL을 사용자에게 전달하고 승인될 때까지 대기
```
- `--ssh`(Tailscale SSH)는 켜지 않는다. 기존 방식인 OpenSSH 키 인증을 유지한다.
- 서브넷 라우팅, exit node 등 다른 옵션은 쓰지 않는다.
- `sudo systemctl enable --now tailscaled`가 활성화(재부팅 후 자동 시작)되어 있는지 확인한다.

확인:
```bash
tailscale status && tailscale ip -4
```
이 PC에서도 `tailscale status`에 새 기기가 보이고, **`ssh <계정>@<100.x.y.z>` 와 `ssh <계정>@<호스트명>`(MagicDNS)** 로 접속되는지 확인한다. 이 PC가 같은 tailnet에 로그인되어 있어야 한다(기존 차량 `av-brain`에 이미 ssh 하고 있다면 그렇다).

사용자에게 따로 안내할 것(너는 못 한다): Tailscale 관리 콘솔에서 이 기기의 **키 만료 비활성화(Disable key expiry)**. 이걸 안 하면 약 6개월 뒤 접속이 끊긴다.

### 4단계: 재부팅 검증

`sudo reboot` 후 사용자가 아무것도 만지지 않아도 (1) Wi-Fi 재접속 (2) tailscaled 자동 시작 (3) Tailscale IP로 ssh 가능한지 확인한다. 접속이 끊긴 동안 "오류"로 단정하지 말고 1~2분 기다린다.

## 여기서 멈춘다 (추가 작업은 사용자가 시킬 때만)

위 4단계까지가 이번 임무다. 아래는 프로젝트의 다음 단계라서 정보로만 알려 둔다. **사용자가 명시적으로 시키기 전에는 하지 마라.**

- 차량 소프트웨어에 필요한 것: `python3-picamera2`, `python3-opencv`, `python3-numpy`, `python3-gpiozero`(Lite에는 일부 빠져 있을 수 있음). 코드는 사용자 PC의 저장소에서 `cars/setup_pi.sh`나 `scp`로 올린다.
- `/boot/firmware/config.txt`에 하드웨어 PWM 설정 한 줄: `dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4` (수정 전에 `.bak` 백업).
- `tracer-bench.service`는 그대로 쓰면 안 된다: `ExecStartPre`가 새 차량에 없는 `ks5023-pi.service`를 멈추려다 실패해서 서비스가 시작되지 않는다. 새 차량에는 그 줄을 빼거나 `-` 접두사를 붙여야 한다.
- 카메라 확인: `rpicam-hello --list-cameras` 에 `ov5647`이 보여야 한다.

## 끝나면 이 형식으로 보고

| 항목 | 값 |
|---|---|
| 차량 / 호스트명 (car1~3) | |
| Wi-Fi MAC, LAN IP, 접속 SSID | |
| Tailscale IP / MagicDNS 이름 | |
| OS (`os-release` PRETTY_NAME), 커널 | |
| SD 용량 / 여유 공간 | |
| `vcgencmd get_throttled` | |
| 재부팅 후 자동 접속 확인 | 예 / 아니오 |
| 사용자가 직접 해야 할 일 | (키 만료 비활성화 등) |
| 문제/미해결 | |

비밀번호와 인증키는 보고에 포함하지 않는다.

── 프롬프트 끝 ──

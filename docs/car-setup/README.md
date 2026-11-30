# 새 차량 네트워크 세팅

새로 구운 Pi를 **Wi-Fi에 자동으로 붙고 Tailscale로 어디서나 ssh 되는 상태**로 만드는 단계. 사람이 직접 해도 되고, AI 에이전트(Claude Code 등)에게 맡겨도 된다.

| 파일 | 용도 |
|---|---|
| [network-setup-prompt.md](network-setup-prompt.md) | 기존 차량의 Wi-Fi 프로필을 새 차량에 복사 + Tailscale 연결. 에이전트에게 그대로 붙여넣는 프롬프트 |
| [../sd-card-setup-prompt.md](../sd-card-setup-prompt.md) | SD카드 굽기부터 맡기는 프롬프트(미사용 초안. 실제로는 Raspberry Pi Imager로 사람이 구웠다) |

전체 순서(SD카드 → 첫 접속 → 네트워크 → 패키지 → 배선 시험)는 [위키: 새 차량 세팅](../wiki/New-Car-Setup.md).

## 비밀 정보는 여기에 적지 않는다

원래 이 폴더에는 차량 Wi-Fi(`PiCar`)와 로그인 비밀번호가 평문으로 적힌 파일이 있었고, 그 때문에 원래 저장소는 공개할 수 없었다. 공개본에서는 그 파일을 뺐다.

- Wi-Fi 비밀번호, 로그인 비밀번호, Tailscale 인증키는 **프롬프트를 붙여넣을 때만** 채우고, 이 저장소의 파일에는 적지 않는다.
- 팀 안에서 공유할 접속 정보는 비공개 메모(팀 드라이브, 비밀번호 관리자)에 둔다. 무엇을 받아야 하는지는 [시작하기](../getting-started/README.md#비밀-정보는-따로-받는다).

## 한 번 정해 두면 편한 것

| 항목 | 지금까지 쓴 값 | 메모 |
|---|---|---|
| 호스트명 | `av-brain`, `car1`, `car2`, `car3` | Tailscale 기기 이름도 같게. MagicDNS로 `ssh car1`이 된다 |
| 계정 | 네 대 모두 같은 이름 하나 | 서비스 파일 경로가 같아진다. sudo 비밀번호 없음, SSH 키 인증 |
| 공용 Wi-Fi | `PiCar` (팀 공유기/핫스폿) | 어느 장소에서든 이 이름의 AP만 켜면 네 대가 붙는다 |
| 국가코드 / 시간대 | `KR` / `Asia/Seoul` | |
| Tailscale | `--ssh` 안 씀, 기기마다 **Disable key expiry** | 안 하면 약 6개월 뒤 접속이 끊긴다 |

PC 쪽 `~/.ssh/config` 예:

```
Host av-brain car1 car2 car3
    User <계정>
    IdentityFile ~/.ssh/<키 파일>
```

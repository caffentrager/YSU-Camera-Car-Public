# 첫 주 체크리스트

[← 인수인계](README.md)

하루 2~3시간 기준. 순서대로 하면 금요일에는 차를 직접 한 바퀴 돌려 보고 주행 기록을 남길 수 있다. 막히면 [문제 해결](../wiki/Troubleshooting.md)을 먼저 본다.

## 1일차: 읽기와 안전

- [ ] [인수인계 안내](README.md), [안전 수칙](../wiki/Safety.md), [프로젝트 개요](../wiki/Overview.md)
- [ ] [하드웨어와 배선](../wiki/Hardware.md)의 **L298N ↔ Pi 핀 표**와 **전원 구성 그림**을 실물 차량과 대조해 본다(전원은 끈 상태로)
- [ ] [용어집](../wiki/Glossary.md)에서 ARM, err, ROI, throttled만이라도 익힌다
- [ ] 비밀 정보(계정, `PiCar` 비밀번호, Tailscale)를 받을 사람을 정한다([인수인계](README.md#비밀-정보는-따로-받는다))

## 2일차: PC에서 전부 돌려 보기

차량 없이 된다. Python 3와 OpenCV(4.7 이상), numpy만 필요하다.

```powershell
git clone <이 저장소 주소>
cd <저장소 폴더>
pip install opencv-python numpy
```

저장소 루트에서 아래를 하나씩 돌린다. 2026-11-30에 개발 PC(Windows, Python 3.14, OpenCV 4.13)에서 전부 통과했다.

| 명령 | 기대 결과 | 무엇을 시험하나 |
|---|---|---|
| `python av-brain\test_track.py` | `15 passed` + 시뮬레이션 표 | 라인 추적·교차로, 합성 코스 폐루프 주행 |
| `python av-brain\test_signs.py` | `11 passed` | 표지판 정지·감속 상태 머신 |
| `python cars\test_track.py` | `10 passed` + 시뮬레이션 표 | car1~3용 라인 추적 |
| `python cars\test_color.py` | `7 passed` | 검은 바탕 컬러선 |
| `python cars\test_tags.py` | `17 passed` | AprilTag 명령, 앞차 거리·추종 |
| `python cars\test_indicator.py` | `8 passed` | LED·부저 |
| `python cars\test_wifi.py` | `10 passed` | Wi-Fi 바꾸기·자동 되돌림 |
| `python cars\test_overhead.py` | `8 passed` | 천장 카메라 좌표 계산 |
| `python cars\test_webcam.py` | `3 passed` | 웹캠 입력 |
| `python webcam3d\test_vision.py` | `10 passed` | 태그 6자유도 |
| `python covolt\test_covolt.py` | `ok` 5줄 | COVOLT I2C 드라이버(가짜 버스) |

시뮬레이션 표 읽는 법: `progress`(코스를 몇 % 갔나), `mean dev`(선에서 평균 몇 픽셀 벗어났나), `lost%`(선을 놓친 비율). `basic`과 `advanced`(고급 트래커)를 같은 코스에서 비교한다. 헤어핀에서 기본 방식이 크게 벗어나는 것이 고급 트래커를 만든 이유다.

데모도 띄워 본다:

- [ ] `run_demo.bat` → <http://localhost:9000> (가상 차 3대), <http://localhost:9000/3d> (3D 화면, 마우스 드래그·휠, `1`/`2`/`3` 시점)
- [ ] `run_webcam3d_demo.bat` → <http://localhost:9100>. 웹캠이 있으면 `run_webcam3d.bat`과 인쇄한 태그(`cars\tags\tags_id0-20_60mm.pdf`, 100% 크기로 인쇄)

## 3일차: 차량에 접속

- [ ] PC에 SSH 키가 없으면 만든다: `ssh-keygen -t ed25519`
- [ ] Tailscale을 PC에 설치하고 팀 tailnet에 들어간다(또는 같은 `PiCar` Wi-Fi에 붙는다)
- [ ] `~/.ssh/config`에 차량을 등록한다([car-setup](../car-setup/README.md#한-번-정해-두면-편한-것)). 처음 한 번은 비밀번호로 들어가 `ssh-copy-id`로 키를 등록한다
- [ ] Pi는 **별도 5V 3A**로 켜고 1~2분 기다린 뒤 `ssh car1` → `vcgencmd get_throttled`가 `0x0`인지
- [ ] 코드 대조: `bash cars/verify_deployed.sh car1 car2 car3`(Git Bash). `all files identical`이 아니면 ARM이 아닐 때 `bash cars/deploy.sh carN -r`
- [ ] 브라우저로 `http://car1:8090` → 영상이 나오고 fps가 약 60인지

## 4일차: 바퀴 시험과 벤치 익히기

**바퀴를 바닥에서 띄운 채로** 한다.

- [ ] 벤치의 **모터 점검** 카드: 바퀴별 전진/후진. 방향이 틀리면 코드보다 배선부터 의심한다([새 차량 세팅 7단계](../wiki/New-Car-Setup.md#7-핀-4개-직접-시험))
- [ ] **수동 조종** 카드: 어느 속도부터 바퀴가 실제로 구르는지(그 아래는 삑 소리만 난다) 적어 둔다
- [ ] ARM → STOP(스페이스바) → 탭을 닫으면 1초 안에 멈추는지(heartbeat)
- [ ] 흰 종이에 검은 선(또는 검은 바탕에 컬러 테이프)을 놓고 선을 좌/중/우로 옮기며 `err`와 좌우 바퀴 명령의 부호가 맞는지

## 5일차: 첫 주행과 기록

- [ ] 밝은 곳, 떨어질 곳 없는 바닥에 코스를 만든다(무광 바닥, 선 폭 2~3cm)
- [ ] [튜닝 가이드](../wiki/Tuning.md)의 순서대로: 카메라 노출 → 검색 영역 → `BASE_SPEED` 0.3, `KD=0`에서 `KP`만
- [ ] 한 손은 스페이스바 위에. 주행 중에는 벤치 탭을 열어 두는 것이 ARM 유지 조건이다(car1~3은 영상을 봐도 제어 60fps 유지)
- [ ] 주행 기록을 남긴다: `/api/state`를 초당 수십 번 읽어 CSV로 저장하는 스크립트(첫 과제로 좋다, [next-year.md](next-year.md)). 예시와 분석 코드는 [docs/data](../data/README.md)
- [ ] 끌 때는 `ssh carN sudo poweroff` 후 LED가 꺼지면 전원을 뺀다
- [ ] 오늘 바꾼 값과 결과를 팀 기록에 남긴다(파라미터는 `GET /api/state`의 `params`)

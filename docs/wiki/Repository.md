# 저장소 구조

[← 위키 홈](Home.md) · 관련: [운영과 배포](Operations.md)

이 저장소는 원래 개발 저장소(비공개)를 2026-11-30에 **공개본**으로 옮긴 것이다. 코드는 원래 `main` 그대로이고, 비밀 정보를 지우고 폴더를 정리했다(아래 "공개본에서 바뀐 것").

```
├─ av-brain/              0호기 코드 (차량에서는 ~/ 에 둔다)
│   ├─ tracer.py            카메라, 라인 검출, PID, L298N, 교차로, 표지판 연동
│   ├─ tracer_web.py        웹 벤치 (:8090)
│   ├─ signs.py             YOLO 표지판 인식, 정지/감속 상태 머신
│   ├─ test_track.py        라인 추적·교차로 단위 테스트 + 합성 폐루프 시뮬레이션
│   ├─ test_signs.py        표지판 로직 테스트
│   ├─ tracer-bench.service 부팅 시 벤치 자동 시작(systemd)
│   └─ model-tools/         ONNX 디코딩 검증(check_decode.py), Pi 지연 측정(bench_dnn.py)
├─ cars/                  car1~3 코드 (av-brain에서 fork, 차량에서는 ~/cars/)
│   ├─ tracer.py, tracer_web.py, test_track.py   라인 추적·벤치 (컬러선, 영상 스레드 분리)
│   ├─ tags.py              AprilTag 명령, 뒷면 태그 거리·추종
│   ├─ indicator.py         상태 LED·부저
│   ├─ wifi.py              벤치의 Wi-Fi 바꾸기(확인 안 하면 60초 뒤 되돌림)
│   ├─ overhead.py          천장 카메라 노드(지붕 태그 → 바닥 좌표), overhead.service
│   ├─ make_tags.py, tags/  인쇄용 태그 만들기 / 만들어 둔 PDF·PNG
│   ├─ setup_pi.sh          새 Pi 세팅 한 번에 (패키지, PWM, 코드, 서비스, 보고)
│   ├─ deploy.sh            코드 배포 (md5 비교, -r 재시작)
│   ├─ verify_deployed.sh   차량 파일과 이 폴더 대조 (아무것도 안 바꿈)
│   └─ test_*.py            각 모듈 테스트 (PC에서 실행)
├─ showcase/              전시 대시보드(server.py, :9000)와 3D 화면
├─ webcam3d/              USB 웹캠 → 태그 6자유도 → 브라우저 3D (:9100)
├─ esp32/                 ESP32-CAM C++ 트래커 + PC 골든 테스트
├─ covolt/                COVOLT 보드(I2C 0x11) 드라이버, UART 조사 스크립트
├─ install_all.sh         전시 PC: 모든 차 세팅 → 대조 → 대시보드
├─ run_*.bat              Windows 데모 실행 파일
└─ docs/wiki/             모든 문서 (이 위키). sample_drive_log.csv(주행 기록 예시),
                          junction-wip.patch(옛 교차로 1차 구현, 원래 저장소 기준이라 그대로 적용되지 않을 수 있음)
```

## 테스트

저장소 루트에서 PC로 실행한다(Python 3, `opencv-python` 4.7 이상, `numpy`). 2026-11-30 개발 PC(Windows, Python 3.14, OpenCV 4.13)에서 전부 통과.

| 명령 | 결과 | 대상 |
|---|---|---|
| `python av-brain/test_track.py` | 15 passed + 시뮬레이션 표 | 라인 추적·교차로, 합성 코스 폐루프 |
| `python av-brain/test_signs.py` | 11 passed | 표지판 상태 머신 |
| `python cars/test_track.py` | 10 passed + 시뮬레이션 표 | car1~3 라인 추적 |
| `python cars/test_color.py` | 7 passed | 검은 바탕 컬러선 |
| `python cars/test_tags.py` | 17 passed | AprilTag 명령, 앞차 거리·추종 |
| `python cars/test_indicator.py` | 8 passed | LED·부저 |
| `python cars/test_wifi.py` | 10 passed | Wi-Fi 바꾸기·되돌림 |
| `python cars/test_overhead.py` | 8 passed | 천장 카메라 좌표 |
| `python cars/test_webcam.py` | 3 passed | 웹캠 입력 |
| `python webcam3d/test_vision.py` | 10 passed | 태그 6자유도 |
| `python covolt/test_covolt.py` | ok 5개 | COVOLT I2C(가짜 버스) |

시뮬레이션 표: `progress` 코스 진행률, `mean dev`/`max dev` 선에서 벗어난 픽셀, `lost%` 선 놓친 비율, `ms/frame` 처리 시간. 같은 코스에서 `basic`과 `advanced`를 비교한다.

## 규칙

- **`.gitignore` 대상**: `params.json`, `sign_params.json`, `tag_params.json`, `hw.json`, `models/`, `*.onnx`, `*.pt`, `dataset/`, `webcam3d/settings.json`, `dist/`. 튜닝 값·모델은 **차량에만** 있고 저장소에 없다.
- **줄바꿈**: `.gitattributes`로 `*.py`, `*.sh`, `*.service`, `*.md` 등을 LF 고정(`*.bat`은 CRLF). Windows에서 파일을 Pi로 직접 복사할 때 CRLF가 섞이면 shebang이 깨진다.
- **차량별 설정**은 코드에 넣지 않고 차량의 `params.json`으로 둔다(바퀴 반전, `BALANCE`, `VFLIP`/`HFLIP`, 노출, `MIN_DRIVE`, 선 색, 태그 임계). 배선이 다른 차량용으로 `hw.json`(LEFT, RIGHT, EN_CHANNEL, INDICATOR)을 읽는 기능이 `cars/`에 있다.
- **fork 주의**: `cars/`는 av-brain 코드를 복사해 교차로·표지판을 뺀 것이라, PID/구동/추적 수정은 양쪽에 따로 반영해야 한다.
- **비밀 정보 금지**: 이 저장소는 공개다. 비밀번호·인증키·계정은 커밋하지 않는다([안전 수칙](Safety.md#데이터계정)).

## 공개본에서 바뀐 것

| 바뀐 것 | 이유 |
|---|---|
| 루트의 `tracer.py` 등 → `av-brain/` | car1~3의 `cars/tracer.py`와 헷갈리지 않게 |
| `docs/car-setup/`(차량별 접속 정보·세팅 프롬프트) 삭제 | 평문 비밀번호, 개인 Wi-Fi 이름, 학교 계정 프로필 정보가 있었음 |
| Tailscale IP, 로그인 계정 이름 → 호스트 이름(`av-brain`, `car1`)과 `<계정>` | 개인 정보. 접속은 `~/.ssh/config`나 `CAR_USER`로 |
| 서비스 파일 `User=pi`, `/home/pi` (자리표시) | `deploy.sh -r`·`setup_pi.sh`가 설치할 때 실제 계정으로 바꿔 넣는다 |
| 배포 스크립트의 계정 고정 제거 | `~/.ssh/config`의 `User` 또는 `CAR_USER` 환경 변수 |
| 테스트·데모 데이터의 개인 Wi-Fi 이름 → `HomeAP`, `MyLab` | 개인 정보 |
| `av-brain/model-tools/`, `docs/wiki/sample_drive_log.csv`, `covolt/uart_probe.py` 추가 | 원래 저장소 밖(개발 PC)에 있던 도구·데이터 |
| 문서를 모두 `docs/wiki/`로(`STATUS.md` → `AV-Brain-Status.md` 등), 에이전트용 프롬프트(SD 설치, 시연장 PC) 삭제 | 문서를 한곳에 |

빠진 것: 원래 저장소의 git 이력(비밀번호가 이력에 남아 있어서), `car3-debug` 브랜치의 실험 코드(주행 로그 `/api/log.csv`, 선 놓친 순간 사진, `LOST_FWD`/`MIN_SPEED`/`WHEEL_DEAD`). `sample_drive_log.csv`는 그 실험 코드로 찍은 것이다.

## 모델 파일 (저장소 밖)

- PC: 저장소 밖 폴더(예: `av-brain/model-tools/models/`, `.gitignore`됨)에 `tsd/best.pt`, `onnx/tsd_*.onnx`(320, 416, 640, 256×320), 독립 venv(Python 3.12 + torch CPU + ultralytics).
- Pi(av-brain): `~/models/tsd_256x320.onnx`. 다시 만드는 법은 [표지판 인식](Sign-Detection.md#모델-다시-만들기-공개본에는-모델-파일이-없다).

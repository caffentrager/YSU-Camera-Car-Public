# YSU Camera Car — 카메라 라인 트레이서

Raspberry Pi 4 + CSI 카메라로 **바닥의 선을 따라가는 2륜 자율주행 차량**을 만든 2026년 가을 프로젝트의 코드와 기록입니다.
PID 라인 추적, YOLO 표지판 인식, 교차로, AprilTag 명령·앞차 거리 측정, 천장 카메라 + 3D 관제 화면까지 다룹니다.

**📖 문서: [위키 홈](docs/wiki/Home.md)** · 처음 해 보면 [시작하기](docs/getting-started/README.md)(첫 주 체크리스트, 교훈, 다음 과제)

## 무엇이 되고, 무엇이 아직인가

| 표기 | 뜻 |
|---|---|
| ✅ | 실제 차량·하드웨어에서 확인 |
| 🧪 | PC 테스트·합성 영상으로만 확인 |
| ❓ | 아직 안 해 봄 |

| 기능 | 상태 | 문서 |
|---|---|---|
| 하드웨어 PWM 모터 구동, 카메라 60fps, 부팅 시 웹 벤치 자동 시작 (4대) | ✅ | [하드웨어](docs/wiki/Hardware.md) |
| 기본 라인 추적 + PID, 웹에서 실시간 튜닝 (av-brain) | ✅ 주행·튜닝함 | [라인 추적](docs/wiki/Line-Tracking.md), [튜닝](docs/wiki/Tuning.md) |
| 고급 라인 추적 (블랙햇 + 띠 추적 + 곡선 피팅) | 🧪 Pi에서 60fps, 실주행 ❓ | [라인 추적](docs/wiki/Line-Tracking.md) |
| YOLO 정지 표지판 인식 | ✅ 폰 화면 이미지로 검출 / 인쇄물 ❓ | [표지판](docs/wiki/Sign-Detection.md) |
| 교차로 (팔 분류, 방향 선택, 회전) | 🧪 | [교차로](docs/wiki/Junction.md) |
| 검은 바탕 컬러선 (차량마다 다른 색) | 🧪 | [라인 추적](docs/wiki/Line-Tracking.md#선-종류-검은-바탕의-컬러선-car13-2026-11-16-사양-변경) |
| AprilTag 명령, 뒷면 태그로 앞차 거리·간격 유지 | 🧪 | [AprilTag](docs/wiki/AprilTag.md) |
| 천장 카메라 + 3D 관제 화면 | 🧪 데모 모드 동작 | [천장 카메라](docs/wiki/Overhead.md) |
| 웹캠 하나로 태그 6자유도 → 브라우저 3D (`webcam3d`) | ✅ PC에서 동작 | [webcam3d](webcam3d/README.md) |
| ESP32-CAM 이식 (C++ 트래커) | 🧪 PC 골든 테스트, 보드 실측 ❓ | [esp32](esp32/README.md) |

**솔직한 현재 위치:** car1~3의 선 추적 실주행은 아직 검증되지 않았습니다. 가장 먼저 할 일이 "실제로 달려서 측정하기"입니다([로드맵](docs/wiki/Roadmap.md)).

## 폴더 지도

```
av-brain/     0호기(개발 기준 차량) 코드: 흰 바탕 검은 선, YOLO 표지판, 교차로
  STATUS.md     0호기 상세 기술 현황
  model-tools/  YOLO ONNX 디코딩 검증·지연 측정 스크립트
cars/         car1~3 코드 (av-brain에서 fork): 컬러선, AprilTag, 추종, LED·부저, Wi-Fi 관리, 천장 카메라
  tags/         인쇄용 AprilTag PDF·PNG
  setup_pi.sh   새 Pi를 한 번에 세팅 / deploy.sh 배포 / verify_deployed.sh 대조
showcase/     전시용 대시보드와 3D 화면 (PC에서 실행)
webcam3d/     USB 웹캠 → 태그 3D (PC 단독 프로그램)
esp32/        ESP32-CAM용 C++ 라인 트래커 (PlatformIO)
covolt/       COVOLT 차량 보드(I2C) 드라이버 조사
docs/
  wiki/         ★ 주제별 위키 (하드웨어, 튜닝, 문제 해결, 결정 기록 …) — Home.md부터
  getting-started/  시작하기: 첫 주 체크리스트, 교훈, 다음 과제
  car-setup/    새 차량 네트워크 세팅 프롬프트
  data/         실제 주행 기록 CSV 예시
run_*.bat     PC 데모 실행 파일 (Windows)
```

## 30분 안에 PC에서 돌려 보기 (차량 없이)

Python 3(개발 PC 3.14, Pi 3.13에서 확인)과 `opencv-python`(4.7 이상), `numpy`만 있으면 됩니다.

```powershell
pip install opencv-python numpy
python av-brain\test_track.py      # 라인 추적 테스트 + 합성 코스 폐루프 시뮬레이션
python cars\test_tags.py           # AprilTag 명령·거리 측정 테스트
run_demo.bat                       # 가상 차 3대 + 천장 카메라 → http://localhost:9000 (3D: /3d)
run_webcam3d_demo.bat              # 가상 태그 3D → http://localhost:9100
```

전체 테스트 목록과 기대 결과는 [첫 주 체크리스트](docs/getting-started/first-week.md#2일차-pc에서-전부-돌려-보기)에 있습니다.

## 차량에서 쓰기

```bash
bash cars/setup_pi.sh car1          # 패키지, PWM 오버레이, 코드, 서비스까지 한 번에 (--check는 보기만)
bash cars/deploy.sh car1 -r         # 코드만 다시 올리고 재시작 (ARM 중에는 금지)
# 벤치: http://car1:8090
```

접속 설정(`~/.ssh/config`, Tailscale)은 [운영과 배포](docs/wiki/Operations.md), 새 차량은 [새 차량 세팅](docs/wiki/New-Car-Setup.md).

## 꼭 지킬 것

- 배선을 바꿀 때는 **배터리와 Pi 전원을 모두 분리**한다. 이 프로젝트에서 보드 한 장을 합선으로 잃었다.
- **Pi는 별도 5V 3A 전원**으로 먹인다. L298N의 `+5V` 핀으로 먹이면 저전압으로 모든 게 이상해진다.
- 끌 때는 `sudo poweroff`. 그냥 뽑으면 설정 파일이 0바이트로 깨진다.
- ARM은 사람이 직접 누르고, 스페이스바(STOP) 위에 손을 둔다. 모터 점검은 바퀴를 띄우고.
- **이 저장소는 공개다.** 비밀번호·인증키·학교 계정을 커밋하지 않는다. 자세히는 [안전 수칙](docs/wiki/Safety.md).

## 라이선스

코드와 문서는 [MIT 라이선스](LICENSE). 표지판 모델(별도 다운로드)은 [cvtechniques/TrafficSignDetection](https://huggingface.co/cvtechniques/TrafficSignDetection)의 라이선스(MIT)를 따릅니다.

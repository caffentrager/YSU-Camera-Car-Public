# YSU Camera Car — 카메라 라인 트레이서

Raspberry Pi 4 + CSI 카메라(OV5647) + L298N으로 만든 2륜 라인 트레이서의 코드와 기록(2026-10 ~ 11). PID 라인 추적, YOLO 표지판 인식, 교차로, AprilTag 명령·앞차 거리 측정, 천장 카메라 + 3D 관제 화면.

**문서는 모두 [위키(docs/wiki)](docs/wiki/Home.md)에 있다.**

## 상태

✅ 실차 확인 · 🧪 PC·합성 영상으로만 확인 · ❓ 안 해 봄

| 기능 | 상태 | 문서 |
|---|---|---|
| 하드웨어 PWM 모터 구동, 카메라 60fps, 부팅 시 웹 벤치 자동 시작 (4대) | ✅ | [하드웨어](docs/wiki/Hardware.md) |
| 기본 라인 추적 + PID, 웹 실시간 튜닝 (av-brain) | ✅ | [라인 추적](docs/wiki/Line-Tracking.md), [튜닝](docs/wiki/Tuning.md) |
| 고급 라인 추적 (블랙햇 + 띠 추적 + 곡선 피팅) | 🧪 Pi 60fps, 실주행 ❓ | [라인 추적](docs/wiki/Line-Tracking.md) |
| YOLO 정지 표지판 인식 | ✅ 폰 화면 이미지 / 인쇄물 ❓ | [표지판](docs/wiki/Sign-Detection.md) |
| 교차로 (팔 분류, 방향 선택, 회전) | 🧪 | [교차로](docs/wiki/Junction.md) |
| 검은 바탕 컬러선, car1~3 선 추적 | 🧪 실주행 ❓ | [라인 추적](docs/wiki/Line-Tracking.md#선-종류-검은-바탕의-컬러선-car13-2026-11-16-사양-변경) |
| AprilTag 명령, 뒷면 태그로 앞차 거리·간격 유지 | 🧪 | [AprilTag](docs/wiki/AprilTag.md) |
| 천장 카메라 + 3D 관제 화면 | 🧪 데모 모드 | [천장 카메라](docs/wiki/Overhead.md) |
| 웹캠 태그 6자유도 → 브라우저 3D (`webcam3d`) | ✅ PC | [webcam3d](webcam3d/README.md) |
| ESP32-CAM C++ 트래커 | 🧪 PC 골든 테스트, 보드 ❓ | [esp32](esp32/README.md) |

## 폴더

```
av-brain/     0호기 코드: 흰 바탕 검은 선, YOLO 표지판, 교차로 (model-tools/: ONNX 검증·지연 측정)
cars/         car1~3 코드 (av-brain에서 fork): 컬러선, AprilTag, 추종, LED·부저, Wi-Fi, 천장 카메라, 배포 스크립트
  tags/         인쇄용 AprilTag PDF·PNG
showcase/     전시 대시보드와 3D 화면 (PC)
webcam3d/     USB 웹캠 → 태그 3D (PC 단독)
esp32/        ESP32-CAM C++ 라인 트래커 (PlatformIO)
covolt/       COVOLT 차량 보드(I2C) 드라이버
docs/wiki/    모든 문서
run_*.bat     PC 데모 실행 파일 (Windows)
```

## PC에서 실행 (차량 없이)

Python 3, `opencv-python` 4.7 이상, `numpy`.

```powershell
pip install opencv-python numpy
python av-brain\test_track.py      # 라인 추적 테스트 + 합성 코스 시뮬레이션
run_demo.bat                       # 가상 차 3대 + 천장 카메라 → http://localhost:9000 (3D: /3d)
run_webcam3d_demo.bat              # 가상 태그 3D → http://localhost:9100
```

전체 테스트 목록: [저장소 구조](docs/wiki/Repository.md#테스트).

## 차량

```bash
bash cars/setup_pi.sh car1          # 패키지, PWM 오버레이, 코드, 서비스 (--check는 보기만)
bash cars/deploy.sh car1 -r         # 코드 배포 후 재시작 (ARM 중 금지)
# 벤치: http://car1:8090
```

접속은 [운영과 배포](docs/wiki/Operations.md), 새 차량은 [새 차량 세팅](docs/wiki/New-Car-Setup.md), 배선·전원 주의는 [안전 수칙](docs/wiki/Safety.md).

## 라이선스

[MIT](LICENSE). 표지판 모델(별도 다운로드)은 [cvtechniques/TrafficSignDetection](https://huggingface.co/cvtechniques/TrafficSignDetection)(MIT).

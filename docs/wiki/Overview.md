# 프로젝트 개요

[← 위키 홈](Home.md)

## 한 줄 설명
Raspberry Pi 4의 CSI 카메라로 선을 보고(av-brain: 흰 바탕의 검은 선, **car1~3: 검은 바탕의 컬러선**), 2개의 바퀴(모터 각 1개)를 PID로 제어해 따라가는 차량. 길가의 표지판/태그를 읽어 정지·감속하고, 교차로에서 방향을 고른다.

## 구성 요소

| 영역 | 기술 | 상세 |
|---|---|---|
| 언어/런타임 | Python 3.13 (Debian 13 trixie) | |
| 카메라 | picamera2 + OV5647, 60fps, 스트림 2개 | [하드웨어](Hardware.md) |
| 영상 처리 | OpenCV + numpy | [라인 추적](Line-Tracking.md) |
| 제어 | PID 직접 구현 | [라인 추적](Line-Tracking.md#제어-control_step) |
| 모터 | L298N, ENA/ENB 하드웨어 PWM | [하드웨어](Hardware.md#l298n--pi-배선) |
| 표지판 | YOLO11n(ONNX, cv2.dnn) | [표지판 인식](Sign-Detection.md) |
| 태그 | cv2.aruco AprilTag 36h11 | [AprilTag](AprilTag.md) |
| UI | 차량에서 도는 웹 벤치 `:8090` | [웹 벤치](Web-Bench.md) |
| 서비스 | systemd `tracer-bench` | [운영](Operations.md) |
| 원격 접속 | Tailscale + SSH 키 | [운영](Operations.md#접속) |

## 두 개의 코드 라인

| | av-brain (0호기) | car1~3 |
|---|---|---|
| 위치 | `av-brain/` | `cars/` |
| 라인 추적 | 기본 + 고급 | 기본 + 고급 (같음) |
| 표지판 | YOLO | 없음 |
| 교차로 | 있음(기본 꺼짐) | 없음 |
| 태그 | 없음 | AprilTag (`tags.py`) |
| 관계 | 기준 개발 차량 | av-brain을 복사(fork)해서 기능을 덜어냄 |

자세한 차량 정보는 [차량 목록](Vehicles.md).

## 현재 상태 한눈에

- ✅ 하드웨어 PWM, 바퀴 4방향, 카메라 60fps, 부팅 시 벤치 자동 시작(4대 모두)
- ✅ YOLO가 정지 표지판을 실제 카메라로 검출(폰 화면 이미지 기준)
- 🧪 고급 트래킹, 교차로, AprilTag은 시뮬레이션/PC 테스트까지
- ❓ **car1~3 선 추적 실주행**, 인쇄한 표지판·태그 인식, 교차로 실차 시험
- 알려진 하드웨어 이슈: car2 왼쪽 모터 소음, car3 왼쪽 후진 소음

남은 일은 [로드맵](Roadmap.md).

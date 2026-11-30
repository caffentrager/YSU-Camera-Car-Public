# 표지판 인식 (YOLO)

[← 위키 홈](Home.md) · 관련: [AprilTag](AprilTag.md), [교차로](Junction.md) · 코드: `av-brain/signs.py`, `av-brain/test_signs.py` (av-brain 전용, 기본 꺼짐)

## 모델

| 항목 | 내용 |
|---|---|
| 출처 | [cvtechniques/TrafficSignDetection](https://huggingface.co/cvtechniques/TrafficSignDetection) (Hugging Face, MIT) |
| 구조 | YOLO11n, `best.pt` 5.5MB |
| 클래스 | **13개**(모델 카드는 12개라고 하지만 `speedLimit55` 포함): `doNotEnter`, `pedestrianCrossing`, `speedLimit15/25/30/35/40/45/50/55/65`, `stop`, `yield` |
| 학습 데이터 | 미국 도로 사진(LISA 기반) → **장난감 환경과 도메인이 다름** |
| 선정 이유 | 가볍고(Pi 4용), 사전학습이라 직접 수집 없이 시작 가능. 더 큰 JC 모델(s 크기)은 Pi 4에 부적합 |

> `.pt`는 pickle이라 로드하면 코드가 실행될 수 있다. 받은 뒤 pickle 연산을 검사해 `set` 외에 위험한 import가 없음을 확인했다. 새 모델도 같은 방식으로 검사한다.

## 표지판 디자인

- **정지** = 빨간 팔각형 STOP, **감속** = 미국식 흰 직사각형 "SPEED LIMIT 25" (모델에 노란 삼각형 클래스가 없기 때문). 숫자는 구분하지 않고 `speedLimit*`면 감속.
- **실제 표지판 이미지를 그대로 인쇄**(글자·흰 테두리 포함), 한 변 약 10cm, 무광, 카메라 높이에 세움.
- 320px로 줄면 안의 그림은 뭉개져 색·외곽선으로 구분된다.
- **검은 면적을 줄이고 높이 세운다.** 큰 검은 영역이 화면 아래쪽에 들어오면 라인으로 오인된다(폰 화면 테스트에서 실제로 발생).
- 처음 고려했던 노란 삼각형 + 신호등 구성은 접었다(모델이 안 맞음, 빨간 테두리는 정지와 혼동).

## 변환과 실행

1. PC의 저장소 밖 폴더에 만든 독립 venv(Python 3.12 + torch CPU + ultralytics)에서 ONNX로 export: 320, 416, 640, **256×320**(4:3이라 레터박스 낭비 적음).
2. Pi에는 `~/models/tsd_256x320.onnx`만 둔다(저장소 제외, `.gitignore`의 `models/`).
3. Pi에서 `cv2.dnn`으로 실행. 추가 설치 없음(Pi에 `pip`이 없고 Python 3.13용 `ncnn` 휠 존재 여부는 미확인).
4. 디코딩(레터박스 + NMS)을 직접 구현했고 **Ultralytics 결과와 박스·신뢰도까지 일치**를 확인했다.

### 지연 측정 (Pi 4, `cv2.dnn`)

| 입력 | 저전압 상태 | 전원 해결 후 |
|---|---|---|
| 256×320 | 약 397ms | **약 126ms (8fps)** |
| 320×320 | 약 460ms | 약 162ms |
| 416×416 | 약 754ms | 약 263ms |
| 640×640 | 약 1.7초 | 약 608ms |

- 저전압(`throttled=0x50005`)이 측정을 3배 가까이 망쳤다. **속도 측정 전에 `get_throttled`가 `0x0`인지 먼저 확인.**
- 서비스에 통합한 뒤: 인식 꺼짐 60fps, 켜짐 약 54fps, 검출 약 138ms(7fps), 온도 52℃. 11/06에는 44fps/162ms로 측정됐다.
- 벤치 영상을 같이 보면 약 33~40fps. 코어 2개를 쓰므로 모터 구동 중 전원 안정성은 ❓.
- 속도 개선 후보: NCNN, 입력 위쪽 크롭(학습도 같은 크롭 필요).

### 모델 다시 만들기 (공개본에는 모델 파일이 없다)

모델 파일(`.pt`, `.onnx`)은 `.gitignore` 대상이라 저장소에 없다. 아래는 기록을 바탕으로 정리한 순서이고, 공개본을 정리할 때 다시 실행해 보지는 않았다.

```powershell
py -3.12 -m venv C:\yolo-venv            # 저장소 밖에. torch가 아직 최신 Python을 지원하지 않을 수 있다
C:\yolo-venv\Scripts\activate
pip install ultralytics                   # torch CPU판이 같이 깔린다
# https://huggingface.co/cvtechniques/TrafficSignDetection 의 Files 탭에서 best.pt를 받는다 (MIT)
python -c "from ultralytics import YOLO; YOLO('best.pt').export(format='onnx', imgsz=(256, 320))"
# 나온 best.onnx를 tsd_256x320.onnx로 이름을 바꿔 차량의 ~/models/에 올린다 (signs.py의 MODEL)
```

- `.pt`는 pickle이다. 받은 파일은 로드하기 전에 검사한다(위 경고).
- `av-brain/model-tools/check_decode.py`: `signs.py`의 디코딩이 Ultralytics와 같은 박스를 내는지 비교(PC, 모델 폴더는 `TSD_MODELS`).
- `av-brain/model-tools/bench_dnn.py`: Pi에서 `cv2.dnn` 지연 측정(ONNX 파일이 있는 폴더에서 실행).

## 로직 (`SignLogic`)

| 동작 | 조건 | 결과 |
|---|---|---|
| 정지 | `stop`이 `CONFIRM`(3)프레임 연속 + 박스 높이 ≥ `STOP_MIN_H`(40px) | `STOP_HOLD_S`(2초) 정지 → 쿨다운 4초. 표지판이 시야에서 사라져야 재인식 |
| 감속 | `speedLimit*` 아무거나 3프레임 연속, 높이 ≥ `SLOW_MIN_H`(25px) | 전진 속도 × `SLOW_SCALE`(0.5). 마지막 확인 후 `SLOW_HOLD_S`(1초) 유지. 조향 세기는 그대로 |

- 민감도 조절 순서: `CONF`(기본 0.5) → `STOP_MIN_H`/`SLOW_MIN_H` → `CONFIRM`. 높이는 거리 대용(반응이 늦어지는 대가).
- 로직은 `stop`과 `speedLimit*`만 본다. `doNotEnter`/`yield`/`pedestrianCrossing`은 박스만 그려지고 차 동작에는 영향이 없다(교차로 방향 선택에는 쓰임, [교차로](Junction.md)).
- `STOP_MIN_H=40`은 사실상 항상 통과하는 값이라 **보정 필요**(원하는 정지 거리에 표지판을 두고 표시되는 `h`를 읽어 그 근처로).

## 구조 (`SignSystem`)

- 검출 스레드(cv2 스레드 2개). 제어 루프는 `tick()`으로 프레임을 넘기고 `command()`로 (정지, 속도 배율)만 읽는다. 검출을 기다리지 않는다.
- 검출이 1초 넘게 갱신되지 않거나 오류가 나면 **표지판 인식만 꺼지고 라인 추적은 계속**.
- 카메라는 제어 루프 한 곳에서만 접근한다.
- 설정은 `sign_params.json`(원자적 저장).

## 검증 상태

| 항목 | 상태 |
|---|---|
| 합성 정지 표지판(작은/큰) 검출, 디코딩 일치 | ✅ |
| 로직 단위 테스트 9~11개 (확인 프레임, 먼 표지판 무시, 재인식, 방향 기억 등) | ✅ |
| 가짜 카메라 전체 루프(검출→정지→재출발→쿨다운→idle) | 🧪 |
| **실제 카메라 + 정지 표지판**(폰 화면 이미지) | ✅ 신뢰도 0.55~0.89, 박스 높이 124~211px, 상태 머신 동작 |
| 인쇄한 속도제한 표지판, 인쇄물 전반 | ❓ (합성으로 그린 속도제한은 못 잡음) |
| 모터를 돌리며 검출 켰을 때 전원·fps | ❓ |

인식률이 부족하면 데이터 수집 기능([웹 벤치](Web-Bench.md))으로 클래스당 150~250장 + 배경 10~20%를 모아 PC에서 `best.pt`부터 파인튜닝 → ONNX로 다시 변환한다.

## 시도했다가 접은 것

- **좌우 가장자리 크롭**(벽 오인식 대응): 벽이 문제였던 게 아니라 **라인 검출이 벽을 선으로 잡은 것**이라 롤백했다. 입력 크기가 고정이라 속도 이득도 없었다.
- **COCO 사전학습의 `traffic light`/`stop sign`**: 신호등은 상자 안쪽 색을 HSV로 판별하면 학습 없이 가능하다는 아이디어로만 남아 있음.
- **좌/우/직진 화살표 모델**: 바로 쓸 공개 가중치를 못 찾았다(Roboflow Universe 데이터셋 등은 있으나 로그인·도메인 문제). 교차로 방향은 기존 표지판에 배정(양보=좌, 횡단보도=직진, 진입금지=우)하는 방식으로 대체.

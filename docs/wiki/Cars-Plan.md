# car1~3 제어 계획: av-brain 뼈대 + 라인 추적 + AprilTag

작성: 2026-11-13. 진행 상황과 시험 결과는 [car1~3 진행 기록](Cars-Test-Log.md)에 있다. 코드는 `cars/`에 있다.

## 1. 목표

car1, car2, car3 각각에서 라인을 따라가고(기본 + 고급 트래킹), 길가의 **AprilTag**를 읽어 정지·감속 같은 동작을 한다. av-brain의 뼈대(모터 구동, PID, 카메라, 웹 벤치, 파라미터 저장)는 가져오고, 교차로·신호등·표지판(YOLO)은 뺀다.

## 2. 현재 상태 (2026-11-13 확인)

| 항목 | av-brain | car1 | car2 | car3 |
|---|---|---|---|---|
| 카메라 | OV5647 | OV5647, 촬영 성공 | OV5647, 촬영 성공 | OV5647, 촬영 성공 |
| RAM | 2GB | 약 1.8GB | 약 3.8GB | 약 1.8GB |
| OS / Python | Debian 13 / 3.13 | 같음 | 같음 | 같음 |
| `python3-picamera2` | 있음 | **없음** | **없음** | **없음** |
| `python3-opencv`, `numpy` | 4.10.0, 2.2.4 | **없음** | **없음** | **없음** |
| gpiozero, lgpio, RPi.GPIO | 있음 | 있음 | 있음 | 있음 |
| `dtoverlay=pwm-2chan,...` | 있음 | **없음** | **없음** | **없음** |
| `pip` | 없음 | 없음 | 없음 | 없음 |
| 전원 (`get_throttled`) | - | 0x0 | 0x0 | 0x0 |
| 모터 배선 | [av-brain 상세 현황](AV-Brain-Status.md)의 표 | **미확인** | **미확인** | **미확인** |

- av-brain의 OpenCV 4.10은 `cv2.aruco`에 `DICT_APRILTAG_36h11` 등이 들어 있고 `ArucoDetector`도 있다(확인함). 그래서 AprilTag용 새 라이브러리(`pupil-apriltags` 등)는 필요 없다. apt의 `python3-opencv`만 깔면 된다. Pi에 `pip`가 없고 Python 3.13 휠이 불확실하니 이쪽이 안전하다.
- 세 대의 `config.txt`에는 하드웨어 PWM 오버레이가 없다. 이게 없으면 `HwPwm`이 동작하지 않는다.

## 3. 뺄 것 / 남길 것 / 새로 넣을 것

### 남김 (av-brain에서 가져옴)
- `tracer.py`: `HwPwm`, `EnMotor`, `InMotor`, `Drive`, `PID`, `open_camera`/`grab_*`, `find_line_basic`, `find_line_adv`(+`trace_line`, `fit_path`, `dark_map`), `control_step`, 파라미터 저장/불러오기, `run`
- `tracer_web.py`: 벤치 뼈대(영상 스트림, 파라미터 슬라이더, 모터 점검, ARM + heartbeat, STOP, 자동 저장)
- `test_track.py`의 라인 추적 테스트와 폐루프 시뮬레이션(교차로 테스트는 제외)
- `tracer-bench.service`(`ks5023-pi` 정지 줄은 제거)

### 뺌
- `tracer.py`: `Junction` 클래스, `JX_*`·`RED_*` 상수, `find_red`, `info["cross"]`/`info["junction"]`/빨간 픽셀 제외 처리, `run()`의 `jx` 연동
- `signs.py`, `test_signs.py`, `sign_params.json`, `~/models/*.onnx`
- `tracer_web.py`: 데이터 수집 카드(`dataset/`), 표지판 인식 카드, 교차로 카드, 관련 합성 오버레이
- av-brain 상세 현황의 YOLO / 교차로 항목은 car용 문서에는 가져오지 않음

### 새로 넣음: `tags.py` (AprilTag)
`signs.py`와 같은 모양(`tick()`으로 프레임을 넘기고 `command()`로 결과만 읽는 검출 스레드)으로 만들어, 제어 루프 쪽 변경을 최소로 한다.

1. **`TagDetector`**: `cv2.aruco.ArucoDetector` + `DICT_APRILTAG_36h11`, 코너 보정은 `CORNER_REFINE_APRILTAG`. 입력은 `main` 스트림(640×480)의 Y 평면(회색조). YUV420이라 변환 비용이 거의 없다.
2. **`TagLogic`**: ID → 동작 표(`tag_params.json`)와 상태 머신. 확인 프레임 수(기본 2~3), 쿨다운, "시야에서 사라져야 재인식"은 `SignLogic`과 같은 방식.
3. **`TagSystem`**: 스레드, 오류가 나도 라인 추적은 계속, `status()`로 벤치에 표시.
4. **태그 마스크**: 검출된 태그 사각형을 라인 검출 입력에서 지운다(검은 면적이 큰 태그가 선으로 오인되는 것 방지). 지금은 표지판을 "높이 세우기"로 피한 문제인데, 코너 4점을 이미 알고 있으니 거의 공짜로 막을 수 있다. 단, 태그는 lores(320×240) 좌표로 변환해야 한다.

### 기본 동작 표 (제안, 바꿀 수 있음)

| 태그 ID | 동작 |
|---|---|
| 0 | 정지 `STOP_HOLD_S` 초 후 재출발 |
| 1 | 정지 후 그 자리에서 대기 (벤치나 다음 태그가 풀어 줌) |
| 2 | 감속 (`SLOW_SCALE` 배, 3번 태그를 만날 때까지 유지) |
| 3 | 속도 원복 (감속 해제) |
| 그 외 | 무시 |

- 정지는 "태그가 충분히 가까울 때"만 한다. 1차는 `STOP_MIN_SIDE`(태그 한 변의 픽셀 길이) 임계값으로(표지판의 `STOP_MIN_H`와 같은 방식). 2차에서 카메라 보정 후 거리(cm)로 바꾼다.
- 교차로가 빠지므로 "좌/우 선택" 동작은 넣지 않는다. 필요해지면 `Junction` 설계를 다시 가져와 ID 값으로 방향을 주는 확장 지점만 남겨 둔다.

## 4. 코드 구조 제안

av-brain은 이미 돌아가는 별개 프로젝트이니 건드리지 않고, 이 저장소에 **`cars/` 폴더를 새로 만들어** 거기서 자른다.

```
cars/
  tracer.py          # av-brain에서 복사 후 교차로/빨간색/signs 제거
  tracer_web.py      # 수집·표지판·교차로 카드 제거, 태그 카드 추가
  tags.py            # 새로 작성
  test_track.py      # 교차로 테스트 제거
  test_tags.py       # 새로 작성
  make_tags.py       # 태그 인쇄용 PNG/시트 생성 (cv2.aruco.generateImageMarker)
  tracer-bench.service
  deploy.sh          # 3대에 같은 파일을 올리고 md5 확인 후 재시작
```

- 복사(fork)를 택한 이유: 제거 범위가 넓고(코드의 약 3분의 1), av-brain의 교차로/표지판 작업(`docs/wiki/junction-wip.patch`, av-brain 상세 현황의 TODO)을 계속 쓸 수 있다. 대신 PID/구동/라인 추적의 버그 수정은 양쪽에 따로 해야 한다. 나중에 합치려면 공통부(`drive.py`, `line.py`)를 분리하는 작업이 한 번 필요하다.
- 차량마다 달라지는 값은 코드가 아니라 **차량별 `params.json`**(이미 `.gitignore`)로 둔다: 바퀴 반전(`LEFT_INVERT`/`RIGHT_INVERT`), `BALANCE`, `VFLIP`/`HFLIP`, 노출, `MIN_DRIVE`, 태그 임계값. 코드는 세 대가 동일해야 한다.

## 5. 단계별 계획

### 0단계: 확인할 것 (사용자)
- [ ] car1~3 모터 배선이 av-brain과 같은지(ENA/ENB = GPIO12/13, IN1~IN4 = 17/27/22/23). 다르면 `LEFT`/`RIGHT`/`EN_CHANNEL`을 차량별 설정으로 빼야 한다.
- [ ] 카메라가 어느 방향으로 달려 있는지(거꾸로인지). 세 대 모두 촬영은 되지만 방향은 모른다.
- [ ] 사용할 태그 패밀리와 ID 표 확정(위 표로 괜찮은지). 기본은 `tag36h11`(오검출이 적음). 멀리서 읽어야 하면 `tag16h5`(칸이 커서 더 멀리 읽히지만 오검출이 늘어남)도 선택지.
- [ ] 태그를 붙일 위치: 선 **옆**(라인 ROI 밖 또는 마스크 처리) / 선 위 정지선 자리 / 세워 둔 표지판.

### 1단계: 코드 정리 (PC, 차량 없이)
1. `cars/`에 복사하고 교차로·빨간색·signs·수집 코드를 제거. `test_track.py`가 통과하는지 확인.
2. `python -m py_compile`과 기존 시뮬레이션으로 라인 추적 결과가 av-brain과 같은지 비교(회귀 방지).

### 2단계: AprilTag 모듈 (PC)
1. `make_tags.py`로 태그 이미지를 만들고, 합성 장면(원근 변형, 어두움, 흐림, 라인과 겹침)에서 검출을 `test_tags.py`로 시험.
2. `TagLogic` 단위 테스트(확인 프레임 수, 쿨다운, 재인식 조건, 정지 시간).
3. 라인 검출 입력에서 태그 영역을 지우는 마스크가 있을 때/없을 때를 비교.
4. 연결: `control_step(..., speed_scale)`와 `stop_now`에 그대로 합류 (`signs.command()`와 같은 자리).

### 3단계: 벤치 (PC에서 가짜 카메라로 → 차량)
- "태그" 카드: 사용 체크(기본 꺼짐), 검출 목록(ID, 한 변 픽셀 길이, 추론 시간), 임계값 슬라이더, 영상에 태그 박스와 ID.

### 4단계: 차량 세팅 (car1 하나로 먼저, 그다음 car2, car3)
```bash
# 각 차량에서 (재부팅 필요)
sudo apt update
sudo apt install -y python3-picamera2 python3-opencv python3-numpy
echo 'dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4' | sudo tee -a /boot/firmware/config.txt   # 먼저 config.txt를 백업
sudo reboot
```
- `deploy.sh`로 `cars/*.py`와 서비스 파일을 올리고 `md5sum`을 PC와 비교(전원을 그냥 끊으면 파일이 깨진 적이 있음).
- `tracer-bench.service`를 등록하되 **부팅 시 ARM은 꺼진 상태**로 시작.
- 카메라 방향(`VFLIP`/`HFLIP`) 확인 → **바퀴를 띄운 채** 모터 점검 4방향 → 좌우 오차 부호 확인.
- 세 대 모두 `vcgencmd get_throttled`가 `0x0`인지 모터를 돌리면서 다시 확인.

### 5단계: 주행 시험
- [ ] 라인만으로 직선/코너 주행, PID 튜닝 후 "params.json 저장"
- [ ] 태그 인식: 인쇄한 태그를 20~60cm에서 비춰 ID·픽셀 크기 확인, `STOP_MIN_SIDE` 보정
- [ ] 정지/감속 태그를 코스에 놓고 주행, 정지 위치 확인
- [ ] 3대 모두 같은 코스에서 같은 결과가 나오는지(차량별 `BALANCE`, 노출 보정)

### 6단계: 이후 개선 (선택)
- 카메라 보정(체커보드)으로 태그 거리·각도를 cm/도 단위로 얻어 정지 위치를 정확히 하기. OV5647이라도 개체마다 렌즈가 다르니 차량별 보정이 낫다.
- 태그 ID로 속도 제한값 전달(연속값), 태그 두 개로 구간 안내.
- `docs/tracking-improvements.md`의 IPM/칼만 필터.

## 6. 위험과 주의

| 위험 | 대응 |
|---|---|
| 태그 인식 거리가 짧을 수 있음 (OV5647 고정 초점, 640×480) | 계산상 한 변 6cm 태그는 약 0.7m 부근에서 한 칸이 약 5px(추정, **미검증**). 태그 크기를 8~10cm로 키우거나 `main`을 960×720으로 올리는 선택지를 측정 후 결정 |
| 고정 초점이라 가까운 태그가 흐림 | 렌즈 초점 조정, 시험 거리 정하기 |
| 검출이 제어 루프 fps를 깎음 | 스레드 분리(표지판과 동일). av-brain 실측: YOLO 켜면 60 → 54fps. ArUco는 훨씬 가벼울 것으로 보이나 Pi에서 측정 필요 |
| 고정 노출 5000µs/게인 4.0이 어두움 | 태그는 흑백이라 큰 문제는 아니지만 밝기 부족 시 오검출/미검출 → 차량별 `EXPOSURE_US` 조정 |
| 1.8GB 차량(car1, car3) 메모리 | OpenCV + picamera2만 쓰므로 여유 있음. YOLO를 안 쓰는 것이 이득 |
| 서비스 부팅 시 바퀴가 도는 사고 | 부팅 후 ARM 꺼짐, heartbeat 끊기면 1초 안에 정지(기존 동작 유지) |
| 파일 손상, 배선 단락 | 기존 주의사항(av-brain 상세 현황 5절) 그대로. 배선 변경은 전원을 다 뺀 상태에서 |
| 로그인/Wi-Fi 비밀번호 | 저장소에 적지 않는다(원래 저장소에는 평문 파일이 있었고 공개본에서는 뺐다) |

## 7. 이 계획에서 정해야 할 것

1. AprilTag로 무엇을 시킬지(위 정지/감속 표가 맞는지, 방향 지시가 필요한지)
2. 코드를 `cars/`로 복사(제안)할지, av-brain 코드를 직접 줄일지
3. 세 대의 모터 배선이 av-brain과 같은지

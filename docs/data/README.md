# 주행 기록 예시

[`sample_drive_log.csv`](sample_drive_log.csv): car3를 디버깅하면서 찍은, 선을 따라 달린 약 20초(1,238 프레임, 60fps)의 기록. 튜닝할 때 "추측하지 말고 측정하라"([튜닝 가이드](../wiki/Tuning.md#주행-기록--추측하지-말고-측정하라))를 연습하는 데 쓴다.

- 찍은 코드: 원래 저장소의 `car3-debug` 브랜치에 있던 벤치의 `/api/log.csv`(공개본 `cars/`에는 없음). 공개본에서 같은 기록을 얻으려면 `/api/state`를 초당 50번 정도 읽어 CSV로 쓰는 작은 스크립트를 만들거나, 벤치에 기록 버튼을 추가한다([다음 과제](../getting-started/next-steps.md)).
- 이 기록: ARM 상태 1,098 프레임 중 선을 놓친(`lost=1`) 프레임 69개, 제어 루프 약 60fps, 저전압 없음.

## 열

| 열 | 뜻 |
|---|---|
| `t` | Pi의 단조 시계(초). 시작값은 의미 없음, 차이만 본다 |
| `dt_ms` | 직전 프레임과의 간격(ms) |
| `err` | 선 위치 오차 −1~+1 (+ = 선이 오른쪽) |
| `near`, `far` | 가까운/먼 띠의 선 위치 |
| `corner`, `edge`, `coast` | 코너 강도(0~1), 엣지 고정 상태, 갭 복구 중 여부 |
| `heading`, `curv` | 고급 트래커의 선 방향·곡률 |
| `speed_scale`, `stop` | 태그·추종으로 줄인 속도 배율, 정지 명령 |
| `left`, `right` | 계산한 바퀴 명령(−1~+1) |
| `sent_l`, `sent_r` | 실제로 구동부에 넘긴 명령(ARM이면 제어기 값, ARM이 아니면 수동 조종 값, 둘 다 아니면 0) |
| `armed`, `lost` | ARM 여부, 선 놓침 |
| `tag_state` | AprilTag 상태 |
| `fps`, `undervolt`, `mhz`, `temp` | 제어 fps, 저전압 플래그, CPU 클럭, 온도(℃) |

## 이렇게 본다

```python
import csv
import numpy as np

rows = [r for r in csv.DictReader(open("docs/data/sample_drive_log.csv")) if r["armed"] == "1"]
t = np.array([float(r["t"]) for r in rows])
err = np.array([float(r["err"]) for r in rows])
cmd = np.array([float(r["left"]) - float(r["right"]) for r in rows])   # 조향량

print("오차 표준편차", err.std().round(3), "최대", abs(err).max().round(3))
print("조향 명령 최대", abs(cmd).max().round(2))                       # ±1을 크게 넘으면 D항을 의심
zero = np.where(np.diff(np.sign(err)) != 0)[0]                           # 0을 지나는 순간
if len(zero) > 2:
    print("진동 주기 약", round(2 * np.diff(t[zero]).mean(), 2), "초")
```

볼 것: 오차가 흔들리는 **주기와 크기**, 바퀴 명령이 ±1을 넘는지, 선 놓침이 어디서 몰리는지(코너?), fps와 저전압이 정상인지.

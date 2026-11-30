# YSU Camera Car 위키

Raspberry Pi 4 + CSI 카메라로 **흰 바닥의 검은 선을 따라가는 2륜 라인 트레이서**. 정지/감속 표지판(YOLO), 교차로, AprilTag까지 다룬다.

위키 본문 정리: 2026-11-15 · 공개본 정리: 2026-11-30 · **처음이면 [인수인계 안내](../handover/README.md)부터**

> 이 위키는 프로젝트 진행 중의 Claude 작업 기록(2026-10-30 ~ 11-13)과 저장소 문서를 바탕으로 정리했다. 각 페이지의 상태 표기는 아래 범례를 따른다.
>
> | 표기 | 의미 |
> |---|---|
> | ✅ 검증 | 실제 차량/하드웨어에서 확인함 |
> | 🧪 시뮬 | PC·합성 영상 테스트로만 확인함 |
> | ❓ 미검증 | 아직 해 보지 않음 |

## 처음 오셨다면

**내년 팀이라면 [인수인계 안내](../handover/README.md)와 [첫 주 체크리스트](../handover/first-week.md)부터.** 그다음:

1. [프로젝트 개요](Overview.md)로 큰 그림을 본다.
2. 차량을 만지기 전에 [안전 수칙](Safety.md)을 읽는다. (보드를 한 번 태웠다.)
3. 차량에 접속해 코드를 올리려면 [운영과 배포](Operations.md).
4. 이상한 증상이 있으면 [문제 해결](Troubleshooting.md)부터.

## 페이지 목록

### 하드웨어·환경
| 페이지 | 내용 |
|---|---|
| [하드웨어와 배선](Hardware.md) | 부품, L298N↔Pi 핀 표, 전원 구성, Pi 설정 |
| [차량 목록](Vehicles.md) | av-brain(0호기), car1~3 사양·접속·상태 |
| [새 차량 세팅](New-Car-Setup.md) | SD카드부터 배선 확인까지 체크리스트 |
| [운영과 배포](Operations.md) | 서비스, 접속, 배포, 자주 쓰는 명령 |

### 소프트웨어
| 페이지 | 내용 |
|---|---|
| [저장소 구조](Repository.md) | 파일 역할, 브랜치, .gitignore 규칙 |
| [라인 추적](Line-Tracking.md) | 검출 알고리즘 두 가지, PID, 코너 처리 |
| [웹 벤치](Web-Bench.md) | `:8090` 테스트 벤치 기능과 API |
| [튜닝 가이드](Tuning.md) | 파라미터 의미, 튜닝 순서, 주행 기록 방법 |
| [표지판 인식 (YOLO)](Sign-Detection.md) | 모델, 변환, 로직, 성능 (av-brain) |
| [교차로](Junction.md) | 감지·방향 선택·회전 (av-brain) |
| [AprilTag](AprilTag.md) | 태그 검출·동작 표 (car1~3) |
| [천장 카메라 + 3D 관제](Overhead.md) | 전시용 천장 카메라 노드와 3D 화면 |

### 기록·계획
| 페이지 | 내용 |
|---|---|
| [문제 해결](Troubleshooting.md) | 증상 → 원인 → 해결 표 |
| [안전 수칙](Safety.md) | 배선·전원·주행 시 지킬 것 |
| [결정 기록](Decisions.md) | 왜 그렇게 만들었나 |
| [타임라인](Timeline.md) | 날짜별 진행 순서 |
| [로드맵](Roadmap.md) | 남은 일, 우선순위, 개선 후보 |
| [용어집](Glossary.md) | ARM, ROI, 블랙햇, IPM 등 |

## 관련 문서 (위키 밖)

- [av-brain/STATUS.md](../../av-brain/STATUS.md): av-brain의 상세 기술 현황(가장 자세함)
- [cars-apriltag-plan.md](../cars-apriltag-plan.md), [cars-test-log.md](../cars-test-log.md): car1~3 계획과 시험 기록
- [tracking-improvements.md](../tracking-improvements.md): 추적 알고리즘 개선 후보
- [car-setup/](../car-setup/README.md): 새 차량의 Wi-Fi·Tailscale 세팅(AI 에이전트용 프롬프트 템플릿)
- [data/](../data/README.md): 실제 주행 기록(CSV) 예시와 읽는 법
- [esp32/README.md](../../esp32/README.md): ESP32-CAM 이식 검토

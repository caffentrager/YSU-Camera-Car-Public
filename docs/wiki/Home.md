# YSU Camera Car 위키

Raspberry Pi 4 + CSI 카메라로 선을 따라가는 2륜 라인 트레이서. 표지판(YOLO), 교차로, AprilTag, 천장 카메라 관제까지 다룬다. 이 저장소의 모든 문서는 이 폴더에 있다.

정리: 2026-11-15 (본문), 2026-11-30 (공개본)

| 표기 | 의미 |
|---|---|
| ✅ 검증 | 실제 차량/하드웨어에서 확인함 |
| 🧪 시뮬 | PC·합성 영상 테스트로만 확인함 |
| ❓ 미검증 | 아직 해 보지 않음 |

## 하드웨어·환경
| 페이지 | 내용 |
|---|---|
| [프로젝트 개요](Overview.md) | 구성 요소, 코드 두 줄기, 현재 상태 |
| [하드웨어와 배선](Hardware.md) | 부품, L298N↔Pi 핀 표, 전원 구성, Pi 설정, LED·부저 |
| [차량 목록](Vehicles.md) | av-brain(0호기), car1~3 사양·접속·상태 |
| [새 차량 세팅](New-Car-Setup.md) | SD카드부터 배선 확인까지 |
| [운영과 배포](Operations.md) | 접속, 서비스, 배포, 자주 쓰는 명령, API |
| [Pi 시스템 설정](Pi-Settings.md) | 계정·비밀번호 없는 sudo, SSH, Wi-Fi 프로필, Tailscale, config.txt, 권한, 포트 |
| [안전 수칙](Safety.md) | 배선·전원·주행·데이터 |

## 소프트웨어
| 페이지 | 내용 |
|---|---|
| [저장소 구조](Repository.md) | 폴더·파일 역할, 테스트 목록, 규칙 |
| [라인 추적](Line-Tracking.md) | 검출 알고리즘 두 가지, 컬러선, PID, 코너 처리 |
| [웹 벤치](Web-Bench.md) | `:8090` 테스트 벤치 기능, 전시 대시보드 |
| [튜닝 가이드](Tuning.md) | 파라미터 의미, 튜닝 순서, 주행 기록 형식 |
| [표지판 인식 (YOLO)](Sign-Detection.md) | 모델, 변환, 로직, 성능 (av-brain) |
| [교차로](Junction.md) | 감지·방향 선택·회전 (av-brain) |
| [AprilTag](AprilTag.md) | 태그 명령, 앞차 거리·추종, 인쇄 (car1~3) |
| [천장 카메라 + 3D 관제](Overhead.md) | 천장 카메라 노드, 3D 화면 |

## 기록
| 페이지 | 내용 |
|---|---|
| [av-brain 상세 현황](AV-Brain-Status.md) | 0호기 기술 현황(가장 자세함) |
| [car1~3 계획](Cars-Plan.md) | av-brain에서 무엇을 빼고 넣었나 |
| [car1~3 진행 기록](Cars-Test-Log.md) | 배선 시험, 발견한 문제 |
| [추적 개선 후보](Tracking-Improvements.md) | IPM, 칼만, 자이로 등 비교 |
| [문제 해결](Troubleshooting.md) | 증상 → 원인 → 해결 |
| [결정 기록](Decisions.md) | 왜 그렇게 만들었나 |
| [타임라인](Timeline.md) | 날짜별 진행 |
| [로드맵](Roadmap.md) | 남은 일 |
| [용어집](Glossary.md) | ARM, ROI, 블랙햇, IPM 등 |

## 파일
- [sample_drive_log.csv](sample_drive_log.csv): 실제 주행 기록 예시(열 설명은 [튜닝 가이드](Tuning.md#주행-기록-형식))
- [junction-wip.patch](junction-wip.patch): 옛 교차로 1차 구현(보관용)

코드 폴더의 설명: [webcam3d](../../webcam3d/README.md)

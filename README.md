# Drone_2026

Tello 드론으로 정해진 코스를 자율 비행하고, 카메라 영상으로 장애물 통과와 정밀 착륙을 시도하는 Python 프로젝트입니다. 2025년 코드와, 이를 바탕으로 전방 카메라 장애물 통과를 추가한 2026년 코드를 함께 담았습니다.

| 하향 카메라: 타원 추적 (높은 고도) | 하향 카메라: 컨투어 추적 (낮은 고도) |
| :---: | :---: |
| ![타원 추적 결과](docs/images/ellipse_tracking_out.png) | ![컨투어 추적 결과](docs/images/contour_tracking_out.png) |

빨간 점이 프로그램이 계산한 착륙 목표 지점입니다.

## 수상

**은상 (대한전자공학회장상)**, 2026년 제9회 전국대학교 인공지능 드론 경진대회

- 팀: 대림대학교 굿키즈팀
- 주최: (사)대한전자공학회 산업전자소사이어티
- 후원: 과학기술정보통신부, 한국전문대학교육협의회
- 수여일: 2026년 6월 13일
- [상장 보기 (PDF)](docs/awards/은상대한전자공학회장상_2026년_드론경진대회.pdf)

## 팀원

| 이름 | 역할 |
| --- | --- |
| 장호균 | 경로 설계 |
| 서유정 | 코드 작성 |
| 문서진 | 캐드(CAD) 작업 |

## 폴더 구조

```
Drone_2026/
├── 2025/                        # 2025년 버전
│   ├── main.py                  # 웨이포인트 비행 + 정밀 착륙
│   ├── telloController.py       # djitellopy Tello 확장 (영상 스레드, 상태 점검)
│   ├── pid_controller.py        # 착륙 위치 보정 PID
│   ├── main_cam_test.py         # 정밀 착륙 비행 테스트
│   ├── cam_cv_demo.py           # 비행 없이 표적 인식 확인, 결과 이미지 저장
│   ├── depth_estimation.py      # MiDaS 깊이 추정 모델 로딩 실험 (main.py에서 미사용)
│   └── camera_calibration/      # 하향 카메라 촬영, 캘리브레이션, 좌표 변환
├── 2026/                        # 2026년 버전
│   ├── main.py                  # 2025 코스 + 전방 카메라 장애물 통과
│   ├── forward_camera.py        # 사각형 장애물 검출
│   ├── forward_pid_controller.py# 장애물 중심 정렬 PID
│   ├── telloController.py       # 비행 중 프레임 콜백 교체 기능 추가
│   ├── pid_controller.py
│   ├── camera_calibration/
│   ├── pid_tuning/              # PID 게인을 바꿔 본 버전 (main.py에서 미사용)
│   └── waypoint_tests/          # 카메라 없이 이동 명령만 쓰는 코스 테스트
├── docs/
│   ├── images/                  # 표적 인식 결과 이미지
│   └── awards/                  # 대회 상장
└── requirements.txt
```

`2025/`와 `2026/`은 서로 의존하지 않으며 각각 따로 실행됩니다.

## 비행 흐름 (`2026/main.py`)

1. **이륙**: 배터리와 온도를 확인한 뒤 이륙합니다.
2. **웨이포인트 1~3**: `go_xyz_speed`로 이동하고, 2번 지점에서 시계 방향으로 90도 회전합니다.
3. **장애물 통과**: 전방 카메라로 전환해 `approach → align → pass` 순서로 진행합니다.
4. **정밀 착륙**: 하향 카메라로 전환해 표적 중심에 맞추며 내려갑니다.

`2025/main.py`는 3번 대신 직선 이동(142 cm)으로 마지막 지점까지 갑니다.

### 장애물 검출

Canny 엣지에서 꼭짓점이 4개인 윤곽선을 찾고, 가로세로비가 80:50(1.6)에 가까운 것 중 가장 큰 것을 고릅니다. 화면 중심과의 픽셀 오차가 가로·세로 모두 25 px 미만인 상태가 연속 8회 확인되면 통과를 시작합니다.

### 정밀 착륙

| 모드 | 조건 | 표적 중심을 구하는 방법 |
| --- | --- | --- |
| `ellipse` | 고도 50 cm 초과 | 밝은 영역에 타원을 맞추고, 원에 가까운 것 중 가장 큰 것의 중심 |
| `contour` | 고도 50 cm 이하 | 가장 큰 밝은 영역의 무게중심 |

픽셀 좌표 $(u, v)$는 렌즈 왜곡을 보정한 뒤, 고도 $Z$와 핀홀 카메라 모델로 cm 단위 거리로 바꿉니다.

$$X = \frac{u - c_x}{f_x} Z, \qquad Y = \frac{v - c_y}{f_y} Z$$

이 거리를 PID 제어기에 넣어 위치를 보정합니다. 오차가 기준 안에 0.6초 머무르면 50 cm 하강하고, `contour` 모드에서는 착륙합니다.

## 설치와 실행

하향 카메라 영상 전환을 지원하는 Tello 기체가 필요합니다.

```bash
git clone https://github.com/ohyeahah/Drone_2026.git
cd Drone_2026
python -m venv .venv
source .venv/bin/activate      # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

컴퓨터를 드론의 Wi-Fi에 연결한 뒤, 해당 연도 폴더 안에서 실행합니다. 캘리브레이션 파일을 상대 경로로 읽기 때문에 다른 위치에서 실행하면 오류가 납니다.

```bash
cd 2025
python cam_cv_demo.py          # 비행 없이 표적 인식 확인
python main.py                 # 실제 비행
```

`depth_estimation.py`를 실행하려면 PyTorch와 `timm`을 따로 설치해야 합니다.

### 카메라 캘리브레이션

내부 코너가 9×6인 체커보드를 사용합니다. `2025/` 또는 `2026/`에서 실행하세요.

```bash
python camera_calibration/capture_images.py     # s: 저장, q: 종료
python camera_calibration/calibrate_camera.py   # camera_params.yaml 갱신
```

## 코스 테스트 (`2026/waypoint_tests/`)

영상 처리 없이 이동과 회전 명령만으로 코스를 맞춰 본 스크립트입니다. 전진 거리는 cm이고, ↻는 시계 방향, ↺는 반시계 방향 회전입니다.

| 파일 | 이륙 후 상승 | 수평 경로 |
| --- | ---: | --- |
| `simple_test.py` | 40 | ↺10° → 150 → ↻50° |
| `test.py` | 40 | ↺5° → 160 → ↺5° → 60 → ↻100° → 50 → 170 |
| `test1.py` | 40 | ↺10° → 120 → ↻55° → 80 → ↻50° → 150 |
| `test1-1.py` | 70 | 130 → 130 → ↻90° → 50 → 175 |
| `test2.py` | 30 | ↺4° → 170 → ↻55° → 80 → ↻40° → 165 |
| `test3.py` | 40 | ↺8° → 200 → ↻55° → 65 → ↻50° → 200 |

일부 주석의 거리와 각도는 실제 명령 값과 다릅니다. 위 표는 명령 값을 기준으로 적었습니다.

## 알려진 문제 (`2026/main.py`)

코드를 읽고 확인한 내용이며, 실제 비행으로 검증하지는 않았습니다. **비행 전에 먼저 확인하세요.**

- **장애물 정렬 방향이 반대로 보입니다.** `forward_pid_controller.py`는 장애물이 오른쪽에 있으면 왼쪽으로, 아래에 있으면 위로 움직이는 명령을 만듭니다.
- **정밀 착륙이 실행되지 않을 수 있습니다.** 장애물 통과 후 `go_xyz_speed(17, 0, 0, 50)`을 호출하는데, Tello SDK는 x, y, z가 모두 -20~20인 `go` 명령을 허용하지 않습니다. 오류가 나면 그 자리에서 일반 착륙합니다.
- **화면 중심이 어긋날 수 있습니다.** `forward_camera.py`는 960×720 화면을 가정하지만 `main.py`는 480P로 설정합니다. 실제 프레임 크기를 확인해야 합니다.

## 안전

- 넓고 사람이 없는 실내에서 프로펠러 가드를 끼우고 비행하세요.
- 이동 거리는 특정 코스에 맞춘 값입니다. 공간에 맞게 바꾸기 전에는 실행하지 마세요.
- `Ctrl+C`를 누르면 `main.py`는 착륙을 시도합니다. `waypoint_tests/`의 스크립트에는 이 처리가 없습니다.

## 출처

이 프로젝트는 [sjsanjsrh/telloproject](https://github.com/sjsanjsrh/telloproject)를 바탕으로 합니다. `2025/`의 코드는 해당 저장소의 커밋 `9e216b9`와 같으며, 커밋 작성자는 jhpfine, kimyeong-woo, Sinduy입니다. `2026/`은 그 코드에 장애물 통과 기능과 코스 테스트를 더한 것입니다.

사용한 라이브러리: [DJITelloPy](https://github.com/damiafuentes/DJITelloPy), [OpenCV](https://opencv.org/), [simple-pid](https://github.com/m-lundberg/simple-pid)

# 주차 (parking)

핑키 프로(Pinky Pro)가 **자기 센서만으로**(앞 카메라, 라이다, 바퀴 odom. 천장 카메라 없음) 주차장에 들어와
빈 칸을 스스로 찾고 주차하는 패키지입니다. 구동은 기본 비활성입니다(서비스로 시작을 요청해야 움직임).

- 로봇은 어느 칸이 비었는지 모른 채 출발해, 진행 방향의 첫 빈 칸을 찾아 **평행 주차** 또는 **직각 주차(전면·후면)** 를 합니다.
- 칸이 모두 차 있으면 U 턴 뒤 다음 줄을 찾고, 끝까지 없으면 **출구로 나갑니다**.
- 주행은 일반 자동차처럼 움직입니다(제자리 회전 없음, Reeds-Shepp / Hybrid A* 경로).
- 시뮬레이션(MuJoCo + ROS 2 Jazzy)에서 먼저 확인하고, **같은 코드**로 실물 핑키에서 돌립니다.
- 룰 기반 동작이 기준선이며, 같은 조건 묶음으로 학습 모델(모방·PPO 등)과 비교합니다.

개발 원본은 개인 저장소 [solidSnakesado/pinky_wall_parking](https://github.com/solidSnakesado/pinky_wall_parking)이고,
이 폴더는 그 내용과 같게 맞춥니다(아래 "개발 규칙" 참고).

![실물 평행 주차 (A·C 찬 칸, B에 주차, 4배속)](https://raw.githubusercontent.com/solidSnakesado/pinky_wall_parking/c3534df/docs/images/par_park_AC_B_x4.gif)

## 결과 요약

| 구분 | 결과 |
|---|---|
| 실물 평행 주차 (메인 공간 8 + 서브 공간 7 + 추가 2) | **17 / 17** (odom 끝 오차 3 mm 안, 선 침범 0) |
| 실물 주차장 직각 M 줄 / N 줄 / P 줄 | 4 / 4, 3 / 5, 2 / 4 (마지막 코드 기준) |
| 실물 만차 (24칸 모두 물체) → 출구 | 1 / 1 |
| 시뮬레이션 평행 45회 / 직각 54회 | 45 / 45, 54 / 54 |
| 시뮬레이션 줄 고르기 36회 | 32 / 36 |

## 주차장 (v28)

판 5장(1800 x 1500 mm). 위 차로에 평행 칸 A·B·C, 가운데 직각 N·M 줄, 아래 P 줄. 바닥 화살표 4개(입구, U 턴 2, 출구).

| 화살표·주행 길 | 치수 |
|---|---|
| ![주차장 v28](https://raw.githubusercontent.com/solidSnakesado/pinky_wall_parking/c3534df/docs/images/lot_v28_arrows.png) | ![주차장 v28 치수](https://raw.githubusercontent.com/solidSnakesado/pinky_wall_parking/c3534df/docs/images/lot_v28_dimensions.png) |

지도 값: `src/pinky_wall_parking_sim/config/lot_v28_map.yaml`, 시뮬레이션 장면: `scene_lot_v28.yaml`.

## 구조

```text
parking/
  src/
    pinky_wall_parking_maneuver/   주차장 주행 상태 기계, 칸 탐색, 경로 계산, 주차 주행, launch
    pinky_wall_parking_vision/     카메라 바닥 선·화살표 찾기, 카메라 보정 파일 (config/camera_pinky1.yaml)
    pinky_wall_parking_perception/ 라이다 점 처리 (선분 뽑기, 가까운 거리 보정)
    pinky_wall_parking_sim/        MuJoCo 장면·주차장 지도, 시뮬레이션용 라이다·구동 모델 (실물과 같게)
  tools/
    sim/    시뮬레이션 조건 묶음 실행 (run_cases.sh, cases/*.sh), 결과 표·비교
    real/   실물 녹화(bag) 분석, 영상 만들기 (bag_video, lot_video), 각종 점검
    check/  회귀 확인 (regress.py), 카메라 장착값 점검, 합성 보드 시험
    learn/  학습 (모방·PPO, 선 칸 모델), 평가
    repo/   개인 저장소와 맞추기 (sync_parking.py)
  docs/     코드 파일 200줄 규칙 때문에 따로 둔 방법 설명 (lot_drive.md, slot_search.md 등)
  colcon_defaults.yaml  핑키 본체 전용 패키지 빌드 제외
```

핑키 프로 패키지(`pinky_pro`: `pinky_mujoco`, `pinky_description` 등)는 이 폴더에 없습니다.
개인 저장소에서는 서브모듈(포크 [solidSnakesado/pinky_pro](https://github.com/solidSnakesado/pinky_pro))로 들어 있습니다.

노드 구성 (PC에서 실행, 핑키 쪽은 bringup과 카메라 노드만):

```mermaid
flowchart LR
  U[사용자 터미널] -- /lot_drive/start --> L[lot_drive_node<br/>주차장 주행 상태 관리]
  L -- /slot_search/start --> S[slot_search_node<br/>평행 칸 탐색]
  S -- 칸 목표 --> P[slot_parallel_node<br/>평행 주차]
  L -- 줄마다 시작 --> Q[perp_search_node<br/>직각 칸 탐색]
  Q -- 칸 목표 --> R[perp_park_node<br/>직각 주차]
  A[lot_arrow_node<br/>바닥 화살표 보기] --> L
  X[카메라 · 라이다 · odom] --> S & Q & A & L
  S & P & Q & R -- 상태 --> L
```

## 동작 순서 (lot_drive 상태 기계)

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> ENTER: /lot_drive/start
  ENTER --> PAR_SEARCH: 평행 줄
  ENTER --> PERP_SEARCH: 직각 줄 (rows)
  PAR_SEARCH --> PAR_PARK: 빈 칸 확정
  PERP_SEARCH --> PERP_PARK: 빈 칸 확정
  PAR_PARK --> PARKED
  PERP_PARK --> PARKED
  PAR_SEARCH --> PAR_FULL: 줄 끝 (빈 칸 없음)
  PERP_SEARCH --> PERP_FULL: 줄 끝
  PAR_FULL --> UTURN
  PERP_FULL --> UTURN
  UTURN --> PERP_SEARCH: 다음 줄
  UTURN --> TO_EXIT: 남은 줄 없음
  TO_EXIT --> EXITED
  PARKED --> [*]
  EXITED --> [*]
```

- 칸 탐색: 카메라 바닥 선으로 칸 경계를, 라이다로 칸 안 물체(모양 무관)를 봄. 여러 장면에서 같은 칸이 보이면 확정.
- 주차: 칸 계산 → 경로(Reeds-Shepp, Hybrid A*) → 주행 → 칸 안이 아니면 고쳐 넣기.
- 지도 길(입구, U 턴, 출구) 동안 라이다로 앞을 감시해 물체가 있으면 멈춰 기다림.
- 어느 상태에서든 실패하면 FAIL(멈춤, 이유 기록). 판단·상태가 바뀔 때마다 `lot_drive/debug`에 JSON으로 기록(학습 데이터).
- 자세한 설명: [docs/lot_drive.md](docs/lot_drive.md), [docs/slot_search.md](docs/slot_search.md)

## 설치·빌드

필요: Ubuntu 24.04, ROS 2 Jazzy, MuJoCo를 쓰는 파이썬 가상환경(예 `~/venv/pinky_ros`).

```bash
cd ~/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/parking
source /opt/ros/jazzy/setup.bash
source ~/venv/pinky_ros/bin/activate
export COLCON_DEFAULTS_FILE=$PWD/colcon_defaults.yaml
python -m colcon build --symlink-install
source install/setup.bash
```

- `build/`, `install/`, `log/`, `runs/`는 `.gitignore`로 Git 밖에 둡니다.
- 파이썬·launch·yaml은 symlink라 고친 뒤 다시 빌드하지 않아도 됩니다.
- 시뮬레이션은 `pinky_mujoco`가 필요해서, 시뮬레이션 묶음은 `pinky_pro` 서브모듈이 있는 개인 저장소 작업본에서 실행합니다.

## 사용법

### 시뮬레이션 한 번 돌리기

```bash
ros2 launch pinky_wall_parking_maneuver lot_sim.launch.py parked:=1,2 pick:=1 \
    slot:=A entry_gear:=1 lidar_model:=real_c1 drive_model:=real_pinky1 \
    keep_lines:=true line_margin:=0.006 tol_x:=0.005 rtf:=2
# 다른 터미널
ros2 service call /lot_drive/start std_srvs/srv/Trigger
```

주요 인자: `rows`(예 `N,PAR,P` = 줄 고르기), `park_type`(front / rear), `parked`(물체 놓을 칸),
`seed`(출발 흔들기), `decider`(rule / policy), `arrows`(바닥 화살표 보기), `rtf`(배속).

### 시뮬레이션 조건 묶음 (같은 조건으로 여러 번, 결과 표)

```bash
bash tools/sim/run_cases.sh lot_par                 # 묶음 전체 (tools/sim/cases/lot_par.sh)
bash tools/sim/run_cases.sh lot_par --table         # 다시 돌리지 않고 표만
RESUME=1 bash tools/sim/run_cases.sh lot_par        # 끊긴 회차부터 이어서
```

결과는 `runs/<묶음>/`에 회차별 로그(+ 녹화)로 남습니다. 묶음 목록: `ls tools/sim/cases`.

### 실물

1. 핑키에서 bringup과 카메라 노드 실행, PC와 같은 `ROS_DOMAIN_ID`.
2. 핑키를 지도 출발 자리(입구 화살표 꼬리 뒤, 화살표 방향)에 놓음.
3. PC에서:

```bash
ros2 launch pinky_wall_parking_maneuver lot_real.launch.py rows:=N,PAR,P,M \
    entry_back:=0.4 arrows:=fix center:=true
ros2 service call /lot_drive/start std_srvs/srv/Trigger
```

- 로봇별 값(라이다 장착 각도, 카메라 파일)은 `slot_parallel_real.launch.py`의 ROBOTS 표 한 곳에 있음.
- 평행 칸 3개 판만 쓸 때: `slot_parallel_real.launch.py` + `/slot_search/start`.
- **주의**: 핑키에는 명령 끊김 정지가 없음(무선이 끊기면 마지막 속도로 계속 감). 손으로 멈출 준비.
- 녹화(bag)는 Git 밖에 둡니다.

### 녹화 분석

`tools/real/`의 도구는 bag 폴더를 받아 결과를 뽑습니다(예 `lot_video.py` = 카메라 + 지도 궤적 + 상태 영상,
`odom_drift.py`, `line_check.py`). 사용법은 각 파일 첫 주석에 있습니다.

## 시험

이 폴더에서:

```bash
python -m colcon test --packages-select pinky_wall_parking_maneuver pinky_wall_parking_vision \
    pinky_wall_parking_perception pinky_wall_parking_sim
python -m colcon test-result --verbose
```

저장소 루트에서(팀 공통 검사, [docs/checks.md](../../../../../docs/checks.md)):

```bash
uv run --locked ruff format --check .
uv run --locked ruff check .
```

## 개발 규칙

- 팀 규칙은 [AGENTS.md](../../../../../AGENTS.md)와 [브랜치 작업 절차](../../../../../docs/workflow.md)를 따릅니다.
- 흐름: 최신 `dev`에서 `feature/<주제>` 브랜치 → PR(대상 `dev`) → 팀원 검토·머지. `dev`, `main`에 직접 푸시하지 않음.
- 커밋: 영어 Conventional Commits (`feat(parking): ...`, `fix(...)`, `docs(...)`).
- 모든 코드 파일(시험·도구 포함) **200줄 이하**, 한 줄 88자, Ruff 0.14.4. 긴 설명은 `docs/<파일>.md`로.
- 개인 저장소와 같은 내용을 유지합니다: `python3 tools/repo/sync_parking.py to-team|to-personal [--apply]`
  (Git 추적 파일만 복사, 양쪽 작업본이 깨끗해야 함, `pinky_pro`·`ruff.toml` 등은 건드리지 않음).

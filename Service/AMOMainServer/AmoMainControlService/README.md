# Main Control — 로봇택시 군집 관제 (FMS)

**호출 접수부터 배차·경로 계획·교통 정리·장애 복구까지, Pinky Pro 군집의 모든 판단을 담당하는 중앙 관제 서비스.**
차량은 스스로 달리지만(차선·신호 인식은 차량 몫), *어느 차가 · 어디로 · 지금 가도 되는지*는 전부 이 서비스 한 곳이 결정한다.

> 담당: 관제 파트 · Python 3.12 · FastAPI · PostgreSQL · ROS 2 Jazzy (rclpy)
> 업무 규칙: [FMS 동작 명세](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/22544428) · 설계: [Main Control Python 설계](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/23527524)

## 검증 결과

| 항목 | 결과 | 검증 |
| --- | --- | --- |
| 호출→배차→주행→도착→DB 기록 전 과정 완주 | 4건 (12/17 1건 · 12/18 3건) | [실차] |
| 단일 관제로 동시 운행 | 2대 — 호출 2건 병행 완료 | [실차] |
| 교통 정보 기반 차간 추종 | 앞차 뒤 0.16 m 자동 정지 → 재출발 | [실차] |
| 신호 주기 마스터 + ESP32 실물 신호등 | 완주 4건 동안 빨간불 통과 0회 | [실차] |
| 관제 중단 → 복구 (세대 만료·승인 재개) | 충돌·오명령 없이 운행 복귀 | [실차] |
| 4대 군집 운영 · 교차로/합류 구역 정리 | 60분 부하 시험, 충돌 0 | [시뮬레이션] |
| 자동 테스트 | pytest 219개 통과 (ROS 필요 70개 별도) | [시뮬레이션] |

실차 기록: [12/17 전 과정 완주](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/37126145) · [12/18 2대 동시 운행](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/38993928) · [Stage 6 첫 연동 (12/14)](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/32145425)

## 설계 원칙

1. **모든 판단은 한 곳에서.** 차 4대가 각자 판단하면 같은 호출에 두 대가 가거나 교차로에서 마주친다. 전체 상황은 관제만 알고 있으므로, 배차·경로·출발 허가를 전부 관제가 결정한다.
2. **차량은 허락 없이 움직이지 않는다.** 모든 이동 명령은 Motion Gate(연결됨 · 승인 대기 없음 · 정지 아님)를 통과해야 나가고, 재연결·비상 정지 뒤의 재출발은 반드시 운영자 승인을 받는다.
3. **모르면 멈춘다 (fail-safe).** 응답 없음·보고 두절·상태 불일치·배터리 미보고 — 확인되지 않은 차량은 배차에서 빼고 사유를 화면에 표시한다. 자동으로 되살리지 않는다.
4. **업무 규칙과 입출력의 분리.** 도메인 로직은 DB·네트워크·ROS를 모른다(ports & adapters). 그래서 같은 로직을 mock 차량·메모리 버스·실차 ROS 2에서 동일하게 검증했다.

## 코드 구조

| 폴더 | 내용 |
| --- | --- |
| `amo_main_control/domain/` | 상태 머신, 배차 규칙(`dispatch_policy.py`), 경로(`routing.py`), 교차로 예약(`reservations.py`), 보고 대조, 배터리 규칙. DB·네트워크·ROS를 모른다 |
| `amo_main_control/application/` | 유스케이스: 배차(`dispatch_service.py`), 경로 계획·재계획(`routing.py`), 이동 허가(`motion.py`), 차량 링크·세대 관리(`link_service.py`, `restart.py`), 교차로 조정(`intersections.py`), 재배치(`stands.py`), 정지 감시(`stuck_watch.py`), 운영자 명령(`operator_service.py`) |
| `amo_main_control/adapters/` | 포트 구현: PostgreSQL(`db/`), FastAPI(`http/`), FMS TCP(`tcp/`), ROS 2(`ros/` — 차량 링크·신호 보드·교통 방송), mock 차량·시뮬레이터(`mock/`) |
| `amo_main_control/runtime.py` | 환경 변수에 따라 무엇을 띄울지 정한다(DB, 시뮬레이션, ROS 도메인, 계정) |

## 핵심 기술

### 1. 배차 — FCFS 큐 + 7단계 자격 검사 + ETA Greedy

호출은 들어온 순서대로 줄을 선다. 호출마다 모든 차량을 7단계로 거른다(연결·상태·경로 존재·배터리 등). 배터리는 에너지 모델로 판정한다: **기본 25% + 운행 1분당 1%** × 경유지 포함 예상 운행시간. 미달 차량은 제외하고 **사유를 화면에 표시**한다. 통과 차량 중 가장 빨리 닿는 차(ETA Greedy, 동률이면 잔량 많은 차)를 고른다.

- **Lookahead**: 지금은 바쁘지만 곧 비는 차가 10초 이상 빠르면 그 차를 예약하고 호출을 대기시킨다. 예약은 저장하지 않고 매번 다시 계산한다
- **Idempotent**: 같은 호출 키가 재시도로 두 번 와도 배차는 1회 — 차 두 대가 출동하지 않는다

### 2. 경로 계획 — 차로 그래프 위 결정적 Dijkstra

지도를 도로가 아니라 **차로 단위(Lanelet) 그래프**(60차로)로 들고, 제약을 먼저 건다: 다른 차가 서 있는 차로 폐쇄 · 금지 턴(실차 미검증 좌회전) 제외 · 마당 통과 금지. 비용 계산은 µm 반올림으로 **같은 입력 = 항상 같은 경로**(디버깅 가능성). 경로는 **경유점 압축**(갈림길·차선 변경·목적지만)으로 차량에 전달하고, 막히면 **Dynamic Rerouting**(`APPLY_ROUTE`, 차량당 3초에 1회)으로 우회 — 우회가 없으면 원래 경로 폴백(차량의 전방 가드가 간격을 지킨다). 경로 길이÷속도의 ETA는 배차 판단에 재사용되고, 경로 교차점(Conflict Point)은 교차로 조정에 전달된다.

### 3. Command & Control — Motion Gate와 세대(Epoch)

`MOVE_TO`는 `application/motion.py`의 한 경로로만 나간다(원천 봉쇄). 차량이 재등록하면 새 epoch를 받고 **이전 세대 명령은 자동 만료** — 재부팅 전의 낡은 "출발해"가 되살아나는 사고를 구조적으로 막는다. 지금 할 수 없는 운영자 명령은 큐에 쌓지 않고 **409로 즉시 거부**한다(운영자가 "아무 일도 안 일어났다"를 알아야 하므로). 모든 명령은 계정 id와 함께 감사 사건으로 남는다.

### 4. 장애 대응 — 침묵은 고장이다

| 타이머 | 조치 |
| --- | --- |
| 명령 응답 5초 없음 | 그 배차 실패 처리, 다른 차량 재배차, 운영자 승인 대기 |
| 상태 보고 10초 두절 | 연결 끊김 — 배차 제외, 탑승 전 호출은 다른 차로 이관 |
| 운행 중 45초 정지 | `VEHICLE_STUCK` 알림 — 관제는 알리기만, 차량을 밀지 않는다 |

차량 보고는 믿기 전에 7단계 검증(순번·세대·상태 전이 규칙)을 거치고, 순번(`seq`)은 **보고 종류마다 분리**해 센다 — ROS 2가 토픽 간 순서를 보장하지 않아 공유 순번이면 늦게 온 보고가 버려지기 때문이다.

### 5. 교통 조정 — 신호 마스터 · 구역당 1대 · 차간 추종

관제가 신호 주기의 마스터다: 모든 차량 도메인에 신호 상태 5 Hz, ESP32 실물 신호등 3대는 **교차 방향의 적색 회신을 받은 뒤에만 녹색**. 신호 없는 합류부는 구역당 1대(점유 규칙), 옵션으로 통과 순서 예약 규칙(`AMO_TRAFFIC=reservation`, Action Dependency Graph 방식). 그리고 각 차량 도메인에 `/amode/traffic`으로 다른 차량들의 위치·속도를 5 Hz 방송 — 차량 주행기가 이것으로 **앞차 뒤 0.16 m 자동 정지·재출발** [실차]을 한다.

### 6. Rebalancing — 빈 차는 자리당 1대씩 분산

빈 차를 전부 차고에 모으면 먼 정류장 픽업이 느리다. 유휴 차량을 대기 자리 W1–W4에 **자리당 1대**씩 보내되, 기준은 Coverage — *어느 정류장에서 불러도 최악의 픽업 시간이 최소*가 되는 자리. 호출이 없으면 자기 자리로 자동 복귀한다 [실차: 복귀 오차 1.9 cm].

## 트러블슈팅 하이라이트

| 문제 | 원인 → 해결 |
| --- | --- |
| 차간 추종 가드가 에러 없이 무음 — 수신 0건 | 관제는 BEST_EFFORT 발행, 차량은 RELIABLE 구독 — QoS 불일치로 연결 자체가 성립 안 됨 → 센서 QoS 통일 → [실차] 0.16 m |
| 운행 중 관제 프로세스 소실 | 차량은 안전 정지 대기 → 재등록·세대 만료·승인 재개로 복구 — 설계된 복구가 그대로 작동 [실차 12/18] |
| 배터리 미보고로 전 차량 배차 제외 | fail-safe는 유지한 채 에이전트 고정값 보고로 우회 — '모르면 제외' 설계 검증 |
| 상태 보고가 간헐적으로 무시됨 | ROS 2 토픽 간 순서 비보장 + 공유 순번 → 토픽별 seq 분리 |

시뮬레이션이 잡아낸 군집 버그들(브레인 재고정·ZUPT·합류 교착 등)은 아래 [4대 통합 시뮬레이션](#4대-통합-시뮬레이션-simulated-2026-12-15) 표 참조.

---

## 실행

```bash
uv sync
env -u PYTHONPATH uv run pytest
uv run ruff format --check . && uv run ruff check .
uv run amo-main-control          # http://127.0.0.1:18088/api/health
```

ROS 2를 `source`한 터미널에서는 ROS의 `PYTHONPATH` 때문에 pytest가 실패할 수 있다.
그때는 `env -u PYTHONPATH uv run pytest`로 실행한다.

DB 테스트는 Docker로 임시 PostgreSQL 컨테이너를 띄우고 끝나면 지운다. 강의실 DB에는 접속하지 않는다.
Docker가 없으면 DB 테스트는 건너뛴다.

### 시뮬레이션 모드 (DB 없이)

로봇 없이 FMS 화면을 확인할 때 쓴다. mock Pinky 4대가 차량 대기소(지도 G-3의 `DEPOT`, 대기칸 D1–D4)에서 출발해 스스로 이동·탑승·하차·충전하고,
`AMO_SIM_RIDE_EVERY_S`초마다 정류장 S1–S12(주민센터, 병원, 지하철역 등) 사이 호출이 생긴다. 모든 기록은 메모리에만 있고 프로세스를 끄면 사라진다.

- 차량은 [공유 지도](../../../maps/README.md)의 G-3 차로 그래프(`amode-map`, uv 경로 의존성)를 따라 최단 경로로 움직인다.
  속도는 0.1 m/s이고 어린이 보호구역에서는 0.06 m/s로 줄인다. 차고 앞마당처럼 차로 밖 장소는 가장 가까운 차로까지 직선으로 오간다.
- 배차 ETA도 같은 차로 경로 길이로 계산한다(`adapters/mock/trips.py`).
- 모의 신호 제어기 `SIG-SIM`이 실제 제어기와 같은 단계 이름으로 돈다(북쪽 초록 12초, 노랑 3초, 모두 빨강 2초, 서–동 초록 12초).
  북쪽 신호등은 NORTH 단계, 서·동쪽 신호등은 EAST 단계를 따른다. 차량은 자기 신호가 초록이 아니면 정지선 3 cm 앞에서 기다린다.
  운영 현황의 `signals[]`에 DB 모드와 같은 키로 나온다.
- mock 차량은 자기 경로 앞 0.5 m 안에 다른 차량이 있으면 0.2 m 뒤에서 선다(실차의 LiDAR 차간 거리 흉내). 대기소 마당처럼 서로의 길을 막으면 15초 뒤 한 번 비켜 지나간다.
- 정류장 좌표가 바뀌었으므로 DB와 함께 시뮬레이션하면 DB의 데모 장소 좌표(v0.2)와 화면 위치가 다를 수 있다.

```bash
AMO_SIMULATION=1 AMO_DEV_PASSWORD='<개발용 비밀번호>' uv run amo-main-control
# FMS TCP 127.0.0.1:18087 에 admin@amo.local / <개발용 비밀번호> 로 로그인
```

### ROS 2 차량 연결

mock 차량 대신 ROS 2로 Pinky와 명령·보고를 주고받는다(IF-04/05, [Interface Specification v2](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/22511664)).
도메인마다 rclpy 연결을 하나씩 열고(`adapters/ros/rclpy_bus.py`), 각 도메인에서 등록 서비스 `/amo/register`를 제공한다.
차량이 등록한 도메인에 그 차량의 토픽 `/amo/vehicle_{id}/cmd|cmd_result|event|status`가 생긴다. 메시지 정의는 [interfaces/amo_msgs](../../../interfaces/amo_msgs/README.md)에 있다.
실제 Pinky 쪽은 차량 에이전트(`amo_vehicle_agent`, KC-152)가 맡으며, **12/17·18 실차 운행에 이 연결을 그대로 사용했다.**

| 규칙 | 내용 |
| --- | --- |
| 등록 | 차량이 `vehicle_no`와 자기 현재 상태를 보내면 `vehicle_id`와 새 `epoch`를 받는다. `AMO_VEHICLE_NOS`에 없는 차량은 `UNKNOWN_VEHICLE`로 거절 |
| 첫 보고 전 명령 | 등록 직후 보낸 명령은 그 차량의 새 세대 보고가 처음 올 때까지 링크에 보관했다가 보낸다. 차량은 등록 응답을 받은 뒤에야 `cmd`를 구독하기 때문이다. 그래서 **차량은 등록 직후 status를 한 번 보내야 한다** |
| 이전 세대 | 이전 `epoch`의 명령은 보내지 않고, 이전 `epoch`의 보고는 `STALE_EPOCH`로 기록만 한다 |
| 잘못된 값 | 부록 열거형 밖의 값이 든 보고는 반영하지 않고 로그만 남긴다 |
| 배터리 | status는 `battery_pct`, 관제 안에서는 Pinky 전압으로 바꿔 쓴다(6.8 V = 0 %, 7.6 V = 100 %) |

```bash
source /opt/ros/jazzy/setup.bash
source <작업공간>/install/setup.bash          # amo_msgs를 colcon으로 빌드한 곳
AMO_ROS_DOMAINS=30,31,32,33 AMO_DEV_PASSWORD='<개발용 비밀번호>' uv run amo-main-control
# 대기소 통로를 피하려면(KC-154 전): AMO_HOME_PLACE=S9 를 앞에 붙인다
# 실험 기능(기본 꺼짐): AMO_STANDS=1 대기 자리, AMO_TRAFFIC=reservation 교차로 예약 규칙
# 실차가 아직 못 다니는 길 빼기: AMO_AVOID_ROADS=junction,link,road_e,road_n,road_w,depot (바깥 순환로만)
```

로봇 없이 확인할 때는 도메인마다 가짜 Pinky를 띄운다. 가짜 Pinky는 등록하고, 명령에 실제 차량처럼 답하고, 0.1 m/s로 장소 사이를 직선으로 움직인 것처럼 보고한다.

```bash
python -m amo_main_control.adapters.ros.fake_pinky --domain 30 --vehicle-no PINKY-01
python -m amo_main_control.adapters.ros.fake_pinky --domain 31 --vehicle-no PINKY-02
```

호출과 탑승 확인은 관제 TCP 포트에 직원 계정으로 넣는다. 고객 앱(IF-01)과 비전 탑승 확인(SR-009)이 아직 연결되지 않아서다.

```bash
export AMO_FMS_EMAIL=admin@amo.local         # 비밀번호는 물어보거나 AMO_FMS_PASSWORD
uv run amo-fms ride S8 S2                    # 호출 접수 (응답의 requestId)
uv run amo-fms status                        # 차량과 호출 상태
uv run amo-fms commands                      # 최근 명령 15개: 종류·대상·상태·결과 (MOVE_TO가 나갔는지, 차량이 답했는지)
uv run amo-fms events                        # 최근 사건 15개: 차량 보고·배차·경로 변경
uv run amo-fms board 5                       # "출발": 탑승 확인
uv run amo-fms alight 5                      # 하차 확인
uv run amo-fms cancel 5 | stop 1 | resume 1 | approve 1 | recall 1
```

링크 계층 검증 이력:

- ROS 없이 같은 링크 코드를 `MemoryBus`로 돌린 테스트 14개 통과(`tests/ros/test_ros_link.py`): 도메인 4개 등록, 택시 운행 끝에서 끝까지, 운영자 정지·재개, 등록 중 보낸 명령 보관, 명령 유실 후 다른 차량 재배차, 토픽 간 순서 뒤바뀜, 늦게 온 status, 차량 재시작(새 epoch, 이전 명령 만료, 재시작 승인 대기), 같은 명령 중복, 만료 명령 거절, 미등록 차량·잘못된 상태 거절, 잘못된 값 보고.
- 실제 rclpy 위 테스트(`tests/ros/test_rclpy_link.py`) 통과(2026-12-14, 강의실 Ubuntu 노트북, ROS 2 Jazzy, domain 77): `amo_msgs` colcon 빌드, 등록 서비스, 상태 보고, 정지·재개 명령과 결과·사건이 실제 DDS로 오갔다. ROS 2와 `amo_msgs`가 있는 곳에서만 돈다(`uv venv --python /usr/bin/python3.12 --system-site-packages`로 만든 환경에서 `source` 후 `uv run python -m pytest tests/ros/test_rclpy_link.py`).
- 이후 같은 연결로 실차 검증: [Stage 6 (12/14)](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/32145425) → [12/17 전 과정 완주](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/37126145) → [12/18 2대 동시 운행](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/38993928).

### DB와 함께

```bash
export AMO_DB_DSN='postgresql://...'      # 개발용 DB. 강의실 DB 금지
export AMO_JWT_SECRET='<32바이트 이상 임의 문자열>'
uv run amo-main-control-account --email <메일> --name 관제 --role ADMIN   # 비밀번호는 터미널에서 입력
uv run amo-main-control
```

DB만 주면 로그인과 운영 현황만 제공하고, 차량 연결이 없으므로 운영자 명령은 503이다.
`AMO_SIMULATION=1`을 함께 주면 mock 차량 기록을 그 DB에 쓰므로 버려도 되는 DB에서만 쓴다.

| 환경 변수 | 내용 |
| --- | --- |
| `AMO_DB_DSN` | PostgreSQL 접속 문자열. `vehicle_commands.params`(V26)가 있어야 쓰기 저장소가 열린다 |
| `AMO_JWT_SECRET` | 토큰 서명 키(32바이트 이상). DB를 쓰면 필수. DB 없는 시뮬레이션에서 없으면 실행마다 새로 만든다 |
| `AMO_SESSION_TTL_S` | 로그인 유지 시간(기본 43200초 = 12시간) |
| `AMO_SIMULATION` | `1`이면 mock 차량 4대로 FMS를 돌린다 |
| `AMO_DEV_PASSWORD` | DB 없는 시뮬레이션의 `admin@amo.local` 비밀번호. 메모리에만 있다 |
| `AMO_AVOID_ROADS` | 경로에 쓰지 않을 지도 도로 묶음(쉼표). 그 위 정류장은 호출할 수 없다. 예: 바깥 순환로만 = `junction,link,road_e,road_n,road_w,depot` (정류장 S2·S5·S7·S8·S9·S11·S12) |
| `AMO_AVOID_LANES` | 경로에 쓰지 않을 차로(쉼표). 예: 아직 실차 미검증인 교차로 좌회전 = `x_n_e,x_w_n,x_e_n,x_n_w` (이때 S3는 호출할 수 없다) |
| (설정 없음) 교통 정보 | 항상 켜짐. 관제가 각 차량 도메인에 `/amode/traffic`으로 **다른 도메인 차량들의 위치·속도·상태**를 초당 5회 보낸다(3초 넘은 보고는 뺀다). 차량의 주행기(`Equipment/AMOVehicle/AmoControlBoard/DrivingController/g3_drive/fms_traffic.py`)가 같은 차로 앞차와 거리를 지키는 데 쓴다 |
| `AMO_SIGNAL_MASTER` | 기본 `1`. 관제가 교차로 신호 주기를 돌리고 모든 차량 도메인에 `/amode/signals_fms`로 보낸다. `0`이면 끈다 |
| `AMO_SIGNAL_BOARDS` | 실물 ESP32 신호등(SignalKit) 연동. `1`이면 보드 도메인 71에서 A(TL-E)·B(TL-N)·C(TL-W)가 관제 주기를 따른다. 교차하는 방향은 적색 회신을 받은 뒤에만 녹색을 보낸다. micro-ROS Agent가 같은 컴퓨터에서 실행 중이어야 한다 |
| `AMO_SIM_RIDE_EVERY_S` | 시뮬레이션 호출 간격(기본 30초, `0`이면 자동 호출 없음) |
| `AMO_FMS_HOST`, `AMO_FMS_PORT` | FMS TCP 주소와 포트(기본 `127.0.0.1:18087`). TLS가 없으므로 LAN에 열기 전에 정한다 |
| `AMO_HTTP_HOST`, `AMO_HTTP_PORT` | HTTP 주소와 포트(기본 `0.0.0.0:18088`). 지금은 상태 확인만 |

비밀값(DSN, JWT 키, 비밀번호)은 로그와 설정 출력에 나오지 않는다. 저장소에도 넣지 않는다.
TCP 프레임, 경로, 오류 코드는 [TCP 계약](../../../interfaces/tcp/README.md)에 있다.

## DB 저장 규칙

- 업무 코드는 메모리의 기록을 다루고, 트랜잭션이 끝날 때 바뀐 것만 DB에 쓴다. 실패하면 DB와 메모리를 모두 되돌리고 그 명령은 보내지 않는다.
- 같은 DB에는 Main Control 하나만 쓸 수 있다(advisory lock). 두 번째 프로세스는 `StoreInUse`로 거부한다.
- 차량 상태는 `state_scope = 'VEHICLE'`인 마지막 사건, 운영자 승인 대기·정지·연결은 `state_scope = 'FMS'`인 마지막 사건이다.
  그래서 비상 정지 보류는 재시작해도 풀리지 않는다.
- 재시작 전에 보내지 못한 명령은 다시 보내지 않는다. 응답 없음(5초)으로 처리해 운영자 승인을 기다린다.

## 차량을 움직이는 규칙

- `MOVE_TO`는 `application/motion.py`의 `resume()`만 보낸다. 연결돼 있고, 재시작 승인 대기가 아니고,
  정지 상태가 아닐 때만 보낸다. 못 보낸 이동은 `RESUMED`, 재시작 승인, 연결 복구 때 다시 계산해 보낸다.
- 비상 정지(`EMERGENCY_STOP`)는 정지 사유가 비어 있어도 정지로 처리하고, 운영자 재시작 승인을 받아야 다시 움직인다.
- 이동을 거부·실패했거나, 명령을 보내지 못했거나, 5초 안에 응답이 없는 차량은 `NEEDS_OPERATOR` 사건을 남기고
  운영자 승인 전까지 움직이지도 배차되지도 않는다. 탑승 전 호출은 대기열로 돌아가고, 승인하면 현재 이동을 다시 보낸다.
- 새 `MOVE_TO`는 그 차량의 이전 `MOVE_TO`를 대체(`EXPIRED`/`SUPERSEDED`)한다. 이미 보냈는지는 가장 최근 `MOVE_TO`로만 판단한다.
- 연결이 10초 끊기면 `LINK_LOST`와 재시작 승인 대기가 된다. 승차지로 가던 호출은 다른 차량으로 넘기고, 원래 차량은 승인 뒤 차고로 보낸다.
  승차지에서 기다리던 차량은 호출을 유지한다.
- 재등록 때 차량이 알려 준 상태를 따른다(재부팅한 Pinky는 `CHARGING`). 상태가 5초 넘게 어긋나면 배차에서 빼고 운영자 승인을 기다린다.
- 재시작 승인 때 정리한다: 상태가 5초 넘게 어긋났던 차량은 차량이 보고한 상태를 따르고(`STATE_ADOPTED`),
  재부팅해 승차지로 갈 수 없는 차량의 탑승 전 호출은 대기열로 돌린다. 승객이 탄 채 재부팅한 차량은 승인 뒤
  목적지로 계속 간다(제안 전이 `CHARGING→TO_DEST`, `IDLE→TO_DEST`, 상태 명세 반영 필요).
- 차량 사건의 중복 검사는 epoch별이다(재부팅 뒤 같은 `event_key`가 와도 버리지 않는다).
- 명령은 커밋 순서대로 나간다(전송 잠금).
- `seq`는 보고 종류(event, result, status)마다 따로 센다. ROS 2는 토픽 사이의 순서를 보장하지 않기 때문이다.

## 경로 계획과 작업 스케줄링 (2026-12-15)

관제는 차로 그래프(`maps/amode_map`, 차로 60개) 위에서 경로를 계획하고, 그 경로를 차량에 내려보낸다.
`application/routing.py`, `domain/routing.py`, `domain/dispatch_policy.py`.

- **경로 전달**: `MOVE_TO`마다 관제가 계획한 경로를 함께 보낸다(IF-04 `route_lanes` / `route_s`, `route_revision_id` = 그 `MOVE_TO`의 번호, `revision_no` = 1).
  경로는 차로를 전부 나열하지 않고 **선택이 있는 지점만** 찍는다(`amode_map.route.waypoints`: 갈림길 다음 차로, 차선 변경 착지점, 목적지).
  차량은 지금 있는 곳에서 그 점들을 지나는 길을 스스로 계획하므로, 이미 지난 점으로 되돌아가지 않는다. 경로가 없는 추정기(단위 테스트의 직선 추정기)에서는 예전처럼 목적지만 보낸다.
- **차량 간 회피**: 경로를 계획할 때 **다른 차량이 서 있는 차로는 닫는다**(연결된 차량의 마지막 status 위치로 차로를 잡는다; 대기칸처럼 그래프 밖이면 아무 차로도 잡지 않는다).
  닫고 나면 길이 없을 때는 보통 최단 경로로 보낸다(도달 가능한 목적지가 불가능해지지는 않는다). 사건 `ROUTE_PLANNED`에 차로 목록, 닫은 차로, 회피 여부, 예상 시간을 남긴다.
- **막히면 재계획**: status가 올 때마다, 그리고 1초 tick마다 모든 차량의 경로를 본다. 내 경로 **앞쪽** 차로에 다른 차량이 들어와 있으면 지금 위치에서 다시 계획해
  `APPLY_ROUTE`로 보낸다(`route_revision_id`는 원래 `MOVE_TO`, `revision_no` +1). `MOVE_TO` 자체는 그대로다. 차량마다 3초에 한 번만 다시 계획하고(`reroute_every_s`),
  우회로가 없으면 그대로 둔다(차량의 전방 가드가 간격을 지킨다). `APPLY_ROUTE`를 거부·실패해도 차량을 `NEEDS_OPERATOR`로 잡지 않는다 — 원래 경로로 계속 간다. 사건 `ROUTE_CHANGED`.
- **배차 lookahead(작업 스케줄링)**: 호출이 왔을 때 비어 있는 차량만 보지 않고, **지금 타고 있는 승객을 곧 내려 줄 차량**도 후보에 넣는다.
  남은 작업 시간(= 승차지까지 + 승하차 각 15초 + 승차지→목적지 + 목적지→새 승차지)이 `lookahead_s`(120초) 안이면, 그 시간을 더한 ETA로 비교한다.
  바쁜 차량이 비어 있는 어느 차량보다 `reserve_margin_s`(10초) 이상 빠르면 호출은 그 차량을 **기다린다**(`DISPATCH_RESERVED` 사건, 호출은 `WAITING_DISPATCH` 유지).
  실제 배차는 그 차량이 비는 순간(`TO_DEPOT`/`IDLE` 보고) 같은 규칙으로 일어난다. 예약은 매번 다시 계산한다(저장하지 않는다). 비슷하게 빠른 빈 차량이 있으면 빈 차량이 이긴다.
  한 차례 배차에서 예약된 차량은 뒤 순서 호출의 후보에서 빠진다.
- 설정: `FmsSettings.lookahead_s`, `dwell_s`, `reserve_margin_s`, `reroute_every_s`.

- **교차로·합류 조정 (IF-06의 동작, 2026-12-15)**: 지도의 정지선에서 **충돌 구역**을 만든다(`amode_map.graph.RoadGraph.conflict_zones`): T자 교차로(x_* 6개, 진입 차로 w_eb · n_sb · e_wb)와 양보선 합류 3곳(합류 링크 + 합류되는 차로의 앞 0.15 m + 그 차로의 상류 차로).
  진입 차로 끝 0.2 m 안에 온 차량은 구역이 비어 있을 때만 들어간다. 다른 차량이 구역 안에 있으면 관제가 `STOP`(사유 `INTERSECTION_WAIT`)으로 세우고, 비면 `RESUME`으로 보낸다 — 한 번에 한 대(`holder`), 45초 넘게 구역을 못 빠져나가면 권한 회수. 순환로를 달리는 차량(합류되는 쪽)은 우선권이 있어 세우지 않는다.
  IF-06 메시지(`INTERSECTION_GRANT` 등)는 아직 안 쓰고 기존 STOP/RESUME로 같은 효과를 낸다. 사건 `INTERSECTION_HOLD` / `INTERSECTION_GRANT`. `application/intersections.py`, `domain/intersections.py`.
- 재계획 기준(수정): 경로 앞 차로에 **오래 서 있을** 다른 차량이 있을 때만 우회한다 — 승하차 중·대기·운영자 정지·가드 정지인 차량. 달리는 차량, 그리고 운행 중에 빨간불이나 교차로·합류 대기로 잠깐 선 차량은 곧 움직이므로 우회하지 않는다(`routing.blocks`).
- 교차로·합류 대기의 안전장치(2026-12-15 QA): ① 운행 중인 차량(`TO_PICKUP`/`TO_DEST`/`TO_DEPOT`)만 "들어가려는 차"로 본다 — S1·S3처럼 진입 차로 끝 가까이에서 승하차하는 차량은 세우지도, 구역 권한을 주지도 않는다. ② 관제는 **운영자 정지를 풀지 않는다**: 그 차량의 마지막 정지·재개 명령이 관제의 `INTERSECTION_WAIT` 정지일 때만 `RESUME`을 보내고, 재출발 승인을 기다리는 차량에는 보내지 않는다. ③ 관제 화면은 교차로 대기 차량을 "확인이 필요한 차량"에 넣지 않는다(재개 버튼으로 막힌 구역에 밀어 넣지 않도록).
- **대기소 마당**(2026-12-15 QA): 차고로 돌아가는 중 대기소 차로(`depot_in`/`depot_aisle`/…)에 들어선 차량에는 새 호출을 주지 않는다 — 나오려면 통로 끝 제자리 회전이 필요하다(KC-154). 화면의 "새 호출 불가 사유"는 `주차 중`.
- **`AMO_HOME_PLACE`**(ROS 모드, 기본 `DEPOT`): 할 일이 없는 차량이 돌아갈 장소. KC-154가 풀릴 때까지 실차에서는 정류장(예: `S9`)으로 두면 대기소 통로에 들어가지 않는다. 그 정류장에 서 있는 차량은 다른 차량의 경로에서 "서 있는 차"로 피한다.
- **대기 자리(`AMO_STANDS=1`, 기본 꺼짐, 2026-12-15)**: 할 일이 없는 차량을 대기소 대신 지도의 대기 자리 `W1`–`W4`(바깥 차로 위, 정류장·합류 구역 밖)로 보낸다. AMoD 연구의 리밸런싱(빈 차 재배치)을 규칙으로 옮긴 것이다. 고르는 기준은 **커버리지**: 이미 자리 잡은 차량과 합쳐서, 어느 정류장에서 불러도 가장 느린 픽업이 가장 빨라지는 빈 자리. 같으면 가까운 자리. 자리 하나에 한 대다.
  새 명령·새 상태는 없다: 목적지 종류 `DEPOT`인 `MOVE_TO`가 그대로 나가므로 차량은 `TO_DEPOT`(가는 중에도 재배차 가능) → 도착 `CHARGING` → 충전 기준 이상이면 `IDLE`이 된다. 대기소로 보내는 경우: 기능이 꺼짐, 빈 자리 없음, 배터리 70 % 미만(`stand_min_percent`). 대기 자리는 호출의 출발·도착지로 받지 않는다.
  남은 점: 자리에서 오래 기다리다 배터리가 낮아진 차량을 대기소로 부르는 규칙은 없다(`IDLE → TO_DEPOT`는 상태표에 없음). `application/stands.py`, `domain/stands.py`.
- **움직이지 않는 차량 알림(2026-12-15)**: 운행 중(`TO_PICKUP`/`TO_DEST`/`TO_DEPOT`)이고 열린 `MOVE_TO`가 있으며 정지·교차로 대기·승인 대기가 아닌 차량이 45초(`stuck_after_s`) 동안 3 cm 넘게 움직이지 않으면 사건 `VEHICLE_STUCK`(차로, 가장 가까운 차량과 거리)을 남기고 화면의 "확인이 필요한 차량"에 올린다. 다시 움직이거나 운행이 끝나면 `VEHICLE_UNSTUCK`. 관제는 알리기만 하고 차량을 움직이거나 세우지 않는다 — 원인(가드가 맞은편 차량을 장애물로 봄, 위치 추정 오차)은 차량 쪽에 있어 현장 확인이 필요하다. `application/stuck_watch.py`.
- **교차로 예약 규칙(`AMO_TRAFFIC=reservation`, 기본 `occupancy`, 2026-12-15)**: 구역에 다가오는 차량(진입 차로 위, 경로가 구역으로 들어가는 차량)의 **통과 순서**를 정하고 앞 차량이 빠져나갈 때까지 기다리게 한다. 시각이 아니라 순서를 지키므로 차량이 늦어도 계획이 깨지지 않는다(Action Dependency Graph 방식). 기존 규칙에 더해지는 것: ① **나갈 자리 확인** — 구역을 지난 뒤 경로 위 0.30 m(`exit_room_m`) 안에 서 있는 차량이 있으면 들여보내지 않는다(교차로·합류 안에서 멈춰 막지 않도록. 예: S1에서 승하차 중이면 `x_n_w`로 들어가지 않고 정지선에서 대기). ② **승객 우선** — 승객을 태운 차량이 3초 안에 정지선에 닿으면 먼저 와 있던 빈 차량보다 먼저 보낸다(빈 차량은 최대 10초만 양보). ③ **권한 넘김** — 권한을 받은 차량이 정지선 앞에서 5초 넘게 못 움직이면(가드·운영자 정지) 다음 차량에 넘긴다. 구역 안에 차량이 있으면 아무도 들이지 않는 점유 규칙은 그대로 안전장치로 남는다. 대기 사유는 사건 `INTERSECTION_HOLD`의 `why`(`BUSY`/`EXIT`/`YIELD`)로 남고 화면에 한국어로 보인다. `domain/reservations.py`.

확인 결과 (2026-12-15, 시뮬레이션): Main Control 테스트 155개 통과(경로 9개, 교차로 규칙 6개, 메모리 버스 wire 3개, lookahead 5개 포함).
G-3 지도에서 S9→S2 경로(차로 9개)는 점 4개로 전달되고, 다른 차량이 `left_in_b`에 서 있으면 바깥 차로(`left_out_*`)로 우회한 경로가 나가며,
주행 중 `left_in_b`가 막히면 `APPLY_ROUTE` revision 2가 나가고 가짜 Pinky가 받아 `COMPLETED`로 답했다.
이후 12/17·18 실차에서 경로 전달·회피·배차가 실운행으로 검증됐다(위 [검증 결과](#검증-결과)).

## 운영자 명령

- `stop`은 연결된 차량이면 언제든 받는다. `resume`은 정지만 푼다. 재연결, 비상 정지, 연결 끊김, 이동 실패 뒤에는
  `restart-approval`로 승인해야 하고, 승인은 차량이 연결돼 있을 때만 받는다(끊긴 동안 미리 승인할 수 없다).
- `recall`은 배차를 끄고 차고로 보낸다. 탑승 전 호출은 다른 차량에 다시 배차되고, 승객이 타고 있으면 거부한다.
- 지금 할 수 없는 명령은 큐에 쌓지 않고 409로 거부한다. 운영자가 "아무 일도 일어나지 않았다"는 것을 알아야 하기 때문이다.
- 모든 명령은 계정 id와 함께 사건으로 남는다.

차량 모션은 기본으로 꺼져 있다.

## 4대 통합 시뮬레이션 (simulated, 2026-12-15)

`tests/integration/fleet_sim.py`(저장소 루트)는 진짜 코드끼리 잇는다: 이 Main Control(`Fms` + `RosVehicleLink`, 메모리 버스 4개) ↔ 진짜 차량 에이전트 4개 ↔ 진짜 주행 브레인 4개가 주행팀 시뮬레이터 `World`(지연·소음·LiDAR·신호·충돌 판정) 안에서 G-3 지도를 달린다. 30초마다 호출, 5초 승하차.

```bash
PYTHONPATH=Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive \
Service/AMOMainServer/AmoMainControlService/.venv/bin/python \
tests/integration/fleet_sim.py --minutes 60 --ride-every 30 --keep-localizer --out /tmp/fleet
```

이 시뮬레이션이 찾아낸 것과 고친 것:

| 증상 | 원인 | 수정 |
|---|---|---|
| 1시간 운행에서 35분쯤부터 전 차량 정지, 횡오차 2~3 m | 주행 중 새 미션(`APPLY_ROUTE`, 재전송)마다 브레인이 **새로 만들어져 지도 위치를 차로 중심에 다시 고정** — 커브에서 하면 방향 5° 틀어지고 회복 못 함 | 브레인 `retarget()`: 달리는 중엔 위치 추정을 유지하고 미션만 바꿈. 서 있을 때는 예전처럼 다시 고정(방향 오차도 리셋) |
| 호출 사이 서 있다가 출발하면 방향 10° 오차 | 미션이 끝난 뒤에는 정지 중 자이로 드리프트 보정(ZUPT)이 안 돌았음 | 미션 종료 후에도 ZUPT 수행 |
| 커브에서 정지 명령마다 방향 오차 누적 | ZUPT가 "명령 속도 0"을 정지로 봄 — 제동 중 회전을 드리프트로 취급 | 바퀴가 실제로 안 움직였을 때만 ZUPT |
| 재계획 직후 커브에서 위치 추정이 멈춤 | 로봇에서 시작하는 경로는 뒤가 없어, 차로 모양 맞춤(along-fit)이 매 프레임 추정을 뒤로 끌어당김 | `retarget` 경로를 로봇 0.3 m 뒤에서 시작 · along 보정량을 주행 거리의 15 %로 제한 |
| 합류 지점에서 두 대가 마주 서서 영구 정지 | 양보선은 1.5초 서고 그냥 출발, 상대 차량을 안 봄 | 관제 충돌 구역 조정(위) |
| 12분에 재계획 40~54회 | 달리는 차량도 "막힘"으로 봄 | 서 있는 차량만 막힘으로 |

60분 결과(수정 후, 30초마다 호출 = 용량 이상의 부하): 호출 120건 중 98건 완료, 충돌 0, 4대 모두 위치 추정 오차 ≤ 9 cm. **단, 이 운행에서는 차량이 한 번도 차고로 돌아가지 않았다.**
2026-12-15 QA 재시험(같은 조건, 차고 복귀 발생): 차고로 가던 차량이 대기소 통로에서 위치 추정을 잃고(243 s, 385 s, 1995 s) 그 뒤 길을 막거나 다른 차량과 부딪혔다(충돌 3건 모두 위치를 잃은 차량). 완료 43/120. **대기소 통로 주행(KC-154)이 군집 운행의 첫 번째 걸림돌**이고 관제 로직이 아니다.
정류장을 "집"으로 두면(`AMO_HOME_PLACE=S9`) 할 일 없는 차량이 연석에 서서 뒤차를 영구히 막는다(21분 9건). 한 대 실차 시험에서만 쓴다. 하차 후 제자리 대기(`STOPPED_WAIT → IDLE`)는 상태 다이어그램에 없어 팀 결정이 필요하다.

## 남은 과제

- 재시작 승인 후 열린 배차의 `MOVE_TO` 재발행 (KC-155 — 현재는 취소→재접수로 우회, [명세 v2 제안](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/22544428) 2번)
- 대기소 통로 주행(KC-154) — 군집 차고 복귀의 선결 과제
- Pinky 실제 배터리 잔량 보고 연동 ([배터리·에너지 관리](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/38993964))
- 교차로·합류 구역 정리의 실차 확장 (현재 [시뮬레이션] 검증)

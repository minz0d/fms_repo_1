# TCP 계약

Admin 및 Web Service와 Main Control 사이의 요청과 응답 형식을 관리합니다.

## 연동 범위

메시지 경계, 최대 크기, 인증, 요청 식별자, 시간 제한과 오류 규칙을 양쪽이 합의합니다.

## 통합 전 검증

분할 수신, 연속 메시지, 중복 요청, 연결 종료 및 권한 거부를 시험합니다.

## 프레임 (v1)

이전 PyQt FMS(`f73221a`의 `amo_fms/control_tcp.py`)가 쓰던 프레임을 그대로 쓴다.

| 항목 | 규칙 |
| --- | --- |
| 경계 | 4바이트 big-endian 길이 + 그 길이만큼의 UTF-8 JSON |
| 최대 크기 | 길이 1 MiB(1,048,576바이트). 0이면 400, 넘으면 본문을 읽지 않고 413 |
| 연결 | 연결 하나에 요청 하나. 응답 프레임 하나를 보내고 서버가 연결을 닫는다. 뒤에 붙은 바이트는 무시한다 |
| 시간 제한 | 연결부터 응답까지 10초. 넘으면 응답 없이 닫는다 |
| 보안 | TLS 없음. 그래서 기본은 `127.0.0.1`에서만 연다. LAN에 열기 전에 TLS 또는 VPN을 정한다 |

요청 봉투:

```json
{"method": "POST", "path": "/api/auth/login",
 "headers": {"Accept": ["application/json"], "Content-Type": ["application/json"]},
 "body": "<JSON 본문의 Base64, 없으면 빈 문자열>"}
```

- `method`: `GET`, `POST`, `PUT`, `DELETE`.
- `path`: `/`로 시작하고 공백이 없다. `?` 뒤는 query string이다.
- `headers`: 값은 문자열 목록(문자열 하나도 받는다). 인증은 `Authorization: ["Bearer <token>"]`.

응답 봉투:

```json
{"status": 200, "headers": {"Content-Type": ["application/json"]}, "body": "<Base64>"}
```

오류 본문은 항상 `{"detail": "<CODE>"}`이다.

## FMS 포트 18087

이 포트는 아래 경로만 받는다. 서버에 있어도 목록에 없는 경로는 404다(`/api/health`도 HTTP 18088에서만).

| 요청 | 본문 | 성공 응답 |
| --- | --- | --- |
| `POST /api/auth/login` | `{"email", "password"}` | 200 `{"token", "expiresAt", "account": {"id", "name", "role"}}` |
| `POST /api/auth/logout` | 없음 | 204 |
| `GET /api/operations` | 없음 | 200 운영 현황(아래) |
| `POST /api/vehicles/{id}/stop` | 없음 | 202 `{"commandId"}` |
| `POST /api/vehicles/{id}/resume` | 없음 | 202 `{"commandId"}` |
| `POST /api/vehicles/{id}/restart-approval` | 없음 | 202 `{"approved": true}` |
| `POST /api/vehicles/{id}/recall` | 없음 | 202 `{"recalled": true}` |
| `PUT /api/vehicles/{id}/dispatch-enabled` | `{"enabled": bool}` | 200 `{"dispatchEnabled"}` |

로그인을 뺀 모든 요청에 토큰이 필요하다. 202는 "차량에 명령을 보냈다"는 뜻이지 "차량이 실행했다"는 뜻이 아니다.
실행 결과는 운영 현황의 상태와 사건으로 확인한다.

### 로그인과 세션

- `ADMIN`, `OPERATOR` 역할이고 `ACTIVE`인 `amo_accounts`만 로그인할 수 있다. 비밀번호는 bcrypt다.
- 토큰은 JWT HS256(`iss=amo-main-control`, `aud=amo-staff`, `sub`=계정 id, `jti`=`amo_sessions.id`)이다.
- 요청마다 서명뿐 아니라 세션 행(만료, 취소)과 계정 상태를 확인한다. 로그아웃하거나 계정을 정지하면 그 토큰은 바로 401이 된다.
- 로그인 실패 이유(없는 계정, 틀린 비밀번호, 승객 계정, 미승인)는 모두 같은 401 `UNAUTHORIZED`로 답한다.

### 운영자 명령 규칙

| 명령 | 받는 경우 | 거부(409 `detail`) |
| --- | --- | --- |
| `stop` | 연결된 차량, 어떤 상태든(승인 대기 중에도) | `VEHICLE_NOT_CONNECTED` |
| `resume` | 운영자 정지 등으로 멈춘 차량 | `RESTART_APPROVAL_REQUIRED`(승인 대기면 승인으로), `NOT_STOPPED` |
| `restart-approval` | 연결돼 있고 승인 대기인 차량. 멈춰 있으면 RESUME도 보낸다 | `VEHICLE_NOT_CONNECTED`, `NOTHING_TO_APPROVE` |
| `recall` | 배차를 끄고 차고로 보낸다. 탑승 전 호출은 대기열로 돌아간다 | `PASSENGER_ON_BOARD` |
| `dispatch-enabled` | 배차 대상에 넣거나 뺀다 | 없음 |

없는 차량은 404 `NOT_FOUND`, 차량 연결(mock 또는 ROS 2)이 없는 서버는 503 `VEHICLE_LINK_NOT_READY`다.
모든 명령은 `OPERATOR_COMMAND`(승인은 `RESTART_APPROVED`) 사건에 계정 id와 함께 남는다.

### 운영 현황

`GET /api/operations`의 키는 이전 PyQt 파서가 읽던 것과 같다.

| 키 | 항목 |
| --- | --- |
| `vehicles[]` | `id`, `vehicleNo`, `status`, `batteryPercent`, `connection`, `stopReason`, `xM`, `yM`, `yawRad`, `speedMps`, `dispatchEnabled`, `needsOperator`, `lastReportAt`, `unavailableReason` |
| `requests[]` | `id`, `pickup`, `destination`, `status` (최근 50건) |
| `events[]` | `id`, `time`(UTC, `Z`), `type`, `vehicle`, `detail` (최근 50건) |
| `commands[]` | `id`, `vehicle`, `type`, `target`, `status`, `outcome`, `issuedAt`, `settledAt` (최근 20건) |
| `signals[]` | `receivedAt`, `state{...}` |

- `signals[]`: 신호 제어기마다 한 건. `state`는 `signalId`, `seq`, `phase`(`NORTH_GREEN`, `NORTH_YELLOW`, `ALL_RED`, `EAST_GREEN`, `EAST_YELLOW`),
  `mode`, `holdTarget`, `remainingMs`, `uptimeMs`, `plan{...}`, `planPending`, `lastCommand`, `commandResult`. DB 모드는 `signal_latest`, 시뮬레이션은 모의 제어기 `SIG-SIM`에서 온다.
- `lastReportAt`: 차량에서 마지막으로 보고가 온 시각. 화면은 위치가 얼마나 오래됐는지 보여 줄 때 쓴다.
- `unavailableReason`: 지금 새 호출을 받을 수 없는 이유. `DISPATCH_DISABLED`, `NOT_CONNECTED`, `PAUSED`(정지 또는 승인 대기),
  `STATE_<상태>`, `BATTERY_UNKNOWN`, `BATTERY_LOW`, `NOT_REGISTERED`. 받을 수 있거나 운행 중이면 `null`.
- `commands[].status`: `ISSUED`(보냈고 답 없음), `ACCEPTED`, `COMPLETED`, `REJECTED`, `FAILED`(`outcome`에 `NO_ACK`,
  `SEND_FAILED` 등), `EXPIRED`(재연결 또는 새 이동 명령으로 대체). 202 응답의 `commandId`로 찾는다.

## 상태 코드

| 코드 | 뜻 |
| --- | --- |
| 400 | 프레임·봉투·본문 오류 (`EMPTY_FRAME`, `INVALID_JSON`, `INVALID_ENVELOPE`, `INVALID_PATH`, `INVALID_HEADERS`, `INVALID_BODY`) |
| 401 | 토큰 없음, 틀림, 만료, 로그아웃, 계정 정지 (`UNAUTHORIZED`) |
| 404 | 이 포트에 없는 경로, 없는 차량 (`NOT_FOUND`) |
| 409 | 지금 차량에 맞지 않는 명령 (위 표의 코드) |
| 413 | 1 MiB 초과 (`FRAME_TOO_LARGE`) |
| 422 | JSON 본문의 필드 오류 |
| 503 | DB 연결 불가(`DATABASE_UNAVAILABLE`), 현황 원본 없음, 차량 연결 없음 |

구현과 시험: [Main Control](../../Service/AMOMainServer/AmoMainControlService/README.md)의
`adapters/tcp/`와 `tests/tcp/`.

# Amo DB

Main Control에서 사용하는 PostgreSQL 스키마와 Flyway 마이그레이션을 관리합니다.
운영 데이터, 백업, 인증 정보는 저장소 밖에 보관합니다.

## 기존 마이그레이션

[보존 커밋 f73221a](https://github.com/sesac-robotics/fms_repo_1/tree/f73221aaf6b8a646d4cca6ae001451c1fca60be5/Server/AMOMainServer/AmoDB/migrations)의
V1–V25 SQL 25개를 파일명과 내용 그대로 이식했습니다. 적용한 SQL을 수정하면 기존 Flyway 체크섬과 달라지므로 변경은 새 버전으로 추가합니다.

- 본체는 `migrations/` 바로 아래의 SQL 16개입니다. 버전 번호 사이에 빈 구간이 있습니다.
- 강의실 구성은 본체와 `migrations/demo/`의 9개(V5, V6, V8, V11, V12, V15, V17, V20, V21)를 함께 사용합니다.
- V14는 이름에 `demo`가 들어가지만 V19가 그 테이블을 참조하므로 본체에 포함됩니다.
- V25는 이미 등록한 차량에 기체 식별자를 연결합니다. 차량이 없는 새 본체 DB에서는 식별자 행이 생기지 않습니다.

Flyway는 하위 폴더도 검색합니다. 본체만 적용할 때는 원본 폴더 전체를 지정하지 말고 최상위 SQL만 별도 경로에 복사합니다.
기존 DB는 최초 설치와 동일한 구성을 유지하고, 업그레이드는 격리된 복원본에서 먼저 검증합니다.

## V26 · 차량 명령의 추가 정보

[V26](migrations/V26__vehicle_command_params.sql)은 `public.vehicle_commands`에
`params jsonb NOT NULL DEFAULT '{}'::jsonb` 열을 추가합니다.
기존 명령과 이 열을 생략한 새 명령에는 빈 객체가 들어갑니다. SQL `NULL`은 허용하지 않습니다.
Main Control은 명령에 따라 `target_kind`, `wait_mode` 등의 값을 저장할 수 있습니다.
V21이 만든 과거 검토용 `amo_review.vehicle_commands`는 변경하지 않습니다.

## Flyway CLI로 검증하기

저장소 루트에서 Bash로 실행합니다. PostgreSQL 16.16과 Flyway CLI 11.7.2로 검증했습니다.
프로필마다 새로 만든 **시험 전용** PostgreSQL 컨테이너를 사용합니다. 포트를 공개하지 않고
`--network none`으로 실행한 컨테이너의 네트워크만 공유합니다. 강의실 운영 DB나 볼륨을 연결하지 않습니다.

- `TEST_PG`는 준비가 끝난 임시 컨테이너 이름 또는 ID입니다.
- `FLYWAY_URL`은 그 컨테이너 안의 시험 DB 주소입니다. 예시는 `jdbc:postgresql://127.0.0.1:5432/verify`입니다.
- `FLYWAY_USER`, `FLYWAY_PASSWORD`는 시험 계정의 환경 변수입니다. 인증 정보를 파일이나 명령 인자에 넣지 않습니다.
- `PROFILE=core`는 본체 17개만 적용합니다. `PROFILE=demo`는 별도 경로에 복사한 9개를 더해 총 26개를 적용합니다.

```bash
(
  set -eu
  : "${TEST_PG:?}" "${FLYWAY_URL:?}" "${FLYWAY_USER:?}" "${PROFILE:?}"
  test "$(docker inspect -f '{{.HostConfig.NetworkMode}}' "$TEST_PG")" = none
  src=Service/AMOMainServer/AmoDB/migrations
  stage=$(mktemp -d)
  trap 'rm -rf -- "$stage"' EXIT
  mkdir -p "$stage/sql/core/migrations"
  cp "$src"/V*.sql "$stage/sql/core/migrations/"
  FLYWAY_LOCATIONS=filesystem:/sql/core/migrations
  case "$PROFILE" in
    core) ;;
    demo)
      mkdir -p "$stage/sql/classroom/migrations/demo"
      cp "$src"/demo/V*.sql "$stage/sql/classroom/migrations/demo/"
      FLYWAY_LOCATIONS+=,filesystem:/sql/classroom/migrations/demo
      ;;
    *) exit 2 ;;
  esac
  chmod -R a+rX "$stage/sql"
  export FLYWAY_LOCATIONS FLYWAY_URL FLYWAY_USER
  flyway() {
    docker run --rm --network "container:$TEST_PG" -v "$stage/sql:/sql:ro" \
      -e FLYWAY_URL -e FLYWAY_USER -e FLYWAY_PASSWORD -e FLYWAY_LOCATIONS \
      -e FLYWAY_CLEAN_DISABLED=true redgate/flyway:11.7.2 "$@"
  }
  flyway info
  flyway '-ignoreMigrationPatterns=*:pending' validate
  flyway migrate
  flyway validate
  flyway info
)
```

새 설치에서는 적용 목록과 최종 버전 V26을 확인합니다. 백업 복원본은 실행 전에 현재 버전과
`flyway_schema_history`의 성공 여부 및 체크섬을 확인합니다. 적용 전 검증에서만 미적용 버전을
제외하고, 적용 후에는 전체를 검증합니다. 예상과 다른 버전이나 체크섬 오류가 있으면 중단합니다.

업그레이드 전후에 `vehicles`, `service_requests`, `pinky_vehicle_identity`, `amo_accounts`의
행 수를 비교합니다. `vehicle_commands`에 기존 명령이 있으면 새 열의 기본값도 확인합니다.

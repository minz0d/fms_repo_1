# 두 카메라로 얼굴 일치와 3D 라이브니스 확인

Ubuntu 컴퓨터 2대의 카메라로 얼굴 본인 확인과 입체 라이브니스 조건을 확인하는 **독립 실험 프로그램**입니다. 기존 로봇·관제 서버와 연결하지 않습니다. 얼굴 검출, 등록 사용자 일치, 라이브니스, 최종 결합 판정을 구분합니다.

[실험 보고서 및 실제 수치](reports/README.md) · [집계 JSON](reports/trial_aggregates.json) · [개발·검증 기준](DEVELOPMENT.md)

## 확인한 환경

Ubuntu 24.04 x86_64, Python 3.12.3, CPU에서 시험했습니다. Python 3.12 계열을 사용하세요. 실제 패키지 버전은 `requirements.lock`, 모델 주소·버전·SHA-256은 `models/manifest.json`에 있습니다. 새 PC와 다른 카메라의 설치·실측 성능은 별도 확인이 필요합니다.

두 컴퓨터는 같은 LAN에서 서로 통신할 수 있어야 합니다. 기본 해상도는 양쪽 모두 640×480입니다. 한글 폰트는 `fonts-noto-cjk`, 카메라 입력은 Linux V4L2를 사용합니다. 필요한 OS 패키지가 없다면 관리자가 `python3-venv`, `libgl1`, `libglib2.0-0`, `fonts-noto-cjk`를 설치해야 합니다.

## 1. 두 컴퓨터에서 설치

저장소 루트에서 `cd experiments/doublecam_face_recognize`로 이동한 다음 실행합니다.

```bash
bash setup.sh
cp lab_connection.env.example lab_connection.env
```

`setup.sh`는 로컬 가상 환경을 만들고 고정 의존성과 공개 모델 4개를 다운로드합니다. SHA-256이 일치하지 않으면 중단합니다. 모델은 Git에 포함하지 않습니다. 두 컴퓨터의 `lab_connection.env`에 같은 무작위 공유 토큰을 입력하고, A 컴퓨터의 `STEREO_REMOTE`에 B 컴퓨터의 실제 LAN 주소를 입력하세요. 실제 환경 파일은 Git에서 제외됩니다. 루프백 기본 주소는 로컬 시험용입니다.

이 HTTP 연결은 신뢰할 수 있는 실험용 LAN에서 사용합니다. 하드웨어 동기화나 운영용 영상 전송 방식이 아닙니다.

## 2. 카메라 연결

B 컴퓨터:

```bash
bash lab.sh sender --camera 0 --port 8765
```

A 컴퓨터:

```bash
bash lab.sh preview --camera 0
```

다른 프로그램이 카메라를 사용 중이면 종료하거나 카메라 번호를 바꾸세요. 두 카메라가 같은 얼굴·보드를 볼 수 있도록 위치를 정한 뒤 **상대 위치와 방향을 고정**합니다. 사람이 움직이는 것은 가능하지만 빠른 움직임, 가림, 시간 불일치는 측정을 보류하게 할 수 있습니다.

## 3. 해당 카메라 쌍의 보정

기존 실험의 보드는 가로 9칸×세로 7칸, 내부 교차점 8×6, 측정 칸 간격 가로 30 mm×세로 29 mm였습니다. 예제 환경 파일의 수치는 그 보드 기준입니다. 다른 보드에는 실제 측정값을 입력해야 합니다.

새 보드를 출력하려면 다음 명령을 쓸 수 있습니다.

```bash
bash lab.sh board --square-mm 25
```

출력한 보드는 25 mm 정사각형 설계이므로 **실제 크기로 인쇄한 뒤 길이를 재고 환경 파일의 X/Y 칸 간격도 수정**하세요. 단단한 평판에 붙이고, 두 카메라를 움직이지 않은 상태에서 보드만 위치·기울기를 바꿔 수집합니다.

```bash
bash lab.sh collect --output calibration_pairs
# 양쪽에서 보드와 시간 품질을 확인한 뒤 C로 저장, Q로 종료
bash lab.sh calibrate --data calibration_pairs --output calibration.npz
```

최소 25개의 유효한 서로 다른 자세가 필요합니다. 파일마다 흑백 칸 수 대신 내부 교차점 수를 저장합니다. 엄격 품질 검사가 실패하면 프로그램은 오류로 끝나고 `accepted=false`를 기록합니다. 임의로 true로 바꾸지 마세요. 카메라 상대 배치·해상도·초점 조건이 바뀌면 다시 보정하세요.

기존 자료의 일부만 재사용해야 할 때는 별도로 다음 실험 도구를 사용할 수 있습니다.

```bash
.venv/bin/python salvage_calibration.py --data calibration_pairs --output results/salvage_strict_candidate.npz
```

이 도구도 엄격 기준의 통과 여부를 기록합니다. 개발 중 재사용한 검사 자료를 독립 성능 평가로 취급하지 않습니다. 새 보정에서는 기본 `calibrate` 절차를 우선 사용하세요.

## 4. 로컬 얼굴 등록과 데모

A 컴퓨터에서 선명한 얼굴을 등록합니다. 다른 사용자의 DB나 임베딩은 배포하지 않으므로 각 장소에서 직접 등록해야 합니다.

```bash
bash lab.sh identity --user-id test01 --display-name '테스트 사용자' --enroll-now
```

15개 표본을 등록한 뒤 화면 밖으로 1초 이상 나갔다 돌아와 새로운 프레임으로 본인 확인을 진행합니다. E는 등록, L은 로컬 로그아웃, Q는 종료입니다. 기존 특징은 `--replace-enrollment`를 명시하지 않으면 덮어쓰지 않습니다.

등록 앱을 종료한 후:

```bash
bash start_demo.sh --user-id test01 --calibration calibration.npz
```

기하 근거를 3개 처리 프레임 동안 안정화하고 정면을 본 뒤 **왼쪽 또는 오른쪽 한쪽으로 약 7~12° 돌려 잠깐 유지**하세요. 추정 회전각 7° 이상이 2개 처리 프레임에서 유지되면 동작 조건이 완료됩니다. 양쪽 카메라의 본인 유사도 각각 0.50 이상이 5개 연속 프레임에서 확인되어야 최종 결합 PASS가 됩니다. 0.50은 확률이 아닙니다.

보정에 실패한 자료로 명시적으로 연구할 경우에만 다음처럼 허용합니다.

```bash
bash start_demo.sh --user-id test01 --calibration results/salvage_strict_candidate.npz --allow-experimental-calibration
```

현재 보고서의 실험은 이 조건에 해당합니다. 화면 PASS는 검증된 운영 인증을 뜻하지 않습니다. 본인 사진도 본인 특징과 일치할 수 있으므로 본인 확인 패널만으로 라이브니스 통과를 판단하지 마세요.

| 키 | 기능 |
| --- | --- |
| C | 고개 동작과 안정화 상태를 초기화해 재검사 |
| F | 전체 화면 전환 |
| R / P / V / U | 실제 사람 / 사진 / 영상 재생 / 정답 미지정 라벨 기록 |
| Q | 종료 |

라벨 키는 정답 기록용이며 판정값을 바꾸지 않습니다. 일반 얼굴 측정은 원본 이미지를 자동 저장하지 않고 `results/`에 수치 CSV·JSONL·설정을 남깁니다. 보정 수집 모드는 `calibration_pairs/`에 원본 영상 쌍을 저장합니다. 특징 DB는 `private_profiles/`, 최신 상태는 `.state/`에만 남습니다. 이 경로들은 Git에서 제외됩니다.

## 5. 자동 검증과 자료 집계

```bash
.venv/bin/python -m unittest selftest test_calibration_pipeline test_face_relief test_demo_decision test_remote_clock test_shape_pipeline -v
.venv/bin/python -m pip install -r requirements-dev.txt
.venv/bin/ruff check .
.venv/bin/ruff format --check .
.venv/bin/python aggregate_trials.py --data results --output results/aggregate.json
```

저장소 공통 검사는 [검사 안내](../../docs/checks.md)를 따르세요. 34개 합성·소프트웨어 시험을 통과했으며 실사용 인증 정확도는 아직 확정하지 않았습니다. 실제 사람/사진/타인 등 정답이 있는 독립 시도 자료가 필요합니다.

## 코드 구성

- `camera.py`, `remote.py`, `sender.py`: 카메라와 실험 통신
- `chessboard.py`, `calibration.py`, `salvage_calibration.py`: 보드 수집·보정
- `identity_model.py`, `face_database.py`, `face_identity_app.py`: 특징 추출·로컬 등록
- `dense_geometry.py`, `surface_metrics.py`, `surface_evidence.py`: 실측 3D·높이차·기하 근거
- `demo_decision.py`: 장치와 DB 없이 실행하는 판정 상태 머신
- `shape_*.py`, `face_shape_app.py`, `ui_ko.py`: 한글 화면과 측정 세션
- `models/manifest.json`, `models/licenses/`: 외부 모델 출처와 라이선스
- `reports/`: 공개 가능한 집계와 한글 보고서

실험용 토큰·장비 주소·사용자 특징·카메라 전용 보정은 포함하지 않습니다. 예전 9점 기하 계산 API는 회귀 시험을 위해 유지하고, 얼굴 실시간 측정은 `lab.sh shape`로 통일했습니다.

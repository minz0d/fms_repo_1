"""src/pinky_wall_parking_sim/test/test_drive_model.py - drive_model (속도 명령 지연) 단위 시험

역할: 고정 지연, 1 차 지연, 명령 끊김 정지가 하나씩 맞게 들어가는지, 기본값이 실물 녹화와 같은 모습인지 확인한다.
방법: 20 Hz 명령 (주차 노드와 같음) 을 넣고 100 Hz 로 읽음 (ROS 불필요).
      실물 (1호기 12-03 18:24, 20 mm/s 명령): 명령 뒤 0.1 s 에 약 12, 0.2 s 에 약 17, 0.3 s 에 약 20
      mm/s
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_sim && python3 -m pytest -q
        test/test_drive_model.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 근삿값 비교

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_sim.drive_model import DriveLag  # 시험 대상


def run(model, cmd, until, hz=100):
    """Return {time: (v, w)} with cmd(t) -> (v, w) or None sent at 20 Hz."""
    out = {}
    for k in range(int(until * hz) + 1):
        t = k / hz
        if k % (hz // 20) == 0 and cmd(t) is not None:
            model.push(t, *cmd(t))
        out[round(t, 2)] = model.step(t)
    return out


def test_no_lag_passes_the_command_through():
    out = run(DriveLag(delay=0.0, tau=0.0), lambda t: (0.02, 0.1), 0.2)
    assert out[0.0] == (0.02, 0.1) and out[0.2] == (0.02, 0.1)


def test_fixed_delay_only_shifts_the_command():
    out = run(DriveLag(delay=0.1, tau=0.0), lambda t: (0.02, 0.0), 0.3)
    assert out[0.09][0] == 0.0 and out[0.1][0] == 0.02  # delay 뒤에 한 번에


def test_first_order_lag_reaches_63_percent_after_tau():
    out = run(DriveLag(delay=0.0, tau=0.1), lambda t: (1.0, 0.0), 0.5)
    assert out[0.1][0] == pytest.approx(0.632, abs=0.01) and out[0.5][0] > 0.99


def test_default_looks_like_the_real_robot():
    out = run(DriveLag(), lambda t: (0.020, 0.0), 0.4)
    assert out[0.04][0] == 0.0  # 늦게 시작
    assert (
        0.007 < out[0.1][0] < 0.013
        and 0.014 < out[0.2][0] < 0.018
        and out[0.3][0] > 0.018
    )


def test_reversal_passes_through_zero_late():
    out = run(DriveLag(), lambda t: (0.02, 0.0) if t < 1.0 else (-0.02, 0.0), 1.5)
    assert (
        out[1.04][0] > 0.019 and out[1.1][0] > 0.0 and out[1.4][0] < -0.018
    )  # 전환 뒤에도 잠깐 앞으로 감


def test_stops_when_commands_stop():
    out = run(DriveLag(), lambda t: (0.02, 0.1) if t < 0.5 else None, 1.5)
    assert out[0.7][0] > 0.019  # timeout 안에는 마지막 명령 유지
    assert abs(out[1.5][0]) < 1e-4 and abs(out[1.5][1]) < 1e-3  # 그 뒤 정지

"""tools/learn/cases.py - lot_par 15 조건을 빠른 환경 장면으로

이름·배치는 tools/sim/cases/lot_par.sh 와 같음.

역할: 이름 = <찬 칸>_<주차할 칸>_<f 전진 / r 후진>, ABC_full = 다 참 (END 가 정답).
      par_env reset options 로 씀.
실행: 라이브러리 (rule_check, evaluate)
"""

LOT_PAR = {
    'BC_A': [1, 2],
    'AC_B': [0, 2],
    'AB_C': [0, 1],
    'A_B': [0],
    'B_A': [1],
    'C_A': [2],
    'none_A': [],
}  # 이름 -> 찬 칸 (0 A, 1 B, 2 C)


def lot_par_cases(shift=0.0):
    """Return [(name, options)] for the 15 lot_par conditions, slots moved by shift."""
    out = [
        (f'{n}_{g}', {'parked': p, 'gear': 1 if g == 'f' else -1, 'shift': shift})
        for n, p in LOT_PAR.items()
        for g in 'fr'
    ]
    return out + [('ABC_full', {'parked': [0, 1, 2], 'gear': 1, 'shift': shift})]

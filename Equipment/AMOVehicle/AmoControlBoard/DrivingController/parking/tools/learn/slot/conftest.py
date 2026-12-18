"""tools/learn/slot/conftest.py - 시험 전에 저장소 src 경로를 넣음

역할: synth_data 를 먼저 읽어 그 파일이 넣는 경로 (src 의 vision·maneuver, tools/check) 를 시험에서도 쓴다
      (경로 목록은 synth_data.py 한 곳).
"""

import synth_data  # noqa: F401  경로 넣기

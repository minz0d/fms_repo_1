"""tools/sim/perp_debug.py - bag 의 직각 탐색 기록 (perp_search*/debug) 을 줄여서 보기

역할: 직각 칸 탐색 (3b) 이 칸을 왜 확정 못 했는지 볼 때 씀. 영상마다 남는 기록에서 로봇 위치 (탐색 기준 x),
      칸 후보 수, 빈 후보 수, 고른 칸, 연속 확정 수, 칸 쪽 나눔 선 x 를 한 줄로 찍는다. 값이 바뀐 줄만 찍음
      (로봇 x 는 빼고 비교).
실행: (ROS 환경을 source 한 터미널)
      python3 tools/sim/perp_debug.py <bag 폴더> <토픽> [x 시작 m] [x 끝 m]
      예: python3 tools/sim/perp_debug.py ~/sim_runs/lot_rows_quick3/N1_f_1_bag
            /perp_search_N/debug 0.6 1.2
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 기록 읽기
import sys  # 인자

# --- ROS 2 -------------------------------------------------------------------------
from rclpy.serialization import deserialize_message  # 메시지 풀기
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions  # bag 읽기
from std_msgs.msg import String  # 기록 (JSON)


def rows(bag, topic):
    """Yield the records (dict) of topic in bag, in time order."""
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag, storage_id=''), ConverterOptions('', ''))
    while reader.has_next():
        name, data, _ = reader.read_next()
        if name == topic:
            yield json.loads(deserialize_message(data, String).data)


def main(bag, topic, x0=-1e9, x1=1e9):
    """Print the changed image records of topic with the robot x in [x0, x1]."""
    last, n = None, 0
    for rec in rows(bag, topic):
        n += 1
        x = rec.get('robot', [0.0])[0]
        if rec.get('event') != 'image':
            print(f'x {x:+.3f}  == {rec.get("event")} {rec.get("end") or ""}')
            continue
        key = (
            rec.get('cands'),
            rec.get('free'),
            rec.get('best'),
            rec.get('hits'),
            [d[0] for d in rec.get('divs', [])],
        )
        if float(x0) <= x <= float(x1) and key != last:
            print(
                f'x {x:+.3f}  cands {key[0]} free {key[1]} best {key[2]} hits {key[3]} '
                f'divs {key[4]}'
            )
            last = key
    print(f'{topic}: {n} records')


if __name__ == '__main__':
    main(*sys.argv[1:])

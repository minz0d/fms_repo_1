"""Read completed single-leg z26 recordings. This tool never imports ROS."""
import argparse
from collections import Counter
import json
from pathlib import Path

BUILD = 'c2.27z26_signal'
D = tuple('D'+str(i) for i in range(1,5))
S = tuple('S'+str(i) for i in range(1,13))


def read_run(p):
    start = end = stage = None
    version = False
    note = None
    with p.open(encoding='utf-8', errors='replace') as f:
        for n,line in enumerate(f):
            try:
                row = json.loads(line)
            except ValueError:
                continue
            event = row.get('data') or {}
            if row.get('kind') == 'event':
                if event.get('event') == 'start':
                    if not event.get('station') or 'measured_start' not in event:
                        return None
                    start = event
                elif event.get('event') == 'stage':
                    stage = event.get('message')
                elif event.get('event') in ('arrived','abort'):
                    end = event
                elif any(tag in str(event.get('message','')) for tag in ('z20 ', 'z26 ')):
                    note = event.get('message')
            if row.get('kind') == 'status':
                version |= (event.get('build') == BUILD)
            if not start and n > 10:
                return None
    if not (start and version and end and start.get('id') == end.get('id')):
        return None
    a,b = start.get('station_from') or '?',start['station']
    if b not in S:
        return None
    return a,b,end,stage,note


def main():
    parser = argparse.ArgumentParser(description='완료된 z26 단일 주행 로그 요약')
    parser.add_argument('--dir',type=Path, default=Path.home()/'amode_runs')
    args=parser.parse_args()
    ok,attempt=Counter(),Counter()
    data = []
    for path in sorted(args.dir.glob('g3_*.jsonl')):
        try:
            run = read_run(path)
        except (OSError,TypeError,AttributeError,ValueError):
            continue
        if run is None:
            continue
        a,b,end,stage,note=run
        data.append((path,a,b,end,stage,note))
        if a in S+D and a!=b:
            attempt[a,b]+=1
            if end['event']=='arrived':
                ok[a,b]+=1
    print(f'z26 완료 기록 {len(data)}건 · 출발지 식별 {len(attempt)}/180개 조합 · 도착 판정 이력 {len(ok)}/180개 조합')
    print('지점별 도착 판정 수 / 시도 수. 점은 미시도, 이동 없는 조합은 제외')
    for a in S+D:
        if any(k[0]==a for k in attempt):
            print(a,' '.join(f'{b}={ok[a,b]}/{attempt[a,b]}' if attempt[a,b] else f'{b}=.' for b in S if a!=b))
    for path,a,b,end,stage,note in data[-5:]:
        print(path.name, a+' → '+b, end['event'], stage or '', end.get('message',''))
        proof=end.get('station_stop') or {}
        if proof:
            print('  판정 근거',json.dumps(proof,ensure_ascii=False))
        elif note:
            print(' ',note)
    print('실제 위치 오차를 판정할 때는 정지 후 독립적으로 측정한 위치도 확인하세요.')


if __name__ == '__main__':
    main()

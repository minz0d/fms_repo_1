"""Compare two link_probe JSONL files offline. All intervals use monotonic ns."""
import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
from datetime import datetime, timedelta, timezone
import json
from math import ceil, isfinite
from pathlib import Path
from statistics import median

MS = 1_000_000
LIMIT = 300 * MS
KST = timezone(timedelta(hours=9))


def number(x):
    return type(x) in (int, float) and isfinite(x)


def read_log(path):
    rows = defaultdict(list)
    skipped = 0
    try:
        with path.open(encoding='utf-8', errors='replace') as stream:
            for line in stream:
                try:
                    row = json.loads(line)
                    if isinstance(row.get('k'), str) and type(row.get('t')) is int:
                        rows[row['k']].append(row)
                        continue
                except (ValueError, AttributeError):
                    pass
                skipped += 1
    except OSError:
        return rows, f'{path.name} 읽기 실패'
    for group in rows.values():
        group.sort(key=lambda r: r['t'])
    return rows, f'{path.name} 불완전한 행 {skipped}개 제외' if skipped else ''


def window(rows, a, b, flank=0):
    # For a gap or counter delta, include the pair straddling the interval.
    lo = bisect_left(rows, a, key=lambda r: r['t'])
    hi = bisect_right(rows, b, key=lambda r: r['t'])
    return rows[max(0, lo-flank):hi+flank]


def incidents(pc):
    odom = pc['odom']
    spans = [(x['t'], y['t']) for x, y in zip(odom, odom[1:]) if y['t']-x['t'] > LIMIT]
    for row in pc['driver']:
        age = row.get('age')
        age = age if number(age) and age >= 0 else 0
        if age > .30 or 'stale odom' in str(row.get('why')).lower():
            spans.append((row['t']-round(max(.30, age)*1e9), row['t']))
    merged = []
    for a, b in sorted(spans):
        if merged and a <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return merged


def udp(pc):
    # PC minus Pinky at the midpoints of the shortest round trips.
    offsets, replies = [], {}
    for r in pc['rx']:
        t0, t1, t2 = (r.get(k) for k in ('t0', 't1', 't2'))
        if not number(t0) or t0 >= r['t']:
            continue
        rtt = r['t']-t0
        replies[t0] = rtt/MS
        if number(t1) and number(t2) and 0 < t1 <= t2 and t2-t1 <= rtt:
            offsets.append((rtt, (t0+r['t']-t1-t2)/2))
    best = sorted(offsets)[:7]
    shift = round(median(d for _, d in best)) if len(best) >= 3 else None
    # Only sends bracketed by successful exchanges are observable for loss.
    sent = {r['t'] for r in pc['tx']}
    if replies:
        lo, hi = min(replies), max(replies)
        sent = {t for t in sent if lo <= t <= hi}
    else:
        sent.clear()
    probes = [dict(t=t, ms=replies.get(t), tx=t in sent) for t in sorted(sent | replies.keys())]
    return shift, best, probes


def network(probes):
    rtt = sorted(r['ms'] for r in probes if r['ms'] is not None)
    n = sum(r['tx'] for r in probes)
    lost = len(probes)-len(rtt)
    p95 = rtt[ceil(.95*len(rtt))-1] if rtt else None
    times = f'{median(rtt):.1f}/{p95:.1f}/{rtt[-1]:.1f}' if rtt else '—'
    missing = f'{lost}/{n}' if n else '—'
    return f'UDP RTT 중앙/p95/최대 {times} ms, 무응답 {missing}', p95, lost/max(1, n), n


def peak(rows, key):
    return max((r[key] for r in rows if number(r.get(key))), default=None)


def fmt(x):
    return '—' if x is None else f'{x:.1f}'


def host(data, a, b):
    # Load covers the preceding sampling period. Lag/spin events log at recovery.
    load = [r for r in window(data['load'], a, b+1000*MS)
            if number(r.get('period_ms', 500)) and r['t']-r.get('period_ms', 500)*MS <= b]
    cpu, psi = peak(load, 'cpu'), peak(load, 'pressure')
    lag, spin = (peak([r for r in window(data[k], a, b+1000*MS)
                       if number(r.get('ms')) and r['t']-r['ms']*MS <= b], 'ms')
                 for k in ('lag', 'spin_gap'))
    detail = f'CPU/PSI {fmt(cpu)}/{fmt(psi)}%, 루프/ROS 지연 {fmt(lag)}/{fmt(spin)} ms'
    radio = window(data['radio'], a, b, 1)
    for key, label in (('retries', '재시도'), ('failed', '송신 실패')):
        delta = [y[key]-x[key] for x, y in zip(radio, radio[1:])
                 if number(x.get(key)) and number(y.get(key)) and y[key] >= x[key]
                 and x['t'] < b and y['t'] > a]
        if delta:
            detail += f', {label} +{sum(delta)}'
    busy = (cpu or 0) >= 90 or (psi or 0) >= 15 or max(lag or 0, spin or 0) >= 80
    return detail, busy, cpu is not None


def gaps(rows, a, b):
    nearby = window(rows, a, b, 1)
    pairs = [(x, y) for x, y in zip(nearby, nearby[1:]) if x['t'] < b and y['t'] > a]
    receipt = max(((y['t']-x['t'])/MS for x, y in pairs), default=None)
    stamps = [(y['stamp']-x['stamp'])/MS for x, y in pairs
              if number(x.get('stamp')) and number(y.get('stamp')) and y['stamp'] > x['stamp']]
    covered = bool(pairs and nearby[0]['t'] <= a and nearby[-1]['t'] >= b)
    return receipt, max(stamps, default=None), covered and len(stamps) == len(pairs)


def report(directory):
    pc, warn_pc = read_log(Path(directory)/'pc.jsonl')
    pi, warn_pi = read_log(Path(directory)/'pinky.jsonl')
    events = incidents(pc)
    shift, best, probes = udp(pc)
    ends = [b+LIMIT for a, b in events]

    def outside(t):
        i = bisect_left(ends, t)
        return i == len(events) or t < events[i][0]-LIMIT

    baseline, normal, loss, total = network([r for r in probes if outside(r['t'])])
    lines = [f'오도메트리 이상 {len(events)}구간 · PC {len(pc["odom"])}건, '
             f'Pinky {len(pi["odom"])}건, 제어기 {len(pc["driver"])}건']
    lines.extend(x for x in (warn_pc, warn_pi) if x)
    if shift is not None:
        lines.append(f'최저 RTT {len(best)}건으로 시각 정렬 · PC−Pinky {shift/MS:.2f} ms')
    else:
        lines.append('UDP 시각 표본 부족 · Pinky와 시간 비교 불가')
    lines.append(f'이상 구간 전후 300 ms 제외 기준 · {baseline}')
    if total < 20 or not pc['driver'] or min(len(pc['odom']), len(pi['odom'])) < 3:
        lines.append('기록 부족 · 누락된 구간이나 제어기 상태는 판단할 수 없음')
    wall = next((r['wall']-r['t'] for group in pc.values() for r in group
                 if number(r.get('wall')) and r['wall'] > 0), None)

    def clock(t):
        if wall is None:
            return f'PC 단조시간 {t/1e9:.3f}초'
        return datetime.fromtimestamp((wall+t)/1e9, KST).isoformat(' ', 'milliseconds')[:-6]

    for a, b in events:
        pc_gap, _, pc_ok = gaps(pc['odom'], a, b)
        pc_load, pc_busy, pc_seen = host(pc, a, b)
        driver = window(pc['driver'], a, b)
        age = peak(driver, 'age')
        stale = any('stale odom' in str(r.get('why')).lower() for r in driver)
        ping, p95, missed, n = network(window(probes, a, b))
        pg = header = None
        pi_load, pi_busy, pi_seen, pi_ok = '—', False, False, False
        if shift is not None:
            pg, header, pi_ok = gaps(pi['odom'], a-shift, b-shift)
            pi_load, pi_busy, pi_seen = host(pi, a-shift, b-shift)
        enough = (pc_ok and pi_ok and pc_seen and pi_seen and total >= 20 and n >= 4
                  and normal is not None and loss < .2 and best[-1][0] <= 100*MS
                  and min(len(pc['odom']), len(pi['odom'])) >= 3)
        suspects = []
        if enough:
            if pc_busy:
                suspects.append('PC 처리 지연')
            if max(pg, header) > 300:
                suspects.append('Pinky 부하' if pi_busy else 'Pinky 오도메트리 생성·수신 지연')
            if missed > loss+.1 or (p95 is not None and p95 > max(40, 3*normal)):
                suspects.append('네트워크 경로 지연 또는 응답 누락')
            if (not suspects and not pi_busy and max(pg, header) < 200 and not missed
                    and p95 is not None and p95 < min(40, max(15, 3*normal))):
                suspects.append('PC ROS/DDS 수신 경로' if pc_gap > 300 else '제어기 수신·시각 검사')
        verdict = ' + '.join(suspects) + ' 의심' if suspects else '판단 보류 · 근거 부족'
        if len(suspects) > 1:
            verdict = '복합 징후 · ' + verdict
        lines.extend([f'\n{clock(a)} ~ {clock(b)}{" KST" if wall is not None else ""} · {verdict}',
                      f'  최대 간격(ms) Pinky 헤더 {fmt(header)}, 현지 수신 {fmt(pg)}, PC 수신 {fmt(pc_gap)}',
                      f'  제어기 최대 age {fmt(age*1000 if age is not None else None)} ms'
                      + (' · stale odom 기록' if stale else '') + f' · {ping}',
                      f'  PC {pc_load}', f'  Pinky {pi_load}'])
    if events:
        lines.append('— 표시는 기록 없음. 부하·재시도는 겹치는 표본 기준이며 UDP 지연만으로 혼잡을 확정할 수 없음.')
    return '\n'.join(lines)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='PC와 Pinky의 오도메트리 지연 분석')
    parser.add_argument('directory', metavar='DIR', type=Path)
    print(report(parser.parse_args().directory))

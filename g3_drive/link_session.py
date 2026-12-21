"""Run on the laptop. Install the read-only probe over a single SSH session."""
import argparse
import datetime
import hashlib
import ipaddress
import json
from pathlib import Path
import secrets
import signal
import socket
import subprocess
import sys
import threading
import time
from link_probe import collect, handlers, logger, stop
from link_report import report

TOPICS = ['/odom','/amode/drive_status','/amode/g3_event','/amode/guard_status',
          '/amode/stop_line','/amode/turn_guides','/amode/cmd_vel','/cmd_vel','/goal_pose']
PROBE = Path(__file__).with_name('link_probe.py').read_bytes()


def command(addr, port, run):
    # Install only our diagnostic file. Do not alter any ROS startup or guard.
    script = f"""set -e
umask 077
test -d "$HOME/amode_basic_drive" && test -f /opt/ros/jazzy/setup.bash || exit 3
mkdir -p "$HOME/amode_diag/z26"
cd "$HOME/amode_diag/z26"
p=$(mktemp ./probe.XXXXXXXX)
trap 'rm -f "$p"' EXIT
head -c {len(PROBE)} > "$p"
echo "{hashlib.sha256(PROBE).hexdigest()}  $p" | sha256sum -c --status -
mv -f "$p" link_probe.py
trap - EXIT
"""
    if port:
        script += f"""source /opt/ros/jazzy/setup.bash </dev/null
export ROS_DOMAIN_ID=30
exec python3 -Bu link_probe.py {port} {run}
"""
    return ['ssh','-T','-o','ConnectTimeout=6','-o','ServerAliveInterval=4',
            '-o','ServerAliveCountMax=3','pinky@'+addr,script]


def recording(d):
    return subprocess.Popen(['ros2','bag','record','-s','mcap','-o',str(d/'bag'),
                             '--topics',*TOPICS],start_new_session=True)


def remote_stream(proc, folder, sock, host, ready):
    with (folder/'pinky.jsonl').open('xb',buffering=0) as file:
        for raw in proc.stdout:
            try:
                x=json.loads(raw)
                if not isinstance(x,dict):
                    continue
                if x.get('k')=='port':
                    sock.connect((host, int(x['port'])))
                elif x.get('k')=='ready':
                    sock.getpeername()
                    ready.set()
                file.write(raw)
            except (ValueError,TypeError,AttributeError):
                continue
    if not stop.is_set():
        print('핑키 SSH 진단 연결 종료. 주행기 상태는 별도입니다.', file=sys.stderr)
        stop.set()


def observe(folder, bag, ready):
    while not stop.wait(1):
        if bag.poll() is not None:
            print('rosbag 기록이 먼저 종료되었습니다. 디스크와 오류를 확인하세요.',file=sys.stderr)
            stop.set()
            return
        if ready.is_set():
            continue
        def kinds(name):
            with (folder/name).open('rb') as f:
                f.seek(max(0, f.seek(0,2)-262144))
                chunk=f.read()
                return {x for x in ('rx','odom') if ('"k":"'+x+'"').encode() in chunk}
        pc=kinds('pc.jsonl')
        pi=kinds('pinky.jsonl')
        if 'odom' in pi and {'odom','rx'}<=pc and any((folder/'bag').glob('*.mcap')):
            print('DIAG READY | 핑키·PC /odom, UDP 응답, rosbag 파일 확인. 종료 후 Ctrl+C로 분석')
            ready.set()
        else:
            print('진단 대기 | 핑키 odom', 'odom' in pi, '| PC odom', 'odom' in pc,
                  '| UDP', 'rx' in pc, '| bag',any((folder/'bag').glob('*.mcap')))


def main():
    opt=argparse.ArgumentParser()
    opt.add_argument('ip',type=ipaddress.IPv4Address)
    opt.add_argument('--install-only', action='store_true')
    args=opt.parse_args()
    host=str(args.ip)
    if args.install_only:
        cmd=command(host,0,'')
        if not sys.stdin.isatty():
            cmd[1:1]=['-o','BatchMode=yes','-o','StrictHostKeyChecking=yes']
        if subprocess.run(cmd,input=PROBE).returncode:
            raise SystemExit('핑키 진단 설치 실패. 노트북 터미널에서 SSH 인증이 필요합니다.')
        print('핑키 ~/amode_diag/z26/link_probe.py 설치 완료')
        return
    run=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_')+secrets.token_hex(3)
    folder=Path.home()/'amode_runs'/('diag_'+run)
    folder.mkdir(mode=0o700,parents=True)
    print('진단 저장 위치',folder)
    handlers()
    udp=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    udp.bind(('',0))
    key=secrets.token_bytes(16)
    ready=threading.Event()
    bag=None
    pi=subprocess.Popen(command(host,udp.getsockname()[1],run),
                        stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    thread=threading.Thread(target=remote_stream,args=(pi,folder,udp,host,ready),daemon=True)
    thread.start()
    try:
        pi.stdin.write(PROBE+key.hex().encode()+b'\n')
        pi.stdin.flush()
        deadline=time.monotonic()+90
        while not ready.wait(.1):
            if stop.is_set() or pi.poll() is not None or time.monotonic()>deadline:
                raise SystemExit('핑키 진단 시작 실패. SSH 주소와 인증, ROS 2 환경을 확인하세요.')
        with (folder/'pc.jsonl').open('x',buffering=1) as file:
            bag=recording(folder)
            threading.Thread(target=observe,args=(folder,bag,threading.Event()),daemon=True).start()
            collect(False,udp,key,logger(file))
    except BrokenPipeError:
        raise SystemExit('핑키 SSH 연결을 확인하세요. 진단 설치를 완료하지 못했습니다.')
    finally:
        stop.set()
        if bag is not None and bag.poll() is None:
            bag.send_signal(signal.SIGINT)
        try:
            pi.stdin.close()
        except BrokenPipeError:
            pass
        try:
            pi.wait(timeout=4)
        except subprocess.TimeoutExpired:
            pi.terminate()
        thread.join(timeout=2)
        if bag is not None:
            try:
                bag.wait(timeout=12)
            except subprocess.TimeoutExpired:
                print('rosbag 저장 중입니다. metadata.yaml 생성 후 확인하세요.')
            summary=report(folder)
            (folder/'report.txt').write_text(summary+'\n')
            print(summary,'\n저장 위치',folder)


if __name__=='__main__':
    main()

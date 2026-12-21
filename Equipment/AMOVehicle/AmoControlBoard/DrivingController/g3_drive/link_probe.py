"""G3 read-only telemetry for the laptop and Pinky. No drive/arm publisher."""
import json
import os
from pathlib import Path
import re
import secrets
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

# Equal-length requests and replies. Authenticate the peer via a per-run nonce
# and SSH endpoint. Use monotonic clocks for intervals, not the two wall clocks.
PACKET = struct.Struct('!16sIQQQ')
PERIOD = .05
stop = threading.Event()
mono = time.monotonic_ns


def cpu():
    values = list(map(int, Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
    return sum(values), values[3] + values[4]


def read(path):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return ''


def optional(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=.35,
                              check=True).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ''


def stats(log, peer):
    iface = re.search(r'\bdev (\S+)', optional(['ip', '-4', 'route', 'get', peer]))
    iface = iface[1] if iface else ''
    prev, then = cpu(), mono()
    def pressure():
        m = re.search(r'total=(\d+)', read('/proc/pressure/cpu'))
        return int(m[1]) if m else None
    last = pressure()
    tick = 0
    while not stop.wait(.5):
        now, cur, stall = mono(), cpu(), pressure()
        busy = 1 - (cur[1]-prev[1])/max(1, cur[0]-prev[0])
        data = dict(cpu=round(100*busy, 1), iface=iface, period_ms=(now-then)//1000000)
        if stall is not None and last is not None:
            data['pressure'] = round((stall-last)*100000/max(now-then, 1), 1)
        prev, then, last = cur, now, stall
        for k, p in (('temp_mC','/sys/class/thermal/thermal_zone0/temp'),
                     ('freq_khz','/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq')):
            val = read(p)
            if val.isdigit():
                data[k] = int(val)
        if iface:
            for stat in ('rx_dropped','tx_dropped','rx_errors','tx_errors'):
                val = read('/sys/class/net/'+iface+'/statistics/'+stat)
                if val.isdigit():
                    data[stat] = int(val)
            for line in read('/proc/net/wireless').splitlines():
                words = line.split()
                if len(words)>7 and words[0].rstrip(':') == iface:
                    data['signal'] = words[3].strip('.')
        log('load', **data)
        if tick % 3 == 0:
            extra = {}
            if iface and shutil.which('iw'):
                link = optional(['iw','dev',iface,'link'])
                ap = re.search(r'Connected to ([\da-fA-F:]{17})',link)
                info = optional(['iw','dev',iface,'station','get',ap[1]]) if ap else ''
                for key,field in [('signal','dbm'),('tx retries','retries'),('tx failed','failed')]:
                    value = re.search(r'\b'+key+r':\s*(-?\d+)',info or link)
                    if value:
                        extra[field] = int(value[1])
                # Don't log SSIDs or MAC addresses.
            if shutil.which('vcgencmd'):
                bits = optional(['vcgencmd','get_throttled'])
                if re.fullmatch(r'throttled=0x[0-9a-fA-F]+',bits):
                    extra['throttled'] = int(bits.split('=')[1],16)
            if extra:
                log('radio', **extra)
        tick += 1


def datagrams(sock, token, robot, log):
    seq, deadline = 0, time.monotonic()
    while not stop.is_set():
        now = time.monotonic()
        if now >= deadline:
            if now-deadline > .025:
                log('lag', ms=round(1000*(now-deadline),2))
            deadline = now + PERIOD
            if not robot:
                seq += 1
                t0 = mono()
                log('tx', seq=seq, at=t0)
                try:
                    sock.send(PACKET.pack(token,seq,t0,0,0))
                except OSError as e:
                    log('socket_error',err=e.errno)
        try:
            stream, _, _ = select.select([sock], [], [], max(0, deadline-time.monotonic()))
            if not stream:
                continue
            raw = sock.recv(PACKET.size+1)
            t = mono()
            if len(raw) != PACKET.size:
                continue
            key, idx, t0, t1, t2 = PACKET.unpack(raw)
            if not secrets.compare_digest(token,key):
                continue
            if robot and not (t1 or t2):
                sock.send(PACKET.pack(key,idx,t0,t,mono()))
                log('echo', seq=idx, at=t)
            elif not robot and 0 < t1 <= t2 and t0 < t:
                log('rx',seq=idx,t0=t0,t1=t1,t2=t2,at=t,ms=round((t-t0)*1e-6,2))
        except OSError as e:
            log('socket_error',err=e.errno)
            stop.wait(.02)


def collect(robot, sock, token, log):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('g3_link_'+('pinky' if robot else 'pc'),
                             enable_rosout=False, start_parameter_services=False)
    peer = sock.getpeername()[0]

    def odom(msg, info):
        now = mono()
        stamp = msg.header.stamp
        log('odom',at=now,stamp=stamp.sec*10**9+stamp.nanosec,
            src=getattr(info,'source_timestamp',0))

    def status(msg):
        try:
            row = json.loads(msg.data)
            if not isinstance(row,dict) or 'odom_age_s' not in row:
                return
            log('driver',age=row['odom_age_s'],why=str(row.get('why',''))[:60],
                state=row.get('state'),route=row.get('route_id'))
        except (TypeError, ValueError):
            pass

    node.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data)
    if not robot:
        node.create_subscription(String,'/amode/drive_status',status,qos_profile_sensor_data)
    log('ready',robot=robot,version=26)
    threads=[threading.Thread(target=f,args=a,daemon=True) for f,a in
             [(stats,(log,peer)), (datagrams,(sock,token,robot,log))]]
    for thread in threads:
        thread.start()
    start = previous = time.monotonic()
    try:
        while not stop.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.025)
            now=time.monotonic()
            if now-previous > .080:
                log('spin_gap',ms=round(1000*(now-previous),1))
            previous=now
            if not threads[1].is_alive():
                raise RuntimeError('UDP probe stopped')
            if robot and (select.select([sys.stdin],[],[],0)[0] or now-start > 3600):
                break   # SSH closed or abandoned session
    finally:
        stop.set()
        for thread in threads:
            thread.join(timeout=1)
        node.destroy_node()
        rclpy.try_shutdown()
        sock.close()


def logger(file, stream=None):
    mutex=threading.Lock()
    def log(kind, at=None, **data):
        row=dict(k=kind,t=mono() if at is None else at,wall=time.time_ns(),**data)
        with mutex:
            line=json.dumps(row,separators=(',',':'))+'\n'
            file.write(line)
            if stream:
                # Remain independent of SSH backpressure: nonblocking writes
                # are atomic below PIPE_BUF. Original records stay on Pinky.
                try:
                    os.write(stream.fileno(),line.encode())
                except BlockingIOError:
                    pass
                except BrokenPipeError:
                    stop.set()
    return log


def handlers():
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_:stop.set())


def pinky():
    pc, _, me, _ = os.environ['SSH_CONNECTION'].split()
    pc_port, session = sys.argv[1:]
    if not re.fullmatch(r'[0-9]{8}_[0-9]{6}_[a-f0-9]{6}',session):
        raise SystemExit('invalid session')
    # Parent Bash reads exactly the source payload; no shell reads the nonce.
    token=bytes.fromhex(sys.stdin.buffer.readline().decode().strip())
    if len(token)!=16:
        raise SystemExit('invalid session token')
    folder=Path.home()/'amode_diag'/'z26'/'log'
    folder.mkdir(parents=True,exist_ok=True)
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sock.bind((me,0))
    sock.connect((pc,int(pc_port)))
    print(json.dumps(dict(k='port',port=sock.getsockname()[1])),flush=True)
    os.set_blocking(sys.stdout.fileno(), False)
    with (folder/(session+'.jsonl')).open('x',buffering=1) as file:
        collect(True,sock,token,logger(file,sys.stdout))


if __name__=='__main__':
    handlers()
    pinky()

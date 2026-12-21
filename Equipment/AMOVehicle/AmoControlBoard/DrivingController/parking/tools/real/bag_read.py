"""tools/real/bag_read.py - bag (MCAP) 파일과 CDR 메시지 바이트를 직접 읽기 (ROS 없이)

역할: ros2 bag record 가 만든 MCAP 파일에서 고른 토픽의 (토픽, 시각 s, 메시지 바이트) 를 꺼내고 (read_mcap),
      메시지 바이트 (CDR) 를 항목 순서대로 푸는 읽개 (Cdr) 를 준다. 메시지 종류별 풀기는 bag_decode.
방법: MCAP 레코드를 직접 읽음 (압축 없는 청크. zstd / lz4 는 그 파이썬 모듈이 있으면 풂).
실행: 라이브러리 (bag_decode 에서 호출).
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import struct  # 바이트 풀기


def _records(b, off, end):
    while off + 9 <= end:
        op, ln = b[off], struct.unpack_from('<Q', b, off + 1)[0]
        yield op, off + 9, ln
        off += 9 + ln


def _string(b, o):
    n = struct.unpack_from('<I', b, o)[0]
    return b[o + 4 : o + 4 + n].decode(errors='replace'), o + 4 + n


def _decompress(kind, data, size):
    if kind == '':
        return data
    if kind == 'zstd':
        import zstandard  # 있을 때만

        return zstandard.ZstdDecompressor().decompress(data, max_output_size=size)
    if kind == 'lz4':
        import lz4.frame  # 있을 때만

        return lz4.frame.decompress(data)
    raise ValueError(f'모르는 압축 {kind}')


def read_mcap(path, topics):
    """Return [(topic, log time s, cdr bytes)] for the wanted topics, in file order."""
    b, chans, out = open(path, 'rb').read(), {}, []

    def handle(op, o, ln, buf):
        if op == 4:  # Channel
            cid = struct.unpack_from('<H', buf, o)[0]
            chans[cid] = _string(buf, o + 4)[0]
        elif op == 5:  # Message
            cid, _, log_t, _ = struct.unpack_from('<HIQQ', buf, o)
            if chans.get(cid) in topics:
                out.append((chans[cid], log_t * 1e-9, buf[o + 22 : o + ln]))
        elif op == 6:  # Chunk
            o2 = o + 8 * 3 + 4
            kind, o2 = _string(buf, o2)
            n = struct.unpack_from('<Q', buf, o2)[0]
            size = struct.unpack_from('<Q', buf, o + 16)[0]
            data = _decompress(kind, buf[o2 + 8 : o2 + 8 + n], size)
            for r in _records(data, 0, len(data)):
                handle(*r, data)

    for r in _records(b, 8, len(b)):
        if r[0] == 2:  # Data End
            break
        handle(*r, b)
    return out


class Cdr:
    """Little-endian CDR reader (after the 4-byte encapsulation header)."""

    def __init__(self, d):
        self.d, self.o = d, 4

    def align(self, n):
        self.o = 4 + (self.o - 4 + n - 1) // n * n

    def get(self, fmt, n):
        self.align(n)
        v = struct.unpack_from('<' + fmt, self.d, self.o)
        self.o += struct.calcsize('<' + fmt)
        return v

    def string(self):
        n = self.get('I', 4)[0]
        s = self.d[self.o : self.o + n].rstrip(b'\0').decode(errors='replace')
        self.o += n
        return s

    def header(self):
        sec, ns = self.get('iI', 4)
        return sec + ns * 1e-9, self.string()

    def pose(self):
        return self.get('7d', 8)  # x y z qx qy qz qw

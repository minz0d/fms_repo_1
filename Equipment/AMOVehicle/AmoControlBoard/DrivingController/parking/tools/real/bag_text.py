"""tools/real/bag_text.py - bag 영상 글자 (한글 상태 이름, 글꼴, 글자 쓰기)

역할: 탐색·주차 상태 이름 -> 한글 이름과 하는 일 (SEARCH_KO, PARK_KO, state_ko), 한글 글꼴 찾기 (find_font,
      fc-match), 글자 모아 쓰기 (Writer: 한글은 PIL, 없으면 OpenCV 영어). (bag_draw.py 에서 나눔, 파일 200 줄
      규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import os  # 글꼴 파일
import subprocess  # fc-match

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 그리기
import numpy as np  # 배열

# 상태 이름 -> (한글 이름, 지금 하는 일). 탐색 = slot_search 노드, 주차 = slot_parallel 노드
SEARCH_KO = {
    'IDLE': ('대기', '출발 신호를 기다림'),
    'CRUISE': ('탐색 주행', '선을 따라 천천히 가며 카메라로 빈 칸을 찾음'),
    'STOP': ('칸 확정, 정지', '빈 칸을 찾아 멈추고 칸 위치를 주차 쪽에 넘김'),
    'DONE': ('탐색 끝', '칸을 넘겨줌. 이제 주차 노드가 움직임'),
    'END': ('빈 칸 없음', '줄 끝 또는 max_dist 까지 빈 칸을 못 찾고 멈춤'),
    'FAIL': ('탐색 실패', '차선을 놓치거나 앞에 물체가 있어 멈춤'),
}
PARK_KO = {
    'IDLE': ('대기', '탐색이 칸을 넘겨주기를 기다림'),
    'OBSERVE': ('주변 관찰', '멈춘 채 라이다로 칸 양옆 이웃 물체를 확인'),
    'PLAN': ('경로 계산', '칸까지 갈 앞뒤 기어 경로를 계산'),
    'READY': ('경로 준비', '경로 계산 끝, 곧 출발'),
    'DRIVE': ('주차 주행', '계산한 경로를 구간마다 앞뒤로 따라감'),
    'ALIGN': ('자세 맞춤', '칸 안에서 위치·각도를 조금씩 고침'),
    'DONE': ('주차 완료', '칸 안에 멈춤'),
    'FAIL': ('주차 실패', ''),
}


def state_ko(table, state):
    """Return (Korean name with original, description) for a state string such as 'FAIL
    align limit'.
    """
    if not state:
        return '-', ''
    key, _, rest = state.partition(' ')
    name, what = table.get(key, (key, ''))
    return f'{name} ({key})', (rest if key == 'FAIL' and rest else what)


def find_font():
    """Return a font file that has Hangul, or None."""
    cands = [
        '/usr/share/fonts/truetype/nanum/NanumGothic.ttf',
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
    ]
    try:
        got = subprocess.run(
            ['fc-match', '-f', '%{file}', ':lang=ko'],
            capture_output=True,
            text=True,
            timeout=5,
        ).stdout.strip()
        if got:
            cands.insert(0, got)
    except (OSError, subprocess.SubprocessError):
        pass
    return next((c for c in cands if os.path.isfile(c)), None)


class Writer:
    """Draw text lines on a BGR frame: Hangul through PIL + a Korean font, else OpenCV
    (English only).
    """

    def __init__(self):
        self.font, self.ko = {}, False
        path = find_font()
        try:
            from PIL import Image, ImageDraw, ImageFont  # 있을 때만 (한글)

            if path:
                self.Image = Image
                self.ImageDraw = ImageDraw
                self.ImageFont = ImageFont
                self.path = path
                self.ko = True
        except ImportError:
            path = None
        print(
            f'[bag_video] 글꼴: {path if self.ko else "한글 글꼴 또는 PIL 없음 -> 영어 상태 이름"}',
            flush=True,
        )
        self.items = []

    def add(self, text, org, size=22, color=(235, 235, 235)):
        self.items.append((text, org, size, color))

    def draw(self, img):
        if self.ko and self.items:
            pil = self.Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            d = self.ImageDraw.Draw(pil)
            for text, (x, y), size, c in self.items:
                if size not in self.font:
                    self.font[size] = self.ImageFont.truetype(self.path, size)
                d.text(
                    (x, y - size), text, font=self.font[size], fill=(c[2], c[1], c[0])
                )
            img[:] = cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)
        else:
            for text, org, size, c in self.items:
                cv2.putText(
                    img,
                    text.encode('ascii', 'replace').decode(),
                    org,
                    cv2.FONT_HERSHEY_SIMPLEX,
                    size / 32,
                    c,
                    1,
                    cv2.LINE_AA,
                )
        self.items = []

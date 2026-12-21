#!/usr/bin/env python3
"""tools/repo/sync_parking.py

팀 저장소 parking 폴더와 개인 저장소 (pinky_wall_parking) 의 주차 내용을 같게 맞춤

역할: 한쪽 저장소의 git 추적 파일을 다른 쪽에 그대로 복사하고, 다른 쪽에만 있는 추적 파일은 지운다.
      두 저장소는 같은 모양 (src/pinky_wall_parking_*, tools, docs, colcon_defaults.yaml) 이고,
      개인 저장소에만 있는 것 (KEEP: pinky_pro 서브모듈, ruff.toml 등) 과 README·docs/images 는 건드리지 않는다.
      기본은 바뀔 파일 목록만 보여 줌. --apply 를 붙여야 복사하고, 어느 쪽이든 커밋 안 한 변경이 있으면
      멈춘다 (복사한 내용 = 보내는 쪽 커밋 그대로). 커밋·푸시는 하지 않음 (사용자가 직접).
실행: python3 tools/repo/sync_parking.py to-personal            (팀 -> 개인, 목록만)
      python3 tools/repo/sync_parking.py to-personal --apply    (팀 -> 개인, 복사)
      python3 tools/repo/sync_parking.py to-team --apply        (개인 -> 팀)
      저장소 위치: --team (기본 ~/fms_repo_1), --personal (기본 ~/pinky_wall_parking)
"""

# --- 표준 라이브러리 --------------------------------------------------------------
import argparse  # 인자
import os  # 경로
import shutil  # 파일 복사
import subprocess  # git
import sys  # 종료 코드
from pathlib import Path  # 경로

PARKING = 'Equipment/AMOVehicle/AmoControlBoard/DrivingController/parking'
# 개인 저장소에만 있는 것과 저장소마다 따로 쓰는 README·그림 (복사·삭제 대상 아님)
KEEP = (
    '.gitmodules',
    'src/pinky_pro',
    'ruff.toml',
    'pyproject.toml',
    'uv.lock',
    'README.md',
    'docs/images',
)


def git(repo, *args):
    """Return the stdout of a git command in repo."""
    out = subprocess.run(
        ['git', '-C', str(repo), *args], capture_output=True, text=True, check=True
    )
    return out.stdout


def tracked(repo, sub):
    """Return {path relative to repo/sub: Path} of git-tracked files under sub."""
    names = git(repo, 'ls-files', '-z', '--', sub or '.').split('\0')
    pre = f'{sub}/' if sub else ''
    files = {}
    for n in filter(None, names):
        rel = n[len(pre) :]
        if not any(rel == k or rel.startswith(k + '/') for k in KEEP):
            files[rel] = Path(repo) / n
    return files


def plan(src, dst):
    """Return (add, change, delete) lists of relative paths."""
    add = sorted(r for r in src if r not in dst)
    change = sorted(
        r
        for r in src
        if r in dst and Path(src[r]).read_bytes() != Path(dst[r]).read_bytes()
    )
    delete = sorted(r for r in dst if r not in src)
    return add, change, delete


def main():
    ap = argparse.ArgumentParser(description='sync parking files between repos')
    ap.add_argument('direction', choices=('to-personal', 'to-team'))
    ap.add_argument('--apply', action='store_true', help='copy (default: list)')
    ap.add_argument('--team', default=os.path.expanduser('~/fms_repo_1'))
    ap.add_argument('--personal', default=os.path.expanduser('~/pinky_wall_parking'))
    a = ap.parse_args()
    team, personal = (a.team, PARKING), (a.personal, '')
    (s_repo, s_sub), (d_repo, d_sub) = (
        (team, personal) if a.direction == 'to-personal' else (personal, team)
    )
    src, dst = tracked(s_repo, s_sub), tracked(d_repo, d_sub)
    d_root = Path(d_repo) / d_sub
    add, change, delete = plan(src, dst)
    head = git(s_repo, 'rev-parse', '--short', 'HEAD').strip()
    branch = git(s_repo, 'branch', '--show-current').strip()
    print(f'[sync] {s_repo} ({branch} {head}) -> {d_repo}')
    for tag, rows in (('+', add), ('~', change), ('-', delete)):
        for r in rows:
            print(f'  {tag} {r}')
    print(f'[sync] 추가 {len(add)}, 바뀜 {len(change)}, 삭제 {len(delete)}')
    if not a.apply or not (add or change or delete):
        print('[sync] 목록만 봄 (복사하려면 --apply)' if not a.apply else '[sync] 같음')
        return 0
    for repo, sub, who in ((s_repo, s_sub, '보내는'), (d_repo, d_sub, '받는')):
        dirty = git(repo, 'status', '--porcelain', '--', sub or '.').strip()
        if dirty:
            print(f'[sync] {who} 쪽에 커밋 안 한 변경이 있어 멈춤:\n{dirty}')
            return 1
    for r in add + change:
        out = d_root / r
        out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src[r], out)
    for r in delete:
        (d_root / r).unlink()
    print(f'[sync] 복사 끝. 커밋 메시지 예: "refactor: sync with {head}"')
    return 0


if __name__ == '__main__':
    sys.exit(main())

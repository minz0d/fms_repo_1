"""Download only documented public model assets and verify their SHA-256 hashes."""

import hashlib
import json
import os
import urllib.request
from pathlib import Path

from settings import ROOT


def download(destination: Path, url: str, expected: str) -> None:
    """Reuse a verified file or atomically replace it after a bounded HTTPS read."""
    if (
        destination.exists()
        and hashlib.sha256(destination.read_bytes()).hexdigest() == expected
    ):
        return
    temporary = destination.with_suffix(destination.suffix + '.part')
    try:
        digest = hashlib.sha256()
        with (
            urllib.request.urlopen(url, timeout=60) as response,
            temporary.open('wb') as output,
        ):
            while chunk := response.read(1024 * 1024):
                digest.update(chunk)
                output.write(chunk)
        if digest.hexdigest() != expected:
            raise ValueError(f'SHA-256 mismatch: {destination.name}')
        os.replace(temporary, destination)
    finally:
        temporary.unlink(missing_ok=True)


def main() -> None:
    """Install public assets; this never downloads a face database or calibration."""
    manifest = json.loads((ROOT / 'models/manifest.json').read_text())
    for item in manifest['models']:
        target = ROOT / 'models' / item['file']
        download(target, item['url'], item['sha256'])
        print(f'Verified {target.name}')


if __name__ == '__main__':
    main()

"""Validate the Git index or CI checkout without starting any runtime services."""

import posixpath
import re
import subprocess
from pathlib import PurePosixPath

GUIDES = (
    'UI/MainControllerPC/AMOAdmin',
    'UI/UserMobile/AndroidApp',
    'Service/AMOMainServer/AmoMainControlService',
    'Service/AMOMainServer/AmoDB',
    'Service/WebServer/AmoWebService',
    'Service/AMOAIServer/AMOAIInterface',
    'Service/AMOAIServer/Vision',
    'Equipment/AMOVehicle/AmoControlBoard/CameraStreamer',
    'Equipment/AMOVehicle/AmoControlBoard/DrivingController',
    'Equipment/AMODepot/DepotServer/DepotController',
    'Equipment/AMODepot/ParkingStationKit/ParkingControlBoard/ParkingController',
    'Equipment/AMODepot/ChargingStationKit/ChargingControlBoard/ChargingController',
    'Equipment/SignalKit/SignalController/LEDController',
    'interfaces/amo_msgs',
    'interfaces/tcp',
    'interfaces/http',
    'maps',
    'docker',
    'tests/integration',
)
SOURCE = frozenset(
    '.bash .c .cc .cpp .css .h .hh .hpp .html .ino .java .js .kt .kts .py .sh '
    '.sql .swift .toml .ts .vue .xml .yaml .yml'.split()
)


def check_files(files: dict[str, bytes]) -> list[str]:
    """Return path-level problems in a mapping of tracked paths to bytes."""
    errors = []
    for folder in GUIDES:
        if not files.get(f'{folder}/README.md', b'').strip():
            errors.append(f'Missing component guide in {folder}')
    for name, data in files.items():
        path = PurePosixPath(name)
        if path.parts[0] in {'GUI', 'Server', 'Device'}:
            errors.append(f'Legacy root in {name}')
        if path.suffix.lower() in {'.java', '.vue'} or path.name == 'pom.xml':
            errors.append(f'Excluded application source in {name}')
        if path.suffix == '.md':
            for target in re.findall(r'\]\(([^)]+)\)', data.decode('utf-8')):
                local = target.split('#', 1)[0]
                if not local or '://' in local or local.startswith('mailto:'):
                    continue
                import_path = posixpath.normpath(str(path.parent / local))
                if import_path not in files and not any(
                    p.startswith(import_path.rstrip('/') + '/') for p in files
                ):
                    errors.append(f'Broken local link in {name} to {local}')
    return errors


def main() -> int:
    """Check staged file contents and return a nonzero status on violations."""
    paths = subprocess.check_output(['git', 'ls-files', '-z']).decode().split('\0')
    files = {
        name: (
            subprocess.check_output(['git', 'show', f':{name}'])
            if PurePosixPath(name).suffix.lower() in SOURCE | {'.md'}
            else b''
        )
        for name in paths
        if name
    }
    errors = check_files(files)
    for error in errors:
        print(error)
    print(
        f'{len(files)} tracked files, {len(GUIDES)} required guides, {len(errors)} errors'
    )
    return int(bool(errors))


if __name__ == '__main__':
    raise SystemExit(main())

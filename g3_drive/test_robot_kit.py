"""Reproduce the field kit settings without starting ROS, Docker or a robot."""

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

KIT = Path(__file__).resolve().parent


class RobotKitTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.home = Path(temp.name)
        self.src = self.home / 'g3_drive'
        for pattern in (
            '*.sh',
            'overlay/*.sh',
            'runtime/pc_env.sh',
            'runtime/calibration/*.yaml',
            'preflight.py',
            'camera_receiver.py',
            'g3_vision.launch.py',
        ):
            for file in KIT.glob(pattern):
                dst = self.src / file.relative_to(KIT)
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(file, dst)
        # The full model and map preflight runs separately on a provisioned PC.
        (self.src / 'check.sh').write_text(
            'set -e\nfor f in *.sh; do bash -n "$f"; done\n'
        )

    def generate(self, domain, name, *args):
        subprocess.run(
            ['bash', 'make_robot_kit.sh', domain, name, str(self.src), *args],
            cwd=self.src,
            env={'HOME': str(self.home), 'PATH': os.environ['PATH']},
            stdout=subprocess.PIPE,
            check=True,
        )
        return self.home / f'g3_drive_{name}'

    def test_field_pair(self):
        second = self.generate('31', 'e039')
        first = self.generate('30', 'de7b')
        for folder, dom, port, car in (
            (self.src, 30, 47000, 'de7b'),
            (first, 30, 47000, 'de7b'),
            (second, 31, 47001, 'e039'),
        ):
            with self.subTest(folder=folder.name):
                guard = (folder / 'pinky_guard.sh').read_text()
                self.assertIn(f'export ROS_DOMAIN_ID={dom}', guard)
                if car == 'e039':
                    self.assertIn("camera_sender.PARAMS['port'] = 47001", guard)
                else:
                    self.assertNotIn('camera_sender.PARAMS', guard)
                self.assertIn(
                    f"'port': {port},", (folder / 'camera_receiver.py').read_text()
                )
                launch = (folder / 'g3_vision.launch.py').read_text()
                self.assertIn(f"'udp_port': ('{port}',", launch)
                self.assertIn(f'== {dom} ]]', (folder / 'station.sh').read_text())
                fms = (folder / 'run_drive_fms.sh').read_text()
                default = '${AMODE_DOMAIN:-' + str(dom) + '}'
                self.assertIn('name=amode-drive-' + default, fms)
                self.assertIn('export ROS_DOMAIN_ID=' + default, fms)
                for script in ('run_drive_fms.sh', 'run_drive_udp.sh'):
                    self.assertIn(f'pinky_{car}.yaml', (folder / script).read_text())

    def test_custom_calibration(self):
        custom = self.home / 'camera & mount.yaml'
        custom.touch()
        folder = self.generate('31', 'e039', custom)
        for script in ('run_drive_fms.sh', 'run_drive_udp.sh'):
            line = next(
                row
                for row in (folder / script).read_text().splitlines()
                if row.startswith('calib=')
            )
            value = subprocess.check_output(
                ['bash', '-c', line + '\nprintf %s "$calib"'], env={}, text=True
            )
            self.assertEqual(value, str(custom))

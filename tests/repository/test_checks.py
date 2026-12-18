"""Exercise the repository checks against synthetic content and temporary Git history."""

import contextlib
import io
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from check_commits import TOKEN, inspect_range, private_path
from check_tree import GUIDES, check_files


class RepositoryTests(unittest.TestCase):
    """Verify acceptance and rejection cases without accessing a deployed system."""

    def setUp(self) -> None:
        """Create a minimal guide inventory for each test."""
        self.files = {f'{path}/README.md': b'guide' for path in GUIDES}

    def test_long_source_is_allowed(self) -> None:
        """Source files have no length limit."""
        self.files['test.py'] = b'pass\n' * 1000
        self.assertEqual(check_files(self.files), [])

    def test_bad_layout(self) -> None:
        """Reject missing guides, old roots, Java and Vue imports."""
        self.files.popitem()
        self.files.update({'GUI/a.py': b'', 'a.java': b'', 'a.vue': b''})
        self.assertEqual(len(check_files(self.files)), 4)

    def test_links(self) -> None:
        """Normalize relative parent links and detect missing documents."""
        self.files['docs/example.md'] = b'[root](../README.md#heading)'
        self.assertEqual(len(check_files(self.files)), 1)
        self.files['README.md'] = b'[home](https://example.org)'
        self.assertEqual(check_files(self.files), [])

    def test_sensitive_paths(self) -> None:
        """Allow shared examples while rejecting actual local settings."""
        for name in ('.env', '.env.test', 'a/secrets.h', 'b/client_secret_x.json'):
            self.assertTrue(private_path(name))
        for name in ('.env.example', 'a/secrets.example.h'):
            self.assertFalse(private_path(name))
        self.assertTrue(TOKEN.search(b'ghp_' + b'a' * 36))

    def test_intermediate_commit(self) -> None:
        """Detect a removed token and an oversized blob without disclosing the token."""
        with tempfile.TemporaryDirectory() as folder, contextlib.chdir(folder):

            def git(*args: str) -> None:
                subprocess.run(
                    [
                        'git',
                        '-c',
                        'user.name=Test',
                        '-c',
                        'user.email=test@localhost',
                        '-c',
                        'commit.gpgSign=false',
                        *args,
                    ],
                    check=True,
                    capture_output=True,
                )

            git('init', '-q')
            git('commit', '--allow-empty', '-m', 'initial')
            token = 'ghp_' + 'b' * 36
            Path('sample').write_text(token)
            Path('extra').write_bytes(b'x' * 81)
            git('add', '--', 'sample', 'extra')
            git('commit', '-m', 'intermediate')
            git('rm', '--', 'sample', 'extra')
            git('commit', '-m', 'final')
            output = io.StringIO()
            with (
                patch('check_commits.MAX_BYTES', 80),
                contextlib.redirect_stdout(output),
            ):
                self.assertEqual(inspect_range('HEAD~2', 'HEAD'), 1)
            self.assertNotIn(token, output.getvalue())
            self.assertIn('2 findings', output.getvalue())

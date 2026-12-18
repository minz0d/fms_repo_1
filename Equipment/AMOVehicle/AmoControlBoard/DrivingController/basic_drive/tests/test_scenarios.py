"""The five basic driving functions in the simulator (simulated only)."""

import unittest

from amode_drive.scenarios import SCENARIOS
from amode_drive.sim.run import run


class ScenarioTest(unittest.TestCase):
    def test_all_five_functions(self) -> None:
        for key, sc in SCENARIOS.items():
            with self.subTest(key):
                result = run(sc, seed=3)
                self.assertEqual(result.problems, [], key)

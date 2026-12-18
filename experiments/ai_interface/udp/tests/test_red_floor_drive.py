from unittest import TestCase
from unittest.mock import patch

import cv2
import numpy as np

from red_floor_drive import RedFloorController, RedZoneTracker
from teleop_floor_gate import KEY_TIMEOUT, VISION_TIMEOUT, limit_request
from Vision.traffic.floor import floor_bands


def observe(entry, exit_band):
    image = np.full((480, 640, 3), 150, dtype=np.uint8)
    image[290:340, 235:405] = entry
    image[408:455, 235:405] = exit_band
    return floor_bands(image, 0.65, 0.90)


def band_states(entry, exit_band):
    return [band.state for band in observe(entry, exit_band)]


class RedFloorTests(TestCase):
    def test_ten_percent_red_is_enough_in_each_band(self):
        image = np.full((400, 490, 3), 150, dtype=np.uint8)
        for red_columns, expected in [(29, "clear"), (30, "red")]:
            for band in floor_bands(image):
                left, top, right, bottom = band.box
                self.assertEqual(right - left, 300)
                image[top:bottom, left:left + red_columns] = (0, 0, 210)
            self.assertEqual([b.state for b in floor_bands(image)], [expected, expected])

    def test_floor_bands_include_the_wider_left_and_right_edges(self):
        image = np.full((480, 640, 3), 150, dtype=np.uint8)
        image[293:331, 130:203] = (0, 0, 210)
        image[293:331, 437:510] = (0, 0, 210)

        entry, exit_band = floor_bands(image)

        self.assertEqual(entry.box, (124, 293, 516, 331))
        self.assertEqual(exit_band.box, (124, 413, 516, 451))
        self.assertEqual((entry.state, exit_band.state), ("red", "clear"))

    def test_keyboard_request_is_limited_and_stops_when_input_expires(self):
        self.assertEqual(limit_request(.13, .4, 30, key_age=0, vision_age=0), (.03, .4))
        self.assertEqual(limit_request(.13, .8, 50, key_age=0, vision_age=0), (.08, .45))
        self.assertEqual(limit_request(-.13, 0, 30, key_age=0, vision_age=0), (-.03, 0))
        self.assertEqual(limit_request(.13, .4, 50, key_age=KEY_TIMEOUT+.1, vision_age=0), (0, 0))
        self.assertEqual(limit_request(.13, .4, 50, key_age=0, vision_age=VISION_TIMEOUT+.1), (0, 0))
        self.assertEqual(limit_request(0, 0, 50, key_age=0, vision_age=0), (0, 0))

    def test_single_key_travel_respects_zone_stop_and_vision_timeout(self):
        def command(linear, turn, limit, vision_age=0):
            return limit_request(linear, turn, limit, key_age=10, vision_age=vision_age,
                                 latch_straight=True)

        self.assertEqual(command(.08, 0, 50), (.08, 0))
        self.assertEqual(command(.08, 0, 30), (.03, 0))
        self.assertEqual(command(-.08, 0, 30), (-.03, 0))
        self.assertEqual(command(0, 0, 50), (0, 0))
        self.assertEqual(command(0, .4, 50), (0, 0))
        self.assertEqual(command(.08, 0, 50, VISION_TIMEOUT + .1), (0, 0))

    def test_red_mask_uses_both_hue_ranges_and_ignores_upper_image(self):
        red = (0, 0, 210)
        wrap_red = tuple(cv2.cvtColor(
            np.array([[[175, 230, 220]]], dtype=np.uint8), cv2.COLOR_HSV2BGR,
        )[0, 0])
        entry, exit_band = observe(red, wrap_red)
        self.assertEqual((entry.state, exit_band.state), ("red", "red"))

        image = np.full((480, 640, 3), 150, dtype=np.uint8)
        image[:270] = red
        entry, exit_band = floor_bands(image, 0.65, 0.90)
        self.assertEqual((entry.state, exit_band.state), ("clear", "clear"))
        entry, exit_band = observe((40, 40, 40), (38, 38, 38))
        self.assertEqual((entry.state, exit_band.state), ("clear", "clear"))

    def test_50_does_not_raise_limit_before_the_floor_exit_sequence(self):
        tracker = RedZoneTracker()
        clear = (150, 150, 150)
        red = (0, 0, 210)

        def update(entry, exit_band, count=1):
            for _ in range(count):
                state = tracker.update(*band_states(entry, exit_band))
            return state

        self.assertEqual(update(clear, clear, 3), "outside")
        self.assertEqual(update(red, clear, 2), "approach")
        self.assertEqual(update(red, red, 2), "red")
        self.assertEqual(update(clear, clear, 3), "red")
        self.assertEqual(update(clear, red), "red")
        self.assertEqual(update(clear, clear, 2), "red")
        self.assertEqual(update(clear, clear), "outside")

    def test_dark_floor_does_not_count_as_an_exit(self):
        tracker = RedZoneTracker()
        red, clear, dark = (0, 0, 210), (150, 150, 150), (0, 0, 0)
        for _ in range(2):
            tracker.update(*band_states(red, red))
        tracker.update(*band_states(clear, red))
        for _ in range(4):
            self.assertEqual(tracker.update(*band_states(dark, dark)), "red")

    def test_stable_sign_is_applied_after_three_fresh_misses(self):
        controller = RedFloorController()

        def sample(sign, road):
            return controller.update({"limit_kmh": sign, "floor": {"entry": road, "exit": road}}, .08)

        for _ in range(10):
            initial = sample(None, "clear")
            self.assertEqual((initial["applied_limit_kmh"], initial["pending_limit_kmh"]), (50, None))
        seen = sample(30, "clear")
        self.assertEqual(seen["applied_limit_kmh"], 50)
        self.assertEqual(seen["pending_limit_kmh"], 30)
        for value in [None, None, 30, None, None]:
            self.assertEqual(sample(value, "clear")["applied_limit_kmh"], 50)
        self.assertEqual(sample(None, "clear")["applied_sign_kmh"], 30)
        self.assertIsNone(sample(None, "clear")["applied_sign_kmh"])

    @patch("red_floor_drive.monotonic", return_value=10.0)
    def test_pending_50_waits_for_three_seconds_of_confirmed_clear_floor(self, clock):
        controller = RedFloorController()
        def step(sign, entry, exit_band):
            return controller.update({"limit_kmh": sign, "floor": {"entry": entry, "exit": exit_band}}, .08)

        for sign in (30, 30, 30, None, None, None, 50, 50, 50):
            state = step(sign, "red", "red")
        for exit_band in ("red", "red", "red", "clear", "clear", "uncertain", "clear", "clear"):
            state = step(None, "clear", exit_band)
            self.assertEqual((state["applied_limit_kmh"], state["pending_limit_kmh"]), (30, 50))
        self.assertEqual(step(None, "clear", "clear")["applied_limit_kmh"], 30)
        clock.return_value = 12.99
        self.assertEqual(step(None, "clear", "clear")["applied_limit_kmh"], 30)
        self.assertEqual(step(None, "red", "clear")["applied_limit_kmh"], 30)
        clock.return_value = 13.0
        for _ in range(3):
            self.assertEqual(step(None, "clear", "clear")["applied_limit_kmh"], 30)
        clock.return_value = 15.99
        self.assertEqual(step(None, "clear", "clear")["applied_limit_kmh"], 30)
        clock.return_value = 16.0
        self.assertEqual(step(None, "clear", "clear")["applied_sign_kmh"], 50)

    def test_unstable_signs_and_connection_loss_do_not_trigger_a_switch(self):
        controller = RedFloorController()
        def sample(sign):
            return controller.update({"limit_kmh": sign, "floor": {"entry": "uncertain", "exit": "red"}}, .08)
        for sign in [None, 50, None, 50, None, None, None]:
            self.assertEqual(sample(sign)["applied_limit_kmh"], 50)
        sample(30)
        for _ in range(2):
            self.assertEqual(sample(50)["applied_limit_kmh"], 50)
        switched = sample(50)
        self.assertEqual((switched["applied_limit_kmh"], switched["pending_limit_kmh"]), (30, 50))
        for sign in [50, 50, 50, None, None]:
            sample(sign)
        controller.invalidate()
        self.assertIsNone(sample(None)["pending_limit_kmh"])
        self.assertEqual(sample(None)["applied_limit_kmh"], 30)

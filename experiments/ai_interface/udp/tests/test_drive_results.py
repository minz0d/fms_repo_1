import io
import json
import unittest
from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stdout
from threading import Thread
from time import monotonic
from urllib.error import HTTPError
from urllib.request import urlopen

from common.drive_results import decode_result, encode_result
from common.preview_server import LatestFrame, PreviewServer
from drive_receiver import DriveServer
from server.drive_http import DriveHttp


def frame_id(sequence: int) -> bytes:
    return b"drive123" + sequence.to_bytes(8, "big")


def partial_report() -> dict:
    return {
        "results": {
            "1": {
                "ok": True,
                "lane": {
                    "valid": True,
                    "centerline": {"points_xy_m": [[0.1, 0.2]] * 225},
                },
            },
            "2": {"ok": True, "traffic_lights": []},
            "3": {"ok": False, "error": "vision_request_failed"},
        }
    }


class DriveResultTests(unittest.TestCase):
    def test_json_keeps_three_role_outcomes_and_validates_frame_time(self) -> None:
        payload = encode_result(
            frame_id(10), "pinky_test", 10, partial_report(), sent_at_ns=20
        )
        result = decode_result(payload)
        self.assertGreater(len(payload), 1200)
        self.assertEqual(result["results"]["traffic_lights"], [])
        self.assertEqual(result["errors"], {"speed_signs": "vision_request_failed"})
        self.assertFalse(result["ok"])
        self.assertEqual(result["captured_at_ns"], 10)
        result["captured_at_ns"] = 11
        with self.assertRaisesRegex(ValueError, "frame ID or time"):
            decode_result(json.dumps(result).encode())

    def test_http_delivers_latest_frame_and_ignores_older_result(self) -> None:
        with DriveServer(("127.0.0.1", 0), "127.0.0.1", "pinky_test") as server:
            worker = Thread(target=server.serve_forever, daemon=True)
            worker.start()
            try:
                output = io.StringIO()
                with (
                    ThreadPoolExecutor(max_workers=1) as executor,
                    redirect_stdout(output),
                ):
                    sender = DriveHttp(
                        f"http://127.0.0.1:{server.server_port}/vision/results",
                        executor,
                    )
                    sender.offer(frame_id(10), "pinky_test", 10, partial_report())
                    sender.offer(frame_id(11), "pinky_test", 11, partial_report())
                    sender.sweep(monotonic())
                    sender.running.result(timeout=2)
                    sender.offer(frame_id(10), "pinky_test", 10, partial_report())
                    sender.sweep(monotonic())
                    sender.running.result(timeout=2)
                lines = output.getvalue().splitlines()
                self.assertEqual(len(lines), 1)
                self.assertEqual(json.loads(lines[0])["frame_id"], frame_id(11).hex())
            finally:
                server.shutdown()
                worker.join(timeout=2)

    def test_preview_shows_exact_acknowledged_http_payload(self) -> None:
        latest_result = LatestFrame()
        with (
            DriveServer(("127.0.0.1", 0), "127.0.0.1", "pinky_test") as drive,
            PreviewServer(
                ("127.0.0.1", 0), LatestFrame(), latest_result=latest_result
            ) as preview,
            ThreadPoolExecutor(max_workers=1) as executor,
            redirect_stdout(io.StringIO()),
        ):
            workers = [
                Thread(target=server.serve_forever, daemon=True)
                for server in (drive, preview)
            ]
            for worker in workers:
                worker.start()
            try:
                base_url = f"http://127.0.0.1:{preview.server_port}"
                with urlopen(base_url, timeout=2) as response:
                    self.assertIn(b"/preview.mjpg", response.read())
                with self.assertRaises(HTTPError) as error:
                    urlopen(f"{base_url}/results/latest.json", timeout=2)
                self.assertEqual(error.exception.code, 404)
                error.exception.close()

                sender = DriveHttp(
                    f"http://127.0.0.1:{drive.server_port}/vision/results",
                    executor,
                    on_ack=latest_result.publish,
                )
                sender.offer(frame_id(10), "pinky_test", 10, partial_report())
                sender.sweep(monotonic())
                sender.running.result(timeout=2)
                with urlopen(f"{base_url}/results/latest.json", timeout=2) as response:
                    wire_payload = response.read()
                self.assertEqual(wire_payload, latest_result.snapshot())
                self.assertEqual(
                    decode_result(wire_payload)["frame_id"], frame_id(10).hex()
                )

                with urlopen(
                    f"{base_url}/results/latest.json?pretty=1", timeout=2
                ) as response:
                    self.assertEqual(
                        json.loads(response.read()), json.loads(wire_payload)
                    )
            finally:
                for server in (drive, preview):
                    server.shutdown()
                for worker in workers:
                    worker.join(timeout=2)


if __name__ == "__main__":
    unittest.main()

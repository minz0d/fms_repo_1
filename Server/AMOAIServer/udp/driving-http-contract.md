# Driving notebook Vision result HTTP contract

In the direct UDP deployment, the camera supplies one AMO2 JPEG for Vision 1 (lane and stop line), 2 (traffic lights and speed signs), and 3 (front vehicle, taillight and bumper gap). The AI Interface requests inference over HTTP and posts a grouped JSON result for the same frame to the configured driving notebook. This output carries observations.

Set `AMO_DRIVING_HTTP_URL` to `http://HOST:PORT/vision/results`. The endpoint accepts a `POST` with `Content-Type: application/json` and a body up to 72 KiB. It returns `204 No Content` after accepting a valid result. The AI Interface keeps the newest pending result per robot and discards pending results after one second. A failed request is logged without retries. The reference receiver exposes `GET /health` for connectivity checks.

| JSON property | Meaning |
| --- | --- |
| `schema` | The literal `amo.vision-results.v1` |
| `robot_id`, `frame_id` | Camera robot ID and lowercase hex identifier of the input JPEG |
| `captured_at_ns` | Pinky epoch nanoseconds carried in the AMO2 frame ID |
| `sent_at_ns` | AI Interface epoch nanoseconds when the result was serialized |
| `ok` | The lane, traffic-light and speed-sign result fields passed transport checks. Inspect vehicle.status separately |
| `results.lane` | V4 lane observation and meter-based point arrays, when available |
| `results.traffic_lights` | Signal types, lamp states and boxes in image coordinates, when available |
| `results.speed_signs` | Speed limits in km/h and boxes in image coordinates, when available |
| `results.lane.stop_line` | `status` plus `distance_m` to the near edge when detected. Missing calibration and mismatched image size have separate statuses. |
| `vehicle` | `status`, `detections`, `distance_m`. Read `taillight_state` with `taillight_valid`. `front_bumper_gap_cm` and `distance_m` are the same longitudinal gap in cm and m. Check `range_status` for missing measurements. A transport failure has its own error status. |
| `errors` | Per-service errors for results that could not be verified |

An empty detection array means the service completed with no detections. A missing result key corresponds to a service error. Lane geometry is usable only when `results.lane.valid` is true. The reference receiver discards older or duplicate completed messages per robot. Consumers should account for timestamp freshness before using any result for driving.

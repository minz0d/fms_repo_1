# Main Control FMS implementation plan

Working plan for the Python Main Control and its FMS core. Read the root
[AGENTS.md](../../../../AGENTS.md), [architecture](../../../../docs/architecture.md)
and [workflow](../../../../docs/workflow.md) first; this file does not repeat them.

- Owner: 관제 팀장 (control team lead). Business rules: FMS 동작 명세; messages:
  Interface Specification v2; data: Data Structure v2 (Confluence, FMS 관련 문서).
- Schedule: implementation ends 2026-12-12; the following week is for the presentation.
- Scope this week: taxi (`ONE_WAY`) only. Rent, Cargo and depot (IF-10) come later.

## How to work on a stage

1. Start a new branch from the latest `dev` with the name given in the stage.
2. Write the stage's acceptance tests first; they must fail before the change.
3. Implement, then run the checks below from a clean worktree.
4. Update this file: tick the stage, record the commit, the commands and results.
5. Open one PR to `dev` per stage with the PR template filled in.

Checks for every stage:

```bash
cd Service/AMOMainServer/AmoMainControlService
uv sync --locked
uv run ruff format --check . && uv run ruff check .
env -u PYTHONPATH uv run pytest -q
cd ../../.. && uv run python tests/repository/check_tree.py
```

## Rules already in the code (keep them)

- `MOVE_TO` is sent only by `application/motion.py` `resume()`: the vehicle must be
  connected, not awaiting restart approval and not stopped.
- STOPPED / EMERGENCY_STOP always stop the vehicle; an emergency stop needs approval.
- Any refused, failed, unsent or unanswered (5 s) command leaves `NEEDS_OPERATOR`
  and holds the vehicle; a ride nobody boarded goes back to the queue.
- A new `MOVE_TO` supersedes the vehicle's earlier ones; only the latest counts.
- Link timeout 10 s; a lost link needs restart approval; a vehicle waiting at the
  pickup keeps its ride.
- `seq` is per report stream; vehicle event keys are unique per epoch.
- Commands are recorded before they are sent and leave in commit order.
- Domain code imports no DB, network, ROS or framework module.

## Stages

### Done

- [x] Stage 1–3: skeleton, domain rules, services and mock vehicles. PR #5 (`fb66329`),
  51 tests. Simulated only.
- [x] Stage 4: PostgreSQL store and operations snapshot. Simulated only; see the
  result and the open dependency in the stage below.

### Stage 4 — PostgreSQL store and operations snapshot

- Branch: `feature/main-control-db`
- Goal: the FMS state lives in PostgreSQL, and `GET /api/operations` returns the
  snapshot the PyQt FMS draws (vehicles, requests, events).
- Depends on: the Amo DB owner importing the verified migrations into
  [AmoDB](../../AmoDB/README.md) (from `main` at `f73221a`, V1–V25 without demo-only
  tables). Do not edit migrations from this component.
- Work:
  - `adapters/db/`: `psycopg` 3 + pool; one repository per table; `transaction()`
    with `SELECT … FOR UPDATE` on the vehicle row. Same interface as `Store`.
  - Vehicle state from the latest `STATE_CHANGED` event (`state_scope = 'VEHICLE'`);
    commands in `vehicle_commands` (needs `params jsonb`, ask the DB owner).
  - Snapshot keys the PyQt client reads: `vehicles[]` (`id`, `vehicleNo`, `status`,
    `batteryPercent`, `connection`, `stopReason`, `xM`, `yM`, `yawRad`, `speedMps`,
    `dispatchEnabled`), `requests[]` (`id`, `pickup`, `destination`, `status`),
    `events[]` (`id`, `time`, `type`, `vehicle`, `detail`), `signals`.
    Add `needsOperator` per vehicle for the alert list.
- Done when: the mock taxi flow passes against a throw-away PostgreSQL (container),
  a snapshot test checks every key above, and a restart of the process keeps state.
- Out of scope: authentication (use a configured development token), TCP.
- Result (2026-12-08, commits `1b4fe17`, `8338b62`, `60bea45`): all three criteria met
  against a throw-away `postgres:17-alpine` container.
  Clean worktree: `uv sync --locked`, ruff format and check passed, `pytest -q` 103
  passed (51 before, 28 of them now also on PostgreSQL), `check_tree.py` 0 errors.
  - Taxi flow: every application test runs on both the in-memory and PostgreSQL store.
  - Snapshot: `tests/http/test_operations.py`; the PyQt parser at `f73221a` also read it.
  - Restart: `tests/db/test_restart.py`, including a process killed in mid-ride.
- Still open:
  - Resolved 2026-12-09 (PR #12): AmoDB holds V1–V25 and V26 (`vehicle_commands.params`).
    The tests now apply the AmoDB migrations (without `demo/`) as they are. Main
    Control still refuses a database without V26.
  - `main.py` serves the snapshot but does not start the FMS: there is no vehicle link
    until Stage 5 (mock) or 6 (ROS 2). Whoever adds it must also call `Fms.tick()`
    about once a second. (Stage 5: the simulation does; Stage 6 must too.)
  - `trips` and `passenger_checks` are not written: the FMS core has no trip record
    yet. Fares and settlement need them.

### Stage 5 — TCP gateway and operator commands

- Branch: `feature/main-control-tcp`
- Goal: the PyQt FMS reads the snapshot and sends operator commands over TCP.
- Depends on: the frame contract in [interfaces/tcp](../../../../interfaces/tcp/README.md)
  (current frame: 4-byte big-endian length + UTF-8 JSON; body Base64; 1 MiB limit).
- Work: asyncio TCP server on 18087; allowed paths per port; commands `STOP`,
  `RESUME`, `restart-approval`, `recall`; login and session check (JWT HS256,
  `amo_sessions`, bcrypt) shared with the Web Service.
- Done when: split frames, back-to-back frames, oversize frames, unknown paths and a
  missing token are tested; the PyQt FMS shows mock vehicles from this server.
- Result (2026-12-08): done. The new PyQt FMS screen is on `feature/fms-gui`
  (UI/MainControllerPC/AMOAdmin); against the simulation it signed in, drew the four
  mock vehicles, and its STOP and RESUME reached a simulated vehicle.
  - `adapters/tcp/`: frame codec and gateway; each framed request goes to the same
    FastAPI app in-process. The FMS port lets through only its routes
    (`FMS_ROUTES`), binds to `127.0.0.1` by default (the frame has no TLS) and cuts a
    client off after 10 s.
  - `application/auth.py`, `adapters/db/accounts.py`: bcrypt, an `amo_sessions` row
    per sign-in, JWT HS256 whose `jti` is the session id; every request checks the
    row and the account. `amo-main-control-account` adds an ADMIN or OPERATOR.
  - `application/operator_service.py`: `stop`, `resume`, `restart-approval`,
    `recall`, `dispatch-enabled`; refused commands are 409, never queued. Approval
    needs a connected vehicle. Each command is an event with the account id.
  - Simulation (`AMO_SIMULATION=1`): four mock Pinkies drive, board, alight and
    charge by themselves; `Fms.tick()` runs every second. Without a database the
    snapshot is built from memory (`application/snapshot.py`).
  - Review 3 items 1–2 (`application/restart.py`): a restart approval adopts the
    vehicle's own state after a lasting mismatch, returns an unboarded ride held by
    a rebooted vehicle to the queue, and lets a rebooted vehicle with a passenger
    drive on to the destination. That needs two proposed transitions,
    CHARGING→TO_DEST and IDLE→TO_DEST (`vehicle_state.PROPOSED`), which still have
    to be added to the State Architecture and Interface v2.
  - Snapshot additions for the screen: `commands[]`, `lastReportAt`,
    `unavailableReason` (one domain rule for the memory and PostgreSQL readers).
  - Tests: `pytest -q` 172 passed (103 before). TCP cases over real loopback
    sockets with the frame the old PyQt client builds; the old client's
    `Snapshot.parse` (`f73221a`) also reads the simulated snapshot.
- Still open:
  - The old PyQt FMS signs in through the Java Web Service, so it cannot sign in here;
    use the new screen.
  - The simulation cannot inject faults yet (position only lost, link lost, no
    answer), which the control research lists as screen tests.
  - The Web Service routes (ride request, cancel) are not on a TCP port yet.
  - No sign-in rate limit or lockout yet.

### Stage 6 — ROS 2 vehicle link

- Branch: `feature/main-control-ros`
- Goal: replace `MockVehicleLink` with `RosVehicleLink`, one `rclpy.Context` and
  executor thread per ROS domain (Pinky 30–33, signals 16).
- Depends on: `amo_msgs` in [interfaces/amo_msgs](../../../../interfaces/amo_msgs/README.md)
  (VehicleCommand, CommandResult, VehicleEvent, VehicleStatus, register service);
  `amo_vehicle_agent` on the Pinky (KC-152, driving team);
  S1–S4 and depot poses on `track_slam_v2` in [maps](../../../../maps/README.md).
- Work: topics `/amo/vehicle_{id}/cmd|cmd_result|event|status`; register service
  returns epoch and takes the vehicle state; route estimates from the driving lane
  graph (`lane_graph.py`) instead of straight lines.
- Done when: a fake Pinky node in each domain runs the taxi flow end to end; message
  loss, reordering between topics and a node restart are tested. Motion stays off.
- Result (2026-12-14, simulated only): `amo_msgs` package (4 messages, `Register`
  service); `adapters/ros` with `RclpyBus` (one context, node and executor thread per
  domain), `RosVehicleLink` and `FakePinky`; `AMO_ROS_DOMAINS` turns it on. The link
  code is tested without ROS on `MemoryBus` (4 domains, taxi flow, loss, reordering,
  restart, duplicates, expiry). On real rclpy (classroom laptop, Jazzy, domain 77,
  2026-12-14): amo_msgs built with colcon and `tests/ros/test_rclpy_link.py` passed
  (register, status, STOP / RESUME with results and events over DDS).
  Commands sent before a vehicle's first report of its new epoch wait in the link,
  so the vehicle agent must publish a status right after registering. Signals
  (domain 16, IF-11) and IF-06 are not part of this stage. A waiting ride is now
  dispatched as soon as a vehicle's battery level is first known.

### Stage 6b — Fleet routing and dispatch lookahead (done, simulated)

- Branch: `feature/main-control-routing` (2026-12-15), on top of Stage 6.
- Route delivery: every MOVE_TO carries the route Main Control planned on the lane
  graph as the stops that pin it down (`amode_map.route.waypoints`: the lane after
  each fork, each lane-change landing, the goal; IF-04 `route_lanes` / `route_s`,
  `route_revision_id`, `revision_no`). The vehicle agent plans from where it is
  through the stops still ahead, so a restart never sends it back.
- Occupancy: lanes other connected vehicles stand on are closed when planning;
  no route with closures falls back to the plain route. When a lane ahead on a
  delivered route becomes occupied, APPLY_ROUTE with the next revision is sent
  (checked on every status and on the tick, at most every 3 s per vehicle). A
  refused APPLY_ROUTE does not hold the vehicle.
- Dispatch lookahead: a vehicle whose ride ends within 120 s competes for the next
  ride with its remaining time added (dwell 15 s per stop); if it beats every free
  vehicle by 10 s the request waits for it (`DISPATCH_RESERVED`), recomputed on each
  dispatch pass, no new DB columns.
- Intersections and merges (IF-06 as behaviour, same branch): conflict zones
  from the map (junction, three yield-line merges); a vehicle at an entry lane's
  end is held with STOP (INTERSECTION_WAIT) while another is in the zone and
  released with RESUME, one at a time; loop traffic has priority. The grant
  messages of IF-06 can replace STOP/RESUME later without changing the rule.
- Fleet simulation (tests/integration/fleet_sim.py): 4 real brains + 4 real agents
  + this Main Control in the brain simulator World, 60 simulated minutes, a ride
  every 30 s: 98 of 120 rides completed, no collision, 1 red-light run, every
  vehicle's belief within 9 cm all hour, 405 missions (109 mid-drive re-targets),
  47 holds all released - in a run where no vehicle went home. QA re-run with
  depot returns: vehicles lose their belief in the depot aisle (KC-154) and the
  fleet degrades (43/120, three collisions, all involving a lost vehicle). The
  depot drive is the first blocker for fleet operation, not Main Control. Found and fixed on the way (vehicle side, for the
  driving team to review): mid-drive re-anchoring, ZUPT not running between
  rides and judging standstill by commanded speed, along-lane fit dragging the
  belief back in bends; (Main Control side) the planner using the depot yard as
  a detour, re-routes around moving traffic, DEPARTED reports refused after a
  quick re-dispatch. Open: one same-lane nose-to-nose stop at minute 59, and
  the merge wait as a vehicle-side rule (seeing the loop traffic itself).
- Result (simulated): Main Control 156 tests pass; vehicle agent 16; maps 15.
  Every stop-to-stop ride on G-3 (312 runs) and every single-lane-closure detour
  (134 runs) driven through the brain simulator with the delivered waypoints:
  all arrive, no red-light run, stop-line stops within -1..+49 mm. Found and
  fixed on the way: the planner used the depot yard as a detour; it is now a
  yard like the cargo lanes (start or goal only).
  Physical check pending: a two-vehicle detour on the G-3 board, and whether the
  brain follows the waypoint missions on the robot. Known limit: the brain's own
  `close` cannot skip a Main Control waypoint; Main Control must re-route.

### Stage 7 — One real Pinky, then four

- Branch: `feature/main-control-pinky`
- Goal: one taxi ride on the track with PINKY-01, then four vehicles.
- Depends on: driving baseline on each vehicle (KC-151), operator present, battery
  above 7.0 V. Record physical results separately from simulated ones.
- Done when: call → dispatch → pickup → boarding (vision or the "출발" fallback) →
  destination → alighting → return, with logs; then two and four vehicles.

### Stage 8 — Intersections (IF-06, KC-39)

- Branch: `feature/main-control-intersection`
- Goal: `STOP_LINE_ARRIVED` → `INTERSECTION_GRANT` → `INTERSECTION_EXITED`, one vehicle
  at a time, green signal and a free exit required.
- Note: send the path only up to the stop line, then the next segment after the
  grant, so Nav2's progress checker does not fail at a red light.
- Done when: two vehicles meeting at one intersection are tested in simulation and on
  the track.

## Open decisions

| Item | Owner | Current default |
| --- | --- | --- |
| Interface v2: per-stream `seq`, register reports state, `ASSIGNED -> WAITING_DISPATCH`, new event types | 관제 팀장 + driving | Implemented as proposals |
| DB: `vehicle_commands.params jsonb`; event scopes `FMS`, `EVENT`, `RESULT` and type `FMS_VEHICLE` in `operation_events` | 관제 + Amo DB owner | Implemented as proposals |
| Energy drain rate and battery curve | driving | 1 %/min, Pinky default line |
| No-show timeout, `valid_until` | 관제 | 60 s, 30 s |
| Topic namespace by `vehicle_id` or `vehicle_no` | 관제 + driving | `vehicle_id` |
| Who writes `amo_vehicle_agent` (KC-152) | 관제 + driving | Undecided |

# Architecture baseline

The supplied SW Dev drawing determines the component paths in the [directory index](../README.md).
Admin and fleet monitoring share a single PyQt6 process, login and role-aware navigation.
The customer client is Kotlin Android. The Python Web Service serves the customer API.
There is no separate web administration product or Java application in this baseline.

| Initiator or producer | Peer | Target transport | Evidence for integration |
| --- | --- | --- | --- |
| PyQt Admin | Python Main Control | TCP | Role enforcement, session expiry, reconnect and observed status |
| Customer app | Python Web Service | HTTP over TLS in deployment | Authentication, idempotent booking and history isolation |
| Web Service | Main Control | TCP | Request correlation, timeout and error propagation |
| Main Control | PostgreSQL | TCP | Migration from a previous schema and a new database |
| Camera Streamer | AI Interface | UDP image stream | Vehicle identity, timestamp, loss and reordering |
| AI Interface | Vision and Main Control | HTTP | Match observation to frame and handle stale data |
| Main Control | Driving, depot and signal controllers | ROS 2 | Distinguish receipt, execution and observed state |
| Depot Controller | Parking and charging controllers | ROS 2 | Sensor evidence for occupancy and release |

## Decisions before importing code

- The previous staff sign-in used a browser route packaged with the old administrative frontend. Verify the replacement sign-in and callback separately from the PyQt user interface. Migrate legacy gateway-based signal commands deliberately.
- The earlier camera trial used ROS 2 best-effort delivery. Agree on the UDP framing or document a reviewed transport change before connecting both ends.
- Preserve database history when reviewing migrations. Test against an isolated upgrade fixture and a fresh database. Never initialize a replacement classroom database as part of this migration.
- Confirm taxi boarding, rental expiry and Cargo handoff guards with the state and scenario owners. A charging threshold alone cannot prove bay release or dispatch eligibility.

These are target boundaries. This baseline contains no deployed endpoints, ROS packages or device drivers.

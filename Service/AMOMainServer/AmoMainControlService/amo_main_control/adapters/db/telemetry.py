"""telemetry_samples: one row per applied vehicle status."""

from __future__ import annotations

from amo_main_control.adapters.db.rows import Connection
from amo_main_control.application.records import Vehicle
from amo_main_control.domain.battery import voltage_of
from amo_main_control.domain.report_check import Stream


class TelemetryRepository:
    def insert(self, conn: Connection, v: Vehicle, dispatch_id: int | None) -> None:
        conn.execute(
            """
            INSERT INTO telemetry_samples (id, vehicle_id, dispatch_id, source_epoch,
                sample_seq, received_at, x_m, y_m, yaw_rad, speed_mps, battery_pct)
            VALUES (nextval('amo_record_id'), %s, %s, %s, %s, %s, %s, %s, %s, %s, %s)
            """,
            (
                v.id,
                dispatch_id,
                v.epoch,
                v.last_seq[Stream.STATUS],
                v.last_report_at,
                v.x_m,
                v.y_m,
                v.yaw_rad,
                v.speed_mps,
                v.battery.percent,
            ),
        )

    def restore(self, conn: Connection, v: Vehicle) -> None:
        """Put the last known pose, battery and status seq into a loaded vehicle."""
        row = conn.execute(
            """
            SELECT source_epoch, sample_seq, received_at, x_m, y_m, yaw_rad, speed_mps,
                   battery_pct
            FROM telemetry_samples WHERE vehicle_id = %s
            ORDER BY received_at DESC, id DESC LIMIT 1
            """,
            (v.id,),
        ).fetchone()
        if row is None:
            return
        epoch, seq, received_at, x_m, y_m, yaw_rad, speed_mps, percent = row
        v.x_m, v.y_m = x_m or 0.0, y_m or 0.0
        v.yaw_rad, v.speed_mps = yaw_rad or 0.0, speed_mps or 0.0
        if percent is not None:
            v.battery.update(voltage_of(percent, v.battery.config.curve))
        if epoch == v.epoch:
            v.last_seq[Stream.STATUS] = seq
            v.last_report_at = max(v.last_report_at or received_at, received_at)

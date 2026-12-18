"""Run by test_restart.py: drive a ride to the pickup, then die without cleanup."""

import json
import os
import sys

from fms_world import build_world

from amo_main_control.adapters.db.store import PgStore

fms, link, _, car, _ = build_world(PgStore(sys.argv[1]))
request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
link.pump()
link.arrive(car.vehicle_id)
link.pump()
print(json.dumps({'request': request.id, 'vehicle': car.vehicle_id}), flush=True)
os._exit(9)

# IF-04 Main Control -> vehicle, topic /amo/vehicle_{vehicle_id}/cmd
# QoS: reliable, keep last 10.
int64 command_id
int64 vehicle_id
int64 dispatch_id            # 0 when no ride (operator STOP etc.)
string epoch                 # Connection epoch when the command was sent
string type                  # MOVE_TO ENTER_WAIT PARK STOP RESUME APPLY_ROUTE INTERSECTION_GRANT SET_DRIVE_PROFILE END_OPERATION
string target_kind           # MOVE_TO: PICKUP DEST CARGO_DEPOT DEPOT
string target_place_key      # MOVE_TO, PARK: place key on the map (S1, DEPOT)
string wait_mode             # ENTER_WAIT: WAIT_BOARDING STOPPED_WAIT COUPLE_WAIT DECOUPLE_WAIT RETURN_WAIT
int64 route_revision_id      # MOVE_TO, APPLY_ROUTE: the MOVE_TO the route belongs to; 0 when none
int32 revision_no            # 1 with the MOVE_TO, +1 per APPLY_ROUTE
string[] route_lanes         # MOVE_TO, APPLY_ROUTE: the route as (lane id, distance) stops
float64[] route_s            #   that pin it down, in order, ending at the target; empty: vehicle plans
string intersection_key      # INTERSECTION_GRANT
string drive_profile         # SET_DRIVE_PROFILE: NORMAL CARGO
string reason_code
builtin_interfaces/Time valid_until   # Do not run the command after this time

# IF-05 vehicle -> Main Control, topic /amo/vehicle_{vehicle_id}/event
# QoS: reliable, keep last 50. seq counts this topic only.
string event_key             # Made by the vehicle; (producer, event_key) is unique
int64 vehicle_id
int64 dispatch_id
int64 command_id             # Command that caused the event, 0 when none
string epoch
uint64 seq
string type                  # STATE_CHANGED DEPARTED ARRIVED STOPPED RESUMED EMERGENCY_STOP ...
string state_from            # STATE_CHANGED only
string state_to
int32 revision_no            # ROUTE_APPLIED only
string place_key
string intersection_key      # STOP_LINE_ARRIVED, INTERSECTION_EXITED
string stop_reason           # NONE OBSTACLE COMM_LOSS OPERATOR INTERSECTION_WAIT ROUTE_BLOCKED
builtin_interfaces/Time occurred_at

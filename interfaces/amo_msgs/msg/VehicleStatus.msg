# IF-05 vehicle -> Main Control, topic /amo/vehicle_{vehicle_id}/status
# QoS: best effort, keep last 1, about 2 Hz. seq counts this topic only.
int64 vehicle_id
int64 dispatch_id
string epoch
uint64 seq
string state                 # VehicleState
string stop_reason
float64 x_m                  # Map frame
float64 y_m
float64 yaw_rad
float64 speed_mps
float64 battery_pct
builtin_interfaces/Time observed_at

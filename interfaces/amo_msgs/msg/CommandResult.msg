# IF-05 vehicle -> Main Control, topic /amo/vehicle_{vehicle_id}/cmd_result
# QoS: reliable, keep last 10. seq counts this topic only.
int64 command_id
int64 vehicle_id
string epoch
uint64 seq
string result                # ACCEPTED REJECTED COMPLETED FAILED
int32 applied_revision_no    # -1 when none
string reason_code
builtin_interfaces/Time stamp

# State of the controller server (the node that streams PX4 offboard setpoints).
uint8 WAIT_FOR_ODOM=0    # no vehicle odometry yet
uint8 PRE_OFFBOARD=1     # streaming hold setpoints, waiting for OFFBOARD + armed
uint8 TAKEOFF=2
uint8 HOVER=3            # holding hold_position, ready for a path
uint8 FOLLOW_PATH=4
uint8 LANDING=5          # PX4's Land mode, asked for through ~/land; disarmed: PRE_OFFBOARD

std_msgs/Header header
uint8 state
geometry_msgs/Point position        # vehicle position in header.frame_id
geometry_msgs/Point hold_position   # where it holds (HOVER) / the reference (FOLLOW_PATH)
bool home_set                       # the vehicle armed on the ground since the start
geometry_msgs/Point home            # where it first armed on the ground, in header.frame_id
bool on_ground_hold                 # landed through ~/land: no automatic arming until ~/takeoff
bool battery_valid                  # PX4 reports a battery: the two fields below are set
float32 battery_remaining           # 0..1
uint8 battery_warning               # px4_msgs/BatteryStatus WARNING_* (0 none, 1 low, 2 critical, ...)

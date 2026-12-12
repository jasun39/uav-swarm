uint8 ROLE_FOLLOWER=0
uint8 ROLE_LEADER=1
builtin_interfaces/Time stamp
uint32 seq
uint8 agent_id
uint8 role
uint8 leader_id
uint8 flight_state          # FlightState value (Task 3)
bool armed
float32[3] position_ned     # shared world frame [m]
float32[3] velocity_ned     # [m/s]
float32 yaw                 # [rad], NED
float32 battery_remaining   # 0..1, -1 = unknown

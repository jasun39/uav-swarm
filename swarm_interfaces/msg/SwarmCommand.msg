uint8 CMD_TAKEOFF=1
uint8 CMD_START_MISSION=2
uint8 CMD_HOLD=3
uint8 CMD_LAND=4
builtin_interfaces/Time stamp
uint8 command
uint8 target_id             # 0 = all agents
float32 altitude            # TAKEOFF only, [m], positive up

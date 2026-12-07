# Virtual-leader state computed by a drone. Frame: NED relative to the mission origin (GPS point).
builtin_interfaces/Time stamp   # moment the state is valid for (common GPS/system clock)
uint8 drone_id                  # the drone that computed the leader
uint32 mission_hash             # mission file digest: if different it is not fused
float64 t0                      # common takeoff moment (unix seconds)
float64[3] position             # [north, east, down] metres
float64[3] velocity             # m/s
float64[3] acceleration         # m/s^2
float64 yaw                     # rad
float64 yaw_rate                # rad/s
bool swarm                     # contributes to the SWARM VL: only a member seated in its slot (MEMBER) sets this
bool clock_synced               # whether the sender's clock is synchronised to GPS

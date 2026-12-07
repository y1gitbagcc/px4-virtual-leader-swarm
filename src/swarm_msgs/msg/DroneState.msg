# State each drone reports to the swarm (common NED frame).
uint8 SOLO=0       # not in the swarm (on the ground or on a solo task)
uint8 JOINING=1    # joining: approaching its slot from above
uint8 MEMBER=2     # in the swarm
uint8 LEAVING=3    # leaving: first moves away vertically

builtin_interfaces/Time stamp
uint8 drone_id
uint32 mission_hash
uint32 table_version    # slot table it applies/knows; 0: none
uint8 membership
float64[3] position
float64[3] velocity
uint32 table_hash       # content digest of the slot table it knows: must be the same on all drones
float64[3] join_offset  # while JOINING: offset to the leader at the moment of joining (rounded to 0.5 m); frozen
float64 formation_stamp # formation choice register (newest stamp wins); 0: never chosen
string formation
bool formation_manual
bool returning          # mission ended: this drone is returning home (the others join this flag when they see it)
bool ready              # nothing blocks the common takeoff
bool armed              # armed AND offboard

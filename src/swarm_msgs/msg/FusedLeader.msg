# Fused virtual leader. If valid=false the follower must NOT use this data.
bool valid
uint8 used_count       # number of leaders that entered the average
uint8 rejected_count   # number of leaders dropped as outliers
bool swarm_source     # true: from swarm VLs only; false: there was no swarm VL, so all leaders were used (fallback)
bool own_used          # whether its own leader is in the average
VlState state          # state.drone_id = the drone doing the fusion

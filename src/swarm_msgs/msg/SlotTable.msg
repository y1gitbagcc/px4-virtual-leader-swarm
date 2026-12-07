# Without a coordinator: EVERY drone computes and proposes the same table from the same inputs; on conflict the
# (version, apply_time, content digest) order picks the winner. Everyone applies at apply_time simultaneously.
uint32 mission_hash
uint32 version
uint8 sender    # the drone publishing this message (in gossip not necessarily the same as the proposer)
uint8 proposer         # the drone that produced the table (informational; no role in the ordering)
float64 apply_time      # seconds since takeoff
string formation
bool manual            # formation was chosen manually (programme disabled)
uint8[] ids
float64[] offsets       # per ID [forward, right, down], in the leader body frame

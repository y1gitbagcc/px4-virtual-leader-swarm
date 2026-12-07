# Joystick (GCS) reference: the virtual-leader state the operator is driving. Frame: NED relative to the mission origin.
# If publishing stops (GCS/joystick drops) every drone's virtual leader brakes smoothly to a stop in ~1.3 s and holds there.
builtin_interfaces/Time stamp   # moment the reference is valid for (GCS clock; assumed common with the drones)
uint32 mission_hash             # mission digest: a reference for a different mission is not accepted
float64[3] position             # [north, east, down] metres
float64[3] velocity             # m/s
float64[3] acceleration         # m/s^2 (passed to the followers as feed-forward: PX4 knows the acceleration beforehand)
float64 yaw                     # rad
float64 yaw_rate                # rad/s

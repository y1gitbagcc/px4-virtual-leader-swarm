#pragma once
// Reduces several virtual leaders to one leader.
#include <cstdint>
#include <vector>

#include "swarm/leader.hpp"

namespace swarm {

struct LeaderSample {
  uint8_t drone_id{0};
  uint32_t mission_hash{0};
  double t0{0.0};
  double stamp{0.0};          // unix seconds
  bool clock_synced{true};
  bool swarm{false};          // contributes to the swarm VL (a member seated in its slot)
  LeaderState state;
};

struct FusionConfig {
  uint8_t own_id{1};
  uint32_t mission_hash{0};
  double timeout{0.5};            // older data is not used (s)
  double future_tolerance{0.2};   // the sender's clock may be this far ahead (s)
  double position_gate{2.0};      // deviation limits from the median
  double velocity_gate{1.5};      // m/s
  double yaw_gate{0.35};          // rad
  double unsynced_weight{0.2};
};

struct FusionResult {
  bool valid{false};
  bool own_used{false};
  bool swarm_source{false};   // computed from swarm VLs only
  int used{0};
  int rejected{0};
  double t0{0.0};
  LeaderState state;
};

LeaderState extrapolate(const LeaderState & s, double dt);

// samples: latest state per drone. now: unix seconds.
// If fresh SWARM VLs exist only they are used (the VL of a solo/joining drone is not included);
// if there are none it is computed from all leaders and swarm_source=false.
FusionResult fuse(const std::vector<LeaderSample> & samples, double now, const FusionConfig & cfg);

}  // namespace swarm

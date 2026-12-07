#pragma once
// Collision avoidance (independent of ROS). Corrects the velocity command of the follower law.
// 1) altitude split: if the predicted horizontal pass is small the upper drone climbs, the lower one descends;
// at the same level the smaller ID climbs
// 2) horizontal push: if the vertical split is not yet enough (biased to pass on the right)
// 3) closing-speed limit: speed toward a neighbour falls to zero as the distance shrinks
#include <cstdint>
#include <map>
#include <vector>

#include "swarm/leader.hpp"

namespace swarm {

struct Neighbor {
  uint8_t id{0};
  Vec3 position{};   // already advanced to now, common NED
  Vec3 velocity{};
};

struct AvoidanceConfig {
  double min_distance{4.0};      // 3-D distance that must not be violated
  double margin{0.8};            // margin for delay and position error
  double influence{7.0};         // horizontal push below this distance
  double cpa_radius{5.5};        // altitude split if the predicted horizontal pass is smaller than this
  double horizon{5.0};           // look-ahead time (s)
  double release_distance{8.0};  // altitude split ends beyond this distance
  double release_height{10.0};   // a neighbour farther than this vertically no longer counts as a conflict
  double layer{2.5};             // how far each drone shifts up/down (m)
  double push_speed{3.0};        // maximum push speed (m/s)
  double closing_gain{0.8};      // allowed closing speed = gain * (distance - limit)
  double side_bias{0.6};         // lateral component that resolves head-on deadlocks
  double vertical_gain{1.5};
  double max_vertical_speed{2.0};
  double max_speed{12.0};
  double min_altitude{8.0};      // no descent below this is requested (m, relative to the origin)
};

struct AvoidanceResult {
  Vec3 velocity{};
  bool active{false};
  double altitude_shift{0.0};   // + up (m)
  double nearest{1e9};          // 3-D distance to the nearest neighbour
};

// Is the vertical climb corridor free: no neighbour comes closer than radius within the horizon.
// Only neighbours above the drone count.
bool column_clear(
  const Vec3 & position, const std::vector<Neighbor> & neighbors, double radius, double horizon);

class Avoidance {
public:
  explicit Avoidance(const AvoidanceConfig & cfg) : cfg_(cfg) {}

  // command: velocity command of the follower law; slot_down: NED down coordinate of the slot.
  // altitude_split=false: if altitudes are already planned apart (homing) only push + speed limit apply.
  AvoidanceResult apply(
    uint8_t own_id, const Vec3 & position, const Vec3 & velocity, const Vec3 & command,
    double slot_down, const std::vector<Neighbor> & neighbors, bool altitude_split = true);

private:
  AvoidanceConfig cfg_;
  std::map<uint8_t, int> conflicts_;   // neighbour -> my direction (+1 up); held until the conflict ends
};

}  // namespace swarm

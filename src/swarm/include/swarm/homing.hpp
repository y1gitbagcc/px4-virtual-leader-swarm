#pragma once
// Return home: 1) climb vertically to the own altitude layer 2) go above the takeoff point.
#include "swarm/leader.hpp"

namespace swarm {

// Proportional velocity command to the target (horizontal max_speed, vertical limited to 2 m/s).
Vec3 go_to(const Vec3 & goal, const Vec3 & position, double max_speed);

class HomeReturn {
public:
  HomeReturn(const Vec3 & anchor, const Vec3 & home, double down)
  : anchor_(anchor), home_(home), down_(down) {}

  // Current target point (NED).
  Vec3 goal(const Vec3 & position);
  bool arrived(const Vec3 & position, const Vec3 & velocity) const;
  double down() const {return down_;}

private:
  Vec3 anchor_, home_;
  double down_;
  bool at_layer_{false};
};

}  // namespace swarm

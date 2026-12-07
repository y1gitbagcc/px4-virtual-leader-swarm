#include "swarm/homing.hpp"

#include <algorithm>
#include <cmath>

namespace swarm {

Vec3 go_to(const Vec3 & goal, const Vec3 & position, double max_speed) {
  Vec3 v{
    0.5 * (goal[0] - position[0]), 0.5 * (goal[1] - position[1]), 0.8 * (goal[2] - position[2])};
  const double h = std::hypot(v[0], v[1]);
  if (h > max_speed) {
    v[0] *= max_speed / h;
    v[1] *= max_speed / h;
  }
  v[2] = std::clamp(v[2], -2.0, 2.0);
  return v;
}

Vec3 HomeReturn::goal(const Vec3 & position) {
  if (std::abs(position[2] - down_) < 1.5) {at_layer_ = true;}
  const Vec3 & xy = at_layer_ ? home_ : anchor_;
  return {xy[0], xy[1], down_};
}

bool HomeReturn::arrived(const Vec3 & position, const Vec3 & velocity) const {
  return at_layer_ && std::hypot(position[0] - home_[0], position[1] - home_[1]) < 1.0 &&
         std::hypot(velocity[0], velocity[1]) < 0.5;
}

}  // namespace swarm

#include "swarm/avoidance.hpp"

#include <algorithm>
#include <cmath>

namespace swarm {

namespace {
// Closest horizontal pass distance within the horizon for relative position (rn,re) and relative velocity (vn,ve).
double horizontal_cpa(double rn, double re, double vn, double ve, double horizon) {
  const double speed_sq = vn * vn + ve * ve;
  const double t = speed_sq > 1e-6 ? std::clamp(-(rn * vn + re * ve) / speed_sq, 0.0, horizon) : 0.0;
  return std::hypot(rn + vn * t, re + ve * t);
}
}  // namespace

bool column_clear(
  const Vec3 & position, const std::vector<Neighbor> & neighbors, double radius, double horizon)
{
  for (const auto & n : neighbors) {
    if (n.position[2] > position[2] - 1.0) {continue;}   // NED: lower or at the same level
    const double rn = n.position[0] - position[0], re = n.position[1] - position[1];
    if (horizontal_cpa(rn, re, n.velocity[0], n.velocity[1], horizon) < radius) {return false;}
  }
  return true;
}

AvoidanceResult Avoidance::apply(
  uint8_t own_id, const Vec3 & position, const Vec3 & velocity, const Vec3 & command,
  double slot_down, const std::vector<Neighbor> & neighbors, bool altitude_split)
{
  AvoidanceResult out;
  out.velocity = command;
  std::map<uint8_t, int> still;
  int layers = 0;

  // 1) which neighbours are in conflict?
  for (const auto & n : neighbors) {
    const double rn = n.position[0] - position[0], re = n.position[1] - position[1];
    const double h = std::hypot(rn, re);
    const double cpa = horizontal_cpa(
      rn, re, n.velocity[0] - velocity[0], n.velocity[1] - velocity[1], cfg_.horizon);
    const bool starts = altitude_split && cpa < cfg_.cpa_radius &&
      std::abs(n.position[2] - position[2]) < cfg_.min_distance + cfg_.margin;
    const bool continues = altitude_split && conflicts_.count(n.id) && h < cfg_.release_distance &&
      std::abs(n.position[2] - position[2]) < cfg_.release_height;
    if (starts || continues) {
      int direction;
      if (conflicts_.count(n.id)) {
        direction = conflicts_.at(n.id);
      } else {
        const double above = n.position[2] - position[2];   // NED: if positive I am above
        direction = std::abs(above) > 1.0 ? (above > 0.0 ? 1 : -1) : (own_id < n.id ? 1 : -1);
      }
      still[n.id] = direction;
      layers += direction;
    }
    out.nearest = std::min(out.nearest, std::hypot(h, n.position[2] - position[2]));
  }
  conflicts_ = still;

  // Altitude split: it is enough that both sides know the same rule, no negotiation.
  if (!conflicts_.empty()) {
    double shift = cfg_.layer * layers;
    const double slot_altitude = -slot_down;
    if (slot_altitude + shift < cfg_.min_altitude) {
      shift = std::min(0.0, cfg_.min_altitude - slot_altitude);
    }
    const double target_down = slot_down - shift;
    out.velocity[2] = std::clamp(
      cfg_.vertical_gain * (target_down - position[2]),
      -cfg_.max_vertical_speed, cfg_.max_vertical_speed);
    out.altitude_shift = shift;
    out.active = true;
  }

  // 2) horizontal push. If we are separated vertically by min_distance the x/y velocity is left alone.
  const double limit = cfg_.min_distance + cfg_.margin;
  for (const auto & n : neighbors) {
    const double rn = n.position[0] - position[0], re = n.position[1] - position[1];
    const double h = std::hypot(rn, re);
    const double dz = std::abs(n.position[2] - position[2]);
    if (dz >= limit || h >= cfg_.influence || h < 1e-3) {continue;}
    const double un = rn / h, ue = re / h;   // unit vector toward the neighbour
    const double need = 1.0 - dz / limit;
    const double push = cfg_.push_speed * need *
      std::min(1.0, (cfg_.influence - h) / (cfg_.influence - cfg_.min_distance));
    // backward + right (in NED, if forward is u then right = (-ue, un))
    out.velocity[0] += push * (-un - cfg_.side_bias * ue);
    out.velocity[1] += push * (-ue + cfg_.side_bias * un);
    out.active = true;
  }

  // 3) last: limit the 3-D relative velocity toward the neighbour. The allowance falls to zero as the distance nears the limit,
  // and is negative below it (move away). Vertical approach included.
  for (int pass = 0; pass < 3; ++pass) {
    for (const auto & n : neighbors) {
      Vec3 to{};
      for (int i = 0; i < 3; ++i) {to[i] = n.position[i] - position[i];}
      const double d = std::sqrt(to[0] * to[0] + to[1] * to[1] + to[2] * to[2]);
      if (d < 1e-3 || d >= cfg_.influence + cfg_.min_distance) {continue;}
      double closing = 0.0;
      for (int i = 0; i < 3; ++i) {closing += (out.velocity[i] - n.velocity[i]) * to[i] / d;}
      const double allowed = cfg_.closing_gain * (d - limit);
      if (closing > allowed) {
        for (int i = 0; i < 3; ++i) {out.velocity[i] -= (closing - allowed) * to[i] / d;}
        out.active = true;
      }
    }
  }
  out.velocity[2] = std::clamp(out.velocity[2], -cfg_.max_vertical_speed, cfg_.max_vertical_speed);

  const double total = std::hypot(out.velocity[0], out.velocity[1]);
  if (total > cfg_.max_speed) {
    out.velocity[0] *= cfg_.max_speed / total;
    out.velocity[1] *= cfg_.max_speed / total;
  }
  return out;
}

}  // namespace swarm

#include "swarm/follower.hpp"

#include <algorithm>
#include <cmath>

namespace swarm {

FollowerCommand follow(
  const LeaderState & leader, const Vec3 & offset, const Vec3 & position, const FollowerConfig & cfg,
  const Vec3 & offset_velocity, const Vec3 & offset_acceleration)
{
  const double c = std::cos(leader.yaw), s = std::sin(leader.yaw);
  const double rn = c * offset[0] - s * offset[1];
  const double re = s * offset[0] + c * offset[1];
  const double w = leader.yaw_rate;

  // slot position, velocity (w x r) and acceleration (centripetal; yaw acceleration neglected)
  const Vec3 slot{leader.position[0] + rn, leader.position[1] + re, leader.position[2] + offset[2]};
  FollowerCommand out;
  out.velocity = {leader.velocity[0] - w * re, leader.velocity[1] + w * rn, leader.velocity[2]};
  out.acceleration = {
    leader.acceleration[0] - w * w * rn, leader.acceleration[1] - w * w * re, leader.acceleration[2]};
  // motion of the slot relative to the leader axes (formation transition) and the Coriolis term
  const double vn = c * offset_velocity[0] - s * offset_velocity[1];
  const double ve = s * offset_velocity[0] + c * offset_velocity[1];
  out.velocity[0] += vn;
  out.velocity[1] += ve;
  out.velocity[2] += offset_velocity[2];
  out.acceleration[0] += c * offset_acceleration[0] - s * offset_acceleration[1] - 2.0 * w * ve;
  out.acceleration[1] += s * offset_acceleration[0] + c * offset_acceleration[1] + 2.0 * w * vn;
  out.acceleration[2] += offset_acceleration[2];
  out.yaw = leader.yaw;
  out.yaw_rate = w;

  const double en = slot[0] - position[0], ee = slot[1] - position[1], ed = slot[2] - position[2];
  const double horizontal = std::hypot(en, ee);
  out.slot_error = std::hypot(horizontal, ed);

  // Soft dead band: it starts from zero at the edge so the command does not jump.
  // The velocity feed-forward continues inside the dead band too.
  if (horizontal > cfg.deadband_horizontal) {
    const double speed = std::min(
      cfg.kp_horizontal * (horizontal - cfg.deadband_horizontal), cfg.max_correction);
    out.velocity[0] += speed * en / horizontal;
    out.velocity[1] += speed * ee / horizontal;
  }
  const double excess = std::max(0.0, std::abs(ed) - cfg.deadband_vertical);
  out.velocity[2] += std::copysign(cfg.kp_vertical * excess, ed);

  const double total = std::hypot(out.velocity[0], out.velocity[1]);
  if (total > cfg.max_speed) {
    out.velocity[0] *= cfg.max_speed / total;
    out.velocity[1] *= cfg.max_speed / total;
  }
  out.velocity[2] = std::clamp(out.velocity[2], -cfg.max_vertical_speed, cfg.max_vertical_speed);
  return out;
}

}  // namespace swarm

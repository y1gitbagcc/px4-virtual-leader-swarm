#pragma once
// Slot-following law (independent of ROS). Output is velocity + acceleration + yaw; NO position setpoint.
#include "swarm/leader.hpp"

namespace swarm {

struct FollowerConfig {
  double kp_horizontal{0.5};      // 1/s
  double kp_vertical{0.8};
  double deadband_horizontal{1.0};  // m: no correction for errors up to this size
  double deadband_vertical{0.5};
  double max_correction{3.0};     // horizontal catch-up speed limit (m/s)
  double max_speed{12.0};         // total horizontal speed limit (m/s); PX4 MPC_XY_VEL_MAX default is 12
  double max_vertical_speed{2.0};
};

struct FollowerCommand {
  Vec3 velocity{};
  Vec3 acceleration{};
  double yaw{0.0};
  double yaw_rate{0.0};
  double slot_error{0.0};   // m, 3-D (before the dead band is applied)
};

// offset: relative to the leader body axes [forward, right, down]. position: the drone's common NED position.
FollowerCommand follow(
  const LeaderState & leader, const Vec3 & offset, const Vec3 & position, const FollowerConfig & cfg,
  const Vec3 & offset_velocity = {}, const Vec3 & offset_acceleration = {});

}  // namespace swarm

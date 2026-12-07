#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>

#include "swarm/follower.hpp"
#include "swarm/geo.hpp"

using namespace swarm;

TEST(Follower, NoCorrectionInsideDeadband) {
  LeaderState leader;
  leader.velocity = {4.0, 0.0, 0.0};
  const auto cmd = follow(leader, {0.0, 0.0, 0.0}, {-0.9, 0.0, 0.0}, FollowerConfig{});
  EXPECT_DOUBLE_EQ(cmd.velocity[0], 4.0);
}

TEST(Follower, CommandIsContinuousAtDeadbandEdge) {
  const FollowerConfig cfg;
  const auto in = follow({}, {}, {-0.999, 0.0, 0.0}, cfg);
  const auto out = follow({}, {}, {-1.001, 0.0, 0.0}, cfg);
  EXPECT_LT(std::abs(out.velocity[0] - in.velocity[0]), 0.01);
}

TEST(Follower, TurningSlotHasTangentialVelocity) {
  LeaderState leader;
  leader.yaw_rate = 0.4;
  const Vec3 offset{0.0, 10.0, 0.0};   // 10 m to the right of the leader
  const auto cmd = follow(leader, offset, {0.0, 10.0, 0.0}, FollowerConfig{});
  EXPECT_NEAR(cmd.velocity[0], -4.0, 1e-9);
  EXPECT_NEAR(cmd.velocity[1], 0.0, 1e-9);
}

// Crude model: the drone tracks the velocity command with a 0.5 s delay. Not a real flight.
TEST(Follower, CatchesUpAndStaysInBandWhileCruising) {
  const FollowerConfig cfg;
  const double dt = 0.02, tau = 0.5;
  LeaderState leader;
  leader.velocity = {4.0, 0.0, 0.0};
  Vec3 pos{-15.0, 5.0, 0.0}, vel{};
  double error = 0.0, worst_late = 0.0;
  for (int i = 0; i < 3000; ++i) {
    const auto cmd = follow(leader, {}, pos, cfg);
    for (int k = 0; k < 3; ++k) {
      vel[k] += (cmd.velocity[k] - vel[k]) / tau * dt;
      pos[k] += vel[k] * dt;
      leader.position[k] += leader.velocity[k] * dt;
    }
    error = cmd.slot_error;
    if (i > 1500) {worst_late = std::max(worst_late, error);}
  }
  std::printf("son slot hatasi %.2f m, 30. saniyeden sonra en buyuk %.2f m\n", error, worst_late);
  EXPECT_LT(worst_late, 2.0);
}

TEST(Geo, ReferenceShift) {
  const auto p = geo_to_ned(47.0 + 0.001, 8.0, 500.0, 47.0, 8.0, 488.0);
  EXPECT_NEAR(p[0], 111.19, 0.01);
  EXPECT_NEAR(p[1], 0.0, 1e-9);
  EXPECT_NEAR(p[2], -12.0, 1e-9);
}

#include <gtest/gtest.h>

#include <cmath>

#include "swarm/fusion.hpp"

using namespace swarm;

namespace {

MissionConfig mission() {
  MissionConfig c;
  c.waypoints = {{50.0, 0.0, 20.0}, {50.0, 50.0, 20.0}, {0.0, 0.0, 20.0}};
  return c;
}

LeaderSample sample(uint8_t id, double north, double stamp = 100.0) {
  LeaderSample s;
  s.drone_id = id;
  s.mission_hash = 7;
  s.stamp = stamp;
  s.state.position = {north, 0.0, -20.0};
  return s;
}

FusionConfig config() {
  FusionConfig c;
  c.own_id = 1;
  c.mission_hash = 7;
  return c;
}

}  // namespace

TEST(Leader, ContinuousAndConsistent) {
  const auto c = mission();
  LeaderTrajectory traj(c);
  const double dt = 0.01;
  auto prev = traj.sample(0.0);
  // 2-3 laps: speed/position must be continuous at lap boundaries too (the leader does not end with time)
  const double end = traj.lap_start() + 2.3 * traj.lap_duration();
  for (double t = dt; t < end; t += dt) {
    const auto s = traj.sample(t);
    for (int i = 0; i < 3; ++i) {
      EXPECT_NEAR(s.position[i] - prev.position[i], 0.5 * (s.velocity[i] + prev.velocity[i]) * dt, 2e-4);
      EXPECT_LE(std::abs(s.velocity[i] - prev.velocity[i]), c.accel * dt + 1e-9);
    }
    EXPECT_NEAR(wrap_pi(s.yaw - prev.yaw), 0.5 * (s.yaw_rate + prev.yaw_rate) * dt, 2e-4);
    prev = s;
  }
  EXPECT_GT(traj.lap_duration(), 0.0);
}

TEST(Leader, StillBeforeTakeoffAndHashDetectsChange) {
  auto c = mission();
  EXPECT_EQ(LeaderTrajectory(c).sample(-5.0).velocity[2], 0.0);
  const auto before = mission_hash(c);
  c.waypoints[0][0] += 1.0;
  EXPECT_NE(before, mission_hash(c));
}

TEST(Fusion, RejectsFaultyLeader) {
  const auto r = fuse({sample(1, 10.0), sample(2, 10.2), sample(3, 20.0), sample(4, 9.8)}, 100.0, config());
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.rejected, 1);
  EXPECT_NEAR(r.state.position[0], 10.0, 1e-9);
}

TEST(Fusion, RejectsOwnLeaderWhenItIsFaulty) {
  const auto r = fuse({sample(1, 20.0), sample(2, 10.0), sample(3, 10.0)}, 100.0, config());
  EXPECT_FALSE(r.own_used);
  EXPECT_NEAR(r.state.position[0], 10.0, 1e-9);
}

TEST(Fusion, WorksWithoutOwnLeader) {
  const auto r = fuse({sample(1, 99.0, 90.0), sample(2, 10.0), sample(3, 10.0)}, 100.0, config());
  ASSERT_TRUE(r.valid);
  EXPECT_FALSE(r.own_used);
  EXPECT_EQ(r.used, 2);
}

TEST(Fusion, TwoDisagreeingFallBackToOwn) {
  const auto r = fuse({sample(1, 0.0), sample(2, 10.0)}, 100.0, config());
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.used, 1);
  EXPECT_NEAR(r.state.position[0], 0.0, 1e-9);
}

TEST(Fusion, CompensatesDelay) {
  auto late = sample(2, 10.0, 99.8);
  late.state.velocity = {5.0, 0.0, 0.0};
  const auto r = fuse({late}, 100.0, config());
  EXPECT_NEAR(r.state.position[0], 11.0, 1e-9);
}

TEST(Fusion, YawWrapsCorrectly) {
  auto a = sample(1, 0.0), b = sample(2, 0.0);
  a.state.yaw = 3.10;
  b.state.yaw = -3.10;
  const auto r = fuse({a, b}, 100.0, config());
  EXPECT_EQ(r.used, 2);
  EXPECT_GT(std::abs(r.state.yaw), 3.1);
}

TEST(Fusion, IgnoresStaleAndOtherMission) {
  auto other = sample(2, 0.0);
  other.mission_hash = 8;
  EXPECT_FALSE(fuse({sample(1, 0.0, 99.0), other}, 100.0, config()).valid);
}

TEST(Leader, LapsRepeatForeverAndCloseAtTheStartState) {
  auto c = mission();
  c.waypoints.pop_back();   // even if the last point is not home the lap must close by returning home
  LeaderTrajectory traj(c);
  const double start = traj.lap_start(), lap = traj.lap_duration();
  ASSERT_GT(lap, 0.0);
  for (int k = 0; k < 4; ++k) {
    const auto begin = traj.sample(start + k * lap);
    EXPECT_NEAR(begin.position[0], 0.0, 1e-6) << "tur " << k;
    EXPECT_NEAR(begin.position[1], 0.0, 1e-6);
    EXPECT_NEAR(begin.position[2], -c.takeoff_alt, 1e-6);
    EXPECT_NEAR(begin.yaw, 0.0, 1e-6);
    EXPECT_NEAR(begin.velocity[0], 0.0, 1e-9);
    const auto mid = traj.sample(start + k * lap + 0.37 * lap), first = traj.sample(start + 0.37 * lap);
    EXPECT_NEAR(mid.position[0], first.position[0], 1e-6);   // every lap follows the same path
    EXPECT_NEAR(mid.position[1], first.position[1], 1e-6);
  }
  EXPECT_NEAR(traj.sample(1e6).position[2], -c.takeoff_alt, 25.0);   // a valid state long afterwards too
}

// ---- swarm VL: only members seated in their slot are the reference ----
namespace {
LeaderSample vl(uint8_t id, double north, bool swarm) {
  auto s = sample(id, north);
  s.swarm = swarm;
  return s;
}
}  // namespace

TEST(SwarmLeader, NonMembersDoNotPolluteTheReference) {
  auto cfg = config();
  cfg.own_id = 5;   // joining drone: its own VL is off by 12 m
  const auto r = fuse({vl(1, 10.0, true), vl(2, 10.1, true), vl(3, 9.9, true), vl(5, 22.0, false)}, 100.0, cfg);
  ASSERT_TRUE(r.valid);
  EXPECT_TRUE(r.swarm_source);
  EXPECT_FALSE(r.own_used);
  EXPECT_EQ(r.used, 3);
  EXPECT_NEAR(r.state.position[0], 10.0, 0.01);
}

TEST(SwarmLeader, OwnLeaderJoinsOnceItIsAMember) {
  auto cfg = config();
  cfg.own_id = 5;
  const auto r = fuse({vl(1, 10.0, true), vl(2, 10.0, true), vl(5, 10.0, true)}, 100.0, cfg);
  EXPECT_TRUE(r.own_used);
  EXPECT_EQ(r.used, 3);
}

TEST(SwarmLeader, FallsBackToAnyLeaderWhenNoSwarmLeaderExists) {
  auto cfg = config();
  const auto r = fuse({vl(1, 10.0, false), vl(2, 10.0, false)}, 100.0, cfg);
  ASSERT_TRUE(r.valid);
  EXPECT_FALSE(r.swarm_source);
  EXPECT_EQ(r.used, 2);
}

TEST(SwarmLeader, TwoDisagreeingSwarmLeadersStillGiveAReferenceForNonMember) {
  auto cfg = config();
  cfg.own_id = 5;
  const auto r = fuse({vl(1, 0.0, true), vl(2, 10.0, true)}, 100.0, cfg);   // its own VL is not a candidate
  ASSERT_TRUE(r.valid);
  EXPECT_EQ(r.used, 1);
}

#include "swarm/teleop.hpp"

TEST(Teleop, ReferenceExtrapolatesThenStopsSmoothly) {
  swarm::LeaderState ref;
  ref.position = {10.0, 0.0, -20.0};
  ref.velocity = {4.0, 0.0, 0.0};
  ref.acceleration = {1.0, 0.0, 0.0};
  ref.yaw = 0.5;
  ref.yaw_rate = 0.2;
  const auto fresh = swarm::from_reference(ref, 0.2);
  EXPECT_NEAR(fresh.position[0], 10.0 + 4.0 * 0.2 + 0.5 * 1.0 * 0.04, 1e-9);
  EXPECT_NEAR(fresh.velocity[0], 4.2, 1e-9);
  EXPECT_NEAR(fresh.acceleration[0], 1.0, 1e-9);
  // position and speed are continuous at 0.3 s
  const auto a = swarm::from_reference(ref, swarm::kTeleopFresh - 1e-6);
  const auto b = swarm::from_reference(ref, swarm::kTeleopFresh + 1e-6);
  EXPECT_NEAR(a.position[0], b.position[0], 1e-4);
  EXPECT_NEAR(a.velocity[0], b.velocity[0], 1e-4);
  double previous = 1e9, last_x = 0.0;
  for (double age = 0.3; age < 1.5; age += 0.05) {
    const auto s = swarm::from_reference(ref, age);
    EXPECT_LE(s.velocity[0], previous + 1e-9);   // speed only decreases
    EXPECT_GE(s.position[0], last_x - 1e-9);     // never moves backwards
    previous = s.velocity[0];
    last_x = s.position[0];
  }
  const double v_end = 4.0 + 1.0 * 0.3;
  const auto stopped = swarm::from_reference(ref, 10.0);
  EXPECT_NEAR(stopped.velocity[0], 0.0, 1e-9);
  EXPECT_NEAR(stopped.position[0], 10.0 + 4.0 * 0.3 + 0.5 * 0.09 + v_end * 0.5, 1e-9);
  EXPECT_NEAR(stopped.yaw, 0.5 + 0.2 * 0.8, 1e-9);
}

#include <gtest/gtest.h>

#include "swarm/failsafe.hpp"

using swarm::Action;
using swarm::EnvState;
using swarm::Failsafe;
using swarm::Observation;
using swarm::Policy;

namespace {
const Policy & policy() {
  static const Policy p;
  return p;
}
}  // namespace

TEST(Policy, IndexRoundTrip) {
  for (int i = 0; i < Policy::kStates; ++i) {EXPECT_EQ(Policy::index(Policy::from_index(i)), i);}
}

TEST(Policy, NominalContinues) {
  EXPECT_EQ(policy().act({2, 2, 0, 0, 0}, Action::CONTINUE), Action::CONTINUE);
  EXPECT_EQ(policy().act({1, 2, 0, 0, 0}, Action::CONTINUE), Action::CONTINUE);   // a single VL must be enough
  EXPECT_EQ(policy().act({2, 1, 0, 0, 0}, Action::CONTINUE), Action::CONTINUE);   // one neighbour silent: must continue
}

TEST(Policy, BlindGoesToOwnLayerThenHome) {
  EXPECT_EQ(policy().act({2, 0, 0, 0, 0}, Action::CONTINUE), Action::LAYER);
  EXPECT_EQ(policy().act({2, 0, 0, 0, 1}, Action::LAYER), Action::HOME);
}

TEST(Policy, LeaderLostHoldsThenHome) {
  EXPECT_EQ(policy().act({0, 2, 0, 0, 0}, Action::CONTINUE), Action::HOLD);
  EXPECT_EQ(policy().act({0, 2, 0, 0, 1}, Action::HOLD), Action::HOME);
}

TEST(Policy, LowBatteryGoesHome) {
  EXPECT_EQ(policy().act({2, 2, 1, 0, 0}, Action::CONTINUE), Action::HOME);
  EXPECT_EQ(policy().act({2, 2, 2, 0, 0}, Action::CONTINUE), Action::HOME);
}

TEST(Policy, BadGpsLandsEverywhere) {
  for (int i = 0; i < Policy::kStates; ++i) {
    const EnvState s = Policy::from_index(i);
    if (s.gps != 1) {continue;}
    for (const auto prev : {Action::CONTINUE, Action::LAYER, Action::HOLD}) {
      EXPECT_EQ(policy().act(s, prev), Action::LAND) << "state " << i;
    }
  }
}

TEST(Policy, NeverContinuesWhenUnsafe) {
  for (int i = 0; i < Policy::kStates; ++i) {
    const EnvState s = Policy::from_index(i);
    const bool unsafe = s.leader == 0 || s.link == 0 || s.battery > 0 || s.gps == 1;
    if (unsafe) {EXPECT_NE(policy().act(s, Action::CONTINUE), Action::CONTINUE) << "state " << i;}
  }
}

TEST(Failsafe, ShortGlitchIsIgnored) {
  Failsafe fs;
  Observation ok;
  Observation blind;
  blind.link = 0;
  double t = 0.0;
  for (; t < 5.0; t += 0.1) {fs.update(ok, t);}
  for (double end = t + 1.0; t < end; t += 0.1) {fs.update(blind, t);}   // 1 s < debounce
  for (double end = t + 5.0; t < end; t += 0.1) {EXPECT_EQ(fs.update(ok, t), Action::CONTINUE);}
}

TEST(Failsafe, LinkLossLayerThenHomeAfterThirtySeconds) {
  Failsafe fs;
  Observation blind;
  blind.link = 0;
  double t = 0.0;
  for (; t < 5.0; t += 0.1) {fs.update(Observation{}, t);}
  const double cut = t;
  Action first_layer = Action::CONTINUE;
  double layer_at = -1.0, home_at = -1.0;
  for (; t < cut + 90.0; t += 0.1) {
    const Action a = fs.update(blind, t);
    if (a == Action::LAYER && layer_at < 0.0) {layer_at = t - cut;}
    if (a == Action::HOME && home_at < 0.0) {home_at = t - cut;}
    (void)first_layer;
  }
  EXPECT_GT(layer_at, 1.5);
  EXPECT_LT(layer_at, 3.5);
  EXPECT_GT(home_at, 60.0);
  EXPECT_LT(home_at, 66.0);
}

TEST(Failsafe, RecoveryReturnsToContinueBeforeHome) {
  Failsafe fs;
  Observation blind;
  blind.link = 0;
  double t = 0.0;
  for (; t < 5.0; t += 0.1) {fs.update(Observation{}, t);}
  for (double end = t + 10.0; t < end; t += 0.1) {fs.update(blind, t);}
  EXPECT_EQ(fs.action(), Action::LAYER);
  for (double end = t + 5.0; t < end; t += 0.1) {fs.update(Observation{}, t);}
  EXPECT_EQ(fs.action(), Action::CONTINUE);
}

TEST(Failsafe, HomeAndLandAreLatched) {
  Failsafe fs;
  Observation low;
  low.battery = 0.30;
  double t = 0.0;
  for (; t < 5.0; t += 0.1) {fs.update(low, t);}
  EXPECT_EQ(fs.action(), Action::HOME);
  for (double end = t + 10.0; t < end; t += 0.1) {fs.update(Observation{}, t);}   // battery "recovered"
  EXPECT_EQ(fs.action(), Action::HOME);
}

TEST(Failsafe, UnknownBatteryIsTreatedAsGood) {
  Failsafe fs;
  double t = 0.0;
  for (; t < 10.0; t += 0.1) {fs.update(Observation{}, t);}
  EXPECT_EQ(fs.action(), Action::CONTINUE);
}

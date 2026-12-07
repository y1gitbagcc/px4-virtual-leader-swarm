#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

#include "swarm/membership.hpp"

using namespace swarm;

namespace {
double distance(const Vec3 & a, const Vec3 & b) {
  return std::sqrt(std::pow(a[0] - b[0], 2) + std::pow(a[1] - b[1], 2) + std::pow(a[2] - b[2], 2));
}
}  // namespace

TEST(Formation, SlotsAreSeparatedAndCentered) {
  for (const auto * name : {"arrow", "line", "square"}) {
    for (size_t n = 1; n <= 8; ++n) {
      const auto slots = formation_offsets(name, n, 10.0);
      double north = 0.0, east = 0.0;
      for (size_t i = 0; i < n; ++i) {
        north += slots[i][0];
        east += slots[i][1];
        for (size_t j = i + 1; j < n; ++j) {EXPECT_GE(distance(slots[i], slots[j]), 10.0 - 1e-9) << name << n;}
      }
      EXPECT_NEAR(north, 0.0, 1e-9);
      EXPECT_NEAR(east, 0.0, 1e-9);
    }
  }
}

TEST(Formation, HungarianMatchesBruteForce) {
  for (int seed = 0; seed < 50; ++seed) {
    const size_t n = 5;
    std::vector<std::vector<double>> cost(n, std::vector<double>(n));
    for (size_t i = 0; i < n; ++i) {
      for (size_t j = 0; j < n; ++j) {cost[i][j] = std::fmod((seed + 1) * 37.0 * (i + 3) * (j + 7) + 11.0 * j * j, 101.0);}
    }
    std::vector<size_t> p(n);
    std::iota(p.begin(), p.end(), 0);
    double best = 1e18;
    do {
      double sum = 0.0;
      for (size_t i = 0; i < n; ++i) {sum += cost[i][p[i]];}
      best = std::min(best, sum);
    } while (std::next_permutation(p.begin(), p.end()));
    const auto chosen = hungarian(cost);
    double sum = 0.0;
    for (size_t i = 0; i < n; ++i) {sum += cost[i][chosen[i]];}
    EXPECT_NEAR(sum, best, 1e-9);
  }
}

TEST(Membership, TransitionsKeepSeparation) {
  std::map<uint8_t, Vec3> from{{1, {0, -12, 0}}, {2, {0, -4, 0}}, {3, {0, 4, 0}}, {4, {0, 12, 0}}};
  std::map<uint8_t, SlotTracker> trackers;
  for (const auto & [id, p] : from) {
    trackers.emplace(id, SlotTracker(12.0));
    trackers.at(id).reset(p);
  }
  double minimum = 1e9, t = 0.0;
  for (const auto * name : {"square", "arrow", "line", "square"}) {
    const auto table = make_table(1, 1, t, name, from, 10.0);
    for (const auto & [id, goal] : table.goals) {trackers.at(id).move_to(goal, t);}
    for (const double end = t + 14.0; t < end; t += 0.05) {
      for (uint8_t i = 1; i <= 4; ++i) {
        for (uint8_t j = i + 1; j <= 4; ++j) {
          minimum = std::min(minimum, distance(trackers.at(i).sample(t).position, trackers.at(j).sample(t).position));
        }
      }
    }
    from = table.goals;
  }
  EXPECT_GE(minimum, 5.0);
}

TEST(Membership, SilentDroneKeepsSlotButSoloIsRemoved) {
  Table table;
  table.goals = {{1, {}}, {2, {}}, {3, {}}};
  EXPECT_EQ(desired_ids(table, {}, {}), (std::set<uint8_t>{1, 2, 3}));    // even if 3 is silent
  EXPECT_EQ(desired_ids(table, {5}, {2}), (std::set<uint8_t>{1, 3, 5}));
}

TEST(Membership, TableOrderIsTotalAndAgnosticToArrivalOrder) {
  // Different proposals at the same version: EVERYONE must pick the same winner in whatever order they arrive
  std::map<uint8_t, Vec3> from{{1, {0, -4, 0}}, {2, {0, 4, 0}}};
  const auto base = make_table(1, 1, 24.0, "square", from, 10.0);
  std::vector<Table> proposals;
  proposals.push_back(make_table(2, 1, 50.0, "arrow", from, 10.0));
  proposals.push_back(make_table(2, 2, 50.5, "arrow", from, 10.0));       // same content, later time
  proposals.push_back(make_table(2, 3, 50.0, "line", from, 10.0));    // different content
  proposals.push_back(make_table(2, 4, 50.0, "arrow", {{1, {0, -4, 0}}, {2, {0, 4, 0}}, {3, {0, 9, 0}}}, 10.0));
  std::vector<size_t> order(proposals.size());
  std::iota(order.begin(), order.end(), 0);
  uint32_t winner_hash = 0;
  double winner_apply = 0.0;
  bool first = true;
  do {
    Table table = base;
    for (const auto i : order) {if (newer(proposals[i], table)) {table = proposals[i];}}
    EXPECT_EQ(table.version, 2u);
    if (first) {winner_hash = content_hash(table); winner_apply = table.apply_time; first = false;}
    EXPECT_EQ(content_hash(table), winner_hash);
    EXPECT_EQ(table.apply_time, winner_apply);
  } while (std::next_permutation(order.begin(), order.end()));
  EXPECT_FALSE(newer(proposals[0], proposals[0]));   // not newer than itself
}

TEST(Membership, ProposalIsIdenticalOnEveryReplica) {
  std::map<uint8_t, Vec3> from{{1, {0, -12, 0}}, {2, {0, -4, 0}}, {3, {0, 4, 0}}, {4, {0, 12, 0}}};
  const Table current = make_table(1, 1, 24.0, "square", from, 10.0);
  ProposalInput in;
  in.current = &current;
  in.joining = {5};
  in.join_offsets = {{5, {-30.0, 14.5, 0.0}}};
  in.formation = "square";
  in.now = 60.0;
  std::optional<Table> reference;
  for (uint8_t replica = 1; replica <= 6; ++replica) {   // every drone computes with the same input
    in.proposer = replica;
    const auto p = propose(in);
    ASSERT_TRUE(p.has_value());
    EXPECT_EQ(p->version, 2u);
    EXPECT_EQ(p->goals.size(), 5u);
    if (!reference) {reference = p;}
    EXPECT_EQ(content_hash(*p), content_hash(*reference));
    EXPECT_EQ(p->apply_time, reference->apply_time);
    EXPECT_FALSE(newer(*p, *reference) || newer(*reference, *p));   // no conflict: all equivalent
  }
}

TEST(Membership, ProposalWaitsForRunningTransitionAndNeedsAChange) {
  std::map<uint8_t, Vec3> from{{1, {0, -4, 0}}, {2, {0, 4, 0}}};
  const Table current = make_table(3, 1, 100.0, "arrow", from, 10.0);
  ProposalInput in;
  in.current = &current;
  in.formation = "arrow";
  in.joining = {7};
  in.now = 105.0;                                    // transition (100..112) in progress
  EXPECT_FALSE(propose(in).has_value());
  in.now = 111.0;                                    // transition about to end (+2 s lead time)
  EXPECT_TRUE(propose(in).has_value());
  in.joining = {};
  EXPECT_FALSE(propose(in).has_value());             // no change
  in.formation = "line";
  EXPECT_TRUE(propose(in).has_value());
}

TEST(Membership, ProposalDropsSoloAndKeepsSilentDrones) {
  std::map<uint8_t, Vec3> from{{1, {0, -4, 0}}, {2, {0, 4, 0}}, {3, {0, 12, 0}}};
  const Table current = make_table(1, 1, 24.0, "square", from, 10.0);
  ProposalInput in;
  in.current = &current;
  in.formation = "square";
  in.now = 60.0;
  in.solo = {2};                                      // 3 silent: its slot is kept
  const auto p = propose(in);
  ASSERT_TRUE(p.has_value());
  EXPECT_EQ(p->goals.size(), 2u);
  EXPECT_TRUE(p->goals.count(1) && p->goals.count(3));
}

TEST(Membership, SlotVelocityMatchesPosition) {
  SlotTracker tracker(5.0);
  tracker.reset({0, -4, 0});
  tracker.move_to({0, 6, 0}, 1.0);
  for (double t = 0.0; t < 8.0; t += 0.1) {
    const double h = 1e-4;
    const double numeric = (tracker.sample(t + h).position[1] - tracker.sample(t - h).position[1]) / (2 * h);
    EXPECT_NEAR(tracker.sample(t).velocity[1], numeric, 1e-3);
  }
}

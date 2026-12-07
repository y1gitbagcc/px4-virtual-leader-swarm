// Crude model: the velocity command is tracked with a 0.5 s delay, neighbour data is 0.2 s old. Not a real flight.
#include <gtest/gtest.h>

#include <algorithm>

#include <cmath>
#include <cstdio>
#include <deque>
#include <random>
#include <vector>

#include "swarm/avoidance.hpp"
#include "swarm/follower.hpp"
#include "swarm/homing.hpp"

using namespace swarm;

namespace {

struct Run { double minimum; double final_error; bool activated; double h{0.0}; double dz{0.0}; };

// Each drone follows a slot sliding linearly from start to goal, both within the given time.
Run simulate(const std::vector<Vec3> & start, const std::vector<Vec3> & goal, double move_time,
  bool avoid, const Vec3 & cruise = {}, double offset_t = 0.0)
{
  const size_t n = start.size();
  const double dt = 0.02, tau = 0.5, delay = 0.2;
  std::vector<Vec3> p = start, v(n, cruise);
  std::vector<Avoidance> avoidance(n, Avoidance(AvoidanceConfig{}));
  std::deque<std::pair<std::vector<Vec3>, std::vector<Vec3>>> history;
  Run run{1e9, 0.0, false};
  for (double t = 0.0; t < move_time + 20.0; t += dt) {
    history.push_back({p, v});
    if (history.size() > static_cast<size_t>(delay / dt)) {history.pop_front();}
    const auto & old = history.front();
    run.final_error = 0.0;
    for (size_t i = 0; i < n; ++i) {
      const double x = std::fmin(1.0, std::fmax(0.0, (t - offset_t) / move_time));
      LeaderState slot;
      slot.velocity = cruise;
      for (int a = 0; a < 3; ++a) {
        slot.position[a] = start[i][a] + (goal[i][a] - start[i][a]) * x + cruise[a] * t;
        if (x > 0.0 && x < 1.0) {slot.velocity[a] += (goal[i][a] - start[i][a]) / move_time;}
      }
      const auto cmd = follow(slot, {}, p[i], FollowerConfig{});
      Vec3 wanted = cmd.velocity;
      if (avoid) {
        std::vector<Neighbor> near;
        for (size_t j = 0; j < n; ++j) {
          if (j == i) {continue;}
          Neighbor other{static_cast<uint8_t>(j + 1), old.first[j], old.second[j]};
          for (int a = 0; a < 3; ++a) {other.position[a] += other.velocity[a] * delay;}
          near.push_back(other);
        }
        const auto r = avoidance[i].apply(
          static_cast<uint8_t>(i + 1), p[i], v[i], wanted, slot.position[2], near);
        wanted = r.velocity;
        run.activated = run.activated || r.active;
      }
      for (int a = 0; a < 3; ++a) {v[i][a] += (wanted[a] - v[i][a]) / tau * dt;}
      run.final_error = std::fmax(run.final_error, cmd.slot_error);
    }
    for (size_t i = 0; i < n; ++i) {
      for (int a = 0; a < 3; ++a) {p[i][a] += v[i][a] * dt;}
    }
    for (size_t i = 0; i < n; ++i) {
      for (size_t j = i + 1; j < n; ++j) {
        const double h = std::hypot(p[i][0] - p[j][0], p[i][1] - p[j][1]);
        const double dz = std::abs(p[i][2] - p[j][2]);
        if (std::hypot(h, dz) < run.minimum) {run.minimum = std::hypot(h, dz); run.h = h; run.dz = dz;}
      }
    }
  }
  return run;
}

void check(const char * name, const std::vector<Vec3> & start, const std::vector<Vec3> & goal,
  double move_time, const Vec3 & cruise = {})
{
  const auto off = simulate(start, goal, move_time, false, cruise);
  const auto on = simulate(start, goal, move_time, true, cruise);
  std::printf("%-14s closest without avoidance %.2f m, with %.2f m, final slot error %.2f m\n",
    name, off.minimum, on.minimum, on.final_error);
  EXPECT_LT(off.minimum, 4.0) << "scenario produces no conflict";
  EXPECT_GE(on.minimum, 4.0);
  EXPECT_LT(on.final_error, 2.0) << "did not return to the slot after avoiding";
}

}  // namespace

TEST(Avoidance, HeadOnSlow) {
  check("head-on", {{0, 0, -20}, {20, 0, -20}}, {{20, 0, -20}, {0, 0, -20}}, 10.0);
}

TEST(Avoidance, HeadOnFast) {
  check("fast head-on", {{0, 0, -20}, {40, 0, -20}}, {{40, 0, -20}, {0, 0, -20}}, 7.0);
}

TEST(Avoidance, Crossing) {
  check("right angle", {{-15, 0, -20}, {0, -15, -20}}, {{15, 0, -20}, {0, 15, -20}}, 8.0);
}

TEST(Avoidance, FourWaySwap) {
  check("four-way swap",
    {{10, 10, -20}, {-10, -10, -20}, {10, -10, -20}, {-10, 10, -20}},
    {{-10, -10, -20}, {10, 10, -20}, {-10, 10, -20}, {10, -10, -20}}, 12.0);
}

TEST(Avoidance, SwapWhileCruising) {
  check("swap cruising", {{0, -5, -20}, {0, 5, -20}}, {{0, 5, -20}, {0, -5, -20}}, 8.0, {4.0, 0.0, 0.0});
}

TEST(Avoidance, SilentInNormalFormation) {
  const std::vector<Vec3> square{{5, -5, -20}, {5, 5, -20}, {-5, -5, -20}, {-5, 5, -20}};
  const auto r = simulate(square, square, 10.0, true, {4.0, 0.0, 0.0});
  EXPECT_FALSE(r.activated);
}

TEST(Avoidance, DoesNotPushBelowMinimumAltitude) {
  Avoidance a{AvoidanceConfig{}};
  const auto r = a.apply(2, {0, 0, -8}, {}, {}, -8.0, {{1, {3, 0, -8}, {}}});
  EXPECT_GE(r.altitude_shift, 0.0);
}

// Random swaps: 2-6 drones, points on a 10 m grid are shuffled, everyone crosses at the same time.
TEST(Avoidance, RandomPermutations) {
  std::mt19937 rng(1);
  double worst = 1e9, worst_error = 0.0;
  int below = 0;
  const int trials = 500;
  for (int k = 0; k < trials; ++k) {
    const size_t n = 2 + rng() % 5;
    std::vector<Vec3> start;
    for (size_t i = 0; i < n; ++i) {
      start.push_back({10.0 * static_cast<double>(i / 3), 10.0 * static_cast<double>(i % 3), -25.0});
    }
    auto goal = start;
    std::shuffle(goal.begin(), goal.end(), rng);
    const double move = 6.0 + static_cast<double>(rng() % 100) / 10.0;
    const auto r = simulate(start, goal, move, true);
    worst = std::fmin(worst, r.minimum);
    worst_error = std::fmax(worst_error, r.final_error);
    if (r.minimum < 4.0) {
      ++below;
      std::printf("  n=%zu duration=%.1f closest=%.2f horizontal=%.2f vertical=%.2f\n", n, move, r.minimum, r.h, r.dz);
    }
  }
  std::printf("%d random swaps: closest %.2f m, %d went below 4 m, largest final error %.2f m\n",
    trials, worst, below, worst_error);
  EXPECT_EQ(below, 0);
}

TEST(Avoidance, ClimbColumn) {
  const Vec3 ground{0, 0, 0};
  EXPECT_FALSE(column_clear(ground, {{1, {3, 0, -20}, {}}}, 10.0, 10.0));        // directly above
  EXPECT_FALSE(column_clear(ground, {{1, {-30, 0, -20}, {4, 0, 0}}}, 10.0, 10.0));  // approaching
  EXPECT_TRUE(column_clear(ground, {{1, {15, 0, -20}, {4, 0, 0}}}, 10.0, 10.0));    // moving away
  EXPECT_TRUE(column_clear(ground, {{1, {3, 0, 0}, {}}}, 10.0, 10.0));             // on the ground next to it
}

// Deadlock seen in SITL: once the conflict has started and the neighbour descends the altitude split must still end.
TEST(Avoidance, ReleasesWhenNeighborIsFarBelow) {
  Avoidance a{AvoidanceConfig{}};
  EXPECT_NE(a.apply(3, {0, 0, -40}, {}, {}, -40.0, {{1, {3, 0, -40}, {}}}).altitude_shift, 0.0);
  const auto r = a.apply(3, {0, 0, -37.5}, {}, {}, -40.0, {{1, {3, 0, 0}, {}}});
  EXPECT_EQ(r.altitude_shift, 0.0);
  EXPECT_FALSE(r.active);
}

// Return home: from the formation slots to the ID layers, from there to the mixed home points.
TEST(Avoidance, HomeReturnNeverDeadlocks) {
  std::mt19937 rng(7);
  const double dt = 0.05, tau = 0.5, delay = 0.2;
  int stuck = 0, below = 0;
  const int trials = 300;
  for (int k = 0; k < trials; ++k) {
    const size_t n = 2 + rng() % 5;
    std::vector<Vec3> p, home;
    for (size_t i = 0; i < n; ++i) {
      p.push_back({10.0 * static_cast<double>(i / 3), 10.0 * static_cast<double>(i % 3), -20.0});
      home.push_back({0.0, 8.0 * static_cast<double>(i) - 16.0, 0.0});
    }
    std::shuffle(home.begin(), home.end(), rng);
    std::vector<Vec3> v(n);
    std::vector<HomeReturn> back;
    std::vector<Avoidance> avoidance(n, Avoidance(AvoidanceConfig{}));
    for (size_t i = 0; i < n; ++i) {back.emplace_back(p[i], home[i], -(28.0 + 6.0 * static_cast<double>(i)));}
    std::vector<bool> done(n, false);
    std::deque<std::pair<std::vector<Vec3>, std::vector<Vec3>>> history;
    double minimum = 1e9;
    for (double t = 0.0; t < 120.0; t += dt) {
      history.push_back({p, v});
      if (history.size() > static_cast<size_t>(delay / dt)) {history.pop_front();}
      for (size_t i = 0; i < n; ++i) {
        std::vector<Neighbor> near;
        for (size_t j = 0; j < n; ++j) {
          if (j != i) {near.push_back({static_cast<uint8_t>(j + 1), history.front().first[j], history.front().second[j]});}
        }
        const auto goal = back[i].goal(p[i]);
        const auto r = avoidance[i].apply(
          static_cast<uint8_t>(i + 1), p[i], v[i], go_to(goal, p[i], 4.0), back[i].down(), near, false);
        for (int a = 0; a < 3; ++a) {v[i][a] += ((done[i] ? 0.0 : r.velocity[a]) - v[i][a]) / tau * dt;}
        done[i] = done[i] || back[i].arrived(p[i], v[i]);
      }
      for (size_t i = 0; i < n; ++i) {
        for (int a = 0; a < 3; ++a) {p[i][a] += v[i][a] * dt;}
        for (size_t j = i + 1; j < n; ++j) {
          minimum = std::fmin(minimum, std::hypot(std::hypot(p[i][0] - p[j][0], p[i][1] - p[j][1]), p[i][2] - p[j][2]));
        }
      }
    }
    if (std::count(done.begin(), done.end(), true) != static_cast<long>(n)) {
      ++stuck;
    }
    if (minimum < 4.0) {++below;}
  }
  std::printf("%d random returns home: %d stuck, %d went below 4 m\n", trials, stuck, below);
  EXPECT_EQ(stuck, 0);
  EXPECT_EQ(below, 0);
}

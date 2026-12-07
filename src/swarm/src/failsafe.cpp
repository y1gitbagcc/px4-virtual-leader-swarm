#include "swarm/failsafe.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace swarm {

namespace {

constexpr int kLeader = 3, kLink = 3, kBattery = 3, kGps = 2, kLong = 2;
constexpr int kActions = 5, kLive = 3;   // CONTINUE, LAYER, HOLD live on; HOME, LAND are terminal

// Step reward (1 step = 1 s). Terminal actions carry a one-off cost.
double reward(const EnvState & s, Action a) {
  const double lost = s.leader == 0, single = s.leader == 1;
  const double no_link = s.link == 0, some_link = s.link == 1;
  const double low = s.battery == 1, critical = s.battery == 2, gps_bad = s.gps == 1;
  const double drift = s.long_degraded;
  switch (a) {
    case Action::CONTINUE:
      return 1.0 - 5.0 * no_link - 0.2 * some_link - 0.3 * single - 10.0 * lost - 1.5 * low -
             8.0 * critical - 12.0 * gps_bad;
    case Action::LAYER:
      return 0.3 - 0.2 * no_link - 0.1 * some_link - 10.0 * lost - 1.5 * low - 8.0 * critical -
             12.0 * gps_bad - 3.0 * drift;
    case Action::HOLD:
      return -0.6 * no_link - 0.2 * lost - 1.5 * low - 8.0 * critical - 6.0 * gps_bad - 3.0 * drift;
    case Action::HOME:
      return -6.0 - 40.0 * gps_bad;
    case Action::LAND:
      return -25.0 + 15.0 * critical + 15.0 * gps_bad;
  }
  return 0.0;
}

// Transition probability of one variable on its own: p[from][to]
using Row = std::array<double, 3>;
const std::array<Row, 3> kLeaderMove{Row{0.95, 0.05, 0.0}, Row{0.005, 0.945, 0.05}, Row{0.0, 0.01, 0.99}};
const std::array<Row, 3> kLinkMove{Row{0.92, 0.08, 0.0}, Row{0.03, 0.89, 0.08}, Row{0.0, 0.01, 0.99}};
const std::array<Row, 3> kBatteryMove{Row{0.99, 0.0, 0.0}, Row{0.0, 0.99, 0.0}, Row{0.0, 0.0, 1.0}};

}  // namespace

const char * action_name(Action a) {
  static const char * names[] = {"DEVAM", "KATMAN", "BEKLE", "EVE", "INIS"};
  return names[static_cast<int>(a)];
}

int Policy::index(const EnvState & s) {
  return (((s.leader * kLink + s.link) * kBattery + s.battery) * kGps + s.gps) * kLong + s.long_degraded;
}

EnvState Policy::from_index(int i) {
  EnvState s;
  s.long_degraded = i % kLong; i /= kLong;
  s.gps = i % kGps; i /= kGps;
  s.battery = i % kBattery; i /= kBattery;
  s.link = i % kLink; i /= kLink;
  s.leader = i;
  return s;
}

Policy::Policy(const FailsafeConfig & cfg) {
  // Transition matrix: leader, link, battery, gps are independent; the "long degraded" flag depends on them.
  // Battery drop and GPS failure are modelled with constant probabilities.
  const double battery_drop[2] = {0.004, 0.01};   // good->low, low->critical
  const double gps_fail = 0.003, gps_recover = 0.05, long_rate = 1.0 / cfg.long_after;
  std::vector<std::vector<double>> T(kStates, std::vector<double>(kStates, 0.0));
  for (int i = 0; i < kStates; ++i) {
    const EnvState s = from_index(i);
    for (int l = 0; l < kLeader; ++l) {
      for (int k = 0; k < kLink; ++k) {
        for (int b = 0; b < kBattery; ++b) {
          for (int g = 0; g < kGps; ++g) {
            double p = kLeaderMove[s.leader][l] * kLinkMove[s.link][k];
            if (s.battery == 0) {p *= b == 0 ? 1.0 - battery_drop[0] : b == 1 ? battery_drop[0] : 0.0;}
            else if (s.battery == 1) {p *= b == 1 ? 1.0 - battery_drop[1] : b == 2 ? battery_drop[1] : 0.0;}
            else {p *= b == 2 ? 1.0 : 0.0;}
            if (s.gps == 0) {p *= g == 0 ? 1.0 - gps_fail : gps_fail;}
            else {p *= g == 1 ? 1.0 - gps_recover : gps_recover;}
            if (p == 0.0) {continue;}
            const bool degraded = l == 0 || k == 0;
            for (int d = 0; d < kLong; ++d) {
              double q;
              if (!degraded) {q = d == 0 ? 1.0 : 0.0;}
              else if (s.long_degraded) {q = d == 1 ? 1.0 : 0.0;}
              else {q = d == 1 ? long_rate : 1.0 - long_rate;}
              T[i][index({l, k, b, g, d})] += p * q;
            }
          }
        }
      }
    }
  }

  for (auto & row : value_) {row.fill(0.0);}
  constexpr double kSwitchCost = 0.5;
  for (int iter = 0; iter < 3000; ++iter) {
    double change = 0.0;
    std::array<std::array<double, 3>, kStates> next{};
    for (int i = 0; i < kStates; ++i) {
      const EnvState s = from_index(i);
      std::array<double, kLive> expected{};
      for (int a = 0; a < kLive; ++a) {
        for (int j = 0; j < kStates; ++j) {expected[a] += T[i][j] * value_[j][a];}
      }
      for (int prev = 0; prev < kLive; ++prev) {
        double best = -1e18;
        Action best_action = Action::CONTINUE;
        for (int a = 0; a < kActions; ++a) {
          double q = reward(s, static_cast<Action>(a));
          if (a < kLive) {q += cfg.gamma * expected[a] - (a == prev ? 0.0 : kSwitchCost);}
          if (q > best + 1e-12) {best = q; best_action = static_cast<Action>(a);}
        }
        next[i][prev] = best;
        policy_[i][prev] = best_action;
        change = std::max(change, std::abs(best - value_[i][prev]));
      }
    }
    value_ = next;
    if (change < 1e-7) {break;}
  }
}

Action Policy::act(const EnvState & s, Action previous) const {
  return policy_[index(s)][std::min(static_cast<int>(previous), kLive - 1)];
}

double Policy::value(const EnvState & s, Action previous) const {
  return value_[index(s)][std::min(static_cast<int>(previous), kLive - 1)];
}

Failsafe::Failsafe(const FailsafeConfig & cfg) : cfg_(cfg), policy_(cfg) {}

void Failsafe::debounce(int & level, int & candidate, double & since, int observed, double now) const {
  if (observed == level) {
    candidate = level;
    since = now;
  } else if (observed != candidate) {
    candidate = observed;
    since = now;
  } else if (now - since >= cfg_.debounce) {
    level = observed;
  }
}

Action Failsafe::update(const Observation & obs, double now) {
  if (action_ == Action::HOME || action_ == Action::LAND) {return action_;}   // not reversible
  int battery = 0;
  if (obs.battery >= 0.0) {battery = obs.battery < cfg_.battery_critical ? 2 : obs.battery < cfg_.battery_low ? 1 : 0;}
  if (!started_) {
    started_ = true;
    since_.fill(now);
  }
  debounce(state_.leader, candidate_[0], since_[0], std::clamp(obs.leader, 0, 2), now);
  debounce(state_.link, candidate_[1], since_[1], std::clamp(obs.link, 0, 2), now);
  debounce(state_.battery, candidate_[2], since_[2], battery, now);
  debounce(state_.gps, candidate_[3], since_[3], obs.gps_ok ? 0 : 1, now);
  if (state_.leader == 0 || state_.link == 0) {
    if (degraded_since_ < 0.0) {degraded_since_ = now;}
    state_.long_degraded = now - degraded_since_ >= cfg_.long_after ? 1 : 0;
  } else {
    degraded_since_ = -1.0;
    state_.long_degraded = 0;
  }
  action_ = policy_.act(state_, action_);
  return action_;
}

}  // namespace swarm

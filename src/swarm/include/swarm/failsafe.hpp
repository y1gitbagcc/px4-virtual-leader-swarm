#pragma once
// Failure/degradation policy: an MDP (state x action) solved by value iteration; the drone reads it from a table.
// Every drone computes its own policy itself; no agreement with other drones is needed.
#include <array>
#include <cstdint>

namespace swarm {

enum class Action : uint8_t {CONTINUE = 0, LAYER = 1, HOLD = 2, HOME = 3, LAND = 4};
const char * action_name(Action a);

// Measured (non-discrete) inputs
struct Observation {
  int leader{2};         // 0 none, 1 only a single VL, 2 several VLs
  int link{2};           // 0 no neighbour visible, 1 some, 2 all (or no neighbour known)
  double battery{-1.0};  // 0..1; negative = unknown (counts as good)
  bool gps_ok{true};
};

// Discrete state: leader(3) x link(3) x battery(3) x gps(2) x long_degraded(2) = 108
struct EnvState {
  int leader{2}, link{2}, battery{0}, gps{0}, long_degraded{0};   // gps: 0 good, 1 bad; battery: 0 good, 1 low, 2 critical
  bool operator==(const EnvState & o) const {
    return leader == o.leader && link == o.link && battery == o.battery && gps == o.gps &&
           long_degraded == o.long_degraded;
  }
};

struct FailsafeConfig {
  double debounce{2.0};          // a level does not change before it has been stable this many seconds
  double long_after{60.0};       // seconds of leader/link loss before "long degraded" (slot_release is 30 s: in between a drone can return and rejoin)
  double battery_low{0.40}, battery_critical{0.25};
  double gamma{0.95};            // 1 step = 1 s
};

// Solves the policy: policy(state, previous action) -> action. The previous action can only be CONTINUE/LAYER/HOLD
// (HOME and LAND are not reversible).
class Policy {
public:
  explicit Policy(const FailsafeConfig & cfg = {});
  Action act(const EnvState & s, Action previous) const;
  double value(const EnvState & s, Action previous) const;
  static int index(const EnvState & s);
  static EnvState from_index(int i);
  static constexpr int kStates = 108;

private:
  std::array<std::array<Action, 3>, kStates> policy_{};
  std::array<std::array<double, 3>, kStates> value_{};
};

// Discretises the measurements (with per-level hold times) and returns the policy's action.
class Failsafe {
public:
  explicit Failsafe(const FailsafeConfig & cfg = {});
  Action update(const Observation & obs, double now);
  Action action() const {return action_;}
  const EnvState & state() const {return state_;}

private:
  void debounce(int & level, int & candidate, double & since, int observed, double now) const;
  FailsafeConfig cfg_;
  Policy policy_;
  EnvState state_;
  Action action_{Action::CONTINUE};
  std::array<int, 4> candidate_{2, 2, 0, 0};
  std::array<double, 4> since_{0.0, 0.0, 0.0, 0.0};
  double degraded_since_{-1.0};
  bool started_{false};
};

}  // namespace swarm

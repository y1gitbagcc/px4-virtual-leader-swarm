#pragma once
// Virtual-leader state from a joystick reference: extrapolated with the reference acceleration for 0.3 s, then brakes to a stop in ~1 s and holds.
#include <algorithm>

#include "swarm/leader.hpp"

namespace swarm {

constexpr double kTeleopFresh = 0.3;   // s: the reference is extrapolated with its acceleration up to this age
constexpr double kTeleopStop = 1.0;    // s: duration of the linear braking that follows

// age: time since the reference timestamp.
inline LeaderState from_reference(const LeaderState & ref, double age) {
  age = std::max(age, 0.0);
  const double fresh = std::min(age, kTeleopFresh);
  const double extra = std::clamp(age - kTeleopFresh, 0.0, kTeleopStop);   // time spent in the braking phase
  const double scale = 1.0 - extra / kTeleopStop;                          // 1 -> 0
  // braking distance: v_end * (x - x^2 / 2T)
  const double brake = extra - extra * extra / (2.0 * kTeleopStop);
  LeaderState s;
  for (int i = 0; i < 3; ++i) {
    const double v_end = ref.velocity[i] + ref.acceleration[i] * kTeleopFresh;
    s.position[i] = ref.position[i] + ref.velocity[i] * fresh + 0.5 * ref.acceleration[i] * fresh * fresh;
    s.velocity[i] = ref.velocity[i] + ref.acceleration[i] * fresh;
    if (age > kTeleopFresh) {
      s.position[i] += v_end * brake;
      s.velocity[i] = v_end * scale;
      s.acceleration[i] = extra < kTeleopStop ? -v_end / kTeleopStop : 0.0;
    } else {
      s.acceleration[i] = ref.acceleration[i];
    }
  }
  s.yaw = ref.yaw + ref.yaw_rate * (fresh + brake);
  s.yaw_rate = age > kTeleopFresh ? ref.yaw_rate * scale : ref.yaw_rate;
  return s;
}

}  // namespace swarm

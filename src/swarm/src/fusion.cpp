#include "swarm/fusion.hpp"

#include <algorithm>
#include <cmath>

namespace swarm {
namespace {

double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

struct Candidate {
  LeaderSample sample;
  LeaderState now;
  double weight;
};

}  // namespace

LeaderState extrapolate(const LeaderState & s, double dt) {
  LeaderState out = s;
  for (int i = 0; i < 3; ++i) {
    out.position[i] += s.velocity[i] * dt + 0.5 * s.acceleration[i] * dt * dt;
    out.velocity[i] += s.acceleration[i] * dt;
  }
  out.yaw = wrap_pi(s.yaw + s.yaw_rate * dt);
  return out;
}

FusionResult fuse(const std::vector<LeaderSample> & samples, double now, const FusionConfig & cfg) {
  FusionResult result;

  // 1) drop stale, future-dated and different-mission data, advance the rest to "now"
  std::vector<Candidate> fresh;
  for (const auto & s : samples) {
    const double age = now - s.stamp;
    if (s.mission_hash != cfg.mission_hash || age > cfg.timeout || age < -cfg.future_tolerance) {
      continue;
    }
    const double freshness = std::max(0.05, 1.0 - std::max(0.0, age) / cfg.timeout);
    fresh.push_back(
      {s, extrapolate(s.state, age), freshness * (s.clock_synced ? 1.0 : cfg.unsynced_weight)});
  }
  if (fresh.empty()) {return result;}
  // If there are members seated in their slots the reference is only them
  const bool any_swarm = std::any_of(fresh.begin(), fresh.end(), [](const Candidate & c) {return c.sample.swarm;});
  if (any_swarm) {
    fresh.erase(
      std::remove_if(fresh.begin(), fresh.end(), [](const Candidate & c) {return !c.sample.swarm;}),
      fresh.end());
  }
  result.swarm_source = any_swarm;

  // 2) drop those far from the median. The yaw difference is measured against the first candidate's yaw (for the +-pi wrap).
  Vec3 mid_pos{}, mid_vel{};
  for (int i = 0; i < 3; ++i) {
    std::vector<double> p, v;
    for (const auto & c : fresh) {
      p.push_back(c.now.position[i]);
      v.push_back(c.now.velocity[i]);
    }
    mid_pos[i] = median(p);
    mid_vel[i] = median(v);
  }
  const double yaw_ref = fresh.front().now.yaw;
  std::vector<double> yaw_offsets, t0s;
  for (const auto & c : fresh) {
    yaw_offsets.push_back(wrap_pi(c.now.yaw - yaw_ref));
    t0s.push_back(c.sample.t0);
  }
  const double mid_yaw = wrap_pi(yaw_ref + median(yaw_offsets));

  std::vector<Candidate> kept;
  for (const auto & c : fresh) {
    double dp = 0.0, dv = 0.0;
    for (int i = 0; i < 3; ++i) {
      dp += std::pow(c.now.position[i] - mid_pos[i], 2);
      dv += std::pow(c.now.velocity[i] - mid_vel[i], 2);
    }
    if (std::sqrt(dp) <= cfg.position_gate && std::sqrt(dv) <= cfg.velocity_gate &&
      std::abs(wrap_pi(c.now.yaw - mid_yaw)) <= cfg.yaw_gate)
    {
      kept.push_back(c);
    }
  }

  // 3) if there is no majority (e.g. two conflicting sources) fall back to the own leader.
  // A proper resolution of a two-source conflict is left for later.
  if (kept.empty()) {
    for (const auto & c : fresh) {
      if (c.sample.drone_id == cfg.own_id) {kept.push_back(c);}
    }
    if (kept.empty()) {   // the own leader is not a candidate (not a member): pick the one closest to the median
      double best = 1e18;
      const Candidate * pick = nullptr;
      for (const auto & c : fresh) {
        double d = 0.0;
        for (int i = 0; i < 3; ++i) {d += std::pow(c.now.position[i] - mid_pos[i], 2);}
        if (d < best) {best = d; pick = &c;}
      }
      kept.push_back(*pick);
    }
  }

  // 4) weighted mean
  double total = 0.0, sin_sum = 0.0, cos_sum = 0.0;
  LeaderState & out = result.state;
  for (const auto & c : kept) {
    total += c.weight;
    for (int i = 0; i < 3; ++i) {
      out.position[i] += c.weight * c.now.position[i];
      out.velocity[i] += c.weight * c.now.velocity[i];
      out.acceleration[i] += c.weight * c.now.acceleration[i];
    }
    sin_sum += c.weight * std::sin(c.now.yaw);
    cos_sum += c.weight * std::cos(c.now.yaw);
    out.yaw_rate += c.weight * c.now.yaw_rate;
    result.own_used = result.own_used || c.sample.drone_id == cfg.own_id;
  }
  for (int i = 0; i < 3; ++i) {
    out.position[i] /= total;
    out.velocity[i] /= total;
    out.acceleration[i] /= total;
  }
  out.yaw = std::atan2(sin_sum, cos_sum);
  out.yaw_rate /= total;
  result.valid = true;
  result.used = static_cast<int>(kept.size());
  result.rejected = static_cast<int>(fresh.size() - kept.size());
  result.t0 = median(t0s);
  return result;
}

}  // namespace swarm

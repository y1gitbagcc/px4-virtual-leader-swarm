#pragma once
// Estimation of the offset between the local clock and GPS UTC (independent of ROS, testable).
// For each GNSS sample offset = utc - local_receive_time; true offset = this value + network/driver delay (>= 0).
// So the LARGEST value in the window is closest to the truth (the least-delayed sample).
#include <algorithm>
#include <cmath>
#include <deque>
#include <utility>
#include <vector>

namespace swarm {

struct ClockOffsetConfig {
  double window{20.0};          // s: sample window used for the estimate
  double outlier{0.1};          // s: samples this far above the window median (GNSS glitch) are dropped
  double slew_rate{0.02};       // s/s: small corrections slew the clock at this rate (so the VL position does not jump)
  double step_threshold{0.5};   // s: a larger difference is taken in one step (including the first lock)
  double lock_timeout{60.0};    // s: "not locked" if there has been no valid sample for longer than this
};

class ClockOffset {
public:
  explicit ClockOffset(const ClockOffsetConfig & cfg = {}) : cfg_(cfg) {}

  // local: local clock when the sample arrived (s); utc: UTC given by the receiver (s)
  void add(double local, double utc) {
    const double off = utc - local;
    // If the clock jumped (5 consecutive samples at least step_threshold from the target) the old window is invalid: drop it
    jumped_ = has_target_ && std::abs(off - target_) > cfg_.step_threshold ? jumped_ + 1 : 0;
    if (jumped_ >= 5) {
      samples_.clear();
      jumped_ = 0;
    }
    samples_.emplace_back(local, off);
    while (!samples_.empty() && local - samples_.front().first > cfg_.window) {samples_.pop_front();}
    last_sample_ = local;
    target_ = estimate();
    has_target_ = true;
  }

  // Applied offset (added to the local clock). Slews slowly toward the target according to call time.
  double offset(double local) {
    if (!has_target_) {return 0.0;}
    if (!has_applied_) {
      applied_ = target_;
      has_applied_ = true;
    } else {
      const double dt = std::clamp(local - last_update_, 0.0, 1.0);
      const double diff = target_ - applied_;
      if (std::abs(diff) > cfg_.step_threshold) {
        applied_ = target_;
      } else {
        applied_ += std::clamp(diff, -cfg_.slew_rate * dt, cfg_.slew_rate * dt);
      }
    }
    last_update_ = local;
    return applied_;
  }

  bool locked(double local) const {return has_target_ && local - last_sample_ < cfg_.lock_timeout;}
  double target() const {return target_;}
  size_t samples() const {return samples_.size();}

private:
  double estimate() const {
    std::vector<double> v;
    v.reserve(samples_.size());
    for (const auto & s : samples_) {v.push_back(s.second);}
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    const double median = v[v.size() / 2];
    double best = median;
    for (double x : v) {
      if (x <= median + cfg_.outlier) {best = std::max(best, x);}
    }
    return best;
  }

  ClockOffsetConfig cfg_;
  std::deque<std::pair<double, double>> samples_;
  double target_{0.0}, applied_{0.0}, last_update_{0.0}, last_sample_{0.0};
  bool has_target_{false}, has_applied_{false};
  int jumped_{0};
};

}  // namespace swarm

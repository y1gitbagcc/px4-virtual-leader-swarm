#include "swarm/leader.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace swarm {
namespace {

constexpr double PI = 3.14159265358979323846;

struct Profile { double s; double v; double a; };

// Trapezoidal profile (triangular for short distances) that starts and ends at rest.
double profile_duration(double d, double v, double a) {
  if (d <= 0.0) {return 0.0;}
  if (d >= v * v / a) {return d / v + v / a;}
  return 2.0 * std::sqrt(d / a);
}

Profile profile_at(double t, double d, double v, double a) {
  const double total = profile_duration(d, v, a);
  if (t <= 0.0) {return {0.0, 0.0, 0.0};}
  if (t >= total) {return {d, 0.0, 0.0};}
  const double peak = std::min(v, std::sqrt(d * a));
  const double ta = peak / a;
  if (t < ta) {return {0.5 * a * t * t, a * t, a};}
  if (t < total - ta) {return {0.5 * peak * ta + peak * (t - ta), peak, 0.0};}
  const double left = total - t;
  return {d - 0.5 * a * left * left, a * left, -a};
}

}  // namespace

double wrap_pi(double angle) {
  return std::remainder(angle, 2.0 * PI);
}

uint32_t mission_hash(const MissionConfig & c) {
  std::vector<double> values{
    c.origin_lat, c.origin_lon, c.origin_alt, c.takeoff_alt, c.cruise_speed,
    c.accel, c.climb_speed, c.climb_accel, c.yaw_rate, c.yaw_accel,
    c.hold_after_takeoff, c.spacing, c.transition};
  values.insert(values.end(), c.formation_times.begin(), c.formation_times.end());
  for (const auto & w : c.waypoints) {values.insert(values.end(), w.begin(), w.end());}
  uint32_t hash = 2166136261u;
  for (const double value : values) {
    for (const char ch : std::to_string(value) + ";") {
      hash = (hash ^ static_cast<uint8_t>(ch)) * 16777619u;
    }
  }
  for (const auto & name : c.formation_names) {
    for (const char ch : name + ";") {hash = (hash ^ static_cast<uint8_t>(ch)) * 16777619u;}
  }
  return hash;
}

LeaderTrajectory::LeaderTrajectory(const MissionConfig & c) {
  if (c.cruise_speed <= 0 || c.accel <= 0 || c.climb_speed <= 0 || c.climb_accel <= 0 ||
    c.yaw_rate <= 0 || c.yaw_accel <= 0 || c.takeoff_alt <= 0)
  {
    throw std::invalid_argument("speeds, accelerations and takeoff altitude must be positive");
  }
  Vec3 here{0.0, 0.0, 0.0};
  double yaw = 0.0;
  const Vec3 top{0.0, 0.0, -c.takeoff_alt};
  add_move(here, top, c.climb_speed, c.climb_accel, yaw);
  here = top;
  if (c.hold_after_takeoff > 0.0) {
    Segment hold;   // hold in place
    hold.start = duration_;
    hold.duration = c.hold_after_takeoff;
    hold.from = top;
    duration_ += hold.duration;
    segments_.push_back(hold);
  }
  lap_start_ = duration_;
  auto route = c.waypoints;
  route.push_back({0.0, 0.0, c.takeoff_alt});   // the lap closes by returning home (origin)
  for (size_t k = 0; k < route.size(); ++k) {
    const auto & w = route[k];
    const Vec3 next{w[0], w[1], -w[2]};
    if (std::hypot(next[0] - here[0], next[1] - here[1]) > 0.5) {
      const double heading = std::atan2(next[1] - here[1], next[0] - here[0]);
      add_turn(here, yaw, wrap_pi(heading - yaw), c.yaw_rate, c.yaw_accel);
      yaw = heading;
    }
    add_move(here, next, c.cruise_speed, c.accel, yaw);
    here = next;
  }
  add_turn(here, yaw, wrap_pi(0.0 - yaw), c.yaw_rate, c.yaw_accel);   // end of lap = start of lap (face north)
  lap_duration_ = duration_ - lap_start_;
}

void LeaderTrajectory::add_move(
  const Vec3 & from, const Vec3 & to, double speed, double accel, double yaw)
{
  Segment s;
  const Vec3 delta{to[0] - from[0], to[1] - from[1], to[2] - from[2]};
  s.distance = std::sqrt(delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]);
  if (s.distance < 1e-6) {return;}
  s.start = duration_;
  s.from = from;
  for (int i = 0; i < 3; ++i) {s.direction[i] = delta[i] / s.distance;}
  s.speed = speed;
  s.accel = accel;
  s.yaw_from = yaw;
  s.duration = profile_duration(s.distance, speed, accel);
  duration_ += s.duration;
  segments_.push_back(s);
}

void LeaderTrajectory::add_turn(
  const Vec3 & at, double yaw_from, double yaw_delta, double speed, double accel)
{
  if (std::abs(yaw_delta) < 1e-6) {return;}
  Segment s;
  s.start = duration_;
  s.from = at;
  s.yaw_from = yaw_from;
  s.yaw_delta = yaw_delta;
  s.yaw_speed = speed;
  s.yaw_accel = accel;
  s.duration = profile_duration(std::abs(yaw_delta), speed, accel);
  duration_ += s.duration;
  segments_.push_back(s);
}

LeaderState LeaderTrajectory::sample(double t) const {
  LeaderState out;
  if (t < 0.0) {return out;}   // before takeoff: at the origin, motionless
  if (lap_duration_ > 0.0 && t >= lap_start_) {   // the lap repeats forever
    t = lap_start_ + std::fmod(t - lap_start_, lap_duration_);
  }
  for (const auto & s : segments_) {
    if (t >= s.start + s.duration) {continue;}
    const double local = t - s.start;
    out.position = s.from;
    out.yaw = s.yaw_from;
    if (s.distance > 0.0) {
      const Profile p = profile_at(local, s.distance, s.speed, s.accel);
      for (int i = 0; i < 3; ++i) {
        out.position[i] += s.direction[i] * p.s;
        out.velocity[i] = s.direction[i] * p.v;
        out.acceleration[i] = s.direction[i] * p.a;
      }
    } else if (s.yaw_delta != 0.0) {
      const Profile p = profile_at(local, std::abs(s.yaw_delta), s.yaw_speed, s.yaw_accel);
      const double sign = s.yaw_delta > 0.0 ? 1.0 : -1.0;
      out.yaw = wrap_pi(s.yaw_from + sign * p.s);
      out.yaw_rate = sign * p.v;
    }
    return out;
  }
  // no lap (no waypoints given): wait at the takeoff point
  out.position = segments_.empty() ? Vec3{} : segments_.back().from;
  return out;
}

}  // namespace swarm

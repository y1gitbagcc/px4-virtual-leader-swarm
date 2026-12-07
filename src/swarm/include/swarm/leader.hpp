#pragma once
// Virtual-leader mathematics, independent of ROS.
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace swarm {

using Vec3 = std::array<double, 3>;   // NED

struct LeaderState {
  Vec3 position{};
  Vec3 velocity{};
  Vec3 acceleration{};
  double yaw{0.0};
  double yaw_rate{0.0};
};

struct MissionConfig {
  double origin_lat{0.0};
  double origin_lon{0.0};
  double origin_alt{0.0};
  std::vector<Vec3> waypoints;   // [north, east, altitude (up +)] metres
  double takeoff_alt{20.0};
  double cruise_speed{4.0};
  double accel{1.0};
  double climb_speed{1.0};        // takeoff climb only
  double climb_accel{0.3};
  double yaw_rate{0.4};          // rad/s
  double yaw_accel{0.4};         // rad/s^2
  double hold_after_takeoff{0.0};          // s: wait to assemble into the first formation
  std::vector<std::string> formation_names;
  std::vector<double> formation_times;     // seconds since takeoff
  double spacing{10.0};
  double transition{12.0};
};

double wrap_pi(double angle);

// Digest of every number that affects the mission (FNV-1a). Must be identical on all drones.
uint32_t mission_hash(const MissionConfig & cfg);

// The leader is only a function of (mission, t - t0): independent of drone count and observations.
// Takeoff -> for each leg: turn in place, travel with a trapezoidal speed profile, stop.
class LeaderTrajectory {
public:
  explicit LeaderTrajectory(const MissionConfig & cfg);   // std::invalid_argument on invalid settings
  LeaderState sample(double t) const;                     // t: seconds since takeoff
  // Takeoff + wait once; then the lap (waypoints + return) repeats FOREVER.
  // The drones end the mission (SwarmCommand RETURN_HOME); the leader does not end with time.
  double lap_start() const { return lap_start_; }
  double lap_duration() const { return lap_duration_; }

private:
  struct Segment {
    double start{0.0};
    double duration{0.0};
    Vec3 from{};
    Vec3 direction{};      // unit vector (zero when turning)
    double distance{0.0};
    double speed{0.0};
    double accel{0.0};
    double yaw_from{0.0};
    double yaw_delta{0.0};
    double yaw_speed{0.0};
    double yaw_accel{0.0};
  };
  void add_move(const Vec3 & from, const Vec3 & to, double speed, double accel, double yaw);
  void add_turn(const Vec3 & at, double yaw_from, double yaw_delta, double speed, double accel);

  std::vector<Segment> segments_;
  double duration_{0.0};
  double lap_start_{0.0};
  double lap_duration_{0.0};
};

}  // namespace swarm

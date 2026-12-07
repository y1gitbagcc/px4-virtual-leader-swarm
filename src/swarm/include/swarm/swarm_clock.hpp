#pragma once
// The swarm's common clock. With gps_time=true the offset of the local clock is estimated from PX4's GNSS UTC
// time (vehicle_gnss) and now() returns the corrected time; with gps_time=false (default) it is the system clock.
// All nodes (leader, fusion, follower) use the SAME class, so they stay consistent with each other.
#include <chrono>
#include <string>

#include "px4_msgs/msg/vehicle_gnss.hpp"
#include "rclcpp/rclcpp.hpp"
#include "swarm/clock_offset.hpp"

namespace swarm {

class SwarmClock {
public:
  explicit SwarmClock(rclcpp::Node & node)
  : node_(node)
  {
    enabled_ = node.declare_parameter<bool>("gps_time", false);
    test_offset_ = node.declare_parameter<double>("test_clock_offset", 0.0);   // test only: shifts the local clock
    const auto topic = node.declare_parameter<std::string>("gnss_topic", "/fmu/out/vehicle_gnss");
    if (enabled_) {
      sub_ = node.create_subscription<px4_msgs::msg::VehicleGnss>(
        topic, rclcpp::SensorDataQoS(), [this](const px4_msgs::msg::VehicleGnss & m) {on_gnss(m);});
      poll_ = node.create_wall_timer(std::chrono::milliseconds(200), [this]() {
          test_offset_ = node_.get_parameter("test_clock_offset").as_double();
          log();
        });
    } else {
      poll_ = node.create_wall_timer(std::chrono::milliseconds(200), [this]() {
          test_offset_ = node_.get_parameter("test_clock_offset").as_double();
        });
    }
  }

  // Local clock (system clock + test shift)
  double local() const {return node_.get_clock()->now().seconds() + test_offset_;}
  double offset() {return enabled_ ? estimator_.offset(local()) : 0.0;}
  bool locked() const {return enabled_ && estimator_.locked(local());}
  bool enabled() const {return enabled_;}

  // The swarm's common clock
  rclcpp::Time now() {
    const double t = local() + offset();
    return rclcpp::Time(static_cast<int64_t>(t * 1e9), RCL_ROS_TIME);
  }

private:
  void on_gnss(const px4_msgs::msg::VehicleGnss & m) {
    const auto & r = m.receiver;
    constexpr uint64_t kMinUtcUs = 1500000000ULL * 1000000ULL;   // before 2017: the receiver does not know the time yet
    if (r.fix_type < 3 || r.time_utc_usec < kMinUtcUs) {return;}
    estimator_.add(local(), static_cast<double>(r.time_utc_usec) * 1e-6);
  }

  void log() {
    if (++ticks_ % 25 != 0) {return;}   // every 5 s
    RCLCPP_INFO(
      node_.get_logger(), "saat: gps_ofseti=%+.3f s (hedef %+.3f) kilit=%s ornek=%zu",
      offset(), estimator_.target(), locked() ? "evet" : "HAYIR", estimator_.samples());
  }

  rclcpp::Node & node_;
  bool enabled_{false};
  double test_offset_{0.0};
  int ticks_{0};
  ClockOffset estimator_;
  rclcpp::Subscription<px4_msgs::msg::VehicleGnss>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr poll_;
};

}  // namespace swarm

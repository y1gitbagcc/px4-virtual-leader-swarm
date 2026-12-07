// Runs on every drone: computes the virtual leader from the mission + common clock and publishes it on /swarm/vl_state.
#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "swarm/leader.hpp"
#include "swarm/ros_common.hpp"
#include "swarm/swarm_clock.hpp"
#include "swarm/teleop.hpp"
#include "swarm_msgs/msg/drone_state.hpp"
#include "swarm_msgs/msg/teleop_ref.hpp"
#include "swarm_msgs/msg/vl_state.hpp"

using swarm_msgs::msg::DroneState;
using swarm_msgs::msg::TeleopRef;
using swarm_msgs::msg::VlState;

class VirtualLeader : public rclcpp::Node {
public:
  VirtualLeader()
  : Node("virtual_leader")
  {
    id_ = swarm::load_drone_id(*this);
    const auto mission = swarm::load_mission(*this);
    hash_ = swarm::mission_hash(mission);
    trajectory_ = std::make_unique<swarm::LeaderTrajectory>(mission);
    t0_ = declare_parameter<double>("t0", 0.0);   // 0: unknown, learn from the other leaders
    clock_synced_ = declare_parameter<bool>("clock_synced", true);
    clock_ = std::make_unique<swarm::SwarmClock>(*this);
    // test only: deliberately shifts the leader
    declare_parameter<double>("fault_offset_north", 0.0);

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(20)).best_effort();
    pub_ = create_publisher<VlState>("/swarm/vl_state", qos);
    // if we do not know t0 (restart, late-joining drone) take it from those flying the same mission
    sub_ = create_subscription<VlState>(
      "/swarm/vl_state", qos, [this](const VlState & msg) {
        if (t0_ <= 0.0 && msg.mission_hash == hash_ && msg.drone_id != id_ && msg.t0 > 0.0) {
          t0_ = msg.t0;
          RCLCPP_INFO(get_logger(), "t0=%.3f taken from drone %u", t0_, msg.drone_id);
        }
      });
    // Joystick: when a reference arrives the leader passes to the operator (one-way: until the mission ends). If the GCS drops the leader stops and holds.
    teleop_sub_ = create_subscription<TeleopRef>(
      "/swarm/teleop_ref", qos, [this](const TeleopRef & m) {
        if (m.mission_hash != hash_) {return;}
        if (!manual_) {RCLCPP_WARN(get_logger(), "TELEOP: the operator now drives the leader");}
        manual_ = true;
        reference_ = {m.position, m.velocity, m.acceleration, m.yaw, m.yaw_rate};
        reference_stamp_ = rclcpp::Time(m.stamp).seconds();
      });
    // This VL counts towards the swarm VL only if the drone is seated in its slot in the swarm (MEMBER).
    // The membership information comes from the same drone's formation_follower.
    state_sub_ = create_subscription<DroneState>(
      "/swarm/drone_state", qos, [this](const DroneState & m) {
        if (m.drone_id == id_) {
          member_ = m.membership == DroneState::MEMBER;
          member_time_ = now().seconds();
        }
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
    RCLCPP_INFO(
      get_logger(), "drone %u, mission hash %08x, lap %.1f s (repeats), t0=%.3f",
      id_, hash_, trajectory_->lap_duration(), t0_);
  }

private:
  void tick() {
    if (t0_ <= 0.0) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for t0");
      return;
    }
    const rclcpp::Time now = this->now();
    const auto s = manual_ ?
      swarm::from_reference(reference_, now.seconds() - reference_stamp_) :
      trajectory_->sample(now.seconds() - t0_);
    VlState msg;
    msg.stamp = now;
    msg.drone_id = id_;
    msg.mission_hash = hash_;
    msg.t0 = t0_;
    msg.position = s.position;
    msg.position[0] += get_parameter("fault_offset_north").as_double();
    msg.velocity = s.velocity;
    msg.acceleration = s.acceleration;
    msg.yaw = s.yaw;
    msg.yaw_rate = s.yaw_rate;
    msg.clock_synced = clock_->enabled() ? clock_->locked() : clock_synced_;
    msg.swarm = member_ && now.seconds() - member_time_ < 1.0;   // if the membership information is fresh
    pub_->publish(msg);
  }

  uint8_t id_{1};
  uint32_t hash_{0};
  rclcpp::Time now() {return clock_->now();}   // the swarm's common clock (according to GNSS UTC if gps_time=true)
  std::unique_ptr<swarm::SwarmClock> clock_;
  double t0_{0.0};
  bool clock_synced_{true};
  bool manual_{false};
  swarm::LeaderState reference_{};
  double reference_stamp_{0.0};
  rclcpp::Subscription<TeleopRef>::SharedPtr teleop_sub_;
  std::unique_ptr<swarm::LeaderTrajectory> trajectory_;
  rclcpp::Publisher<VlState>::SharedPtr pub_;
  rclcpp::Subscription<VlState>::SharedPtr sub_;
  rclcpp::Subscription<DroneState>::SharedPtr state_sub_;
  bool member_{false};
  double member_time_{0.0};
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VirtualLeader>());
  rclcpp::shutdown();
  return 0;
}

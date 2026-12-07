// Separate process: fuses its own and its neighbours' leaders and publishes vl_fused.
// It keeps working with its neighbours' leaders even if its own virtual_leader process dies.
#include <chrono>
#include <map>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "swarm/fusion.hpp"
#include "swarm/link_impairment.hpp"
#include "swarm/ros_common.hpp"
#include "swarm/swarm_clock.hpp"
#include "swarm_msgs/msg/fused_leader.hpp"
#include "swarm_msgs/msg/vl_state.hpp"

using swarm_msgs::msg::FusedLeader;
using swarm_msgs::msg::VlState;

class VlFusion : public rclcpp::Node {
public:
  VlFusion()
  : Node("vl_fusion")
  {
    cfg_.own_id = swarm::load_drone_id(*this);
    cfg_.mission_hash = swarm::mission_hash(swarm::load_mission(*this));
    cfg_.timeout = declare_parameter<double>("timeout", cfg_.timeout);
    cfg_.position_gate = declare_parameter<double>("position_gate", cfg_.position_gate);
    cfg_.velocity_gate = declare_parameter<double>("velocity_gate", cfg_.velocity_gate);
    cfg_.yaw_gate = declare_parameter<double>("yaw_gate", cfg_.yaw_gate);

    clock_ = std::make_unique<swarm::SwarmClock>(*this);
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(20)).best_effort();
    link_ = std::make_unique<swarm::LinkImpairment>(*this, cfg_.own_id);   // test only
    sub_ = create_subscription<VlState>(
      "/swarm/vl_state", qos, link_->wrap<VlState>([this](const VlState & m) {
        swarm::LeaderSample s;
        s.drone_id = m.drone_id;
        s.mission_hash = m.mission_hash;
        s.t0 = m.t0;
        s.stamp = rclcpp::Time(m.stamp).seconds();
        s.clock_synced = m.clock_synced;
        s.swarm = m.swarm;
        s.state = {m.position, m.velocity, m.acceleration, m.yaw, m.yaw_rate};
        latest_[m.drone_id] = s;   // the number of drones is not fixed: a new ID is added automatically
      }, [](const VlState & m) {return m.drone_id;}));
    pub_ = create_publisher<FusedLeader>("vl_fused", rclcpp::QoS(10));
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
  }

private:
  rclcpp::Time now() {return clock_->now();}
  void tick() {
    const rclcpp::Time now = this->now();
    std::vector<swarm::LeaderSample> samples;
    for (const auto & [id, sample] : latest_) {samples.push_back(sample);}
    const auto r = swarm::fuse(samples, now.seconds(), cfg_);

    FusedLeader out;
    out.valid = r.valid;
    out.used_count = static_cast<uint8_t>(r.used);
    out.rejected_count = static_cast<uint8_t>(r.rejected);
    out.own_used = r.own_used;
    out.swarm_source = r.swarm_source;
    out.state.stamp = now;
    out.state.drone_id = cfg_.own_id;
    out.state.mission_hash = cfg_.mission_hash;
    out.state.t0 = r.t0;
    out.state.position = r.state.position;
    out.state.velocity = r.state.velocity;
    out.state.acceleration = r.state.acceleration;
    out.state.yaw = r.state.yaw;
    out.state.yaw_rate = r.state.yaw_rate;
    pub_->publish(out);

    if (!r.valid) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "gecerli sanal lider YOK");
    } else if (!r.own_used || r.rejected > 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "kullanilan=%d atilan=%d kendi_lideri=%s",
        r.used, r.rejected, r.own_used ? "var" : "YOK");
    }
  }

  swarm::FusionConfig cfg_;
  std::map<uint8_t, swarm::LeaderSample> latest_;
  std::unique_ptr<swarm::LinkImpairment> link_;
  rclcpp::Subscription<VlState>::SharedPtr sub_;
  rclcpp::Publisher<FusedLeader>::SharedPtr pub_;
  std::unique_ptr<swarm::SwarmClock> clock_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VlFusion>());
  rclcpp::shutdown();
  return 0;
}

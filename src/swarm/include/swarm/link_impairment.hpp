#pragma once
// TEST ONLY: simulates network impairment on the RECEIVER side of /swarm/* messages (no root needed).
// test_link_delay [s]  : incoming messages are processed this late
// test_link_loss  [0-1]: incoming messages are dropped with this probability
// test_link_block [id] : messages from these drones are dropped (network partition)
// Its own messages are unaffected. Parameters can be changed at runtime with `ros2 param set`.
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <random>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace swarm {

class LinkImpairment {
public:
  LinkImpairment(rclcpp::Node & node, uint8_t own_id)
  : node_(node), own_(own_id), rng_(std::random_device{}())
  {
    node.declare_parameter<double>("test_link_delay", 0.0);
    node.declare_parameter<double>("test_link_loss", 0.0);
    node.declare_parameter<std::vector<int64_t>>("test_link_block", std::vector<int64_t>{});
    timer_ = node.create_wall_timer(std::chrono::milliseconds(10), [this]() {flush();});
  }

  // wraps the handler; sender(m) returns the ID of the drone that sent the message.
  template<class Msg>
  std::function<void(const Msg &)> wrap(
    std::function<void(const Msg &)> handler, std::function<uint8_t(const Msg &)> sender)
  {
    return [this, handler, sender](const Msg & m) {
             deliver(sender(m), [handler, m]() {handler(m);});
           };
  }

private:
  void deliver(uint8_t sender, std::function<void()> run) {
    if (sender != own_) {
      const auto blocked = node_.get_parameter("test_link_block").as_integer_array();   // copy (so we do not reference a temporary)
      for (const auto id : blocked) {
        if (id == sender) {return;}
      }
      const double loss = node_.get_parameter("test_link_loss").as_double();
      if (loss > 0.0 && std::uniform_real_distribution<double>(0.0, 1.0)(rng_) < loss) {return;}
      const double delay = node_.get_parameter("test_link_delay").as_double();
      if (delay > 0.0) {
        queue_.push_back({node_.get_clock()->now().seconds() + delay, std::move(run)});
        return;
      }
    }
    run();
  }

  void flush() {
    const double now = node_.get_clock()->now().seconds();
    while (!queue_.empty() && queue_.front().due <= now) {
      auto item = std::move(queue_.front());
      queue_.pop_front();
      item.run();
    }
  }

  struct Item {double due; std::function<void()> run;};
  rclcpp::Node & node_;
  uint8_t own_;
  std::mt19937 rng_;
  std::deque<Item> queue_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace swarm

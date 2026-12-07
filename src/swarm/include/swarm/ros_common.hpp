#pragma once
// Parameter reading shared by two nodes.
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "swarm/leader.hpp"

namespace swarm {

inline MissionConfig load_mission(rclcpp::Node & node) {
  MissionConfig c;
  c.origin_lat = node.declare_parameter<double>("origin_lat", c.origin_lat);
  c.origin_lon = node.declare_parameter<double>("origin_lon", c.origin_lon);
  c.origin_alt = node.declare_parameter<double>("origin_alt", c.origin_alt);
  c.takeoff_alt = node.declare_parameter<double>("takeoff_alt", c.takeoff_alt);
  c.cruise_speed = node.declare_parameter<double>("cruise_speed", c.cruise_speed);
  c.accel = node.declare_parameter<double>("accel", c.accel);
  c.climb_speed = node.declare_parameter<double>("climb_speed", c.climb_speed);
  c.climb_accel = node.declare_parameter<double>("climb_accel", c.climb_accel);
  c.yaw_rate = node.declare_parameter<double>("yaw_rate", c.yaw_rate);
  c.yaw_accel = node.declare_parameter<double>("yaw_accel", c.yaw_accel);
  c.hold_after_takeoff = node.declare_parameter<double>("hold_after_takeoff", c.hold_after_takeoff);
  c.formation_names =
    node.declare_parameter<std::vector<std::string>>("formation_names", std::vector<std::string>{"square"});
  c.formation_times =
    node.declare_parameter<std::vector<double>>("formation_times", std::vector<double>{0.0});
  c.spacing = node.declare_parameter<double>("spacing", c.spacing);
  c.transition = node.declare_parameter<double>("transition", c.transition);
  const auto flat = node.declare_parameter<std::vector<double>>("waypoints", std::vector<double>{});
  if (flat.size() % 3 != 0) {
    throw std::invalid_argument("waypoints must be [north, east, altitude] triples");
  }
  for (size_t i = 0; i < flat.size(); i += 3) {c.waypoints.push_back({flat[i], flat[i + 1], flat[i + 2]});}
  return c;
}

inline uint8_t load_drone_id(rclcpp::Node & node) {
  const auto id = node.declare_parameter<int64_t>("drone_id", 1);
  if (id < 1 || id > 255) {throw std::invalid_argument("drone_id must be 1..255");}
  return static_cast<uint8_t>(id);
}

}  // namespace swarm

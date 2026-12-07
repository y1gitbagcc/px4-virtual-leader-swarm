// Flight node of a swarm drone. Sends ONLY velocity + acceleration + yaw to PX4 (position = NaN).
// Flight phases (state names are Turkish in the logs): BEKLE (wait) -> HAZIR (ready) -> ARM -> UCUS (flight) -> INIS (landing) -> BITTI (done)
// (a drone not on the takeoff list: YEDEK (standby) -> join command -> ARM -> UCUS)
// Return home (PX4 RTL is not used): the virtual leader flies home and descends; members follow
// without breaking the formation and land in their slots. Solo drones fly to their own takeoff points
// at per-ID altitudes after the RETURN_HOME announcement.
// Membership (within UCUS): UYE (member) -> AYRILIYOR (leaving) -> TEKIL (solo) -> KATILIYOR (joining) -> UYE
// Without a coordinator every drone computes the slot table from the same inputs; everyone applies it at the common time.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "px4_msgs/msg/battery_status.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
#include "swarm/avoidance.hpp"
#include "swarm/failsafe.hpp"
#include "swarm/follower.hpp"
#include "swarm/fusion.hpp"
#include "swarm/geo.hpp"
#include "swarm/homing.hpp"
#include "swarm/link_impairment.hpp"
#include "swarm/membership.hpp"
#include "swarm/ros_common.hpp"
#include "swarm/swarm_clock.hpp"
#include "swarm_msgs/msg/drone_state.hpp"
#include "swarm_msgs/msg/fused_leader.hpp"
#include "swarm_msgs/msg/slot_table.hpp"
#include "swarm_msgs/msg/swarm_command.hpp"

using px4_msgs::msg::BatteryStatus;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleStatus;
using swarm_msgs::msg::DroneState;
using swarm_msgs::msg::FusedLeader;
using swarm_msgs::msg::SlotTable;
using swarm_msgs::msg::SwarmCommand;

constexpr float NAN_F = std::numeric_limits<float>::quiet_NaN();
constexpr double TABLE_LEAD = 2.0;      // how many seconds before application the table is published
constexpr double PEER_TIMEOUT = 1.5;    // freshness limit for the drones in the proposal

class FormationFollower : public rclcpp::Node {
  enum class State { WAIT, READY, STANDBY, ARMING, FLY, LAND, DONE };
  struct Peer { DroneState msg; double time; };

public:
  FormationFollower()
  : Node("formation_follower")
  {
    id_ = swarm::load_drone_id(*this);
    mission_ = swarm::load_mission(*this);
    hash_ = swarm::mission_hash(mission_);
    if (mission_.formation_names.empty() ||
      mission_.formation_names.size() != mission_.formation_times.size())
    {
      throw std::invalid_argument("formation_names ve formation_times ayni uzunlukta olmali");
    }
    // drones that take part in the common takeoff; those not listed join later
    for (const auto v : declare_parameter<std::vector<int64_t>>("swarm_ids", std::vector<int64_t>{1})) {
      initial_.insert(static_cast<uint8_t>(v));
    }
    late_ = !initial_.count(id_);
    tracker_ = std::make_unique<swarm::SlotTracker>(mission_.transition);
    partner_tracker_ = std::make_unique<swarm::SlotTracker>(mission_.transition);   // test only

    cfg_.kp_horizontal = declare_parameter<double>("kp_horizontal", cfg_.kp_horizontal);
    cfg_.kp_vertical = declare_parameter<double>("kp_vertical", cfg_.kp_vertical);
    cfg_.deadband_horizontal =
      declare_parameter<double>("deadband_horizontal", cfg_.deadband_horizontal);
    cfg_.deadband_vertical = declare_parameter<double>("deadband_vertical", cfg_.deadband_vertical);
    cfg_.max_correction = declare_parameter<double>("max_correction", cfg_.max_correction);
    cfg_.max_speed = declare_parameter<double>("max_speed", cfg_.max_speed);
    join_height_ = declare_parameter<double>("join_height", 8.0);   // above the formation
    solo_speed_ = declare_parameter<double>("solo_speed", 4.0);
    return_layer_ = declare_parameter<double>("return_layer", 6.0);   // altitude difference per ID
    column_radius_ = declare_parameter<double>("column_radius", 10.0);

    swarm::AvoidanceConfig avoid;
    avoidance_on_ = declare_parameter<bool>("avoidance", true);
    avoid.min_distance = declare_parameter<double>("min_distance", avoid.min_distance);
    avoid.margin = declare_parameter<double>("avoid_margin", avoid.margin);
    avoid.influence = declare_parameter<double>("avoid_influence", avoid.influence);
    avoid.layer = declare_parameter<double>("avoid_layer", avoid.layer);
    avoid.min_altitude = declare_parameter<double>("avoid_min_altitude", avoid.min_altitude);
    avoid.max_speed = cfg_.max_speed;
    min_altitude_ = avoid.min_altitude;
    avoidance_ = std::make_unique<swarm::Avoidance>(avoid);
    // TEST ONLY: at the given time two drones swap slots (deliberate conflict)
    swap_with_ = declare_parameter<int64_t>("test_swap_with", 0);
    swap_time_ = declare_parameter<double>("test_swap_time", 0.0);

    clock_ = std::make_unique<swarm::SwarmClock>(*this);

    // Failure policy (MDP): the drone's OWN decision on link/leader/battery/GPS degradation
    failsafe_on_ = declare_parameter<bool>("failsafe", true);
    slot_release_ = declare_parameter<double>("slot_release", 30.0);   // a silent drone's slot is released after this many seconds
    declare_parameter<double>("test_battery_drain", 0.0);   // TEST ONLY: artificial drain in %/s
    declare_parameter<bool>("test_gps_fail", false);         // TEST ONLY: behave as if GPS were bad
    failsafe_ = std::make_unique<swarm::Failsafe>();

    arm_lead_ = declare_parameter<double>("arm_lead", 3.0);   // < COM_DISARM_PRFLT (10 s)
    auto_arm_ = declare_parameter<bool>("auto_arm", false);   // true only in simulation
    system_id_ = static_cast<uint8_t>(declare_parameter<int64_t>("px4_system_id", 1));
    const auto ns = declare_parameter<std::string>("px4_namespace", "");
    const auto pos_topic = declare_parameter<std::string>(
      "local_position_topic", "/fmu/out/vehicle_local_position_v1");
    const auto status_topic = declare_parameter<std::string>(
      "vehicle_status_topic", "/fmu/out/vehicle_status_v4");
    const auto battery_topic = declare_parameter<std::string>(
      "battery_status_topic", "/fmu/out/battery_status_v1");

    mode_pub_ = create_publisher<OffboardControlMode>(ns + "/fmu/in/offboard_control_mode", 10);
    setpoint_pub_ = create_publisher<TrajectorySetpoint>(ns + "/fmu/in/trajectory_setpoint", 10);
    command_pub_ = create_publisher<VehicleCommand>(ns + "/fmu/in/vehicle_command", 10);

    pos_sub_ = create_subscription<VehicleLocalPosition>(
      ns + pos_topic, rclcpp::SensorDataQoS(), [this](const VehicleLocalPosition & m) {
        pos_ = m;
        pos_time_ = steady();
      });
    status_sub_ = create_subscription<VehicleStatus>(
      ns + status_topic, rclcpp::SensorDataQoS(), [this](const VehicleStatus & m) {
        status_ = m;
        status_time_ = steady();
      });
    battery_sub_ = create_subscription<BatteryStatus>(
      ns + battery_topic, rclcpp::SensorDataQoS(), [this](const BatteryStatus & m) {
        battery_ = m.remaining;
        battery_time_ = steady();
      });
    leader_sub_ = create_subscription<FusedLeader>(
      "vl_fused", 10, [this](const FusedLeader & m) {
        if (m.valid) {
          leader_ = m;
          leader_time_ = steady();
        }
      });
    link_ = std::make_unique<swarm::LinkImpairment>(*this, id_);   // test only
    const auto peer_qos = rclcpp::QoS(rclcpp::KeepLast(20)).best_effort();
    state_pub_ = create_publisher<DroneState>("/swarm/drone_state", peer_qos);
    peer_sub_ = create_subscription<DroneState>(
      "/swarm/drone_state", peer_qos, link_->wrap<DroneState>([this](const DroneState & m) {
        if (m.mission_hash != hash_ || m.drone_id == id_) {return;}
        peers_[m.drone_id] = {m, steady()};
        if (m.formation_stamp > reg_stamp_) {adopt_formation(m.formation_stamp, m.formation_manual, m.formation);}
        if (m.returning && !rth_) {   // the command may not have reached us: if another drone is returning home, so do we
          rth_ = true;
          RCLCPP_WARN(get_logger(), "dron %u eve donuyor: gorev sonlandirildi", m.drone_id);
        }
      }, [](const DroneState & m) {return m.drone_id;}));
    const auto reliable = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    table_pub_ = create_publisher<SlotTable>("/swarm/slot_table", reliable);
    table_sub_ = create_subscription<SlotTable>(
      "/swarm/slot_table", reliable,
      link_->wrap<SlotTable>(
        [this](const SlotTable & m) {receive_table(m);}, [](const SlotTable & m) {return m.sender;}));
    command_sub_ = create_subscription<SwarmCommand>(
      "/swarm/command", reliable, [this](const SwarmCommand & m) {
        if (m.drone_id == id_ || (m.drone_id == 0 && m.command >= SwarmCommand::SET_FORMATION)) {
          handle(m);
        }
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
    table_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {share_table();});
  }

private:
  // ---------------- helpers ----------------
  rclcpp::Time now() {return clock_->now();}   // the swarm's common clock (according to GNSS UTC if gps_time=true)
  double steady() {return steady_.now().seconds();}
  // timestamps sent to PX4 use the RAW system clock (XRCE timesync expects it); the common clock does not interfere here
  uint64_t now_us() {return static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);}
  bool fresh(double stamp, double limit) {return stamp > 0.0 && steady() - stamp < limit;}
  bool armed() const {return status_.arming_state == VehicleStatus::ARMING_STATE_ARMED;}
  bool offboard() const {return status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD;}
  bool leader_ok() {return fresh(leader_time_, 0.5);}
  double mission_time() {return now().seconds() - leader_.state.t0;}

  void set_state(State s, const std::string & why) {
    state_ = s;
    static const char * names[] = {"BEKLE", "HAZIR", "YEDEK", "ARM", "UCUS", "INIS", "BITTI"};
    RCLCPP_INFO(get_logger(), "Durum: %s (%s)", names[static_cast<int>(s)], why.c_str());
  }

  void set_membership(uint8_t m, const std::string & why) {
    membership_ = m;
    static const char * names[] = {"TEKIL", "KATILIYOR", "UYE", "AYRILIYOR"};
    RCLCPP_INFO(
      get_logger(), "Uyelik: %s (%s) t=%.1f", names[m], why.c_str(), leader_ok() ? mission_time() : 0.0);
  }

  swarm::Vec3 common_position() const {
    auto p = swarm::geo_to_ned(
      pos_.ref_lat, pos_.ref_lon, pos_.ref_alt,
      mission_.origin_lat, mission_.origin_lon, mission_.origin_alt);
    return {p[0] + pos_.x, p[1] + pos_.y, p[2] + pos_.z};
  }

  swarm::LeaderState leader_now() {
    const auto & s = leader_.state;
    const double age = (now() - rclcpp::Time(s.stamp)).seconds();
    const swarm::LeaderState leader{s.position, s.velocity, s.acceleration, s.yaw, s.yaw_rate};
    return swarm::extrapolate(leader, std::clamp(age, 0.0, 0.2));
  }

  std::string formation_at(double t) const {
    std::string name = mission_.formation_names.front();
    for (size_t k = 0; k < mission_.formation_times.size(); ++k) {
      if (t >= mission_.formation_times[k]) {name = mission_.formation_names[k];}
    }
    return name;
  }

  // ---------------- slot table ----------------
  void receive_table(const SlotTable & m) {
    if (m.mission_hash != hash_ || m.offsets.size() != 3 * m.ids.size()) {return;}
    swarm::Table t;
    t.version = m.version;
    t.proposer = m.proposer;
    t.apply_time = m.apply_time;
    t.formation = m.formation;
    t.manual = m.manual;
    for (size_t i = 0; i < m.ids.size(); ++i) {
      t.goals[m.ids[i]] = {m.offsets[3 * i], m.offsets[3 * i + 1], m.offsets[3 * i + 2]};
    }
    if (swarm::newer(t, table_)) {table_ = t;}   // everyone picks the same winner with the same ordering
  }

  void publish_table(const swarm::Table & t) {
    SlotTable m;
    m.mission_hash = hash_;
    m.sender = id_;
    m.version = t.version;
    m.proposer = t.proposer;
    m.apply_time = t.apply_time;
    m.formation = t.formation;
    m.manual = t.manual;
    for (const auto & [id, goal] : t.goals) {
      m.ids.push_back(id);
      m.offsets.insert(m.offsets.end(), goal.begin(), goal.end());
    }
    table_pub_->publish(m);
  }

  // Everyone publishes the table it knows regularly: a drone that missed a message catches up (no coordinator needed)
  void share_table() {
    if (table_.version > 0) {publish_table(table_);}
  }

  // WITHOUT A COORDINATOR: every flying drone computes the same proposal from the inputs it sees (membership broadcasts, the joiner's frozen offset,
  // formation register, current table). With identical inputs the proposals are identical;
  // with different ones the newer() order picks the same winner for everybody.
  void propose_table(double t) {
    // during a fault (cut-off/blind drone) it proposes no table: an isolated drone cannot impose its own one-drone table
    if (state_ != State::FLY || rth_ || table_.version == 0 || fs_action_ != swarm::Action::CONTINUE) {return;}
    swarm::ProposalInput in;
    in.current = &table_;
    auto classify = [&](uint8_t id, uint8_t m, const swarm::Vec3 & offset) {
      if (m == DroneState::JOINING) {
        in.joining.insert(id);
        in.join_offsets[id] = offset;
      }
      if (m == DroneState::SOLO) {in.solo.insert(id);}
    };
    classify(id_, membership_, join_offset_);
    for (const auto & [id, peer] : peers_) {
      if (fresh(peer.time, PEER_TIMEOUT)) {
        classify(id, peer.msg.membership, peer.msg.join_offset);
      } else if (steady() - peer.time > slot_release_) {
        in.solo.insert(id);   // silent for a long time: release the slot (it rejoins if it returns)
      }
    }
    in.formation = reg_manual_ ? reg_formation_ : formation_at(t + TABLE_LEAD);
    in.manual = reg_manual_;
    in.spacing = mission_.spacing;
    in.transition = mission_.transition;
    in.lead = TABLE_LEAD;
    in.now = t;
    in.proposer = id_;
    const auto next = swarm::propose(in);
    if (!next) {return;}
    table_ = *next;
    RCLCPP_INFO(
      get_logger(), "tablo v%u onerildi: %zu dron, formasyon=%s, t=%.1f'de",
      table_.version, table_.goals.size(), table_.formation.c_str(), table_.apply_time);
    publish_table(table_);
  }

  // if the time of the new table has come, update my own slot
  void apply_table(double t) {
    if (table_.version == applied_ || t < table_.apply_time) {return;}
    applied_ = table_.version;
    const auto partner = table_.goals.find(static_cast<uint8_t>(swap_with_));
    if (partner != table_.goals.end()) {partner_tracker_->move_to(partner->second, table_.apply_time);}
    const auto own = table_.goals.find(id_);
    if (own == table_.goals.end()) {
      in_table_ = false;
      return;
    }
    if (in_table_) {
      tracker_->move_to(own->second, table_.apply_time);
    } else {
      tracker_->reset(own->second);   // new joiner: heads straight for the slot (from above)
    }
    in_table_ = true;
  }

  // ---------------- before takeoff ----------------
  bool peers_present() {
    for (const auto id : initial_) {
      if (id != id_ && (!peers_.count(id) || !fresh(peers_[id].time, 1.0))) {return false;}
    }
    return true;
  }

  // Every takeoff drone builds the first table itself from the ground positions (same input, same result). Takeoff is vertical.
  std::string make_first_table() {
    if (!peers_present()) {return "suru uyeleri gorunmuyor";}
    std::map<uint8_t, swarm::Vec3> starts;
    for (const auto id : initial_) {
      starts[id] = id == id_ ? common_position() : swarm::Vec3(peers_[id].msg.position);
    }
    for (const auto & [a, pa] : starts) {
      if (std::hypot(pa[0], pa[1]) > 50.0 || std::abs(pa[2]) > 5.0) {
        return "bir dron gorev orijinine uzak (orijin yanlis olabilir)";
      }
      for (const auto & [b, pb] : starts) {
        if (a < b && std::hypot(pa[0] - pb[0], pa[1] - pb[1]) < 4.0) {return "yerde iki dron 4 m'den yakin";}
      }
    }
    std::map<uint8_t, swarm::Vec3> flat = starts;
    for (auto & [id, p] : flat) {   // rounded to 0.5 m so everyone finds the same result
      p = {std::round(p[0] * 2.0) / 2.0, std::round(p[1] * 2.0) / 2.0, 0.0};
    }
    table_ = swarm::make_table(
      1, id_, mission_.formation_times.front(), mission_.formation_names.front(), flat,
      mission_.spacing);
    publish_table(table_);
    return "";
  }

  bool swarm_agrees(bool need_armed) {
    if (table_.version == 0 || !table_.goals.count(id_) || !peers_present()) {return false;}
    for (const auto id : initial_) {
      if (id == id_) {continue;}
      const auto & m = peers_[id].msg;
      if (!m.ready || m.table_version != table_.version || m.table_hash != swarm::content_hash(table_) ||
        (need_armed && !m.armed)) {return false;}
    }
    return true;
  }

  // Formation choice: a stamped register, the newest stamp wins. A drone that missed the command learns it from the other drones'
  // broadcasts (all drones find the same value; no "proposer" comes from there).
  void adopt_formation(double stamp, bool manual, const std::string & formation) {
    if (stamp <= reg_stamp_) {return;}
    reg_stamp_ = stamp;
    reg_manual_ = manual;
    reg_formation_ = formation;
  }

  // ---------------- commands ----------------
  void handle(const SwarmCommand & c) {
    if (c.command == SwarmCommand::RETURN_HOME) {   // only for everyone (drone_id=0)
      if (c.drone_id == 0 && !rth_) {
        rth_ = true;
        RCLCPP_WARN(get_logger(), "GOREV SONLANDIRILDI: eve donuluyor");
      }
      return;
    }
    if (rth_) {
      RCLCPP_WARN(get_logger(), "gorev sonlandirildi: komut kabul edilmiyor");
      return;
    }
    if (c.command == SwarmCommand::SET_FORMATION) {
      const std::set<std::string> known{"square", "arrow", "line"};
      if (!known.count(c.formation)) {
        RCLCPP_WARN(get_logger(), "bilinmeyen formasyon: %s", c.formation.c_str());
        return;
      }
      adopt_formation(c.stamp > 0.0 ? c.stamp : now().seconds(), true, c.formation);
      RCLCPP_INFO(get_logger(), "formasyon elle secildi: %s", c.formation.c_str());
      return;
    }
    if (c.command == SwarmCommand::AUTO_FORMATION) {
      adopt_formation(c.stamp > 0.0 ? c.stamp : now().seconds(), false, "");
      RCLCPP_INFO(get_logger(), "formasyon programa birakildi");
      return;
    }
    if (c.drone_id == 0) {return;}
    if (c.command == SwarmCommand::JOIN) {
      if (state_ == State::STANDBY) {
        want_join_ = true;
        ticks_ = 0;
        set_state(State::ARMING, "katil komutu: tekil kalkis");
      } else if (state_ == State::FLY && membership_ == DroneState::SOLO) {
        want_join_ = true;
        solo_goal_ = above_formation(common_position());
      } else {
        RCLCPP_WARN(get_logger(), "katil komutu su an gecersiz");
      }
    } else if (c.command == SwarmCommand::LEAVE) {
      auto_rejoin_ = false;
      if (state_ == State::FLY && membership_ != DroneState::SOLO) {
        want_join_ = false;
        set_membership(DroneState::LEAVING, "ayril komutu");
      }
    } else if (c.command == SwarmCommand::GOTO) {
      if (c.target[2] < min_altitude_) {
        RCLCPP_WARN(get_logger(), "goto reddedildi: irtifa %.1f m altinda olamaz", min_altitude_);
        return;
      }
      auto_rejoin_ = false;
      pending_goal_ = {c.target[0], c.target[1], -c.target[2]};
      if (state_ == State::STANDBY) {   // drone on the ground: take off and go as a solo drone
        has_pending_goal_ = true;
        want_join_ = false;
        ticks_ = 0;
        set_state(State::ARMING, "goto: tekil kalkis");
        return;
      }
      const bool solo = state_ == State::FLY &&
        (membership_ == DroneState::SOLO || membership_ == DroneState::LEAVING);
      if (!solo) {
        RCLCPP_WARN(get_logger(), "goto reddedildi: dron su an surude ya da ucmuyor (once ayril)");
        return;
      }
      has_pending_goal_ = true;
    }
  }

  // join_height above the formation (NED down)
  double join_down() {return leader_.state.position[2] - join_height_;}
  // return home and the failure layer: separate altitude per ID (NED down)
  double layer_down() {return -(mission_.takeoff_alt + join_height_ + return_layer_ * (id_ - 1));}
  swarm::Vec3 above_formation(swarm::Vec3 p) {
    p[2] = join_down();
    return p;
  }

  // ---------------- PX4 ----------------
  void send_setpoint(const swarm::Vec3 & v, const swarm::Vec3 & a, double yaw, double yaw_rate) {
    OffboardControlMode mode{};
    mode.velocity = true;
    mode.timestamp = now_us();
    mode_pub_->publish(mode);

    TrajectorySetpoint sp{};
    sp.position = {NAN_F, NAN_F, NAN_F};
    for (int i = 0; i < 3; ++i) {
      sp.velocity[i] = static_cast<float>(v[i]);
      sp.acceleration[i] = static_cast<float>(a[i]);
      sp.jerk[i] = NAN_F;
    }
    sp.yaw = static_cast<float>(yaw);
    sp.yawspeed = static_cast<float>(yaw_rate);
    sp.timestamp = now_us();
    setpoint_pub_->publish(sp);
  }

  void hold() {send_setpoint({0, 0, 0}, {0, 0, 0}, pos_.heading, 0.0);}

  // ALL known drones (member or not) are obstacles; data older than 1 s is not used.
  std::vector<swarm::Neighbor> known_neighbors() {
    std::vector<swarm::Neighbor> neighbors;
    for (const auto & [id, peer] : peers_) {
      if (!fresh(peer.time, 1.0)) {continue;}
      const double age = std::clamp((now() - rclcpp::Time(peer.msg.stamp)).seconds(), 0.0, 1.0);
      swarm::Neighbor n{id, peer.msg.position, peer.msg.velocity};
      for (int a = 0; a < 3; ++a) {n.position[a] += n.velocity[a] * age;}
      neighbors.push_back(n);
    }
    return neighbors;
  }

  // When below the formation and another drone passes above, wait below the formation's join_height.
  double gated_down(double target_down, const swarm::Vec3 & position) {
    const double formation = leader_.state.position[2];
    const bool below = position[2] > formation + 4.0;   // NED
    if (!below || target_down > formation + 4.0) {return target_down;}
    if (swarm::column_clear(position, known_neighbors(), column_radius_, 10.0)) {return target_down;}
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "ust dolu, tirmanis bekliyor");
    return std::min(position[2], formation + join_height_);
  }

  swarm::AvoidanceResult avoid(const swarm::Vec3 & command, double slot_down, bool split = true) {
    const auto neighbors = known_neighbors();
    swarm::AvoidanceResult r;
    r.velocity = command;
    if (avoidance_on_) {
      r = avoidance_->apply(
        id_, common_position(), {pos_.vx, pos_.vy, pos_.vz}, command, slot_down, neighbors, split);
    } else {
      const auto own = common_position();
      for (const auto & n : neighbors) {
        r.nearest = std::min(r.nearest, std::hypot(
          n.position[0] - own[0], n.position[1] - own[1], n.position[2] - own[2]));
      }
    }
    if (r.nearest < 4.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "komsu %.2f m!", r.nearest);
    }
    return r;
  }

  // Link quality: 2 all heard, 1 some silent but the majority (quorum) is heard, 0 no quorum.
  // Counted over table members: in a network partition the side left in the MINORITY (ties included) counts as "no link",
  // moves to LAYER (own altitude layer) and proposes no table; so the two sides cannot produce overlapping slots.
  int link_quality() {
    if (table_.version > 0 && table_.goals.count(id_) && table_.goals.size() > 1) {
      size_t alive = 1;
      for (const auto & [id, goal] : table_.goals) {
        const auto peer = peers_.find(id);
        alive += id != id_ && peer != peers_.end() && fresh(peer->second.time, PEER_TIMEOUT);
      }
      const size_t total = table_.goals.size();
      return alive == total ? 2 : (2 * alive > total ? 1 : 0);
    }
    size_t fresh_peers = 0;
    for (const auto & [id, peer] : peers_) {fresh_peers += fresh(peer.time, PEER_TIMEOUT);}
    return peers_.empty() || fresh_peers == peers_.size() ? 2 : (fresh_peers == 0 ? 0 : 1);
  }

  swarm::Observation observe() {
    swarm::Observation o;
    o.leader = !leader_ok() ? 0 : (leader_.used_count >= 2 ? 2 : 1);
    o.link = link_quality();
    if (fresh(battery_time_, 5.0) && battery_ >= 0.0F) {o.battery = battery_;}
    const double drain = get_parameter("test_battery_drain").as_double();
    if (drain > 0.0) {
      if (drain_start_ < 0.0) {drain_start_ = steady();}
      o.battery = std::min(o.battery < 0.0 ? 1.0 : o.battery, 1.0 - drain / 100.0 * (steady() - drain_start_));
    }
    // Short data gaps (>0.5 s) do not count as a GPS failure: bad if PX4 data is absent for 10 s or GPS is invalid in the last message
    o.gps_ok = !get_parameter("test_gps_fail").as_bool() && fresh(pos_time_, 10.0) && pos_.xy_global &&
      pos_.z_global && pos_.xy_valid && pos_.z_valid;
    return o;
  }

  void update_failsafe() {
    const auto previous = fs_action_;
    fs_action_ = failsafe_->update(observe(), steady());
    if (fs_action_ == previous) {return;}
    const auto & s = failsafe_->state();
    RCLCPP_WARN(
      get_logger(), "ARIZA POLITIKASI: %s -> %s (lider=%d baglanti=%d batarya=%d gps=%d uzun=%d)",
      swarm::action_name(previous), swarm::action_name(fs_action_), s.leader, s.link, s.battery,
      s.gps, s.long_degraded);
    if (fs_action_ == swarm::Action::LAND) {
      set_state(State::LAND, "ariza: oldugu yere iniyor");
    } else if (fs_action_ == swarm::Action::HOLD) {
      want_join_ = false;
      has_pending_goal_ = false;
      if (membership_ == DroneState::MEMBER || membership_ == DroneState::JOINING) {
        set_membership(DroneState::LEAVING, "ariza: bekle");
      } else if (membership_ == DroneState::SOLO) {
        solo_goal_ = common_position();
      }
    }
  }

  void send_command(uint32_t id, float p1 = 0.0F, float p2 = 0.0F) {
    VehicleCommand m{};
    m.command = id;
    m.param1 = p1;
    m.param2 = p2;
    m.target_system = system_id_;
    m.target_component = 1;
    m.source_system = system_id_;
    m.source_component = 1;
    m.from_external = true;
    m.timestamp = now_us();
    command_pub_->publish(m);
  }

  void request_offboard_and_arm() {
    if (ticks_++ % 20 != 0) {return;}
    send_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
    if (auto_arm_) {send_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F);}
  }

  void publish_state() {
    DroneState m;
    m.stamp = now();
    m.drone_id = id_;
    m.mission_hash = hash_;
    m.table_version = table_.version;
    m.returning = rth_;
    m.table_hash = table_.version > 0 ? swarm::content_hash(table_) : 0u;
    if (membership_ == DroneState::JOINING) {m.join_offset = join_offset_;}
    m.formation_stamp = reg_stamp_;
    m.formation = reg_formation_;
    m.formation_manual = reg_manual_;
    // a drone that is not flying or has released control is SOLO for the swarm (holds no slot).
    // Those on the takeoff list also count as MEMBER while on the ground.
    const bool grounded_member = !late_ && (state_ == State::READY || state_ == State::ARMING);
    m.membership = state_ == State::FLY ? membership_ :
      (grounded_member ? DroneState::MEMBER : DroneState::SOLO);
    m.position = common_position();
    m.velocity = {pos_.vx, pos_.vy, pos_.vz};
    m.ready = state_ == State::READY || state_ == State::ARMING || state_ == State::FLY;
    m.armed = armed() && offboard();
    state_pub_->publish(m);
  }

  // ---------------- main loop ----------------
  void tick() {
    const bool pos_ok = fresh(pos_time_, 0.5) && pos_.xy_valid && pos_.z_valid &&
      pos_.xy_global && pos_.z_global;
    // Always report the position: otherwise the others cannot see this drone and cannot avoid it.
    if (fresh(pos_time_, 0.5) && pos_.xy_global && pos_.z_global) {publish_state();}
    if (state_ == State::DONE) {return;}
    const double t = leader_ok() ? mission_time() : 0.0;

    if (state_ == State::LAND) {land(); return;}
    if (state_ == State::FLY && !armed()) {set_state(State::DONE, "ucusta disarm"); return;}
    if (state_ == State::FLY && !offboard()) {
      set_state(State::DONE, "offboard'dan cikildi, karisilmiyor");
      return;
    }
    if (state_ == State::FLY && failsafe_on_) {
      update_failsafe();
      if (state_ != State::FLY) {return;}
    }
    // no position: send nothing, let PX4 fall back on its own offboard-loss failsafe
    if (!pos_ok || !fresh(status_time_, 2.0)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "PX4 konumu/durumu bekleniyor");
      return;
    }

    // Mission ended but this drone is not flying yet: it must not take off
    if (rth_ && state_ != State::FLY) {
      if (armed()) {send_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0F);}
      set_state(State::DONE, "gorev sonlandirildi, kalkilmiyor");
      return;
    }

    switch (state_) {
      case State::WAIT:
        if (!leader_ok()) {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000, "sanal lider bekleniyor");
          return;
        }
        if (late_) {set_state(State::STANDBY, "katil komutu bekleniyor"); return;}
        if (t > -arm_lead_) {set_state(State::DONE, "t0 icin gec kalindi, kalkilmayacak"); return;}
        set_state(State::READY, "kalkisa " + std::to_string(-t) + " s");
        break;

      case State::READY:
        if (!leader_ok()) {set_state(State::WAIT, "sanal lider kayboldu"); return;}
        hold();
        if (table_.version == 0 && t >= -arm_lead_ - 2.0) {
          const auto problem = make_first_table();
          if (!problem.empty()) {set_state(State::DONE, problem + ", arm yok"); return;}
        }
        if (t >= -arm_lead_) {
          if (!swarm_agrees(false)) {set_state(State::DONE, "suru hazir degil / tablo yok, arm yok"); return;}
          ticks_ = 0;
          set_state(State::ARMING, "offboard + arm");
        }
        break;

      case State::STANDBY:
        break;   // on the ground: send nothing

      case State::ARMING:
        hold();
        if (!(armed() && offboard())) {request_offboard_and_arm();}
        if (late_) {
          if (armed() && offboard() && leader_ok()) {
            set_state(State::FLY, "tekil kalkis");
            membership_ = DroneState::SOLO;
            home_ = common_position();
            solo_goal_ = above_formation(home_);
          } else if (ticks_ > 600) {   // retry for 30 s until the EKF of a newly started drone settles
            set_state(State::STANDBY, "arm olmadi");
          }
        } else if (t >= 0.0) {
          // common takeoff: if not everyone is armed at t0 nobody takes off
          if (leader_ok() && armed() && offboard() && swarm_agrees(true)) {
            // vertical takeoff: until the first transition the slot = my own ground point
            const auto p = common_position();
            home_ = p;
            tracker_->reset({p[0], p[1], p[2]});
            if (peers_.count(static_cast<uint8_t>(swap_with_))) {
              partner_tracker_->reset(peers_[static_cast<uint8_t>(swap_with_)].msg.position);
            }
            in_table_ = true;
            membership_ = DroneState::MEMBER;
            set_state(State::FLY, "kalkis");
          } else if (t > 1.0) {
            if (armed()) {send_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0F);}
            set_state(State::DONE, "t0'da suru hazir degildi, kalkilmadi");
          }
        }
        break;

      case State::FLY:
        fly(t);
        break;

      default:
        break;
    }
  }

  void fly(double t) {
    // Mission ended (everyone) or the failure policy said HOME (this drone only; not broadcast):
    // returns to its own takeoff point. No leader is needed.
    if (rth_ || returning_ || fs_action_ == swarm::Action::HOME) {return_home(t); return;}
    if (!leader_ok()) {   // no leader: stop but keep avoiding
      const auto r = avoid({0, 0, 0}, common_position()[2]);
      send_setpoint(r.velocity, {0, 0, 0}, pos_.heading, 0.0);
      // with the policy off the old behaviour: land after 5 s; with it on the policy (HOLD -> HOME) decides
      if (!fresh(leader_time_, failsafe_on_ ? 120.0 : 5.0)) {set_state(State::LAND, "sanal lider yok");}
      return;
    }

    propose_table(t);
    apply_table(t);

    const auto position = common_position();
    const auto leader = leader_now();
    swarm::Vec3 velocity{}, acceleration{};
    double yaw = pos_.heading, yaw_rate = 0.0, altitude_ref = 0.0, error = 0.0;

    // a member/leaver without a slot: must not go to an unassigned target, stays solo where it is
    if (!in_table_ && (membership_ == DroneState::MEMBER || membership_ == DroneState::LEAVING)) {
      // a member whose slot was released for silence (link is back): rejoins on its own
      auto_rejoin_ = membership_ == DroneState::MEMBER;
      solo_goal_ = position;
      set_membership(DroneState::SOLO, auto_rejoin_ ? "tabloda slot yok, yeniden katilacak" : "tabloda slot yok");
    }
    // when it leaves the failure state (LAYER), a pending rejoin starts
    if (auto_rejoin_ && membership_ == DroneState::SOLO && fs_action_ == swarm::Action::CONTINUE && !want_join_) {
      want_join_ = true;
      auto_rejoin_ = false;
      RCLCPP_INFO(get_logger(), "yeniden katilma basliyor");
    }

    // joining goes to the slot in the table, leaving (while I still have a slot in the table) goes above the slot
    const bool use_slot = in_table_ && membership_ != DroneState::SOLO;
    if (use_slot) {
      auto slot = test_swap(tracker_->sample(t), t);
      if (membership_ == DroneState::JOINING) {
        // descend once seated in the slot horizontally
        const double horizontal = horizontal_error(leader, slot.position, position);
        if (horizontal < 2.5) {descending_ = true;}
        if (horizontal > 5.0) {descending_ = false;}
        if (!descending_) {slot.position[2] -= join_height_;}
      }
      if (membership_ == DroneState::LEAVING) {slot.position[2] -= join_height_;}
      const auto cmd = swarm::follow(leader, slot.position, position, cfg_, slot.velocity, slot.acceleration);
      velocity = cmd.velocity;
      acceleration = cmd.acceleration;
      yaw = cmd.yaw;
      yaw_rate = cmd.yaw_rate;
      error = cmd.slot_error;
      altitude_ref = leader.position[2] + slot.position[2];
      if (fs_action_ == swarm::Action::LAYER) {   // blind/cut off: follow the VL horizontally, move to the own layer vertically
        altitude_ref = layer_down();
        velocity[2] = std::clamp(0.5 * (altitude_ref - position[2]), -1.5, 1.5);
        acceleration[2] = 0.0;
      }
    } else {
      // solo flight (or waiting to be taken into the table)
      // the join target follows the formation's altitude (the formation may still be on the ground)
      if (want_join_ || membership_ == DroneState::JOINING) {
        solo_goal_[2] = join_down();
        solo_goal_[2] = gated_down(solo_goal_[2], position);
      }
      if (fs_action_ == swarm::Action::LAYER || fs_action_ == swarm::Action::HOLD) {
        solo_goal_[2] = layer_down();
      }
      const auto goal = solo_goal_;
      velocity = swarm::go_to(goal, position, solo_speed_);
      altitude_ref = goal[2];
    }

    update_membership(position, altitude_ref, error);

    const auto safe = avoid(velocity, altitude_ref);
    // so that the feed-forward acceleration does not conflict with the avoidance command
    send_setpoint(safe.velocity, safe.active ? swarm::Vec3{} : acceleration, yaw, yaw_rate);
    record(t, use_slot && membership_ == DroneState::MEMBER, error, safe);
  }

  // 1) climb vertically to the own altitude layer  2) go above the takeoff point  3) descend
  void return_home(double t) {
    const auto position = common_position();
    if (!returning_) {
      returning_ = true;
      return_started_ = steady();
      homing_ = std::make_unique<swarm::HomeReturn>(
        position, home_,
        -(mission_.takeoff_alt + join_height_ + return_layer_ * (id_ - 1)));
      want_join_ = false;
      membership_ = DroneState::SOLO;
      RCLCPP_INFO(get_logger(), "Eve donus basladi t=%.1f", t);
    }
    const auto safe = avoid(
      swarm::go_to(homing_->goal(position), position, solo_speed_), homing_->down(), false);
    send_setpoint(safe.velocity, {}, pos_.heading, 0.0);
    record(t, false, 0.0, safe);

    const double away = std::hypot(position[0] - home_[0], position[1] - home_[1]);
    const bool over_home = homing_->arrived(position, {pos_.vx, pos_.vy, pos_.vz});
    if (over_home || steady() - return_started_ > 300.0) {
      RCLCPP_INFO(get_logger(), "ev uzakligi %.2f m", away);
      set_state(State::LAND, over_home ? "evin ustunde" : "donus zaman asimi, oldugu yere");
    }
  }

  double horizontal_error(
    const swarm::LeaderState & leader, const swarm::Vec3 & offset, const swarm::Vec3 & p) const
  {
    const double c = std::cos(leader.yaw), s = std::sin(leader.yaw);
    return std::hypot(
      leader.position[0] + c * offset[0] - s * offset[1] - p[0],
      leader.position[1] + s * offset[0] + c * offset[1] - p[1]);
  }

  // Position relative to the leader (the time VL) when joining starts: everyone uses this FROZEN value, so
  // the Hungarian input is the same on every drone. Rounded to 0.5 m.
  void freeze_join_offset() {
    const auto leader = leader_now();
    const auto p = common_position();
    const double c = std::cos(leader.yaw), s = std::sin(leader.yaw);
    const double n = p[0] - leader.position[0], e = p[1] - leader.position[1];
    join_offset_ = {std::round((c * n + s * e) * 2.0) / 2.0, std::round((-s * n + c * e) * 2.0) / 2.0, 0.0};
  }

  void update_membership(const swarm::Vec3 & position, double altitude_ref, double error) {
    if (membership_ == DroneState::LEAVING) {
      // become solo once separated enough vertically
      if (!in_table_ || std::abs(position[2] - altitude_ref) < 1.5) {
        solo_goal_ = above_formation(position);
        set_membership(DroneState::SOLO, "ayrildi");
      }
    } else if (membership_ == DroneState::SOLO) {
      if (has_pending_goal_) {
        solo_goal_ = pending_goal_;
        has_pending_goal_ = false;
      }
      if (want_join_ && std::abs(position[2] - join_down()) < 1.5) {
        want_join_ = false;
        in_table_ = false;
        applied_ = 0;
        descending_ = false;
        freeze_join_offset();
        set_membership(DroneState::JOINING, "katilma irtifasinda");
      }
    } else if (membership_ == DroneState::JOINING) {
      if (in_table_ && descending_ && error < 2.0) {set_membership(DroneState::MEMBER, "slota oturdu");}
    }
  }

  // TEST ONLY: from swap_time on, slide to the partner's slot
  swarm::Slot test_swap(swarm::Slot slot, double t) const {
    if (swap_with_ <= 0 || !table_.goals.count(static_cast<uint8_t>(swap_with_)) || t <= swap_time_) {
      return slot;
    }
    const auto other = partner_tracker_->sample(t);
    const double d = mission_.transition;
    const double x = std::min(1.0, (t - swap_time_) / d);
    const double k = x * x * (3.0 - 2.0 * x), dk = 6.0 * x * (1.0 - x) / d;
    for (int a = 0; a < 3; ++a) {
      const double gap = other.position[a] - slot.position[a];
      slot.velocity[a] += k * (other.velocity[a] - slot.velocity[a]) + dk * gap;
      slot.position[a] += k * gap;
    }
    return slot;
  }

  void record(double t, bool member, double error, const swarm::AvoidanceResult & safe) {
    min_neighbor_ = std::min(min_neighbor_, safe.nearest);
    if (safe.active) {++avoid_ticks_;}
    if (member) {
      sum_sq_ += error * error;
      max_error_ = std::max(max_error_, error);
      ++samples_;
    }
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "t=%.1f uyelik=%u slot_hatasi=%.2f m irtifa=%.1f m komsu=%.1f m kacinma=%d tablo=v%u/%zu",
      t, membership_, error, -common_position()[2], safe.nearest, safe.active, applied_,
      table_.goals.size());
  }

  void land() {
    if (!armed()) {
      RCLCPP_INFO(
        get_logger(),
        "Ozet: uyeyken slot hatasi rms=%.2f m, en buyuk=%.2f m, en yakin komsu=%.2f m, kacinma=%.1f s",
        samples_ ? std::sqrt(sum_sq_ / samples_) : 0.0, max_error_, min_neighbor_,
        0.05 * static_cast<double>(avoid_ticks_));
      const auto p = common_position();
      RCLCPP_INFO(
        get_logger(), "inis noktasi kuzey=%.2f dogu=%.2f, kendi kalkis noktasindan %.2f m",
        p[0], p[1], std::hypot(p[0] - home_[0], p[1] - home_[1]));
      set_state(State::DONE, "indi");
      return;
    }
    // if the pilot switched to another mode do not command again
    const bool landing = status_.nav_state == VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
    if (!landing && offboard() && ticks_++ % 20 == 0) {send_command(VehicleCommand::VEHICLE_CMD_NAV_LAND);}
  }

  swarm::MissionConfig mission_;
  swarm::FollowerConfig cfg_;
  double arm_lead_{3.0}, join_height_{8.0}, solo_speed_{4.0}, min_altitude_{8.0};
  bool auto_arm_{false}, avoidance_on_{true}, late_{false};
  uint8_t id_{1}, system_id_{1}, membership_{DroneState::SOLO};
  uint32_t hash_{0}, applied_{0};
  std::set<uint8_t> initial_;
  std::map<uint8_t, Peer> peers_;
  swarm::Table table_;
  double reg_stamp_{0.0};
  bool reg_manual_{false};
  std::string reg_formation_;
  swarm::Vec3 join_offset_{};   // frozen at the moment of joining
  std::unique_ptr<swarm::SlotTracker> tracker_, partner_tracker_;
  std::unique_ptr<swarm::Avoidance> avoidance_;
  bool in_table_{false}, want_join_{false}, descending_{false}, has_pending_goal_{false};
  swarm::Vec3 solo_goal_{}, pending_goal_{}, home_{};
  bool returning_{false}, rth_{false};
  double return_started_{0.0};
  std::unique_ptr<swarm::HomeReturn> homing_;
  double return_layer_{6.0}, column_radius_{10.0};
  std::unique_ptr<swarm::Failsafe> failsafe_;
  std::unique_ptr<swarm::LinkImpairment> link_;
  swarm::Action fs_action_{swarm::Action::CONTINUE};
  bool failsafe_on_{true}, auto_rejoin_{false};
  double slot_release_{30.0}, drain_start_{-1.0}, battery_time_{0.0};
  float battery_{-1.0F};
  int64_t swap_with_{0};
  double swap_time_{0.0};

  State state_{State::WAIT};
  VehicleLocalPosition pos_{};
  VehicleStatus status_{};
  FusedLeader leader_{};
  double pos_time_{0.0}, status_time_{0.0}, leader_time_{0.0};
  size_t ticks_{0}, samples_{0}, avoid_ticks_{0};
  double sum_sq_{0.0}, max_error_{0.0};
  double min_neighbor_{std::numeric_limits<double>::infinity()};
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  std::unique_ptr<swarm::SwarmClock> clock_;

  rclcpp::Publisher<OffboardControlMode>::SharedPtr mode_pub_;
  rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<DroneState>::SharedPtr state_pub_;
  rclcpp::Publisher<SlotTable>::SharedPtr table_pub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr pos_sub_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<BatteryStatus>::SharedPtr battery_sub_;
  rclcpp::Subscription<FusedLeader>::SharedPtr leader_sub_;
  rclcpp::Subscription<DroneState>::SharedPtr peer_sub_;
  rclcpp::Subscription<SlotTable>::SharedPtr table_sub_;
  rclcpp::Subscription<SwarmCommand>::SharedPtr command_sub_;
  rclcpp::TimerBase::SharedPtr timer_, table_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FormationFollower>());
  rclcpp::shutdown();
  return 0;
}

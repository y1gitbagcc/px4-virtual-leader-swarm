#pragma once
// Swarm with variable membership: who proposes, when the table is renewed, slot transitions.
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "swarm/formation.hpp"

namespace swarm {

struct Table {
  uint32_t version{0};
  uint8_t proposer{0};   // informational
  double apply_time{0.0};
  std::string formation;
  bool manual{false};
  std::map<uint8_t, Vec3> goals;   // in the leader body frame
};

// Content digest (EXCLUDING version and proposer): shows whether two drones found the same table.
uint32_t content_hash(const Table & table);

// Strict total order: higher version, then earlier apply_time, then smaller content digest wins.
// Same content in the same order: newer() is false. So everyone picks the same proposal, no leader needed.
bool newer(const Table & candidate, const Table & current);

// Table members + joiners - confirmed leavers. A silent drone KEEPS its slot.
std::set<uint8_t> desired_ids(
  const Table & table, const std::set<uint8_t> & joining, const std::set<uint8_t> & solo);

// Proposal each drone computes from the entries IT sees. With identical inputs the result is identical.
struct ProposalInput {
  const Table * current{nullptr};
  std::set<uint8_t> joining, solo;            // from fresh broadcasts
  std::map<uint8_t, Vec3> join_offsets;       // frozen offset PUBLISHED by the joiner
  std::string formation;
  bool manual{false};
  double spacing{10.0}, transition{12.0}, lead{2.0};
  double now{0.0};                            // mission time (s)
  uint8_t proposer{0};
};
// std::nullopt if nothing changed or the previous transition is still running.
std::optional<Table> propose(const ProposalInput & in);

// from: each drone's current slot (for a newcomer its position relative to the leader).
Table make_table(
  uint32_t version, uint8_t proposer, double apply_time, const std::string & formation,
  const std::map<uint8_t, Vec3> & from, double spacing);

// A single drone's slot: smooth from the old slot to the new one, at the same time as everyone else.
class SlotTracker {
public:
  explicit SlotTracker(double transition) : transition_(transition) {}
  void reset(const Vec3 & slot);                       // in this slot immediately
  void move_to(const Vec3 & goal, double start_time);  // transition starting at start_time
  Slot sample(double t) const;
  const Vec3 & goal() const {return to_;}

private:
  double transition_;
  Vec3 from_{};
  Vec3 to_{};
  double start_{0.0};
};

}  // namespace swarm

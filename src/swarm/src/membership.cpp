#include "swarm/membership.hpp"

#include <algorithm>
#include <cmath>

namespace swarm {

uint32_t content_hash(const Table & t) {
  uint32_t hash = 2166136261u;
  auto mix = [&hash](uint32_t v) {hash = (hash ^ v) * 16777619u;};
  for (const char ch : t.formation) {mix(static_cast<uint8_t>(ch));}
  mix(t.manual ? 1u : 0u);
  for (const auto & [id, goal] : t.goals) {
    mix(id);
    for (const double v : goal) {mix(static_cast<uint32_t>(static_cast<int32_t>(std::lround(v * 1000.0))));}
  }
  return hash;
}

bool newer(const Table & a, const Table & b) {
  if (a.version != b.version) {return a.version > b.version;}
  if (a.apply_time != b.apply_time) {return a.apply_time < b.apply_time;}
  return content_hash(a) < content_hash(b);
}

std::optional<Table> propose(const ProposalInput & in) {
  const Table & cur = *in.current;
  if (in.now + in.lead < cur.apply_time + in.transition) {return std::nullopt;}   // transition in progress
  const auto ids = desired_ids(cur, in.joining, in.solo);
  std::set<uint8_t> have;
  for (const auto & [id, goal] : cur.goals) {have.insert(id);}
  if (ids == have && in.formation == cur.formation && in.manual == cur.manual) {return std::nullopt;}
  // the apply time is rounded to a 0.5 s grid: drones that see the same event at the same time agree on the time
  const double apply = std::ceil((in.now + in.lead) * 2.0) / 2.0;
  std::map<uint8_t, Vec3> from;
  for (const auto id : ids) {
    const auto current = cur.goals.find(id);
    const auto joined = in.join_offsets.find(id);
    from[id] = current != cur.goals.end() ? current->second :
      joined != in.join_offsets.end() ? joined->second : Vec3{};
  }
  Table next = make_table(cur.version + 1, in.proposer, apply, in.formation, from, in.spacing);
  next.manual = in.manual;
  return next;
}

std::set<uint8_t> desired_ids(
  const Table & table, const std::set<uint8_t> & joining, const std::set<uint8_t> & solo)
{
  std::set<uint8_t> ids = joining;
  for (const auto & [id, goal] : table.goals) {ids.insert(id);}
  for (const auto id : solo) {ids.erase(id);}
  return ids;
}

Table make_table(
  uint32_t version, uint8_t proposer, double apply_time, const std::string & formation,
  const std::map<uint8_t, Vec3> & from, double spacing)
{
  Table table;
  table.version = version;
  table.proposer = proposer;
  table.apply_time = apply_time;
  table.formation = formation;
  const size_t n = from.size();
  if (n == 0) {return table;}
  const auto slots = formation_offsets(formation, n, spacing);
  std::vector<std::vector<double>> cost;
  for (const auto & [id, start] : from) {
    std::vector<double> row;
    for (const auto & slot : slots) {
      double sum = 0.0;
      for (int a = 0; a < 3; ++a) {sum += std::pow(start[a] - slot[a], 2);}
      row.push_back(sum);
    }
    cost.push_back(row);
  }
  const auto chosen = hungarian(cost);
  size_t i = 0;
  for (const auto & [id, start] : from) {table.goals[id] = slots[chosen[i++]];}
  return table;
}

void SlotTracker::reset(const Vec3 & slot) {
  from_ = to_ = slot;
  start_ = 0.0;
}

void SlotTracker::move_to(const Vec3 & goal, double start_time) {
  from_ = sample(start_time).position;
  to_ = goal;
  start_ = start_time;
}

Slot SlotTracker::sample(double t) const {
  const double x = std::clamp((t - start_) / transition_, 0.0, 1.0);
  const double s = x * x * x * (10.0 + x * (-15.0 + 6.0 * x));
  const double ds = x * x * (30.0 + x * (-60.0 + 30.0 * x)) / transition_;
  const double dds = x * (60.0 + x * (-180.0 + 120.0 * x)) / (transition_ * transition_);
  Slot out;
  for (int a = 0; a < 3; ++a) {
    out.position[a] = from_[a] + (to_[a] - from_[a]) * s;
    out.velocity[a] = (to_[a] - from_[a]) * ds;
    out.acceleration[a] = (to_[a] - from_[a]) * dds;
  }
  return out;
}

}  // namespace swarm

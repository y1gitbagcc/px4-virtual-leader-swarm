#pragma once
// Formation slots, Hungarian assignment and the time-based transition plan.
// Slots are in the leader body frame: [forward, right, down].
#include <cstdint>
#include <string>
#include <vector>

#include "swarm/leader.hpp"

namespace swarm {

// "arrow" (arrowhead), "line" (line abreast), "square" (grid). Centroid at the leader.
std::vector<Vec3> formation_offsets(const std::string & name, size_t count, double spacing);

// result[i] = column assigned to row i; total cost is minimal. cost must be square.
std::vector<size_t> hungarian(const std::vector<std::vector<double>> & cost);

struct Slot {
  Vec3 position{};
  Vec3 velocity{};
  Vec3 acceleration{};
};

}  // namespace swarm

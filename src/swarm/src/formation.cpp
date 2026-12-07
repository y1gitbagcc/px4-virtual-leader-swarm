#include "swarm/formation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace swarm {

std::vector<Vec3> formation_offsets(const std::string & name, size_t count, double spacing) {
  std::vector<Vec3> out(count, Vec3{});
  if (name == "line") {
    for (size_t i = 0; i < count; ++i) {out[i][1] = static_cast<double>(i) * spacing;}
  } else if (name == "arrow") {
    const double leg = spacing * std::sqrt(0.5);
    for (size_t i = 1; i < count; ++i) {
      const double k = static_cast<double>((i + 1) / 2);
      out[i] = {-k * leg, (i % 2 ? -k : k) * leg, 0.0};
    }
  } else if (name == "square") {
    const auto columns = static_cast<size_t>(std::ceil(std::sqrt(static_cast<double>(count))));
    for (size_t i = 0; i < count; ++i) {
      out[i] = {-static_cast<double>(i / columns) * spacing,
        static_cast<double>(i % columns) * spacing, 0.0};
    }
  } else {
    throw std::invalid_argument("bilinmeyen formasyon: " + name);
  }
  Vec3 center{};
  for (const auto & p : out) {
    for (int a = 0; a < 3; ++a) {center[a] += p[a] / static_cast<double>(count);}
  }
  for (auto & p : out) {
    for (int a = 0; a < 3; ++a) {p[a] -= center[a];}
  }
  return out;
}

std::vector<size_t> hungarian(const std::vector<std::vector<double>> & cost) {
  const size_t n = cost.size();
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> u(n + 1), v(n + 1);
  std::vector<size_t> match(n + 1), way(n + 1);
  for (size_t i = 1; i <= n; ++i) {
    match[0] = i;
    size_t j0 = 0;
    std::vector<double> best(n + 1, inf);
    std::vector<bool> used(n + 1, false);
    do {
      used[j0] = true;
      const size_t i0 = match[j0];
      double delta = inf;
      size_t j1 = 0;
      for (size_t j = 1; j <= n; ++j) {
        if (used[j]) {continue;}
        const double reduced = cost[i0 - 1][j - 1] - u[i0] - v[j];
        if (reduced < best[j]) {best[j] = reduced; way[j] = j0;}
        if (best[j] < delta) {delta = best[j]; j1 = j;}
      }
      for (size_t j = 0; j <= n; ++j) {
        if (used[j]) {
          u[match[j]] += delta;
          v[j] -= delta;
        } else {
          best[j] -= delta;
        }
      }
      j0 = j1;
    } while (match[j0] != 0);
    do {
      match[j0] = match[way[j0]];
      j0 = way[j0];
    } while (j0 != 0);
  }
  std::vector<size_t> result(n);
  for (size_t j = 1; j <= n; ++j) {result[match[j] - 1] = j - 1;}
  return result;
}

}  // namespace swarm

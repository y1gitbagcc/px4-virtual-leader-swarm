#pragma once
// Shifting between GPS-referenced local NED frames (good enough for a few km).
#include <cmath>

#include "swarm/leader.hpp"

namespace swarm {

// NED position of the (lat, lon, alt) point relative to the mission origin.
inline Vec3 geo_to_ned(
  double lat, double lon, double alt, double origin_lat, double origin_lon, double origin_alt)
{
  constexpr double RAD = 3.14159265358979323846 / 180.0;
  constexpr double EARTH_RADIUS_M = 6371000.0;   // same as PX4
  return {
    (lat - origin_lat) * RAD * EARTH_RADIUS_M,
    (lon - origin_lon) * RAD * EARTH_RADIUS_M * std::cos(origin_lat * RAD),
    -(alt - origin_alt)};
}

}  // namespace swarm

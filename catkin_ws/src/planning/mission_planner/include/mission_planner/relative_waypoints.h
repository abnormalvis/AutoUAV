#ifndef MISSION_PLANNER_RELATIVE_WAYPOINTS_H
#define MISSION_PLANNER_RELATIVE_WAYPOINTS_H

#include <cmath>
#include <stdexcept>
#include <vector>

namespace mission_planner
{

struct Point3d
{
  double x;
  double y;
  double z;
};

inline bool finitePoint(const Point3d& point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

// Offsets are in the same fixed local axes as the origin, not body/yaw axes.
inline std::vector<Point3d> relativeWaypoints(const Point3d& origin,
                                               const std::vector<Point3d>& offsets)
{
  if (!finitePoint(origin) || offsets.empty()) {
    throw std::invalid_argument("A finite origin and at least one waypoint are required");
  }

  std::vector<Point3d> result;
  result.reserve(offsets.size());
  for (const Point3d& offset : offsets) {
    const Point3d target{origin.x + offset.x, origin.y + offset.y, origin.z + offset.z};
    if (!finitePoint(offset) || !finitePoint(target)) {
      throw std::invalid_argument("Waypoint offsets and absolute targets must be finite");
    }
    result.push_back(target);
  }
  return result;
}

inline bool reachedWaypoint(const Point3d& current, const Point3d& target, double tolerance)
{
  if (!finitePoint(current) || !finitePoint(target) || !std::isfinite(tolerance) || tolerance <= 0.0) {
    throw std::invalid_argument("Positions and positive arrival tolerance must be finite");
  }
  return std::hypot(std::hypot(current.x - target.x, current.y - target.y),
                    current.z - target.z) <= tolerance;
}

}  // namespace mission_planner

#endif

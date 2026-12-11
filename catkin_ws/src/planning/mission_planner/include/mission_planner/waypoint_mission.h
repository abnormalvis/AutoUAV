#ifndef MISSION_PLANNER_WAYPOINT_MISSION_H
#define MISSION_PLANNER_WAYPOINT_MISSION_H

#include <cmath>
#include <stdexcept>
#include <vector>

#include "mission_planner/relative_waypoints.h"

namespace mission_planner
{

enum class FlightMode { OTHER, OFFBOARD, AUTO_LAND };
enum class MissionState { WAIT_READY, PRESTREAM, WAIT_START, ARMING, TAKEOFF, WAYPOINT,
                          LAND_REQUEST, LANDING, HOLD_FAILURE, COMPLETE, ABORTED };
enum class MissionAction { NONE, HOLD, ARM, TRACK, LAND };

struct MissionInput
{
  bool connected = false;
  bool pose_valid = false;
  bool estimator_valid = false;
  bool bridge_valid = false;
  bool rc_valid = false;
  bool landed = false;
  bool armed = false;
  FlightMode mode = FlightMode::OTHER;
  Point3d position{0.0, 0.0, 0.0};
};

struct MissionConfig
{
  double takeoff_height;
  double arrival_tolerance;
  double prestream_duration;
  double arrival_duration;
  double stage_timeout;
  double failure_hold_duration;
  std::vector<Point3d> waypoints;
};

struct MissionOutput
{
  MissionState state;
  MissionAction action;
  Point3d target;
};

class WaypointMission
{
public:
  explicit WaypointMission(const MissionConfig& config) : config_(config)
  {
    if (!positive(config.takeoff_height) || !positive(config.arrival_tolerance) ||
        !positive(config.prestream_duration) || !positive(config.arrival_duration) ||
        !positive(config.stage_timeout) || !positive(config.failure_hold_duration) ||
        config.waypoints.empty()) {
      throw std::invalid_argument("Mission parameters must be finite and positive");
    }
    for (const auto& point : config.waypoints) {
      if (!finitePoint(point) || point.z < config.takeoff_height) {
        throw std::invalid_argument("Waypoints must be finite and at or above takeoff height");
      }
    }
  }

  bool start()
  {
    if (state_ != MissionState::WAIT_START || start_requested_) {
      return false;
    }
    start_requested_ = true;
    return true;
  }

  MissionOutput update(double now, const MissionInput& input)
  {
    if (!std::isfinite(now) || (have_time_ && now < last_time_)) {
      state_ = MissionState::ABORTED;
      return output(MissionAction::NONE);
    }
    have_time_ = true;
    last_time_ = now;
    if (state_ == MissionState::ABORTED || state_ == MissionState::COMPLETE) {
      return output(MissionAction::NONE);
    }

    const bool healthy = input.connected && input.pose_valid && input.estimator_valid &&
                         input.bridge_valid && input.rc_valid && finitePoint(input.position);
    if (state_ == MissionState::WAIT_READY) {
      if (!healthy) {
        return output(MissionAction::NONE);
      }
      if (input.armed || !input.landed || input.mode != FlightMode::OTHER) {
        state_ = MissionState::ABORTED;
        return output(MissionAction::NONE);
      }
      origin_ = target_ = input.position;
      targets_ = relativeWaypoints(origin_, config_.waypoints);
      transition(MissionState::PRESTREAM, now);
    }

    if (!healthy) {
      state_ = MissionState::ABORTED;
      return output(MissionAction::NONE);
    }
    if (state_ == MissionState::PRESTREAM) {
      if (input.armed || !input.landed) {
        state_ = MissionState::ABORTED;
        return output(MissionAction::NONE);
      }
      if (input.mode == FlightMode::OFFBOARD) {
        if (now - entered_ < config_.prestream_duration) {
          state_ = MissionState::ABORTED;
          return output(MissionAction::NONE);
        }
        transition(MissionState::WAIT_START, now);
      } else if (input.mode != FlightMode::OTHER) {
        state_ = MissionState::ABORTED;
        return output(MissionAction::NONE);
      }
      return output(MissionAction::HOLD);
    }

    if (state_ == MissionState::LANDING) {
      if (input.landed && !input.armed) {
        transition(MissionState::COMPLETE, now);
      } else if (input.mode != FlightMode::AUTO_LAND || now - entered_ > config_.stage_timeout) {
        transition(MissionState::ABORTED, now);
      }
      return output(MissionAction::NONE);
    }
    if (state_ == MissionState::LAND_REQUEST && input.mode == FlightMode::AUTO_LAND) {
      transition(MissionState::LANDING, now);
      return output(MissionAction::NONE);
    }
    if (input.mode != FlightMode::OFFBOARD) {
      transition(MissionState::ABORTED, now);
      return output(MissionAction::NONE);
    }
    if (state_ == MissionState::HOLD_FAILURE) {
      if (!input.armed || now - entered_ >= config_.failure_hold_duration) {
        transition(MissionState::ABORTED, now);
        return output(MissionAction::NONE);
      }
      return output(MissionAction::HOLD);
    }
    if (state_ == MissionState::WAIT_START) {
      if (input.armed || !input.landed) {
        transition(MissionState::ABORTED, now);
        return output(MissionAction::NONE);
      }
      if (start_requested_) {
        transition(MissionState::ARMING, now);
        return output(MissionAction::ARM);
      }
      return output(MissionAction::HOLD);
    }
    if (now - entered_ > config_.stage_timeout) {
      target_ = input.position;
      transition(MissionState::HOLD_FAILURE, now);
      return output(MissionAction::HOLD);
    }
    if (state_ == MissionState::ARMING) {
      if (!input.armed) {
        return output(MissionAction::ARM);
      }
      target_ = {origin_.x, origin_.y, origin_.z + config_.takeoff_height};
      transition(MissionState::TAKEOFF, now);
    } else if (!input.armed) {
      transition(MissionState::ABORTED, now);
      return output(MissionAction::NONE);
    }

    if (state_ == MissionState::TAKEOFF || state_ == MissionState::WAYPOINT) {
      if (reachedWaypoint(input.position, target_, config_.arrival_tolerance)) {
        if (!arriving_) {
          arriving_ = true;
          arrival_started_ = now;
        }
        if (now - arrival_started_ >= config_.arrival_duration) {
          if (state_ == MissionState::TAKEOFF) {
            index_ = 0;
            target_ = targets_[index_];
            transition(MissionState::WAYPOINT, now);
          } else if (++index_ < targets_.size()) {
            target_ = targets_[index_];
            transition(MissionState::WAYPOINT, now);
          } else {
            target_ = input.position;
            transition(MissionState::LAND_REQUEST, now);
          }
        }
      } else {
        arriving_ = false;
      }
    }
    return output(state_ == MissionState::LAND_REQUEST ? MissionAction::LAND : MissionAction::TRACK);
  }

private:
  static bool positive(double value) { return std::isfinite(value) && value > 0.0; }
  MissionOutput output(MissionAction action) const { return {state_, action, target_}; }
  void transition(MissionState next, double now)
  {
    state_ = next;
    entered_ = now;
    arriving_ = false;
  }

  MissionConfig config_;
  MissionState state_ = MissionState::WAIT_READY;
  Point3d origin_{0.0, 0.0, 0.0};
  Point3d target_{0.0, 0.0, 0.0};
  std::vector<Point3d> targets_;
  std::size_t index_ = 0;
  double entered_ = 0.0;
  double arrival_started_ = 0.0;
  double last_time_ = 0.0;
  bool have_time_ = false;
  bool start_requested_ = false;
  bool arriving_ = false;
};

}  // namespace mission_planner

#endif

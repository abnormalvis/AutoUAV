#include <algorithm>
#include <cmath>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include <XmlRpcValue.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/EstimatorStatus.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <ros/ros.h>
#include <sensor_msgs/BatteryState.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>

#include "mission_planner/waypoint_mission.h"

namespace mp = mission_planner;

class WaypointSimNode
{
public:
  WaypointSimNode() : nh_(), private_nh_("~")
  {
    bool enabled = false;
    bool sim_time = false;
    private_nh_.param("enable_simulation", enabled, false);
    nh_.param("/use_sim_time", sim_time, false);
    if (!enabled || !sim_time) {
      throw std::runtime_error("Simulation requires enable_simulation=true and /use_sim_time=true");
    }

    mp::MissionConfig config;
    private_nh_.param("takeoff_height", config.takeoff_height, 1.0);
    private_nh_.param("arrival_tolerance", config.arrival_tolerance, 0.2);
    private_nh_.param("prestream_duration", config.prestream_duration, 2.0);
    private_nh_.param("arrival_duration", config.arrival_duration, 1.0);
    private_nh_.param("stage_timeout", config.stage_timeout, 60.0);
    private_nh_.param("failure_hold_duration", config.failure_hold_duration, 3.0);
    private_nh_.param("input_timeout", input_timeout_, 0.5);
    private_nh_.param("slow_input_timeout", slow_input_timeout_, 3.0);
    private_nh_.param("max_setpoint_speed", max_speed_, 0.3);
    private_nh_.param("min_battery_fraction", min_battery_, 0.25);
    private_nh_.param("rc_center_tolerance", rc_tolerance_, 100);
    if (!std::isfinite(input_timeout_) || input_timeout_ <= 0 ||
        !std::isfinite(slow_input_timeout_) || slow_input_timeout_ < input_timeout_ ||
        !std::isfinite(max_speed_) || max_speed_ <= 0 ||
        !std::isfinite(min_battery_) || min_battery_ <= 0 || min_battery_ > 1 ||
        rc_tolerance_ <= 0 || rc_tolerance_ > 500) {
      throw std::runtime_error("Invalid simulation safety parameters");
    }
    XmlRpc::XmlRpcValue waypoints;
    if (!private_nh_.getParam("waypoints", waypoints) ||
        waypoints.getType() != XmlRpc::XmlRpcValue::TypeArray || waypoints.size() == 0) {
      throw std::runtime_error("waypoints must be a non-empty array of [x,y,z] offsets");
    }
    for (int i = 0; i < waypoints.size(); ++i) {
      auto& point = waypoints[i];
      if (point.getType() != XmlRpc::XmlRpcValue::TypeArray || point.size() != 3) {
        throw std::runtime_error("Each waypoint must contain exactly three coordinates");
      }
      config.waypoints.push_back({number(point[0]), number(point[1]), number(point[2])});
    }
    mission_.reset(new mp::WaypointMission(config));

    state_sub_ = nh_.subscribe("/mavros/state", 1, &WaypointSimNode::stateCallback, this);
    pose_sub_ = nh_.subscribe("/mavros/local_position/pose", 1, &WaypointSimNode::poseCallback, this);
    estimator_sub_ = nh_.subscribe("/mavros/estimator_status", 1, &WaypointSimNode::estimatorCallback, this);
    extended_sub_ = nh_.subscribe("/mavros/extended_state", 1, &WaypointSimNode::extendedCallback, this);
    rc_sub_ = nh_.subscribe("/mavros/rc/in", 1, &WaypointSimNode::rcCallback, this);
    battery_sub_ = nh_.subscribe("/mavros/battery", 1, &WaypointSimNode::batteryCallback, this);
    bridge_sub_ = nh_.subscribe("/vins_mavros_bridge/valid", 1, &WaypointSimNode::bridgeCallback, this);
    setpoint_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 1);
    state_pub_ = private_nh_.advertise<std_msgs::String>("state", 1, true);
    start_service_ = private_nh_.advertiseService("start", &WaypointSimNode::startCallback, this);
    arm_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    timer_ = nh_.createTimer(ros::Duration(0.05), &WaypointSimNode::timerCallback, this);
    ROS_WARN("SITL prototype only: never connect to a real flight controller");
  }

private:
  static double number(XmlRpc::XmlRpcValue& value)
  {
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) return static_cast<int>(value);
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) return static_cast<double>(value);
    throw std::runtime_error("Waypoint coordinates must be numbers");
  }

  bool fresh(const ros::WallTime& stamp, double timeout) const
  {
    return !stamp.isZero() && (ros::WallTime::now() - stamp).toSec() <= timeout;
  }
  void stateCallback(const mavros_msgs::State::ConstPtr& msg) { state_ = *msg; state_time_ = ros::WallTime::now(); }
  void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) { pose_ = *msg; pose_time_ = ros::WallTime::now(); }
  void estimatorCallback(const mavros_msgs::EstimatorStatus::ConstPtr& msg) { estimator_ = *msg; estimator_time_ = ros::WallTime::now(); }
  void extendedCallback(const mavros_msgs::ExtendedState::ConstPtr& msg) { extended_ = *msg; extended_time_ = ros::WallTime::now(); }
  void rcCallback(const mavros_msgs::RCIn::ConstPtr& msg) { rc_ = *msg; rc_time_ = ros::WallTime::now(); }
  void batteryCallback(const sensor_msgs::BatteryState::ConstPtr& msg) { battery_ = *msg; battery_time_ = ros::WallTime::now(); }
  void bridgeCallback(const std_msgs::Bool::ConstPtr& msg) { bridge_ = msg->data; bridge_time_ = ros::WallTime::now(); }

  mp::MissionInput input() const
  {
    mp::MissionInput result;
    result.connected = fresh(state_time_, slow_input_timeout_) && state_.connected;
    const auto& p = pose_.pose.position;
    const auto& q = pose_.pose.orientation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    result.pose_valid = fresh(pose_time_, input_timeout_) && std::isfinite(norm) && norm > 0.9 && norm < 1.1;
    result.position = {p.x, p.y, p.z};
    result.estimator_valid = fresh(estimator_time_, slow_input_timeout_) && estimator_.attitude_status_flag &&
        estimator_.velocity_horiz_status_flag && estimator_.velocity_vert_status_flag &&
        (estimator_.pos_horiz_rel_status_flag || estimator_.pos_horiz_abs_status_flag) &&
        (estimator_.pos_vert_abs_status_flag || estimator_.pos_vert_agl_status_flag) &&
        !estimator_.gps_glitch_status_flag && !estimator_.accel_error_status_flag;
    result.bridge_valid = fresh(bridge_time_, input_timeout_) && bridge_ && fresh(battery_time_, slow_input_timeout_) &&
        battery_.present && std::isfinite(battery_.percentage) && battery_.percentage >= min_battery_;
    result.rc_valid = fresh(rc_time_, input_timeout_) && rc_.channels.size() >= 4;
    if (result.rc_valid) {
      for (std::size_t i = 0; i < 4; ++i) {
        if (std::abs(static_cast<int>(rc_.channels[i]) - 1500) > rc_tolerance_) result.rc_valid = false;
      }
    }
    result.landed = fresh(extended_time_, slow_input_timeout_) &&
        extended_.landed_state == mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND;
    if (!fresh(extended_time_, slow_input_timeout_)) result.connected = false;
    result.armed = state_.armed;
    result.mode = state_.mode == "OFFBOARD" ? mp::FlightMode::OFFBOARD :
                  state_.mode == "AUTO.LAND" ? mp::FlightMode::AUTO_LAND : mp::FlightMode::OTHER;
    return result;
  }

  bool startCallback(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    const auto current = input();
    const auto output = mission_->update(ros::Time::now().toSec(), current);
    response.success = output.state == mp::MissionState::WAIT_START && mission_->start();
    response.message = response.success ? "Start accepted" : "Not ready for start";
    return true;
  }

  static const char* stateName(mp::MissionState state)
  {
    switch (state) {
      case mp::MissionState::WAIT_READY: return "WAIT_READY";
      case mp::MissionState::PRESTREAM: return "PRESTREAM";
      case mp::MissionState::WAIT_START: return "WAIT_START";
      case mp::MissionState::ARMING: return "ARMING";
      case mp::MissionState::TAKEOFF: return "TAKEOFF";
      case mp::MissionState::WAYPOINT: return "WAYPOINT";
      case mp::MissionState::LAND_REQUEST: return "LAND_REQUEST";
      case mp::MissionState::LANDING: return "LANDING";
      case mp::MissionState::HOLD_FAILURE: return "HOLD_FAILURE";
      case mp::MissionState::COMPLETE: return "COMPLETE";
      case mp::MissionState::ABORTED: return "ABORTED";
    }
    return "UNKNOWN";
  }

  void timerCallback(const ros::TimerEvent&)
  {
    const ros::Time now = ros::Time::now();
    const mp::MissionInput current = input();
    const mp::MissionOutput output = mission_->update(now.toSec(), current);
    std_msgs::String status;
    status.data = stateName(output.state);
    if (status.data != last_state_) {
      ROS_WARN_STREAM("SITL mission state: " << status.data);
      if (output.state == mp::MissionState::ABORTED) {
        ROS_ERROR_STREAM("Mission stopped; connected=" << current.connected
                         << " pose=" << current.pose_valid << " estimator=" << current.estimator_valid
                         << " bridge_and_battery=" << current.bridge_valid << " rc=" << current.rc_valid
                         << " armed=" << current.armed << " mode=" << state_.mode);
      }
      state_pub_.publish(status);
      last_state_ = status.data;
    }
    if (output.action == mp::MissionAction::NONE) {
      have_setpoint_ = false;
      return;
    }
    if (!have_setpoint_) {
      setpoint_ = pose_;
      have_setpoint_ = true;
      last_setpoint_time_ = now;
    }
    const double dt = std::max(0.0, std::min(0.1, (now - last_setpoint_time_).toSec()));
    last_setpoint_time_ = now;
    auto& p = setpoint_.pose.position;
    const double dx = output.target.x - p.x, dy = output.target.y - p.y, dz = output.target.z - p.z;
    const double distance = std::hypot(std::hypot(dx, dy), dz);
    if (distance > 0.0) {
      const double scale = std::min(1.0, max_speed_ * dt / distance);
      p.x += scale * dx; p.y += scale * dy; p.z += scale * dz;
    }
    setpoint_.header.stamp = now;
    setpoint_pub_.publish(setpoint_);
    if (pending_.valid() && pending_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      if (!pending_.get()) ROS_WARN("SITL flight service request was rejected");
    }
    if (!pending_.valid() && (now - last_request_).toSec() >= 1.0) {
      if (output.action == mp::MissionAction::ARM) {
        last_request_ = now;
        auto client = arm_client_;
        pending_ = std::async(std::launch::async, [client]() mutable {
          mavros_msgs::CommandBool srv;
          srv.request.value = true;
          return client.call(srv) && srv.response.success;
        });
      } else if (output.action == mp::MissionAction::LAND) {
        last_request_ = now;
        auto client = mode_client_;
        pending_ = std::async(std::launch::async, [client]() mutable {
          mavros_msgs::SetMode srv;
          srv.request.custom_mode = "AUTO.LAND";
          return client.call(srv) && srv.response.mode_sent;
        });
      }
    }
  }

  ros::NodeHandle nh_, private_nh_;
  ros::Subscriber state_sub_, pose_sub_, estimator_sub_, extended_sub_, rc_sub_, battery_sub_, bridge_sub_;
  ros::Publisher setpoint_pub_, state_pub_;
  ros::ServiceServer start_service_;
  ros::ServiceClient arm_client_, mode_client_;
  ros::Timer timer_;
  std::unique_ptr<mp::WaypointMission> mission_;
  mavros_msgs::State state_;
  geometry_msgs::PoseStamped pose_, setpoint_;
  mavros_msgs::EstimatorStatus estimator_;
  mavros_msgs::ExtendedState extended_;
  mavros_msgs::RCIn rc_;
  sensor_msgs::BatteryState battery_;
  bool bridge_ = false, have_setpoint_ = false;
  double input_timeout_, slow_input_timeout_, max_speed_, min_battery_;
  int rc_tolerance_;
  ros::WallTime state_time_, pose_time_, estimator_time_, extended_time_, rc_time_, battery_time_, bridge_time_;
  ros::Time last_request_, last_setpoint_time_;
  std::future<bool> pending_;
  std::string last_state_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "waypoint_sim");
  try {
    WaypointSimNode node;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM("Waypoint simulation refused to start: " << error.what());
    return 1;
  }
  return 0;
}

#ifndef OFFBOARD_PLANNER_TRACKER_H
#define OFFBOARD_PLANNER_TRACKER_H

#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/Altitude.h>
#include <mavros_msgs/EstimatorStatus.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <ros/ros.h>
#include <sensor_msgs/BatteryState.h>
#include <std_msgs/Empty.h>
#include <string>

namespace offboard
{
class PlannerTracker
{
public:
  explicit PlannerTracker(const ros::NodeHandle& nh);
  void run();

private:
  void stateCallback(const mavros_msgs::State::ConstPtr& msg);
  void goCallback(const std_msgs::Empty::ConstPtr& msg);
  void altitudeCallback(const mavros_msgs::Altitude::ConstPtr& msg);
  void estimatorStatusCallback(const mavros_msgs::EstimatorStatus::ConstPtr& msg);
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
  void commandCallback(const quadrotor_msgs::PositionCommand::ConstPtr& msg);
  void localPositionCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
  void rcCallback(const mavros_msgs::RCIn::ConstPtr& msg);
  void batteryCallback(const sensor_msgs::BatteryState::ConstPtr& msg);

  // Inputs are in the VIO/EGO ENU world frame. MAVROS converts the ROS message
  // to NED for the FCU, so do not transform these values here.
  void publishVelocitySetpoint(double vx_enu, double vy_enu, double vz_enu, double yaw_enu,
                               double yaw_rate = 0.0, bool use_yaw_rate = false);

  // Hold `target_enu` using velocity feedback (origin-free): velocity =
  // position_gain * (target_enu - current_enu). Keeps the VIO world frame
  // inside the node and never publishes an absolute position that PX4 would
  // interpret in its own, different, local-NED origin.
  void holdAt(const geometry_msgs::Point& target_enu, double yaw_enu);

  bool requestMode(const std::string& mode);
  bool arm();
  bool disarm();
  double currentYaw() const;
  bool bootstrapEstimateReady(const ros::Time& now) const;
  bool positionEstimateReady(const ros::Time& now) const;
  bool vioOdometryFresh(const ros::Time& now) const;
  bool localPositionFresh(const ros::Time& now) const;
  bool batteryLow(const ros::Time& now) const;
  bool rcKillActive(const ros::Time& now) const;      // hard kill -> disarm
  bool rcStickTakeover(const ros::Time& now) const;   // pilot took sticks -> land

  // Height above the recorded takeoff ground, in metres, positive up. MAVROS
  // exposes local position in ROS ENU, where upward motion increases z.
  double heightAboveGround(double ground_z_enu) const;

  ros::NodeHandle nh_;
  ros::Subscriber state_sub_;
  ros::Subscriber go_sub_;
  ros::Subscriber altitude_sub_;
  ros::Subscriber estimator_status_sub_;
  ros::Subscriber odom_sub_;
  ros::Subscriber command_sub_;
  ros::Subscriber local_pos_sub_;
  ros::Subscriber rc_sub_;
  ros::Subscriber battery_sub_;
  ros::Publisher setpoint_pub_;
  ros::Publisher trigger_pub_;
  ros::ServiceClient mode_client_;
  ros::ServiceClient arm_client_;

  mavros_msgs::State state_;
  mavros_msgs::Altitude altitude_;
  mavros_msgs::EstimatorStatus estimator_status_;
  nav_msgs::Odometry odom_;
  quadrotor_msgs::PositionCommand command_;
  geometry_msgs::PoseStamped local_pos_;
  mavros_msgs::RCIn rc_;
  sensor_msgs::BatteryState battery_;
  ros::Time state_received_;
  ros::Time altitude_received_;
  ros::Time estimator_status_received_;
  ros::Time odom_received_;
  ros::Time command_received_;
  ros::Time local_pos_received_;
  ros::Time rc_received_;
  ros::Time battery_received_;
  bool go_requested_ = false;
  bool have_altitude_ = false;
  bool have_estimator_status_ = false;
  bool have_odom_ = false;
  bool have_command_ = false;
  bool have_local_pos_ = false;
  bool have_rc_ = false;
  bool have_battery_ = false;
  bool stale_hold_active_ = false;
  geometry_msgs::Point stale_hold_position_;

  // Flight-phase parameters.
  double takeoff_height_ = 0.5;
  double takeoff_vertical_speed_ = 0.25;
  double takeoff_tolerance_ = 0.15;
  double yaw_excitation_rate_ = 0.12;
  double yaw_excitation_duration_ = 1.5;
  double offboard_prestream_duration_ = 1.5;
  double sensor_timeout_ = 0.5;
  double vio_stable_duration_ = 2.0;
  double vio_init_timeout_ = 30.0;
  double bootstrap_timeout_ = 5.0;  // was 15.0: an open-loop climb must not run long
  double land_request_retry_ = 1.0;
  double position_gain_ = 0.8;
  double max_velocity_ = 0.8;
  double command_timeout_ = 0.5;

  // Localization / frame parameters.
  std::string odom_topic_ = "/localization/odometry";

  // Safety interlocks.
  double max_altitude_ = 1.5;          // AGL ceiling, positive up
  // Gross-frame-mismatch detector (a jumped/stale command or a frame
  // disagreement), NOT a tight tracking fuse. Must be set LARGER than the
  // largest expected waypoint distance or the drone will never reach it.
  double max_position_error_ = 3.0;
  double min_battery_fraction_ = 0.2;  // land below this battery fraction
  double rc_center_tolerance_ = 150.0; // PWM units around 1500
  int rc_kill_channel_ = -1;           // 0-based channel; -1 disables the kill switch
  double rc_kill_threshold_ = 1700.0;  // channel value above this = kill

  // Climb robustness.
  double climb_stall_timeout_ = 2.0;   // abort if no upward progress for this long
  double min_climb_progress_ = 0.05;   // metres of progress that resets the stall timer
};
}

#endif

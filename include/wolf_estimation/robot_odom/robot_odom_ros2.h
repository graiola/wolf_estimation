#ifndef ROBOT_ODOM_ROS2_H
#define ROBOT_ODOM_ROS2_H

// ROS2 headers
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/transform_datatypes.h>
#include <tf2_eigen/tf2_eigen.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>

// WoLF msgs
#include <wolf_msgs/msg/contact_forces.hpp>
#include <wolf_msgs/msg/controller_state.hpp>

// WoLF estimation
#include "wolf_estimation/robot_odom/robot_odom.h"

namespace wolf_estimation
{

class RobotOdomEstimatorRos : public RobotOdomEstimator
{
public:
  enum estimator_state_t { IDLE=0, ACTIVE };

  const std::string CLASS_NAME = "RobotOdomEstimatorRos";

  /**
   * @brief Shared pointer to RobotOdomEstimatorRos
   */
  typedef std::shared_ptr<RobotOdomEstimatorRos> Ptr;

  /**
   * @brief Shared pointer to const RobotOdomEstimatorRos
   */
  typedef std::shared_ptr<const RobotOdomEstimatorRos> ConstPtr;

  RobotOdomEstimatorRos(const rclcpp::Node::SharedPtr& node);

  void measurementsCallback(const sensor_msgs::msg::JointState::ConstSharedPtr &joints_msg,
                            const sensor_msgs::msg::Imu::ConstSharedPtr &imu_msg,
                            const wolf_msgs::msg::ContactForces::ConstSharedPtr &cf_msg);

  void controllerStateCallback(const wolf_msgs::msg::ControllerState::SharedPtr state_msg);

private:
  void publishOdom(const Eigen::Affine3d &pose, const Eigen::Matrix6d &pose_cov, const Eigen::Vector6d twist, const Eigen::Matrix6d &twist_cov);
  void updateBaseFoot(const Eigen::Affine3d& odom_T_base);

  // ROS2 node object
  rclcpp::Node::SharedPtr nh_;

  // Message filter subscribers
  message_filters::Subscriber<sensor_msgs::msg::JointState> joint_state_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Imu> imu_sub_;
  message_filters::Subscriber<wolf_msgs::msg::ContactForces> cf_sub_;

  // Define synchronization policy for 3 topics
  typedef message_filters::sync_policies::ExactTime<
    sensor_msgs::msg::JointState,
    sensor_msgs::msg::Imu,
    wolf_msgs::msg::ContactForces
  > SyncPolicy;

  // Synchronizer
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

  rclcpp::Subscription<wolf_msgs::msg::ControllerState>::SharedPtr controller_state_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
  rclcpp::Time t_;
  rclcpp::Time t_prev_;

  Eigen::Vector3d contact_force_;
  Eigen::Vector3d base_rpy_;
  Eigen::Vector3d base_xyz_;

  nav_msgs::msg::Odometry odom_msg_;
  geometry_msgs::msg::TransformStamped tf_msg_;

  std::string basefoot_frame_id_;
  std::string odom_frame_id_;

  bool publish_basefoot_;
  std::string controller_state_;
  estimator_state_t estimator_state_;

  // For basefoot
  Eigen::Affine3d base_T_basefoot_;
  Eigen::Affine3d odom_T_basefoot_;
  Eigen::Matrix3d hf_R_base_;
  Eigen::Matrix3d odom_R_hf_;
};

} // namespace wolf_estimation

#endif  // ROBOT_ODOM_ROS2_H

/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef VISUAL_ODOM_ROS_H
#define VISUAL_ODOM_ROS_H

#include <ros/ros.h>
#include <tf2/transform_datatypes.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
  #include <tf2_geometry_msgs/tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#elif __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
  #include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
  #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif
#if __has_include(<tf2_eigen/tf2_eigen/tf2_eigen.hpp>)
  #include <tf2_eigen/tf2_eigen/tf2_eigen.hpp>
#elif __has_include(<tf2_eigen/tf2_eigen/tf2_eigen.h>)
  #include <tf2_eigen/tf2_eigen/tf2_eigen.h>
#elif __has_include(<tf2_eigen/tf2_eigen.hpp>)
  #include <tf2_eigen/tf2_eigen.hpp>
#else
  #include <tf2_eigen/tf2_eigen.h>
#endif
#include <nav_msgs/Odometry.h>

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>

#include <wolf_controller_utils/basefoot_estimator.h>

#include "wolf_estimation/visual_odom/visual_odom.h"

namespace wolf_estimation {

class VisualEstimatorRos
{

public:

  const std::string CLASS_NAME = "VisualEstimatorRos";

  /**
   * @brief Shared pointer to VisualEstimatorRos
   */
  typedef std::shared_ptr<VisualEstimatorRos> Ptr;

  /**
   * @brief Shared pointer to const VisualEstimatorRos
   */
  typedef std::shared_ptr<const VisualEstimatorRos> ConstPtr;


  VisualEstimatorRos(ros::NodeHandle& nh);

  ~VisualEstimatorRos() {}

  void init();

  void singleCameraCallback(const nav_msgs::Odometry::ConstPtr& odom_msg);

  void multiCameraCallback(const nav_msgs::Odometry::ConstPtr &odom_msg_1, const nav_msgs::Odometry::ConstPtr& odom_msg_2);

protected:

  std::string tf_prefix_;
  std::string basefoot_frame_id_;
  std::string base_frame_id_;
  std::string odom_frame_id_;
  std::string odom_topic_;
  bool basefoot_estimation_on_;
  bool initial_height_offset_on_;
  bool publish_tf_odom_;
  double initial_height_;

  ros::NodeHandle nh_;
  ros::Subscriber single_camera_sub_;
  message_filters::Subscriber<nav_msgs::Odometry> multi_camera_0_sub_;
  message_filters::Subscriber<nav_msgs::Odometry> multi_camera_1_sub_;
  std::shared_ptr<message_filters::TimeSynchronizer<nav_msgs::Odometry,nav_msgs::Odometry>> multi_camera_sync_;
  nav_msgs::Odometry odom_msg_out_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  ros::Publisher odom_publisher_;
  ros::Time odom_pub_t_;
  ros::Time odom_pub_t_prev_;
  ros::Time basefoot_pub_t_;
  ros::Time basefoot_pub_t_prev_;
  std::vector<std::string> contact_names_;

  std::vector<bool> contacts_;
  std::vector<double> heights_;
  Eigen::Isometry3d odom_T_base_;
  Eigen::Isometry3d odom_T_basefoot_;
  Eigen::Isometry3d basefoot_T_base_;

  std::vector<VisualEstimator::Ptr> camera_estimators_;
  wolf_controller_utils::BasefootEstimator basefoot_estimator_;

  Eigen::Isometry3d tmp_isometry3d_;
  Eigen::Vector3d tmp_vector3d_;
  Eigen::Vector3d tmp_vector3d_1_;
  Eigen::Vector6d tmp_vector6d_;
  Eigen::Matrix6d tmp_matrix6d_;
  Eigen::Matrix6d tmp_matrix6d_1_;

private:

  void updateBasefoot(const Eigen::Isometry3d& odom_T_base);

  void updateCamera(const unsigned int& camera_id, const nav_msgs::Odometry::ConstPtr& odom_msg);

  void publishOdom(const Eigen::Isometry3d &pose, const Eigen::Matrix6d &pose_cov, const Eigen::Vector6d twist, const Eigen::Matrix6d &twist_cov);

  void publishBasefoot(const Eigen::Isometry3d &pose);

};

} // namespace

#endif

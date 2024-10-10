/*
 * Copyright (C) 2022 Gennaro Raiola
 * Author: Gennaro Raiola, Federico Rollo
 * email:  gennaro.raiola@gmail.com
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>
*/

#ifndef VISUAL_ODOM_ROS2_H
#define VISUAL_ODOM_ROS2_H

#include <rclcpp/rclcpp.hpp>
#include <tf2/transform_datatypes.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_eigen/tf2_eigen.h>
#include <nav_msgs/msg/odometry.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <wolf_controller_utils/basefoot_estimator.h>
#include "wolf_estimation/visual_odom/visual_odom.h"

namespace wolf_estimation {

class VisualEstimatorRos
{

  typedef message_filters::sync_policies::ExactTime<nav_msgs::msg::Odometry, nav_msgs::msg::Odometry> SyncPolicy;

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


  VisualEstimatorRos(rclcpp::Node::SharedPtr node);

  ~VisualEstimatorRos() {}

  void init();

  void singleCameraCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg);

  void multiCameraCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg_0, const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg_1);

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

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr single_camera_sub_;
  std::shared_ptr<message_filters::Subscriber<nav_msgs::msg::Odometry>> multi_camera_0_sub_;
  std::shared_ptr<message_filters::Subscriber<nav_msgs::msg::Odometry>> multi_camera_1_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> multi_camera_sync_;
  nav_msgs::msg::Odometry odom_msg_out_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::Time odom_pub_t_;
  rclcpp::Time odom_pub_t_prev_;
  rclcpp::Time basefoot_pub_t_;
  rclcpp::Time basefoot_pub_t_prev_;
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

  void updateCamera(const unsigned int& camera_id, const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg);

  void publishOdom(const Eigen::Isometry3d &pose, const Eigen::Matrix6d &pose_cov, const Eigen::Vector6d twist, const Eigen::Matrix6d &twist_cov);

  void publishBasefoot(const Eigen::Isometry3d &pose);

};

} // namespace wolf_estimation

#endif  // VISUAL_ODOM_ROS2_H

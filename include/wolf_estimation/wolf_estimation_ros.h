/*
 * Copyright (C) 2022 multidof
 * Author: Gennaro Raiola, Enrico Mingo Hoffman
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

#ifndef WOLF_ESTIMATION_ROS_H
#define WOLF_ESTIMATION_ROS_H

// ROS
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/Imu.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/TransformStamped.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <tf2/transform_datatypes.h>
#include <tf2_eigen/tf2_eigen.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>

// WoLF msgs
#include <wolf_msgs/ContactForces.h>

// WoLF estimation
#include "wolf_estimation/wolf_estimation.h"

namespace wolf_estimation
{

class BaseEstimatorRos : public BaseEstimator
{

public:

  const std::string CLASS_NAME = "BaseEstimatorRos";

  /**
   * @brief Shared pointer to BaseEstimatorRos
   */
  typedef std::shared_ptr<BaseEstimatorRos> Ptr;

  /**
   * @brief Shared pointer to const BaseEstimatorRos
   */
  typedef std::shared_ptr<const BaseEstimatorRos> ConstPtr;

  BaseEstimatorRos(ros::NodeHandle &nh);

  void callback(const sensor_msgs::JointState::ConstPtr& joints_msg,
                const sensor_msgs::Imu::ConstPtr& imu_msg,
                const wolf_msgs::ContactForces::ConstPtr& cf_msg);

private:

  std::shared_ptr<message_filters::TimeSynchronizer<sensor_msgs::JointState,sensor_msgs::Imu,wolf_msgs::ContactForces>> state_sub_;
  message_filters::Subscriber<sensor_msgs::JointState> joint_state_sub_;
  message_filters::Subscriber<sensor_msgs::Imu> imu_sub_;
  message_filters::Subscriber<wolf_msgs::ContactForces> cf_sub_;
  ros::Publisher odom_pub_;
  tf2_ros::TransformBroadcaster tf_pub_;
  ros::Time t_;
  ros::Time t_prev_;

  std::shared_ptr<ddynamic_reconfigure::DDynamicReconfigure> ddr_server_;

  Eigen::Vector3d contact_force_;

  Eigen::Vector3d base_rpy_;
  Eigen::Vector3d base_xyz_;

  nav_msgs::Odometry odom_msg_;
  geometry_msgs::TransformStamped tf_msg_;

  std::string odom_frame_id_;

};

} // namespace

#endif

/*
 * Copyright (C) 2022 Gennaro Raiola
 * Author: Gennaro Raiola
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

#ifdef ROS

// ROS
#include <ros/ros.h>

// WoLF estimation
#include "wolf_estimation/robot_odom/robot_odom_ros.h"

int main(int argc, char **argv)
{
  ros::init(argc, argv, "robot_odom_node");
  ros::NodeHandle nh("~");

  wolf_estimation::RobotOdomEstimatorRos estimator(nh);

  ros::spin();

  return 0;
}

#elif defined(ROS2)

// ROS2
#include <rclcpp/rclcpp.hpp>

// WoLF estimation
#include "wolf_estimation/robot_odom/robot_odom_ros2.h"

int main(int argc, char **argv)
{
  // Initialize the ROS 2 system
  rclcpp::init(argc, argv);

  // Create a node object
  auto node = std::make_shared<rclcpp::Node>("robot_odom_node");

  // Instantiate the RobotOdomEstimatorRos class
  wolf_estimation::RobotOdomEstimatorRos estimator(node);

  // Keep the node spinning to process callbacks
  rclcpp::spin(node);

  // Shutdown the ROS 2 system
  rclcpp::shutdown();

  return 0;
}

#endif

/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

/*
 * @brief visual_odom_node.cpp
 * Info about the odometry for the ROS navigation stack can be found here: http://wiki.ros.org/navigation/Tutorials/RobotSetup/Odom
 */

#ifdef ROS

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

#include "wolf_estimation/visual_odom/visual_odom_ros.h"

#define NODE_NAME "visual_odom_node"

int main(int argc, char** argv)
{
  std::string ns = NODE_NAME;

  ros::init(argc, argv, ns);

  ros::NodeHandle n(ns); // load the relative namespace

  wolf_estimation::VisualEstimatorRos estimator(n);
  estimator.init();

  ros::spin();

  return 0;
}

#elif defined(ROS2)

// ROS2
#include <rclcpp/rclcpp.hpp>

// WoLF estimation
#include "wolf_estimation/visual_odom/visual_odom_ros2.h"

int main(int argc, char **argv)
{
  // Initialize the ROS 2 system
  rclcpp::init(argc, argv);

  // Create a node object
  auto node = std::make_shared<rclcpp::Node>("visual_odom_node");

  // Instantiate the RobotOdomEstimatorRos class
  wolf_estimation::VisualEstimatorRos estimator(node);

  // Keep the node spinning to process callbacks
  rclcpp::spin(node);

  // Shutdown the ROS 2 system
  rclcpp::shutdown();

  return 0;
}

#endif

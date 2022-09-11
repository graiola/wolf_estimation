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

// ROS
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/Imu.h>
#include <nav_msgs/Odometry.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <tf2/transform_datatypes.h>
#include <tf2_eigen/tf2_eigen.h>

// WoLF msgs
#include <wolf_msgs/ContactForces.h>

// WoLF estimation
#include "wolf_estimation/wolf_estimation_ros.h"

// TODO:
// initialize the pose with an external source if available (like map)
// add tracking cameras odom (optional)
// weight imu by covariance
// publish odom and covariance (how do I compute that?)
// Runge kutta?
// Integrate in wolf_controller
// Plot the normalized contact forces

int main(int argc, char **argv)
{
  ros::init(argc, argv, "wolf_estimation_node");
  ros::NodeHandle nh("wolf_estimation_node");

  wolf_estimation::BaseEstimatorRos estimator(nh);

  ros::spin();

  return 0;
}

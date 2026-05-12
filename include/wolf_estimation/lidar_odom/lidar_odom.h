/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */


#ifndef LIDAR_ODOM_H
#define LIDAR_ODOM_H

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#if __has_include(<tf2_eigen/tf2_eigen/tf2_eigen.hpp>)
  #include <tf2_eigen/tf2_eigen/tf2_eigen.hpp>
#elif __has_include(<tf2_eigen/tf2_eigen/tf2_eigen.h>)
  #include <tf2_eigen/tf2_eigen/tf2_eigen.h>
#elif __has_include(<tf2_eigen/tf2_eigen.hpp>)
  #include <tf2_eigen/tf2_eigen.hpp>
#else
  #include <tf2_eigen/tf2_eigen.h>
#endif
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <std_srvs/Empty.h>
#include <wolf_controller_utils/converters.h>
#include <wolf_controller_utils/tools.h>
#include <wolf_msgs/SetPose.h>

namespace wolf_estimation {

class LidarOdometry
{

public:

  typedef std::shared_ptr<LidarOdometry> Ptr;

  LidarOdometry();

  void resetOdometry();

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg);

  bool setInitialPoseCallback(wolf_msgs::SetPose::Request& req, wolf_msgs::SetPose::Response& res);

  bool resetOdometryCallback(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res);

private:
  ros::NodeHandle nh_;
  ros::Subscriber cloud_sub_;
  ros::Publisher odometry_pub_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr previous_cloud_;
  bool use_icp_;
  bool publish_tf_;
  std::string target_frame_;
  std::string odom_frame_;
  std::string tf_prefix_;
  Eigen::Affine3d odom_T_pc_;
  Eigen::Affine3d pc_T_target_;
  Eigen::Affine3d odom_T_target_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  ros::ServiceServer set_initial_pose_srv_;
  ros::ServiceServer reset_odometry_srv_;

  double cov_x_    ;
  double cov_y_    ;
  double cov_z_    ;
  double cov_roll_ ;
  double cov_pitch_;
  double cov_yaw_  ;
};

} // namespace

#endif

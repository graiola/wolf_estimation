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

// WoLF estimation
#include "wolf_estimation/wolf_estimation_ros.h"

#ifdef LOGGER_ON
#include <rt_logger/rt_logger.h>
using namespace rt_logger;
#endif

namespace wolf_estimation
{

#define QUEUE_SIZE 100

// https://github.com/graiola/target_estimation/blob/master/include/target_estimation/geometry.hpp
inline void rotToRpy(const Eigen::Matrix3d& R, Eigen::Vector3d& rpy)
{
  rpy(0) = std::atan2(R(2,1),R(2,2));
  rpy(1) = std::atan2(-R(2,0),std::sqrt(R(2,1)*R(2,1)+R(2,2)*R(2,2)));
  rpy(2) = std::atan2(R(1,0),R(0,0));
}

BaseEstimatorRos::BaseEstimatorRos(ros::NodeHandle& nh)
  :BaseEstimator()
{
  // Get the robot urdf and srdf
  std::string urdf, srdf;
  if(!nh.getParam("/robot_description",urdf)) // Get the robot description from the global namespace "/"
  {
    throw std::runtime_error("No robot_description given in namespace /");
  }
  if(!nh.getParam("/robot_description_semantic",srdf)) // Get the robot semantic description from the global namespace "/"
  {
    throw std::runtime_error("No robot_description_semantic given in namespace /");
  }

  std::vector<std::string> contact_names = {"lf_foot","lh_foot","rf_foot","rh_foot"}; // FIXME
  std::string imu_name = "trunk_imu"; // FIXME

  t_ = t_prev_ = ros::Time::now();

  message_filters::Subscriber<sensor_msgs::JointState> joint_state_sub;
  message_filters::Subscriber<sensor_msgs::Imu> imu_sub;
  message_filters::Subscriber<wolf_msgs::ContactForces> cf_sub;

  std::string joint_states_topic = "/spot/joint_states"; // FIXME
  std::string imu_topic = "/spot/trunk_imu/data"; // FIXME
  std::string contact_forces_topic = "/spot/wolf_controller/contact_forces"; // FIXME

  odom_pub_ = nh.advertise<nav_msgs::Odometry>("/spot/wolf_estimation/odom",QUEUE_SIZE); // FIXME

  joint_state_sub.subscribe(nh,joint_states_topic,QUEUE_SIZE);
  imu_sub.subscribe(nh,imu_topic,QUEUE_SIZE);
  cf_sub.subscribe(nh,contact_forces_topic,QUEUE_SIZE);
  state_sub_ = std::make_shared<message_filters::TimeSynchronizer<sensor_msgs::JointState,sensor_msgs::Imu,wolf_msgs::ContactForces> >(joint_state_sub,imu_sub,cf_sub,QUEUE_SIZE);
  state_sub_->registerCallback(boost::bind(&BaseEstimatorRos::callback,this,_1,_2,_3));

  BaseEstimator(urdf,srdf,contact_names,imu_name);

  #ifdef LOGGER_ON
    rt_logger::RtLogger::getLogger().addPublisher("/wolf_estimation/base_xyz",base_xyz_);
    rt_logger::RtLogger::getLogger().addPublisher("/wolf_estimation/base_rpy",base_rpy_);
  #endif
}

void BaseEstimatorRos::callback(const sensor_msgs::JointState::ConstPtr &joints_msg, const sensor_msgs::Imu::ConstPtr &imu_msg, const wolf_msgs::ContactForces::ConstPtr &cf_msg)
{
  t_ = ros::Time::now();

  double dt = t_.toSec() - t_prev_.toSec();

  if(dt > 0.0)
  {
    // Get the measured q and qdot and set them
    for(unsigned int i =0;i<joints_msg->name.size();i++)
    {
      q_meas_(i+FLOATING_BASE_DOFS) = joints_msg->position[i];
      qdot_meas_(i+FLOATING_BASE_DOFS) = joints_msg->velocity[i];
    }

    // initialize
    if(isInitialized())
      init(q_meas_,qdot_meas_);

    // set imu orientation
    imu_quat_.w() = imu_msg->orientation.w;
    imu_quat_.x() = imu_msg->orientation.x;
    imu_quat_.y() = imu_msg->orientation.y;
    imu_quat_.z() = imu_msg->orientation.z;

    // set imu angular velocity
    imu_ang_vel_.x() = imu_msg->angular_velocity.x;
    imu_ang_vel_.y() = imu_msg->angular_velocity.y;
    imu_ang_vel_.z() = imu_msg->angular_velocity.z;

    // Set contact state
    for(unsigned int i=0; i<cf_msg->name.size(); i++)
    {
      contact_forces_[cf_msg->name[i]].x() = cf_msg->contact_forces[i].force.x;
      contact_forces_[cf_msg->name[i]].y() = cf_msg->contact_forces[i].force.y;
      contact_forces_[cf_msg->name[i]].z() = cf_msg->contact_forces[i].force.z;
      contact_states_[cf_msg->name[i]]     = cf_msg->contact[i];
    }

    // Update estimator
    update(dt);

    // Get xyz and rpy
    rotToRpy(base_pose_.linear(),base_rpy_);
    base_xyz_ = base_pose_.translation();

    // Publish odometry
    // The nav_msgs/Odometry message stores an estimate of the position and velocity of a robot in free space:
    // This represents an estimate of a position and velocity in free space.
    // The pose in this message should be specified in the coordinate frame given by header.frame_id (in our case odom)
    // The twist in this message should be specified in the coordinate frame given by the child_frame_id (in our case the basefootprint)
    odom_msg_.header.seq              ++;
    odom_msg_.header.stamp            = t_;
    odom_msg_.header.frame_id         = odom_frame_name_;
    odom_msg_.child_frame_id          = base_name_;
    odom_msg_.pose.pose               = tf2::toMsg(base_pose_);
    odom_msg_.twist.twist             = tf2::toMsg(base_twist_);
    //tf2::eigenToCovariance(pose_cov,odom_msg_out_.pose.covariance);
    //tf2::eigenToCovariance(twist_cov,odom_msg_out_.twist.covariance);
    odom_pub_.publish(odom_msg_);
  }

#ifdef LOGGER_ON
  rt_logger::RtLogger::getLogger().publish(t_);
#endif

  t_prev_ = t_;
}



} // namespace

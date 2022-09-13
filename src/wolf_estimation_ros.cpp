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
  // get ROS params
  std::vector<std::string> contact_names = {"lf_foot","lh_foot","rf_foot","rh_foot"};
  if(!nh.getParam("contact_names", contact_names))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"contact_names not provided, using default values");

  std::string imu_frame_id = "imu";
  if(!nh.getParam("imu_frame_id", imu_frame_id))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"imu_frame_id not provided, using default value "<<imu_frame_id);

  std::string base_frame_id = "base_link";
  if(!nh.getParam("base_frame_id", base_frame_id))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"base_frame_id not provided, using default value "<<base_frame_id);

  std::string odom_frame_id = "odom";
  if(!nh.getParam("odom_frame_id", odom_frame_id))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"odom_frame_id not provided, using default value "<<odom_frame_id);

  std::string joint_states_topic = "joint_states";
  if(!nh.getParam("joint_states_topic", joint_states_topic))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"joint_states_topic not provided, using default value "<<joint_states_topic);

  std::string imu_topic = "imu/data";
  if(!nh.getParam("imu_topic", imu_topic))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"imu_topic not provided, using default value "<<imu_topic);

  std::string contact_forces_topic = "contact_forces";
  if(!nh.getParam("contact_forces_topic", contact_forces_topic))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"contact_forces_topic not provided, using default value "<<contact_forces_topic);

  contact_names_ = contact_names;
  imu_frame_id_  = imu_frame_id;
  base_frame_id_ = base_frame_id;
  odom_frame_id_ = odom_frame_id;

  // Get the robot urdf and srdf from the ROS param server
  std::string urdf, srdf;
  if(!nh.getParam("/robot_description",urdf)) // Get the robot description from the global namespace "/"
  {
    throw std::runtime_error("No robot_description given in namespace /");
  }
  if(!nh.getParam("/robot_description_semantic",srdf)) // Get the robot semantic description from the global namespace "/"
  {
    throw std::runtime_error("No robot_description_semantic given in namespace /");
  }

  createRobotModel(urdf,srdf);
  createSolver();

#ifdef LOGGER_ON
  rt_logger::RtLogger::getLogger().addPublisher("wolf_estimation/base_xyz",base_xyz_);
  rt_logger::RtLogger::getLogger().addPublisher("wolf_estimation/base_rpy",base_rpy_);
#endif

  // DDynamic reconfigure
  ddr_server_.reset(new ddynamic_reconfigure::DDynamicReconfigure(nh));
  ddr_server_->registerVariable<double>("set_imu_task_lambda",getImuTaskLambda(),boost::bind(&BaseEstimator::setImuTaskLambda,this,_1),"set_imu_task_lambda",0.0,1000.0);
  ddr_server_->registerVariable<double>("set_basefoot_task_lambda",getBaseFootTaskLambda(),boost::bind(&BaseEstimator::setBaseFootTaskLambda,this,_1),"set_basefoot_task_lambda",0.0,1000.0);
  ddr_server_->registerVariable<double>("set_postural_task_lambda",getPosturalTaskLambda(),boost::bind(&BaseEstimator::setPosturalTaskLambda,this,_1),"set_postural_task_lambda",0.0,1000.0);
  ddr_server_->publishServicesTopics();

  t_ = t_prev_ = ros::Time::now();

  odom_pub_ = nh.advertise<nav_msgs::Odometry>("odom",QUEUE_SIZE);

  joint_state_sub_.subscribe(nh,joint_states_topic,QUEUE_SIZE);
  imu_sub_.subscribe(nh,imu_topic,QUEUE_SIZE);
  cf_sub_.subscribe(nh,contact_forces_topic,QUEUE_SIZE);
  state_sub_ = std::make_shared<message_filters::TimeSynchronizer<sensor_msgs::JointState,sensor_msgs::Imu,wolf_msgs::ContactForces> >(joint_state_sub_,imu_sub_,cf_sub_,QUEUE_SIZE);
  state_sub_->registerCallback(boost::bind(&BaseEstimatorRos::callback,this,_1,_2,_3));
}

void BaseEstimatorRos::callback(const sensor_msgs::JointState::ConstPtr &joints_msg, const sensor_msgs::Imu::ConstPtr &imu_msg, const wolf_msgs::ContactForces::ConstPtr &cf_msg)
{

  // initialize
  if(!isInitialized())
  {
    init(q_meas_,qdot_meas_);
    t_ = t_prev_ = ros::Time::now();
    return;
  }

  t_ = ros::Time::now();

  double dt = t_.toSec() - t_prev_.toSec();

  if(dt > 0.0)
  {

    ROS_INFO_ONCE_NAMED(CLASS_NAME,"State estimation started!");

    // Get the measured q and qdot and set them
    for(unsigned int i =0;i<joints_msg->name.size();i++)
    {
      q_meas_(i+FLOATING_BASE_DOFS) = joints_msg->position[i];
      qdot_meas_(i+FLOATING_BASE_DOFS) = joints_msg->velocity[i];
    }

    // set imu orientation
    imu_quat_.w() = imu_msg->orientation.w;
    imu_quat_.x() = imu_msg->orientation.x;
    imu_quat_.y() = imu_msg->orientation.y;
    imu_quat_.z() = imu_msg->orientation.z;

    // set imu angular velocity
    imu_ang_vel_.x() = imu_msg->angular_velocity.x;
    imu_ang_vel_.y() = imu_msg->angular_velocity.y;
    imu_ang_vel_.z() = imu_msg->angular_velocity.z;

    // set imu linear acceleration
    imu_lin_acc_.x() = imu_msg->linear_acceleration.x;
    imu_lin_acc_.y() = imu_msg->linear_acceleration.y;
    imu_lin_acc_.z() = imu_msg->linear_acceleration.z;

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

    // Publish TF msg
    // The navigation stack uses tf to determine the robot's location in the world and relate sensor data to a static map.
    tf_msg_ = tf2::eigenToTransform(base_pose_);
    tf_msg_.header.seq      ++;
    tf_msg_.header.stamp    = t_;
    tf_msg_.header.frame_id = odom_frame_id_;
    tf_msg_.child_frame_id  = base_frame_id_;
    tf_pub_.sendTransform(tf_msg_);

    // Publish odometry
    // The nav_msgs/Odometry message stores an estimate of the position and velocity of a robot in free space:
    // This represents an estimate of a position and velocity in free space.
    // The pose in this message should be specified in the coordinate frame given by header.frame_id (in our case odom)
    // The twist in this message should be specified in the coordinate frame given by the child_frame_id (in our case the basefootprint)
    odom_msg_.header.seq              ++;
    odom_msg_.header.stamp            = t_;
    odom_msg_.header.frame_id         = odom_frame_id_;
    odom_msg_.child_frame_id          = base_frame_id_;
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

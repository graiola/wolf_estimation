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
#include "wolf_estimation/wolf_estimation.h"

#ifdef LOGGER_ON
#include <rt_logger/rt_logger.h>
using namespace rt_logger;
#endif

#define QUEUE_SIZE 100
#define FLOATING_BASE_DOFS 6

static std::shared_ptr<message_filters::TimeSynchronizer<sensor_msgs::JointState,sensor_msgs::Imu,wolf_msgs::ContactForces>> _state_sub;
static ros::Publisher _odom_pub;
static ros::Time _t;
static ros::Time _t_prev;

static wolf_estimation::BaseEstimator::Ptr _estimator;

static Eigen::VectorXd _q_meas;
static Eigen::VectorXd _qdot_meas;
static Eigen::Quaterniond _imu_quat;
static Eigen::Vector3d _imu_ang_vel;
static Eigen::Vector3d _contact_force;
static Eigen::Affine3d _base_pose;
static Eigen::Vector6d _base_twist;
static Eigen::Vector3d _base_rpy;
static Eigen::Vector3d _base_xyz;

static nav_msgs::Odometry _odom_msg;

// https://github.com/graiola/target_estimation/blob/master/include/target_estimation/geometry.hpp
inline void rotToRpy(const Eigen::Matrix3d& R, Eigen::Vector3d& rpy)
{
  rpy(0) = std::atan2(R(2,1),R(2,2));
  rpy(1) = std::atan2(-R(2,0),std::sqrt(R(2,1)*R(2,1)+R(2,2)*R(2,2)));
  rpy(2) = std::atan2(R(1,0),R(0,0));
}

// TODO:
// initialize the pose with the odom from the tracking camera if available
// add tracking camera odom (optional)
// weight imu by covariance
// add height
// create wolf_estimation_ros
// publish odom and covariance (how do I compute that?)
// Runge kutta?
// Ideal contacts (resurrect Gazebo code)

void update(const sensor_msgs::JointState::ConstPtr& joints_msg,
            const sensor_msgs::Imu::ConstPtr& imu_msg,
            const wolf_msgs::ContactForces::ConstPtr& cf_msg)
{

  _t = ros::Time::now();

  double dt = _t.toSec() - _t_prev.toSec();

  if(dt > 0.0)
  {
    // Get the measured q and qdot
    for(unsigned int i =0;i<joints_msg->name.size();i++)
    {
      _q_meas(i+FLOATING_BASE_DOFS) = joints_msg->position[i];
      _qdot_meas(i+FLOATING_BASE_DOFS) = joints_msg->velocity[i];
    }

    // Initialize
    if(!_estimator->isInitialized())
      _estimator->init(_q_meas,_qdot_meas);

    // Set imu orientation
    _imu_quat.w() = imu_msg->orientation.w;
    _imu_quat.x() = imu_msg->orientation.x;
    _imu_quat.y() = imu_msg->orientation.y;
    _imu_quat.z() = imu_msg->orientation.z;
    _estimator->setMeasuredImuOrientation(_imu_quat);
    // set imu angular velocity
    _imu_ang_vel.x() = imu_msg->angular_velocity.x;
    _imu_ang_vel.y() = imu_msg->angular_velocity.y;
    _imu_ang_vel.z() = imu_msg->angular_velocity.z;
    _estimator->setMeasuredImuAngularVelocities(_imu_ang_vel);

    // Set joint state
    _estimator->setMeasuredJointPosition(_q_meas);
    _estimator->setMeasuredJointVelocity(_qdot_meas);

    // Set contact state
    for(unsigned int i=0; i<cf_msg->name.size(); i++)
    {
      _contact_force.x() = cf_msg->contact_forces[i].force.x;
      _contact_force.y() = cf_msg->contact_forces[i].force.y;
      _contact_force.z() = cf_msg->contact_forces[i].force.z;
      _estimator->setMeasuredContactForce(cf_msg->name[i],_contact_force);
      _estimator->setContactState(cf_msg->name[i],cf_msg->contact[i]);
    }

    // Update estimator
    _estimator->update(dt);

    // Get estimated pose
    _base_pose = _estimator->getEstimatedBasePose();
    _base_twist = _estimator->getEstimatedBaseTwist();

    rotToRpy(_base_pose.linear(),_base_rpy);
    _base_xyz = _base_pose.translation();

    // Publish odometry
    // The nav_msgs/Odometry message stores an estimate of the position and velocity of a robot in free space:
    // This represents an estimate of a position and velocity in free space.
    // The pose in this message should be specified in the coordinate frame given by header.frame_id (in our case odom)
    // The twist in this message should be specified in the coordinate frame given by the child_frame_id (in our case the basefootprint)
    _odom_msg.header.seq              ++;
    _odom_msg.header.stamp            = _t;
    _odom_msg.header.frame_id         = "world"; // FIXME
    _odom_msg.child_frame_id          = "base_link"; // FIXME
    _odom_msg.pose.pose               = tf2::toMsg(_base_pose);
    _odom_msg.twist.twist             = tf2::toMsg(_base_twist);
    //tf2::eigenToCovariance(pose_cov,odom_msg_out_.pose.covariance);
    //tf2::eigenToCovariance(twist_cov,odom_msg_out_.twist.covariance);
    _odom_pub.publish(_odom_msg);
  }

#ifdef LOGGER_ON
  rt_logger::RtLogger::getLogger().publish(_t);
#endif

  _t_prev = _t;
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "wolf_estimation_node");
  ros::NodeHandle root_nh;

  // Get the robot urdf and srdf
  std::string urdf, srdf;
  if(!root_nh.getParam("/robot_description",urdf)) // Get the robot description from the global namespace "/"
  {
    throw std::runtime_error("No robot_description given in namespace /");
  }
  if(!root_nh.getParam("/robot_description_semantic",srdf)) // Get the robot semantic description from the global namespace "/"
  {
    throw std::runtime_error("No robot_description_semantic given in namespace /");
  }

  std::vector<std::string> contact_names = {"lf_foot","lh_foot","rf_foot","rh_foot"}; // FIXME
  std::string imu_name = "trunk_imu"; // FIXME

  _estimator = std::make_shared<wolf_estimation::BaseEstimator>(urdf,srdf,contact_names,imu_name);

  _q_meas.resize(_estimator->getNumberOfJoints());
  _qdot_meas.resize(_estimator->getNumberOfJoints());

  _q_meas.setZero();
  _qdot_meas.setZero();
  _t = _t_prev = ros::Time::now();

  message_filters::Subscriber<sensor_msgs::JointState> joint_state_sub;
  message_filters::Subscriber<sensor_msgs::Imu> imu_sub;
  message_filters::Subscriber<wolf_msgs::ContactForces> cf_sub;

  std::string joint_states_topic = "/spot/joint_states"; // FIXME
  std::string imu_topic = "/spot/trunk_imu/data"; // FIXME
  std::string contact_forces_topic = "/spot/wolf_controller/contact_forces"; // FIXME

  _odom_pub = root_nh.advertise<nav_msgs::Odometry>("/spot/wolf_estimation/odom",QUEUE_SIZE); // FIXME

#ifdef LOGGER_ON
  RtLogger::getLogger().addPublisher("/spot/wolf_estimation/base_xyz",_base_xyz);
  RtLogger::getLogger().addPublisher("/spot/wolf_estimation/base_rpy",_base_rpy);
#endif

  joint_state_sub.subscribe(root_nh,joint_states_topic,QUEUE_SIZE);
  imu_sub.subscribe(root_nh,imu_topic,QUEUE_SIZE);
  cf_sub.subscribe(root_nh,contact_forces_topic,QUEUE_SIZE);
  _state_sub = std::make_shared<message_filters::TimeSynchronizer<sensor_msgs::JointState,sensor_msgs::Imu,wolf_msgs::ContactForces> >(joint_state_sub,imu_sub,cf_sub,QUEUE_SIZE);
  _state_sub->registerCallback(update);

  ros::spin();

  return 0;
}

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

// WoLF estimation
#include "wolf_estimation/robot_odom/robot_odom_ros2.h"

#ifdef LOGGER_ON
#include <rt_logger/rt_logger.h>
using namespace rt_logger;
#endif

namespace wolf_estimation
{

#define QUEUE_SIZE 100

RobotOdomEstimatorRos::RobotOdomEstimatorRos(const rclcpp::Node::SharedPtr &nh)
  : RobotOdomEstimator(), publish_basefoot_(false), estimator_state_(IDLE), nh_(nh)
{

  tf_pub_ = std::make_shared<tf2_ros::TransformBroadcaster>(nh_);

  // get ROS 2 parameters
  std::vector<std::string> contact_names = {"lf_foot", "lh_foot", "rf_foot", "rh_foot"};
  nh_->declare_parameter("contact_names", contact_names);
  nh_->get_parameter("contact_names", contact_names);

  std::string imu_frame_id = "imu_link";
  nh_->declare_parameter("imu_frame_id", imu_frame_id);
  nh_->get_parameter("imu_frame_id", imu_frame_id);

  std::string base_frame_id = "base_link";
  nh_->declare_parameter("base_frame_id", base_frame_id);
  nh_->get_parameter("base_frame_id", base_frame_id);

  std::string basefoot_frame_id = "base_footprint";
  nh_->declare_parameter("basefoot_frame_id", basefoot_frame_id);
  nh_->get_parameter("basefoot_frame_id", basefoot_frame_id);

  std::string odom_frame_id = "odom";
  nh_->declare_parameter("odom_frame_id", odom_frame_id);
  nh_->get_parameter("odom_frame_id", odom_frame_id);

  std::string joint_states_topic = "joint_states";
  nh_->declare_parameter("joint_states_topic", joint_states_topic);
  nh_->get_parameter("joint_states_topic", joint_states_topic);

  std::string imu_topic = "imu/data";
  nh_->declare_parameter("imu_topic", imu_topic);
  nh_->get_parameter("imu_topic", imu_topic);

  std::string controller_state_topic = "controller_state";
  nh_->declare_parameter("controller_state_topic", controller_state_topic);
  nh_->get_parameter("controller_state_topic", controller_state_topic);

  std::string contact_forces_topic = "contact_forces";
  nh_->declare_parameter("contact_forces_topic", contact_forces_topic);
  nh_->get_parameter("contact_forces_topic", contact_forces_topic);

  bool activate_base_height_task = false;
  nh_->declare_parameter("activate_base_height_task", activate_base_height_task);
  nh_->get_parameter("activate_base_height_task", activate_base_height_task);

  bool activate_odom_task = false;
  nh_->declare_parameter("activate_odom_task", activate_odom_task);
  nh_->get_parameter("activate_odom_task", activate_odom_task);

  bool activate_imu_linear_task = false;
  nh_->declare_parameter("activate_imu_linear_task", activate_imu_linear_task);
  nh_->get_parameter("activate_imu_linear_task", activate_imu_linear_task);

  bool twist_in_local_frame = true;
  nh_->declare_parameter("twist_in_local_frame", twist_in_local_frame);
  nh_->get_parameter("twist_in_local_frame", twist_in_local_frame);

  bool publish_tf = true;
  nh_->declare_parameter("publish_tf", publish_tf);
  nh_->get_parameter("publish_tf", publish_tf);

  bool publish_odom = true;
  nh_->declare_parameter("publish_odom", publish_odom);
  nh_->get_parameter("publish_odom", publish_odom);

  std::string odom_topic = "/odom";
  nh_->declare_parameter("odom_topic", odom_topic);
  nh_->get_parameter("odom_topic", odom_topic);

  // Save parameters
  contact_names_ = contact_names;
  imu_frame_id_ = imu_frame_id;
  base_frame_id_ = base_frame_id;
  odom_frame_id_ = odom_frame_id;
  basefoot_frame_id_ = basefoot_frame_id;
  twist_in_local_frame_ = twist_in_local_frame;
  publish_tf_ = publish_tf;
  publish_odom_ = publish_odom;

  // Get URDF and SRDF from ROS parameters
  std::string urdf, srdf;
  if (!nh_->get_parameter("robot_description", urdf))
  {
    throw std::runtime_error("No robot_description given in namespace ");
  }
  if (!nh_->get_parameter("robot_description_semantic", srdf))
  {
    throw std::runtime_error("No robot_description_semantic given in namespace ");
  }

  createRobotModel(urdf, srdf);
  createSolver(activate_base_height_task, activate_odom_task, activate_imu_linear_task);

#ifdef LOGGER_ON
  rt_logger::RtLogger::getLogger().addPublisher("wolf_estimation/base_xyz", base_xyz_);
  rt_logger::RtLogger::getLogger().addPublisher("wolf_estimation/base_rpy", base_rpy_);
#endif

  // Subscribe to controller state
  controller_state_sub_ = nh_->create_subscription<wolf_msgs::msg::ControllerState>(
        controller_state_topic, QUEUE_SIZE,
        std::bind(&RobotOdomEstimatorRos::controllerStateCallback, this, std::placeholders::_1));

  // Odometry publisher
  odom_pub_ = nh_->create_publisher<nav_msgs::msg::Odometry>(odom_topic, QUEUE_SIZE);

  // Set up message filters for synchronized subscriptions

  // Extract rmw_qos_profile_t from QoS
  auto sensor_data_qos = rclcpp::SensorDataQoS().get_rmw_qos_profile();

  // Set up message filters for synchronized subscriptions
  joint_state_sub_.subscribe(nh_, joint_states_topic, sensor_data_qos);
  imu_sub_.subscribe(nh_, imu_topic, sensor_data_qos);
  cf_sub_.subscribe(nh_, contact_forces_topic, sensor_data_qos);

  // Create the synchronizer with the defined policy and queue size
  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(QUEUE_SIZE), joint_state_sub_, imu_sub_, cf_sub_);

  sync_->registerCallback(std::bind(&RobotOdomEstimatorRos::measurementsCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
}

void RobotOdomEstimatorRos::measurementsCallback(
    const sensor_msgs::msg::JointState::ConstSharedPtr& joints_msg,
    const sensor_msgs::msg::Imu::ConstSharedPtr& imu_msg,
    const wolf_msgs::msg::ContactForces::ConstSharedPtr& cf_msg)
{
  // Process joint states, IMU, and contact forces similar to the original ROS 1 code.

  // Set the measured q and qdot
  for (unsigned int i = 0; i < joints_msg->name.size(); i++)
  {
    q_meas_(i + FLOATING_BASE_DOFS) = joints_msg->position[i];
    qdot_meas_(i + FLOATING_BASE_DOFS) = joints_msg->velocity[i];
  }

  // Set IMU orientation, angular velocity, and linear acceleration
  imu_quat_.w() = imu_msg->orientation.w;
  imu_quat_.x() = imu_msg->orientation.x;
  imu_quat_.y() = imu_msg->orientation.y;
  imu_quat_.z() = imu_msg->orientation.z;

  imu_ang_vel_.x() = imu_msg->angular_velocity.x;
  imu_ang_vel_.y() = imu_msg->angular_velocity.y;
  imu_ang_vel_.z() = imu_msg->angular_velocity.z;

  imu_lin_acc_.x() = imu_msg->linear_acceleration.x;
  imu_lin_acc_.y() = imu_msg->linear_acceleration.y;
  imu_lin_acc_.z() = imu_msg->linear_acceleration.z;

  // Set contact forces and contact states
  for (unsigned int i = 0; i < cf_msg->name.size(); i++)
  {
    contact_forces_[cf_msg->name[i]].x() = cf_msg->contact_forces[i].force.x;
    contact_forces_[cf_msg->name[i]].y() = cf_msg->contact_forces[i].force.y;
    contact_forces_[cf_msg->name[i]].z() = cf_msg->contact_forces[i].force.z;
    contact_states_[cf_msg->name[i]] = cf_msg->des_contact[i];
  }

  rclcpp::Time t = nh_->now();
  double dt = (t.seconds() - t_prev_.seconds());

  if(dt > 0.0 && dt < 0.1)
  {

    switch(estimator_state_)
    {

    case estimator_state_t::IDLE:

      base_pose_.translation().x();
      base_pose_.translation().y();
      base_pose_.translation().z() = estimateBaseRelativeHeight();
      base_pose_.linear() = imu_quat_.toRotationMatrix();

      if(controller_state_ == "ACTIVE")
        estimator_state_ = ACTIVE;
      break;

    case estimator_state_t::ACTIVE:
      if(controller_state_ == "ACTIVE")
      {
        // Initialize the estimator
        if(!isInitialized())
          init(q_meas_,qdot_meas_,base_pose_);

        // Update estimator
        update(dt);

      }
      else
      {
        estimator_state_ = IDLE;
        reset();
      }
      break;
    }

    // Get xyz and rpy
    wolf_controller_utils::rotToRpy(base_pose_.linear(),base_rpy_);
    base_xyz_ = base_pose_.translation();

    updateBaseFoot(base_pose_);

    // FIXME publish: odom_T_basefoot = odom_T_base * base_T_basefoot
    publishOdom(odom_T_basefoot_,getPoseCovariance(),base_twist_,getTwistCovariance());

#ifdef LOGGER_ON
    rt_logger::RtLogger::getLogger().publish(t_);
#endif
  }

  t_prev_ = t_;
}

void RobotOdomEstimatorRos::controllerStateCallback(const wolf_msgs::msg::ControllerState::SharedPtr state_msg)
{
  // Check flatline?
  // MUTEX?
  controller_state_ = state_msg->current_state;
}

void RobotOdomEstimatorRos::publishOdom(const Eigen::Affine3d &pose, const Eigen::Matrix6d &pose_cov, const Eigen::Vector6d twist, const Eigen::Matrix6d &twist_cov)
{
  // Publish TF msg
  // The navigation stack uses tf to determine the robot's location in the world and relate sensor data to a static map.
  if(publish_tf_)
  {
    tf_msg_ = tf2::eigenToTransform(pose);
    tf_msg_.header.stamp    = t_;
    tf_msg_.header.frame_id = odom_frame_id_;
    tf_msg_.child_frame_id  = basefoot_frame_id_;
    tf_pub_->sendTransform(tf_msg_);
  }

  // Publish odometry
  // The nav_msgs/Odometry message stores an estimate of the position and velocity of a robot in free space:
  // This represents an estimate of a position and velocity in free space.
  // The pose in this message should be specified in the coordinate frame given by header.frame_id (in our case odom)
  // The twist in this message should be specified in the coordinate frame given by the child_frame_id (in our case the basefootprint)
  if(publish_odom_)
  {
    odom_msg_.header.stamp        = tf_msg_.header.stamp;
    odom_msg_.header.frame_id     = tf_msg_.header.frame_id;
    odom_msg_.child_frame_id      = tf_msg_.child_frame_id;
    odom_msg_.pose.pose           = tf2::toMsg(pose);
    odom_msg_.twist.twist         = tf2::toMsg(twist);
    wolf_controller_utils::eigenToCovariance(pose_cov,odom_msg_.pose.covariance);
    wolf_controller_utils::eigenToCovariance(twist_cov,odom_msg_.twist.covariance);
    odom_pub_->publish(odom_msg_);
  }
}

void RobotOdomEstimatorRos::updateBaseFoot(const Eigen::Affine3d &odom_T_base)
{
  // Reset
  base_T_basefoot_.setIdentity();
  odom_T_basefoot_.setIdentity();
  hf_R_base_.setIdentity();
  odom_R_hf_.setIdentity();

  double base_yaw   = std::atan2(odom_T_base.linear()(1,0),odom_T_base.linear()(0,0));
  odom_R_hf_ = Eigen::AngleAxisd(base_yaw,Eigen::Vector3d::UnitZ());

  hf_R_base_ = odom_R_hf_.transpose() * odom_T_base.linear();

  // Create base_T_basefoot
  base_T_basefoot_.translation().x() = 0.0;
  base_T_basefoot_.translation().y() = 0.0;
  base_T_basefoot_.translation().z() = -estimateBaseRelativeHeight();
  base_T_basefoot_.linear() = hf_R_base_.transpose();

  // Create odom_T_basefoot
  odom_T_basefoot_ = odom_T_base * base_T_basefoot_;
}

} // namespace wolf_estimation

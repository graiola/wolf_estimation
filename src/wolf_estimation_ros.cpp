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

// NOTE: code taken from https://github.com/graiola/wolf_navigation/blob/master/wolf_navigation_utils/src/odom/odom_publisher.cpp
namespace tf2 {
void covarianceToEigen(const boost::array<double, 36>& in, Eigen::Matrix6d& out)
{
  //out = Eigen::Map<Eigen::Matrix<double,6,6> >(in.data());
  for(unsigned int i=0;i<6;i++)
    for(unsigned int j=0;j<6;j++)
      out(i,j) = in[i*6 + j];
}
void eigenToCovariance(const Eigen::Matrix6d& in, boost::array<double, 36>& out)
{
  //out = Eigen::Map<Eigen::Matrix<double,6,6> >(in.data());
  for(unsigned int i=0;i<6;i++)
    for(unsigned int j=0;j<6;j++)
      out[i*6 + j] = in(i,j);
}
}

namespace wolf_estimation
{

#define QUEUE_SIZE 100

OdomEstimatorRos::OdomEstimatorRos(ros::NodeHandle& nh)
  :OdomEstimator(), publish_basefoot_(false), estimator_state_(IDLE)
{
  // get ROS params
  std::vector<std::string> contact_names = {"lf_foot","lh_foot","rf_foot","rh_foot"};
  if(!nh.getParam("contact_names", contact_names))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"contact_names not provided, using default values");

  std::string imu_frame_id = "imu_link";
  if(!nh.getParam("imu_frame_id", imu_frame_id))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"imu_frame_id not provided, using default value "<<imu_frame_id);

  std::string base_frame_id = "base_link";
  if(!nh.getParam("base_frame_id", base_frame_id))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"base_frame_id not provided, using default value "<<base_frame_id);

  std::string basefoot_frame_id = "base_footprint";
  if(!nh.getParam("basefoot_frame_id", basefoot_frame_id))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"basefoot_frame_id not provided, using default value "<<basefoot_frame_id);

  std::string odom_frame_id = "odom";
  if(!nh.getParam("odom_frame_id", odom_frame_id))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"odom_frame_id not provided, using default value "<<odom_frame_id);

  std::string joint_states_topic = "joint_states";
  if(!nh.getParam("joint_states_topic", joint_states_topic))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"joint_states_topic not provided, using default value "<<joint_states_topic);

  std::string imu_topic = "imu/data";
  if(!nh.getParam("imu_topic", imu_topic))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"imu_topic not provided, using default value "<<imu_topic);

  std::string controller_state_topic = "controller_state";
  if(!nh.getParam("controller_state_topic", controller_state_topic))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"controller_state_topic not provided, using default value "<<controller_state_topic);

  std::string contact_forces_topic = "contact_forces";
  if(!nh.getParam("contact_forces_topic", contact_forces_topic))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"contact_forces_topic not provided, using default value "<<contact_forces_topic);

  bool activate_base_height_task = false;
  if(!nh.getParam("activate_base_height_task", activate_base_height_task))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"activate_base_height_task not provided, using default value "<< (activate_base_height_task ? "true" : "false"));

  bool activate_odom_task = false;
  if(!nh.getParam("activate_odom_task", activate_base_height_task))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"activate_odom_task not provided, using default value "<< (activate_odom_task ? "true" : "false"));

  bool activate_imu_linear_task = false;
  if(!nh.getParam("activate_imu_linear_task", activate_imu_linear_task))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"activate_imu_linear_task not provided, using default value "<< (activate_imu_linear_task ? "true" : "false"));

  bool twist_in_local_frame = true;
  if(!nh.getParam("twist_in_local_frame", twist_in_local_frame))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"twist_in_local_frame not provided, using default value "<< (twist_in_local_frame ? "true" : "false"));

  bool publish_tf = true;
  if(!nh.getParam("publish_tf", publish_tf))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"publish_tf not provided, using default value "<< (publish_tf ? "true" : "false"));

  bool publish_odom = true;
  if(!nh.getParam("publish_odom", publish_tf))
    ROS_WARN_STREAM_NAMED(CLASS_NAME,"publish_odom not provided, using default value "<< (publish_odom ? "true" : "false"));


  contact_names_          = contact_names;
  imu_frame_id_           = imu_frame_id;
  base_frame_id_          = base_frame_id;
  odom_frame_id_          = odom_frame_id;
  basefoot_frame_id_      = basefoot_frame_id;
  publish_basefoot_       = false; // FIXME this is not used yet but it will when merged with odom_publisher in wolf_navigation
  twist_in_local_frame_   = twist_in_local_frame;
  publish_tf_             = publish_tf;
  publish_odom_           = publish_odom;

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

  createSolver(activate_base_height_task,activate_odom_task,activate_imu_linear_task);

#ifdef LOGGER_ON
  rt_logger::RtLogger::getLogger().addPublisher("wolf_estimation/base_xyz",base_xyz_);
  rt_logger::RtLogger::getLogger().addPublisher("wolf_estimation/base_rpy",base_rpy_);
#endif

  // DDynamic reconfigure
  ddr_server_.reset(new ddynamic_reconfigure::DDynamicReconfigure(nh));
  ddr_server_->registerVariable<double>("set_imu_task_lambda",getImuTaskLambda(),boost::bind(&OdomEstimator::setImuTaskLambda,this,_1),"set_imu_task_lambda",0.0,1000.0);
  ddr_server_->registerVariable<double>("set_base_height_task_lambda",getBaseHeightTaskLambda(),boost::bind(&OdomEstimator::setBaseHeightTaskLambda,this,_1),"set_base_height_task_lambda",0.0,1000.0);
  ddr_server_->registerVariable<double>("set_postural_task_lambda",getPosturalTaskLambda(),boost::bind(&OdomEstimator::setPosturalTaskLambda,this,_1),"set_postural_task_lambda",0.0,1000.0);
  ddr_server_->publishServicesTopics();

  t_ = t_prev_ = ros::Time::now();

  // Connect to controller state
  auto controller_state_msg = ros::topic::waitForMessage<wolf_msgs::ControllerState>(controller_state_topic,nh,ros::Duration(10.0)); // wait 10 sec
  if(controller_state_msg)
    controller_state_ = controller_state_msg->current_state;
  else
    throw std::runtime_error("No controller state message received, did you start the controller?");

  controller_state_sub_ = nh.subscribe(controller_state_topic,QUEUE_SIZE,&OdomEstimatorRos::controllerStateCallback,this);

  odom_pub_ = nh.advertise<nav_msgs::Odometry>("odom",QUEUE_SIZE);

  joint_state_sub_.subscribe(nh,joint_states_topic,QUEUE_SIZE);
  imu_sub_.subscribe(nh,imu_topic,QUEUE_SIZE);
  cf_sub_.subscribe(nh,contact_forces_topic,QUEUE_SIZE);
  state_sub_ = std::make_shared<message_filters::TimeSynchronizer<sensor_msgs::JointState,sensor_msgs::Imu,wolf_msgs::ContactForces> >(joint_state_sub_,imu_sub_,cf_sub_,QUEUE_SIZE);
  state_sub_->registerCallback(boost::bind(&OdomEstimatorRos::measurementsCallback,this,_1,_2,_3));
}

void OdomEstimatorRos::measurementsCallback(const sensor_msgs::JointState::ConstPtr &joints_msg, const sensor_msgs::Imu::ConstPtr &imu_msg, const wolf_msgs::ContactForces::ConstPtr &cf_msg)
{

  // Set the measured q and qdot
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
    contact_states_[cf_msg->name[i]]     = cf_msg->des_contact[i];
  }

  t_ = ros::Time::now();

  double dt = t_.toSec() - t_prev_.toSec();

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
    rotToRpy(base_pose_.linear(),base_rpy_);
    base_xyz_ = base_pose_.translation();

    updateBaseFoot(base_pose_);

    odom_w_.addValue(odom_T_basefoot_);
    twist_w_.addValue(base_twist_);

    // FIXME publish: odom_T_basefoot = odom_T_base * base_T_basefoot
    publishOdom(odom_T_basefoot_,odom_w_.getCovariance(),base_twist_,twist_w_.getCovariance());

#ifdef LOGGER_ON
    rt_logger::RtLogger::getLogger().publish(t_);
#endif
  }

  t_prev_ = t_;
}

void OdomEstimatorRos::controllerStateCallback(const wolf_msgs::ControllerState::ConstPtr &state_msg)
{
  // Check flatline?
  // MUTEX?
  controller_state_ = state_msg->current_state;
}

void OdomEstimatorRos::publishOdom(const Eigen::Affine3d &pose, const Eigen::Matrix6d &pose_cov, const Eigen::Vector6d twist, const Eigen::Matrix6d &twist_cov)
{
  // Publish TF msg
  // The navigation stack uses tf to determine the robot's location in the world and relate sensor data to a static map.
  if(publish_tf_)
  {
    tf_msg_ = tf2::eigenToTransform(pose);
    tf_msg_.header.seq      ++;
    tf_msg_.header.stamp    = t_;
    tf_msg_.header.frame_id = odom_frame_id_;
    tf_msg_.child_frame_id  = basefoot_frame_id_;
    tf_pub_.sendTransform(tf_msg_);
  }

  // Publish odometry
  // The nav_msgs/Odometry message stores an estimate of the position and velocity of a robot in free space:
  // This represents an estimate of a position and velocity in free space.
  // The pose in this message should be specified in the coordinate frame given by header.frame_id (in our case odom)
  // The twist in this message should be specified in the coordinate frame given by the child_frame_id (in our case the basefootprint)
  if(publish_odom_)
  {
    odom_msg_.header.seq          = tf_msg_.header.seq;
    odom_msg_.header.stamp        = tf_msg_.header.stamp;
    odom_msg_.header.frame_id     = tf_msg_.header.frame_id;
    odom_msg_.child_frame_id      = tf_msg_.child_frame_id;
    odom_msg_.pose.pose           = tf2::toMsg(pose);
    odom_msg_.twist.twist         = tf2::toMsg(twist);
    tf2::eigenToCovariance(pose_cov,odom_msg_.pose.covariance);
    tf2::eigenToCovariance(twist_cov,odom_msg_.twist.covariance);
    odom_pub_.publish(odom_msg_);
  }
}

void OdomEstimatorRos::updateBaseFoot(const Eigen::Affine3d &odom_T_base)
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



} // namespace

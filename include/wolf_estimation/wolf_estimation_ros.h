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
#include <wolf_msgs/ControllerState.h>

// WoLF estimation
#include "wolf_estimation/wolf_estimation.h"

namespace wolf_estimation
{

template<class T>
class Welford
{
public:
  void addValue(T x) {
    n++;
    T delta = x - m;
    m += delta / T(n);
    T delta2 = x - m;
    ss += delta * delta2;
  }

  T mean()
  {
    return m;
  }

  T var()
  {
    // Unbiased estimate
    return ss / T(n - 1);
  }

  T sd()
  {
    // Standard deviation
    return sqrt(ss / T(n - 1));
  }

private:
  // Mean
  T m = 0;
  // Sum-of-squares
  T ss = 0;
  // N.
  T n = 0;
};

class Welford6d
{
public:

  Welford6d()
  {
    w_.resize(6);
    lin_.setZero();
    rot_.setZero();
  }

  void addValue(const Eigen::Vector6d& v)
  {
    lin_ = v.head(3);
    rot_ = v.tail(3);
    w_[0].addValue(lin_.x());
    w_[1].addValue(lin_.y());
    w_[2].addValue(lin_.z());
    w_[3].addValue(rot_.x());
    w_[4].addValue(rot_.y());
    w_[5].addValue(rot_.z());
  }

  void addValue(const Eigen::Affine3d& T)
  {
    lin_ = T.translation();
    rotToRpy(T.linear(),rot_);
    w_[0].addValue(lin_.x());
    w_[1].addValue(lin_.y());
    w_[2].addValue(lin_.z());
    w_[3].addValue(rot_.x());
    w_[4].addValue(rot_.y());
    w_[5].addValue(rot_.z());
  }

  Eigen::Vector6d getMean()
  {
    Eigen::Vector6d mean;
    mean.setZero();
    for(unsigned int i=0; i < 6; i++)
      mean(i) = w_[i].mean();
    return mean;
  }

  Eigen::Matrix6d getCovariance()
  {
    Eigen::Matrix6d cov;
    cov.setZero();
    for(unsigned int i=0; i < 6; i++)
      cov(i,i) = w_[i].var();
    return cov;
  }

private:
  std::vector<Welford<double> > w_;
  Eigen::Vector3d lin_;
  Eigen::Vector3d rot_;
};

class OdomEstimatorRos : public OdomEstimator
{

public:

  enum estimator_state_t {IDLE=0,ACTIVE};

  const std::string CLASS_NAME = "OdomEstimatorRos";

  /**
   * @brief Shared pointer to OdomEstimatorRos
   */
  typedef std::shared_ptr<OdomEstimatorRos> Ptr;

  /**
   * @brief Shared pointer to const OdomEstimatorRos
   */
  typedef std::shared_ptr<const OdomEstimatorRos> ConstPtr;

  OdomEstimatorRos(ros::NodeHandle &nh);

  void measurementsCallback(const sensor_msgs::JointState::ConstPtr& joints_msg,
                            const sensor_msgs::Imu::ConstPtr& imu_msg,
                            const wolf_msgs::ContactForces::ConstPtr& cf_msg);


  void controllerStateCallback(const wolf_msgs::ControllerState::ConstPtr& state_msg);

private:

  void publishOdom(const Eigen::Affine3d &pose, const Eigen::Matrix6d &pose_cov, const Eigen::Vector6d twist, const Eigen::Matrix6d &twist_cov);

  void updateBaseFoot(const Eigen::Affine3d& odom_T_base);

  std::shared_ptr<message_filters::TimeSynchronizer<sensor_msgs::JointState,sensor_msgs::Imu,wolf_msgs::ContactForces>> state_sub_;
  message_filters::Subscriber<sensor_msgs::JointState> joint_state_sub_;
  message_filters::Subscriber<sensor_msgs::Imu> imu_sub_;
  message_filters::Subscriber<wolf_msgs::ContactForces> cf_sub_;
  ros::Subscriber controller_state_sub_;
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

  std::string basefoot_frame_id_;
  std::string odom_frame_id_;

  bool publish_basefoot_;

  std::string controller_state_;

  estimator_state_t estimator_state_;

  // For basefoot
  Eigen::Affine3d base_T_basefoot_;
  Eigen::Affine3d odom_T_basefoot_;
  Eigen::Matrix3d hf_R_base_;
  Eigen::Matrix3d odom_R_hf_;

  Welford6d odom_w_;
  Welford6d twist_w_;

};

} // namespace

#endif

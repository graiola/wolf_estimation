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

#ifndef ODOM_ESTIMATOR_H
#define ODOM_ESTIMATOR_H

// OpenSoT
#include <OpenSoT/utils/AutoStack.h>
#include <OpenSoT/solvers/iHQP.h>
#include <OpenSoT/utils/InverseDynamics.h>
#include <OpenSoT/utils/Affine.h>
#include <OpenSoT/constraints/TaskToConstraint.h>
#include <OpenSoT/tasks/velocity/Cartesian.h>
#include <OpenSoT/tasks/floating_base/Contact.h>
#include <OpenSoT/tasks/velocity/Postural.h>

// XBot
#include <ModelInterfaceRBDL/ModelInterfaceRBDL.h>
#include <XBotInterface/Utils.h>

// WoLF utils
#include <wolf_controller_utils/filters.h>
#include <wolf_controller_utils/geometry.h>
#include <wolf_controller_utils/converters.h>

namespace wolf_estimation
{

typedef std::map<std::string,Eigen::Vector3d> contact_forces_t;
typedef std::map<std::string,bool> contact_states_t;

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
    wolf_controller_utils::rotToRpy(T.linear(),rot_);
    w_[0].addValue(lin_.x());
    w_[1].addValue(lin_.y());
    w_[2].addValue(lin_.z());
    w_[3].addValue(rot_.x());
    w_[4].addValue(rot_.y());
    w_[5].addValue(rot_.z());
  }

  const Eigen::Vector6d& getMean()
  {
    mean_.setZero();
    for(unsigned int i=0; i < 6; i++)
      mean_(i) = w_[i].mean();
    return mean_;
  }

  const Eigen::Matrix6d& getCovariance()
  {
    cov_.setZero();
    for(unsigned int i=0; i < 6; i++)
      cov_(i,i) = w_[i].var();
    return cov_;
  }

private:
  std::vector<Welford<double> > w_;
  Eigen::Vector3d lin_;
  Eigen::Vector3d rot_;
  Eigen::Vector6d mean_;
  Eigen::Matrix6d cov_;
};


class RobotOdomEstimator
{

public:

  #define FLOATING_BASE_DOFS 6
  #define WORLD_FRAME_NAME "world"
  #define GRAVITY 9.81

  const std::string CLASS_NAME = "RobotOdomEstimator";

  /**
   * @brief Shared pointer to RobotOdomEstimator
   */
  typedef std::shared_ptr<RobotOdomEstimator> Ptr;

  /**
   * @brief Shared pointer to const RobotOdomEstimator
   */
  typedef std::shared_ptr<const RobotOdomEstimator> ConstPtr;

  RobotOdomEstimator();

  RobotOdomEstimator(const std::string& robot_urdf, const std::string& robot_srdf, const std::vector<std::string>& contact_names,
                const std::string& imu_name = "imu_link", const std::string& base_name = "base_link",
                const bool &base_height_task = false, const bool &odom_task = false, const bool &imu_lin_task = false);

  ~RobotOdomEstimator();

  void init(const Eigen::VectorXd& q_init, const Eigen::VectorXd& qdot_init, const Eigen::Affine3d &pose_init = Eigen::Affine3d::Identity());

  void reset();

  bool update(const double& dt);

  void setTwistInLocalFrame(bool twist_in_local_frame);

  void setImuTaskLambda(const double& lambda);

  void setOdomTaskLambda(const double& lambda);

  void setBaseHeightTaskLambda(const double& lambda);

  void setPosturalTaskLambda(const double& lambda);

  void setOdomPose(const Eigen::Affine3d& odom_pose);

  void setImuOrientation(const Eigen::Quaterniond& imu_quat);

  void setImuAngularVelocities(const Eigen::Vector3d& imu_ang_vel);

  void setImuLinearAccelerations(const Eigen::Vector3d& imu_lin_acc);

  void setImuCovariance(const Eigen::Matrix6d& covariance);

  void setOdomCovariance(const Eigen::Matrix6d& covariance);

  void setBaseHeightTaskWeight(const double& weight);

  void setJointPosition(const Eigen::VectorXd& q_meas);

  void setJointVelocity(const Eigen::VectorXd& qdot_meas);

  void setContactForces(const contact_forces_t& contact_forces);

  void setContactForce(const std::string& contact_name, const Eigen::Vector3d& contact_force);

  void setContactStates(const contact_states_t& contact_states);

  void setContactState(const std::string& contact_name, const bool& contact_state);

  double getImuTaskLambda() const;

  double getBaseHeightTaskLambda() const;

  double getPosturalTaskLambda() const;

  const Eigen::Affine3d& getBasePose() const;

  const Eigen::Vector6d& getBaseTwist() const;

  const Eigen::Matrix6d& getPoseCovariance();

  const Eigen::Matrix6d& getTwistCovariance();

  double getNormalizedContactForce(const std::string& contact_name);

  bool isInitialized() const;

  unsigned int getNumberOfJoints() const;

  XBot::ModelInterface::Ptr getRobotModel();

protected:

  void createRobotModel(const std::string& robot_urdf, const std::string& robot_srdf);
  void createSolver(const bool& base_height_task = false, const bool& odom_task = false, const bool &imu_lin_task = false);
  double estimateBaseRelativeHeight();

  unsigned int n_joints_;
  Eigen::VectorXd q_meas_;
  Eigen::VectorXd qdot_meas_;
  Eigen::VectorXd q_;
  Eigen::VectorXd qdot_;
  Eigen::Affine3d base_pose_;
  Eigen::Vector6d base_twist_;

  Eigen::Affine3d odom_pose_;
  Eigen::Matrix6d odom_cov_;
  Eigen::Matrix6d odom_cov_inv_;
  Eigen::Affine3d imu_pose_;
  Eigen::Quaterniond imu_quat_;
  Eigen::Vector3d imu_ang_vel_;
  Eigen::Vector3d imu_lin_acc_;
  Eigen::Vector3d imu_lin_vel_;
  Eigen::Matrix6d imu_cov_;
  Eigen::Matrix6d imu_cov_inv_;
  double base_height_task_weight_;

  contact_forces_t contact_forces_;
  contact_states_t contact_states_;
  std::vector<std::string> contact_names_;
  std::string imu_frame_id_;
  std::string base_frame_id_;

  bool twist_in_local_frame_;
  bool publish_tf_;
  bool publish_odom_;

private:

  bool initialized_;
  XBot::ModelInterface::Ptr robot_;
  OpenSoT::AutoStack::Ptr stack_;
  std::unique_ptr<OpenSoT::solvers::iHQP> solver_;
  std::map<std::string,OpenSoT::tasks::velocity::Cartesian::Ptr> contact_tasks_;
  OpenSoT::tasks::velocity::Postural::Ptr postural_task_;
  OpenSoT::tasks::velocity::Cartesian::Ptr imu_ang_task_;
  OpenSoT::tasks::velocity::Cartesian::Ptr imu_lin_task_;
  std::map<std::string,OpenSoT::tasks::velocity::Cartesian::Ptr> base_height_task_;
  OpenSoT::tasks::velocity::Cartesian::Ptr odom_task_;

  std::map<std::string,XBot::Utils::SecondOrderFilter<Eigen::Vector3d> > contact_force_filters_;
  XBot::Utils::SecondOrderFilter<Eigen::VectorXd> qdot_meas_filter_;
  XBot::Utils::SecondOrderFilter<Eigen::Vector3d> imu_ang_vel_filter_;
  XBot::Utils::SecondOrderFilter<Eigen::Vector3d> imu_lin_acc_filter_;

  bool odom_task_active_;
  bool base_height_task_active_;
  bool imu_lin_task_active_;

  double imu_task_lambda_;
  double base_height_task_lambda_;
  double postural_task_lambda_;
  double odom_task_lambda_;

  Eigen::Vector3d tmp_vector3d_;
  Eigen::Vector6d tmp_vector6d_;
  Eigen::Affine3d tmp_affine3d_;
  Eigen::Affine3d tmp_affine3d_1_;
  Eigen::Matrix3d tmp_matrix3d_;

  Welford6d pose_welford_filt_;
  Welford6d twist_welford_filt_;

};

} // namespace

#endif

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

#ifndef WOLF_ESTIMATION_H
#define WOLF_ESTIMATION_H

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

// Std
#include <math.h>

namespace wolf_estimation
{

template<class T>
class Welford
{
public:
  void add_value(T x) {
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

class BaseEstimator
{

public:

  #define FLOATING_BASE_DOFS 6
  #define WORLD_FRAME_NAME "world"
  #define GRAVITY 9.81

  const std::string CLASS_NAME = "BaseEstimator";

  /**
   * @brief Shared pointer to BaseEstimator
   */
  typedef std::shared_ptr<BaseEstimator> Ptr;

  /**
   * @brief Shared pointer to const BaseEstimator
   */
  typedef std::shared_ptr<const BaseEstimator> ConstPtr;

  typedef std::map<std::string,Eigen::Vector3d> contact_forces_t;
  typedef std::map<std::string,bool> contact_states_t;

  BaseEstimator();

  BaseEstimator(const std::string& robot_urdf, const std::string& robot_srdf, const std::vector<std::string>& contact_names,
                const std::string& imu_name = "imu_link", const std::string& base_name = "base_link",
                const bool &basefoot_task = false, const bool &odom_task = false);

  ~BaseEstimator();

  void init(Eigen::VectorXd& q_init, Eigen::VectorXd& qdot_init);

  void reset();

  void update(const double& dt);

  void setImuTaskLambda(const double& lambda);

  void setOdomTaskLambda(const double& lambda);

  void setBaseFootTaskLambda(const double& lambda);

  void setPosturalTaskLambda(const double& lambda);

  void setOdomPose(const Eigen::Affine3d& odom_pose);

  void setImuOrientation(const Eigen::Quaterniond& imu_quat);

  void setImuAngularVelocities(const Eigen::Vector3d& imu_ang_vel);

  void setImuLinearAcceleration(const Eigen::Vector3d& imu_lin_acc);

  void setImuCovariance(const Eigen::Matrix6d& covariance);

  void setOdomCovariance(const Eigen::Matrix6d& covariance);

  void setJointPosition(const Eigen::VectorXd& q_meas);

  void setJointVelocity(const Eigen::VectorXd& qdot_meas);

  void setContactForces(const contact_forces_t& contact_forces);

  void setContactForce(const std::string& contact_name, const Eigen::Vector3d& contact_force);

  void setContactStates(const contact_states_t& contact_states);

  void setContactState(const std::string& contact_name, const bool& contact_state);

  double getImuTaskLambda() const;

  double getBaseFootTaskLambda() const;

  double getPosturalTaskLambda() const;

  const Eigen::Affine3d& getBasePose() const;

  const Eigen::Vector6d& getBaseTwist() const;

  double getNormalizedContactForce(const std::string& contact_name);

  bool isInitialized() const;

  unsigned int getNumberOfJoints() const;

protected:

  void createRobotModel(const std::string& robot_urdf, const std::string& robot_srdf);
  void createSolver(const bool& basefoot_task = false, const bool& odom_task = false);
  double estimateHeight();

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

  contact_forces_t contact_forces_;
  contact_states_t contact_states_;
  std::vector<std::string> contact_names_;
  std::string imu_frame_id_;
  std::string base_frame_id_;

private:

  bool initialized_;
  XBot::ModelInterface::Ptr robot_;
  OpenSoT::AutoStack::Ptr stack_;
  std::unique_ptr<OpenSoT::solvers::iHQP> solver_;
  std::map<std::string,OpenSoT::tasks::velocity::Cartesian::Ptr> contact_tasks_;
  OpenSoT::tasks::velocity::Postural::Ptr postural_task_;
  OpenSoT::tasks::velocity::Cartesian::Ptr imu_ang_task_;
  OpenSoT::tasks::velocity::Cartesian::Ptr imu_lin_task_;
  OpenSoT::tasks::velocity::Cartesian::Ptr basefoot_task_;
  OpenSoT::tasks::velocity::Cartesian::Ptr odom_task_;

  bool odom_task_active_;
  bool basefoot_task_active_;

  double imu_task_lambda_;
  double basefoot_task_lambda_;
  double postural_task_lambda_;
  double odom_task_lambda_;

  Eigen::Vector3d tmp_vector3d_;
  Eigen::Vector6d tmp_vector6d_;
  Eigen::Affine3d tmp_affine3d_;


};

} // namespace

#endif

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
  typedef std::map<std::string,bool> contact_status_t;

  BaseEstimator(const std::string& robot_urdf, const std::string& robot_srdf, const std::vector<std::string>& contact_names, const std::string& imu_name);

  ~BaseEstimator();

  void init(Eigen::VectorXd& q_init, Eigen::VectorXd& qdot_init);

  void update(const double& dt);

  void setMeasuredImuOrientation(const Eigen::Quaterniond& imu_quat);

  void setMeasuredImuAngularVelocities(const Eigen::Vector3d& imu_ang_vel);

  void setMeasuredJointPosition(const Eigen::VectorXd& q_meas);

  void setMeasuredJointVelocity(const Eigen::VectorXd& qdot_meas);

  void setMeasuredContactForces(const contact_forces_t& contact_forces);

  void setMeasuredContactForce(const std::string& contact_name, const Eigen::Vector3d& contact_force);

  void setContactStatus(const contact_status_t& contact_status);

  void setContactStatus(const std::string& contact_name, const bool& contact_status);

  const Eigen::Affine3d& getEstimatedBasePose() const;

  const Eigen::Vector6d& getEstimatedBaseTwist() const;

  bool isInitialized() const;

  unsigned int getNumberOfJoints() const;

private:

  void createSolver(const std::vector<std::string> &contact_names, const std::string &imu_name);
  double estimateHeight();

  bool initialized_;

  XBot::ModelInterface::Ptr robot_;

  OpenSoT::AutoStack::Ptr stack_;
  std::unique_ptr<OpenSoT::solvers::iHQP> solver_;
  std::map<std::string,OpenSoT::tasks::velocity::Cartesian::Ptr> contact_tasks_;
  OpenSoT::tasks::velocity::Postural::Ptr postural_;
  OpenSoT::tasks::velocity::Cartesian::Ptr imu_task_;

  unsigned int n_joints_;
  Eigen::VectorXd q_meas_;
  Eigen::VectorXd qdot_meas_;
  Eigen::VectorXd q_;
  Eigen::VectorXd qdot_;
  Eigen::Affine3d base_pose_;
  Eigen::Vector6d base_twist_;

  Eigen::Affine3d imu_pose_;
  Eigen::Quaterniond imu_quat_;
  Eigen::Vector3d imu_ang_vel_;

  contact_forces_t contact_forces_;
  contact_status_t contact_status_;
  std::vector<std::string> contact_names_;
  std::string imu_name_;
  std::string base_name_;

  Eigen::Vector3d tmp_vector3d_;
  Eigen::Vector6d tmp_vector6d_;
  Eigen::Affine3d tmp_affine3d_;


};

} // namespace

#endif

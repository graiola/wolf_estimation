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
#include <XBotInterface/Utils.h>

// Std
#include <math.h>

namespace wolf_estimation
{

typedef std::map<std::string,Eigen::Vector3d> contact_forces_t;
typedef std::map<std::string,bool> contact_states_t;

// FIXME move them
inline void rotToRpy(const Eigen::Matrix3d& R, Eigen::Vector3d& rpy)
{
  rpy(0) = std::atan2(R(2,1),R(2,2));
  rpy(1) = std::atan2(-R(2,0),std::sqrt(R(2,1)*R(2,1)+R(2,2)*R(2,2)));
  rpy(2) = std::atan2(R(1,0),R(0,0));
}

inline void rpyToRotTranspose(const double& roll, const double& pitch, const double& yaw, Eigen::Matrix3d& R)
{
  R.setZero();

  double c_y = std::cos(yaw);
  double s_y = std::sin(yaw);

  double c_r = std::cos(roll);
  double s_r = std::sin(roll);

  double c_p = std::cos(pitch);
  double s_p = std::sin(pitch);

  R << c_p*c_y               ,  c_p*s_y                ,  -s_p,
      s_r*s_p*c_y - c_r*s_y ,  s_r*s_p*s_y + c_r*c_y  ,  s_r*c_p,
      c_r*s_p*c_y + s_r*s_y ,  c_r*s_p*s_y - s_r*c_y  ,  c_r*c_p;
}

class OdomEstimator
{

public:

  #define FLOATING_BASE_DOFS 6
  #define WORLD_FRAME_NAME "world"
  #define GRAVITY 9.81

  const std::string CLASS_NAME = "OdomEstimator";

  /**
   * @brief Shared pointer to OdomEstimator
   */
  typedef std::shared_ptr<OdomEstimator> Ptr;

  /**
   * @brief Shared pointer to const OdomEstimator
   */
  typedef std::shared_ptr<const OdomEstimator> ConstPtr;

  OdomEstimator();

  OdomEstimator(const std::string& robot_urdf, const std::string& robot_srdf, const std::vector<std::string>& contact_names,
                const std::string& imu_name = "imu_link", const std::string& base_name = "base_link",
                const bool &base_height_task = false, const bool &odom_task = false, const bool &imu_lin_task = false);

  ~OdomEstimator();

  void init(Eigen::VectorXd& q_init, Eigen::VectorXd& qdot_init);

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

  double getNormalizedContactForce(const std::string& contact_name);

  bool isInitialized() const;

  unsigned int getNumberOfJoints() const;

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

  contact_forces_t contact_forces_;
  contact_states_t contact_states_;
  std::vector<std::string> contact_names_;
  std::string imu_frame_id_;
  std::string base_frame_id_;

  bool twist_in_local_frame_;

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
  double prev_delta_z_;


};

} // namespace

#endif

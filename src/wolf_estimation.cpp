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

#include <wolf_estimation/wolf_estimation.h>

namespace wolf_estimation
{

BaseEstimator::BaseEstimator()
{
  initialized_ = false;
}

BaseEstimator::BaseEstimator(const std::string& robot_urdf, const std::string& robot_srdf, const std::vector<std::string>& contact_names, const std::string& imu_name, const std::string& base_name)
  :contact_names_(contact_names)
  ,imu_frame_id_(imu_name)
  ,base_frame_id_(base_name)
{
  // create the robot model
  createRobotModel(robot_urdf,robot_srdf);
  // create the solver
  createSolver();
}

BaseEstimator::~BaseEstimator()
{
}

void BaseEstimator::init(Eigen::VectorXd &q_init, Eigen::VectorXd &qdot_init)
{
  // initialize the q
  q_meas_ = q_ = q_init;
  qdot_meas_ = qdot_ = qdot_init;

  // update robot's state
  robot_->setJointPosition(q_);
  robot_->setJointVelocity(qdot_);
  robot_->update();

  // update the stack
  stack_->update(q_);

  initialized_ = true;

  std::cout << CLASS_NAME << " initialization complete!" << std::endl;
}

void BaseEstimator::reset()
{
  tmp_affine3d_.setIdentity();
  robot_->setFloatingBasePose(tmp_affine3d_);
  tmp_vector6d_.setZero();
  robot_->setFloatingBaseTwist(tmp_vector6d_);

  imu_lin_acc_.setZero();
  imu_lin_vel_.setZero();
  imu_ang_vel_.setZero();
  qdot_.setZero();
  qdot_meas_.setZero();
}

void BaseEstimator::update(const double &dt)
{
  if(initialized_)
  {
    if(dt > 0.0)
    {
      // update imu state
      // orientation is defined wrt world (magnetometer)
      imu_pose_.translation().setZero();
      imu_quat_.normalize();
      imu_pose_.linear() = imu_quat_.toRotationMatrix();
      imu_cov_inv_ = imu_cov_.inverse();
      robot_->getPose(imu_frame_id_,tmp_affine3d_); // world_T_imu
      // angular
      //imu_ang_vel_ = tmp_affine3d_.linear() * imu_ang_vel_; // If it is not aligned with world
      tmp_vector6d_ << 0., 0., 0., imu_ang_vel_.x(), imu_ang_vel_.y(), imu_ang_vel_.z();
      imu_ang_task_->setReference(imu_pose_,tmp_vector6d_);
      imu_ang_task_->setWeight(imu_cov_inv_);
      imu_ang_task_->setLambda(imu_task_lambda_);
      // linear
      // https://www.ros.org/reps/rep-0145.html
      //imu_lin_acc_ = tmp_affine3d_.linear() * imu_lin_acc_; // If it is not aligned with world
      //imu_lin_acc_(2) -= GRAVITY;  // integrate the acceleration and remove g
      imu_lin_vel_ = imu_lin_acc_ * dt + imu_lin_vel_; // rotate to align with world
      tmp_vector6d_ << imu_lin_vel_.x(), imu_lin_vel_.y(), imu_lin_vel_.z(), 0., 0., 0.;
      imu_lin_task_->setReference(imu_pose_,tmp_vector6d_);
      imu_lin_task_->setWeight(imu_cov_inv_);

      // set base height
      double z = estimateHeight();
      tmp_affine3d_.setIdentity();
      tmp_affine3d_.translation().z() = z;
      base_height_task_->setReference(tmp_affine3d_);
      base_height_task_->setLambda(base_height_task_lambda_);

      // set joint velocities to postural task
      postural_task_->setReference(q_meas_,qdot_meas_);
      postural_task_->setLambda(postural_task_lambda_);

      // set contact state
      for(unsigned int i=0; i<contact_names_.size(); i++)
      {
        contact_tasks_[contact_names_[i]]->setActive(contact_states_[contact_names_[i]]);
        contact_tasks_[contact_names_[i]]->setWeight(contact_forces_[contact_names_[i]].norm());
      }

      // Update robot's joint states
      robot_->setJointPosition(q_);
      robot_->setJointVelocity(qdot_);
      robot_->update();

      // Solve ik
      stack_->update(q_);
      if(solver_->solve(qdot_))
      {
        // integrate solution
        q_ = qdot_ * dt + q_;

        // Get new FB estimated pose and twist
        robot_->getFloatingBasePose(base_pose_);
        robot_->getFloatingBaseTwist(base_twist_);
      }
      else
        std::cout << CLASS_NAME << " can not solve!" << std::endl;
    }
    else
      std::cout << CLASS_NAME << " dt has to be greater than zero!" << std::endl;
  }
}

void BaseEstimator::createRobotModel(const std::string& robot_urdf, const std::string& robot_srdf)
{
  // create the ModelInterface from XBot
  XBot::ConfigOptions opt;
  if(!opt.set_urdf(robot_urdf))
  {
    throw std::runtime_error("Can not load urdf!");
  }
  if(!opt.set_srdf(robot_srdf))
  {
    throw std::runtime_error("Can not load srdf!");
  }
  if(!opt.generate_jidmap())
  {
    throw std::runtime_error("Unable to load jidmap");
  }
  opt.set_parameter("is_model_floating_base", true);
  std::string model_type = "RBDL";
  opt.set_parameter<std::string>("model_type", model_type);
  robot_ = XBot::ModelInterface::getModel(opt);

  n_joints_ = static_cast<unsigned int>(robot_->getEnabledJointNames().size());
  q_meas_.resize(n_joints_);
  qdot_meas_.resize(n_joints_);
  q_.resize(n_joints_);
  qdot_.resize(n_joints_);

  // reset
  q_meas_.setZero();
  qdot_meas_.setZero();
  q_.setZero();
  qdot_.setZero();
  base_pose_.translation().setZero();
  base_pose_.linear().setIdentity();
  base_twist_.setZero();
  imu_quat_.normalize();
  imu_ang_vel_.setZero();
  imu_lin_vel_.setZero();
  imu_lin_acc_.setZero();
  imu_cov_.setIdentity();
  imu_cov_inv_.setIdentity();
  base_height_task_lambda_ = 100.0; // default value
  imu_task_lambda_         = 100.0; // default value
  postural_task_lambda_    = 0.001; // default value

  for(unsigned int i = 0; i<contact_names_.size(); i++)
  {
    contact_forces_[contact_names_[i]].setZero();
    contact_states_[contact_names_[i]] = true; // we assume the robot starts with feet on the ground
  }
}

void BaseEstimator::createSolver()
{
  // define indices for the tasks
  std::list<unsigned int> id_joints; // joints
  id_joints.resize(12);
  std::list<unsigned int>::iterator it;
  unsigned int idx = FLOATING_BASE_DOFS;
  for (it = id_joints.begin(); it != id_joints.end(); ++it)
  {
    *it = idx;
    idx++;
  }
  std::list<unsigned int> id_Z     = {2};     // z
  std::list<unsigned int> id_XYZ   = {0,1,2}; // xyz
  std::list<unsigned int> id_RPY   = {3,4,5}; // r,p,y

  // contact tasks
  for(unsigned int i = 0; i < contact_names_.size(); ++i)
  {
    contact_tasks_[contact_names_[i]] = std::make_shared<OpenSoT::tasks::velocity::Cartesian>(contact_names_[i]+"_task",q_,*robot_,contact_names_[i],WORLD_FRAME_NAME);
    contact_tasks_[contact_names_[i]]->setLambda(0.0); // mandatory value
  }
  OpenSoT::tasks::Aggregated::Ptr aggregated_contacts; // (x,y,z)
  aggregated_contacts = std::make_shared<OpenSoT::tasks::Aggregated>(contact_tasks_[contact_names_[0]]%id_XYZ,q_.size());
  for(unsigned int i=1;i<contact_names_.size();i++)
    aggregated_contacts = aggregated_contacts + contact_tasks_[contact_names_[i]]%id_XYZ;

  // base height task (z)
  base_height_task_ = std::make_shared<OpenSoT::tasks::velocity::Cartesian>(base_frame_id_+"_height_task",q_,*robot_,base_frame_id_,WORLD_FRAME_NAME);

  // imu angular task (r,p,y)
  imu_ang_task_ = std::make_shared<OpenSoT::tasks::velocity::Cartesian>(imu_frame_id_+"_lin_task",q_,*robot_,imu_frame_id_,WORLD_FRAME_NAME);

  // imu linear task (xdot, ydot, zdot)
  imu_lin_task_ = std::make_shared<OpenSoT::tasks::velocity::Cartesian>(imu_frame_id_+"_lin_task",q_,*robot_,imu_frame_id_,WORLD_FRAME_NAME);
  imu_lin_task_->setLambda(0.0);  // mandatory value

  // postural task (qdot,q)
  postural_task_ = std::make_shared<OpenSoT::tasks::velocity::Postural>(q_);

  // define the stack
  stack_ /= aggregated_contacts + imu_ang_task_%id_RPY + imu_lin_task_%id_XYZ + base_height_task_%id_Z << postural_task_%id_joints;
  stack_->update(q_);

  // create the solver
  solver_ = std::make_unique<OpenSoT::solvers::iHQP>(stack_->getStack(),stack_->getBounds(),1e6);
  solver_->setSolverID(CLASS_NAME);
}

double BaseEstimator::estimateHeight()
{
  // estimate z using the foot heights
  double estimated_z = 0.0;
  int feet_in_stance = 0;
  for(unsigned int i = 0; i<contact_names_.size(); i++)
  {
    if(contact_states_[contact_names_[i]])
    {
      robot_->getPose(contact_names_[i],base_frame_id_,tmp_affine3d_);
      feet_in_stance++;
      estimated_z += tmp_affine3d_.translation().z();
    }
  }
  if(feet_in_stance>=1)
    estimated_z /= -feet_in_stance;

  return estimated_z;
}

bool BaseEstimator::isInitialized() const
{
  return initialized_;
}

unsigned int wolf_estimation::BaseEstimator::getNumberOfJoints() const
{
  return n_joints_;
}

void BaseEstimator::setImuTaskLambda(const double &lambda)
{
  if(lambda >= 0.0)
    imu_task_lambda_ = lambda;
}

void BaseEstimator::setBaseHeightTaskLambda(const double &lambda)
{
  if(lambda >= 0.0)
    base_height_task_lambda_ = lambda;
}

void BaseEstimator::setPosturalTaskLambda(const double &lambda)
{
  if(lambda >= 0.0)
    postural_task_lambda_ = lambda;
}

void wolf_estimation::BaseEstimator::setContactForce(const std::string &contact_name, const Eigen::Vector3d &contact_force)
{
  contact_forces_[contact_name] = contact_force;
}

void BaseEstimator::setContactStates(const contact_states_t &contact_states)
{
  contact_states_ = contact_states;
}

void BaseEstimator::setContactState(const string &contact_name, const bool &contact_state)
{
  contact_states_[contact_name] = contact_state;
}

double BaseEstimator::getImuTaskLambda() const
{
  return imu_task_lambda_;
}

double BaseEstimator::getBaseHeightTaskLambda() const
{
  return base_height_task_lambda_;
}

double BaseEstimator::getPosturalTaskLambda() const
{
  return postural_task_lambda_;
}

void BaseEstimator::setImuOrientation(const Eigen::Quaterniond &imu_quat)
{
  imu_quat_ = imu_quat;
}

void BaseEstimator::setImuAngularVelocities(const Eigen::Vector3d &imu_ang_vel)
{
  imu_ang_vel_ = imu_ang_vel;
}

void BaseEstimator::setImuLinearAcceleration(const Eigen::Vector3d &imu_lin_acc)
{
  imu_lin_acc_ = imu_lin_acc;
}

void BaseEstimator::setImuCovariance(const Eigen::Matrix6d &imu_covariance)
{
  imu_cov_ = imu_covariance;
}

void BaseEstimator::setJointPosition(const Eigen::VectorXd &q_meas)
{
  if(q_meas.size() == n_joints_)
    q_meas_ = q_meas;
  else
    std::cout << CLASS_NAME << " q_meas has a wrong size!" << std::endl;
}

void BaseEstimator::setJointVelocity(const Eigen::VectorXd &qdot_meas)
{
  if(qdot_meas.size() == n_joints_)
    qdot_meas_ = qdot_meas;
  else
    std::cout << CLASS_NAME << " qdot_meas has a wrong size!" << std::endl;
}

void BaseEstimator::setContactForces(const contact_forces_t &contact_forces)
{
  contact_forces_ = contact_forces;
}

const Eigen::Affine3d &BaseEstimator::getBasePose() const
{
  return base_pose_;
}

const Eigen::Vector6d &BaseEstimator::getBaseTwist() const
{
  return base_twist_;
}

} // namespace

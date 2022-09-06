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

#define FLOATING_BASE_DOFS 6
#define WORLD_FRAME_NAME "world"

BaseEstimator::BaseEstimator(const std::string& robot_urdf, const std::string& robot_srdf, const std::vector<std::string>& contact_names, const std::string& imu_name)
{
  // Create the ModelInterface from XBot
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

  // Reset
  q_meas_.setZero();
  qdot_meas_.setZero();
  q_.setZero();
  qdot_.setZero();
  base_pose_.setIdentity();
  base_twist_.setZero();
  imu_quat_.normalize();
  imu_ang_vel_.setZero();
  for(unsigned int i = 0; i<contact_names.size(); i++)
  {
    contact_forces_[contact_names[i]].setZero();
    contact_status_[contact_names[i]] = true; // We assume the robot starts with feet on the ground
  }
  initialized_ = false;
  contact_names_ = contact_names;
  imu_name_ = imu_name;

  // Create the solver
  createSolver(contact_names_,imu_name_);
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
}

void BaseEstimator::update(const double &dt)
{
  if(!initialized_)
    throw std::runtime_error("The estimator is not initialized! Did you call init()?");

  if(dt > 0.0)
  {
    // Update imu state
    imu_pose_.translation().setZero();
    imu_quat_.normalize();
    imu_pose_.linear() = imu_quat_.toRotationMatrix();
    //imu_vel_ref << 0., 0., 0., imu_msg->angular_velocity.x, imu_msg->angular_velocity.y, imu_msg->angular_velocity.z;
    //imu_task_->setReference(imu_pose,imu_vel_ref); // TODO
    imu_task_->setReference(imu_pose_);

    // set joint velocities to postural task
    postural_->setReference(q_meas_,qdot_meas_);

    // set contact state
    for(unsigned int i=0; i<contact_names_.size(); i++)
    {
      contact_tasks_[contact_names_[i]]->setActive(contact_status_[contact_names_[i]]);
      contact_tasks_[contact_names_[i]]->setWeight(contact_forces_[contact_names_[i]].norm());
    }
      // Update imu state
      imu_pose_.translation().setZero();
      imu_quat_.normalize();
      imu_pose_.linear() = imu_quat_.toRotationMatrix();
      tmp_vector6d_ << 0., 0., 0., imu_ang_vel_.x(), imu_ang_vel_.y(), imu_ang_vel_.z();
      imu_task_->setReference(imu_pose_,tmp_vector6d_);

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
      std::cout << CLASS_NAME << " Can not solve!" << std::endl;
  }
  else
    std::cout << CLASS_NAME << " dt has to be greater than zero!" << std::endl;
}

void BaseEstimator::createSolver(const std::vector<std::string> &contact_names, const std::string &imu_name)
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
  std::list<unsigned int> id_XYZ   = {0,1,2}; // xyz
  std::list<unsigned int> id_RPY   = {3,4,5}; // r,p,y

  // contact tasks
  for(unsigned int i = 0; i < contact_names.size(); ++i)
  {
    contact_tasks_[contact_names[i]] = std::make_shared<OpenSoT::tasks::velocity::Cartesian>(contact_names[i],q_,*robot_,contact_names[i],WORLD_FRAME_NAME);
    contact_tasks_[contact_names[i]]->setLambda(0.0);
  }
  OpenSoT::tasks::Aggregated::Ptr aggregated_contacts;
  aggregated_contacts = std::make_shared<OpenSoT::tasks::Aggregated>(contact_tasks_[contact_names[0]]%id_XYZ,q_.size());
  for(unsigned int i=1;i<contact_names.size();i++)
    aggregated_contacts = aggregated_contacts + contact_tasks_[contact_names[i]]%id_XYZ;

  // imu task
  imu_task_ = std::make_shared<OpenSoT::tasks::velocity::Cartesian>(imu_name,q_,*robot_,imu_name,WORLD_FRAME_NAME);
  imu_task_->setLambda(10.0); // FIXME EXPORT

  // postural task
  postural_ = std::make_shared<OpenSoT::tasks::velocity::Postural>(q_);
  postural_->setLambda(0.0);

  // define the stack
  stack_ /= aggregated_contacts + imu_task_%id_RPY << postural_%id_joints;
  stack_->update(q_);

  // create the solver
  solver_ = std::make_unique<OpenSoT::solvers::iHQP>(stack_->getStack(),stack_->getBounds(),1e6); // FIXME EXPORT
  solver_->setSolverID(CLASS_NAME);
}

double BaseEstimator::estimateHeight() // FIXME not used yet
{
  // Estimate z using the foot heights
  double estimated_z = 0.0;
  int feet_in_stance = 0;
  for(unsigned int i = 0; i<contact_names_.size(); i++)
  {
    if(contact_status_[contact_names_[i]])
    {
      robot_->getPose(contact_names_[i],base_name_,tmp_affine3d_);
      feet_in_stance++;
      estimated_z += tmp_affine3d_.translation().z();
    }
  }
  estimated_z /= feet_in_stance;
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

void wolf_estimation::BaseEstimator::setMeasuredContactForce(const std::string &contact_name, const Eigen::Vector3d &contact_force)
{
  contact_forces_[contact_name] = contact_force;
}

void BaseEstimator::setContactStatus(const BaseEstimator::contact_status_t &contact_status)
{
  contact_status_ = contact_status;
}

void BaseEstimator::setContactStatus(const string &contact_name, const bool &contact_status)
{
  contact_status_[contact_name] = contact_status;
}

void BaseEstimator::setMeasuredImuOrientation(const Eigen::Quaterniond &imu_quat)
{
  imu_quat_ = imu_quat;
}

void BaseEstimator::setMeasuredImuAngularVelocities(const Eigen::Vector3d &imu_ang_vel)
{
  imu_ang_vel_ = imu_ang_vel;
}

void BaseEstimator::setMeasuredJointPosition(const Eigen::VectorXd &q_meas)
{
  if(q_meas.size() == n_joints_)
    q_meas_ = q_meas;
  else
    std::cout << CLASS_NAME << " q_meas has a wrong size!" << std::endl;
}

void BaseEstimator::setMeasuredJointVelocity(const Eigen::VectorXd &qdot_meas)
{
  if(qdot_meas.size() == n_joints_)
    qdot_meas_ = qdot_meas;
  else
    std::cout << CLASS_NAME << " qdot_meas has a wrong size!" << std::endl;
}

void BaseEstimator::setMeasuredContactForces(const contact_forces_t &contact_forces)
{
  contact_forces_ = contact_forces;
}

const Eigen::Affine3d &BaseEstimator::getEstimatedBasePose() const
{
  return base_pose_;
}

const Eigen::Vector6d &BaseEstimator::getEstimatedBaseTwist() const
{
  return base_twist_;
}

} // namespace

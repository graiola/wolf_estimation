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

#include <wolf_estimation/robot_odom.h>

using namespace wolf_controller_utils;

namespace wolf_estimation
{

RobotOdomEstimator::RobotOdomEstimator()
{
  initialized_ = false;
}

RobotOdomEstimator::RobotOdomEstimator(const std::string& robot_urdf, const std::string& robot_srdf,
                             const std::vector<std::string>& contact_names, const std::string& imu_name, const std::string& base_name,
                             const bool& base_height_task, const bool& odom_task, const bool& imu_lin_task)
  :contact_names_(contact_names)
  ,imu_frame_id_(imu_name)
  ,base_frame_id_(base_name)
  ,twist_in_local_frame_(true)
{
  // create the robot model
  createRobotModel(robot_urdf,robot_srdf);
  // create the solver
  createSolver(base_height_task,odom_task,imu_lin_task);
}

RobotOdomEstimator::~RobotOdomEstimator()
{
}

void RobotOdomEstimator::init(const Eigen::VectorXd &q_init, const Eigen::VectorXd &qdot_init, const Eigen::Affine3d &pose_init)
{
  // initialize the q
  q_meas_ = q_ = q_init;
  qdot_meas_ = qdot_ = qdot_init;

  q_.segment(0,3) = pose_init.translation(); //xyz
  tmp_matrix3d_ = pose_init.linear();
  rotToRpy(tmp_matrix3d_,tmp_vector3d_);
  q_.segment(3,3) = tmp_vector3d_; //rpy

  // update robot's state
  robot_->setJointPosition(q_);
  robot_->setJointVelocity(qdot_);
  robot_->setFloatingBasePose(pose_init);
  robot_->update();

  // update the stack
  stack_->update(q_);

  initialized_ = true;
}

void RobotOdomEstimator::reset()
{
  tmp_affine3d_.setIdentity();
  robot_->setFloatingBasePose(tmp_affine3d_);
  tmp_vector6d_.setZero();
  robot_->setFloatingBaseTwist(tmp_vector6d_);

  base_twist_.setZero();
  imu_lin_acc_.setZero();
  imu_lin_vel_.setZero();
  imu_ang_vel_.setZero();
  qdot_.setZero();

  initialized_ = false;
}

bool RobotOdomEstimator::update(const double &dt)
{
  if(initialized_)
  {
    if(dt > 0.0)
    {
      // update imu state
      // orientation (magnetometer)
      imu_pose_.translation().setZero();
      imu_quat_.normalize();
      imu_pose_.linear() = imu_quat_.toRotationMatrix();
      imu_cov_inv_ = imu_cov_.inverse();
      if(twist_in_local_frame_) // If the imu angular velocities and linear accelerations are defined wrt the imu itself
      {
       robot_->getPose(imu_frame_id_,tmp_affine3d_); // world_T_imu
       imu_ang_vel_ = tmp_affine3d_.linear() * imu_ang_vel_;
       imu_lin_acc_ = tmp_affine3d_.linear() * imu_lin_acc_;
      }
      // angular (gyroscope)
      //imu_ang_vel_filter_.setTimeStep(dt);
      //imu_ang_vel_filter_.setOmega(2.0*M_PI*20.0); //FIXME
      //imu_ang_vel_ = imu_ang_vel_filter_.process(imu_ang_vel_);
      tmp_vector6d_ << 0., 0., 0., imu_ang_vel_.x(), imu_ang_vel_.y(), imu_ang_vel_.z();
      imu_ang_task_->setReference(imu_pose_,tmp_vector6d_);
      imu_ang_task_->setWeight(imu_cov_inv_);
      imu_ang_task_->setLambda(imu_task_lambda_);
      // linear (accelerometer)
      if(imu_lin_task_active_)
      {
        //imu_lin_acc_(2) -= GRAVITY;  // integrate the acceleration and remove g https://www.ros.org/reps/rep-0145.html
        //imu_lin_acc_filter_.setTimeStep(dt);
        //imu_lin_acc_filter_.setOmega(2.0*M_PI*20.0); //FIXME
        //imu_lin_acc_ = imu_lin_acc_filter_.process(imu_lin_acc_);
        imu_lin_vel_ = imu_lin_acc_ * dt + imu_lin_vel_; // rotate to align with world
        tmp_vector6d_ << imu_lin_vel_.x(), imu_lin_vel_.y(), imu_lin_vel_.z(), 0., 0., 0.;
        imu_lin_task_->setReference(imu_pose_,tmp_vector6d_);
        imu_lin_task_->setWeight(imu_cov_inv_);
      }

      // set base height
      if(base_height_task_active_)
      {
        double z = estimateBaseRelativeHeight();
        tmp_affine3d_.setIdentity();
        tmp_affine3d_.translation().z() = -z;
        for(unsigned int i=0; i<contact_names_.size(); i++)
        {
          base_height_task_[contact_names_[i]]->setActive(contact_states_[contact_names_[i]]);
          base_height_task_[contact_names_[i]]->setReference(tmp_affine3d_);
          base_height_task_[contact_names_[i]]->setLambda(base_height_task_lambda_);
          base_height_task_[contact_names_[i]]->setWeight(base_height_task_weight_);
        }
      }

      // set external odometry
      if(odom_task_active_)
      {
        odom_cov_inv_ = odom_cov_.inverse();
        odom_task_->setReference(odom_pose_);
        odom_task_->setLambda(odom_task_lambda_);
        odom_task_->setWeight(odom_cov_inv_);
      }

      // set joint velocities to postural task
      //qdot_meas_filter_.setTimeStep(dt);
      //qdot_meas_filter_.setOmega(2.0*M_PI*20.0); //FIXME
      //qdot_meas_ = qdot_meas_filter_.process(qdot_meas_);
      postural_task_->setReference(q_meas_,qdot_meas_);
      postural_task_->setLambda(postural_task_lambda_);

      // set contact state
      double w = 0.0;
      double nominal_force_z = (robot_->getMass()*GRAVITY)/4.0;
      int nominal_number_of_stance_legs = 2; // TROT
      for(unsigned int i=0; i<contact_names_.size(); i++)
      {
        //contact_force_filters_[contact_names_[i]].setTimeStep(dt);
        //contact_force_filters_[contact_names_[i]].setOmega(2.0*M_PI*20.0); // FIXME
        contact_tasks_[contact_names_[i]]->setActive(contact_states_[contact_names_[i]]);
        //w = std::abs(contact_forces_[contact_names_[i]].z()/(robot_->getMass()*GRAVITY));
        double force_z = std::abs(contact_forces_[contact_names_[i]].z());
        double argument = (force_z-nominal_number_of_stance_legs*nominal_force_z)/(nominal_force_z);
        w = std::exp(-0.5 * (argument*argument));
        contact_tasks_[contact_names_[i]]->setWeight(w);
      }

      // update the robot model
      robot_->setJointPosition(q_);
      robot_->setJointVelocity(qdot_);
      robot_->update();

      // solve ik
      stack_->update(q_);
      if(solver_->solve(qdot_))
      {
        // integrate solution
        q_ = qdot_ * dt + q_;

        // Get new FB estimated pose and twist
        robot_->getFloatingBasePose(base_pose_);
        robot_->getFloatingBaseTwist(base_twist_);

        pose_welford_filt_.addValue(base_pose_);
        twist_welford_filt_.addValue(base_twist_);

      }
      else
        return false;
    }
    else
      return false;
  }
  return true;
}

void RobotOdomEstimator::setTwistInLocalFrame(bool twist_in_local_frame)
{
  twist_in_local_frame_ = twist_in_local_frame;
}

void RobotOdomEstimator::createRobotModel(const std::string& robot_urdf, const std::string& robot_srdf)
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
  base_pose_.setIdentity();
  base_twist_.setZero();
  imu_pose_.setIdentity();
  imu_quat_.normalize();
  imu_ang_vel_.setZero();
  imu_lin_vel_.setZero();
  imu_lin_acc_.setZero();
  imu_cov_.setIdentity();
  imu_cov_inv_.setIdentity();
  odom_pose_.setIdentity();
  odom_cov_.setIdentity();
  odom_cov_inv_.setIdentity();
  base_height_task_lambda_    = 1.0;    // default value
  odom_task_lambda_           = 10.0;   // default value
  imu_task_lambda_            = 10.0;   // default value
  postural_task_lambda_       = 0.0001; // default value

  for(unsigned int i = 0; i<contact_names_.size(); i++)
  {
    contact_forces_[contact_names_[i]].setZero();
    contact_states_[contact_names_[i]] = true; // we assume the robot starts with feet on the ground
  }
}

void RobotOdomEstimator::createSolver(const bool& base_height_task, const bool& odom_task, const bool& imu_lin_task)
{
  base_height_task_active_ = base_height_task;
  odom_task_active_ = odom_task;
  imu_lin_task_active_ = imu_lin_task;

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
  std::list<unsigned int> id_XY    = {0,1};   // xy
  std::list<unsigned int> id_XYZ   = {0,1,2}; // xyz
  std::list<unsigned int> id_RPY   = {3,4,5}; // r,p,y

  // contact tasks  (x,y,z)
  for(unsigned int i = 0; i < contact_names_.size(); ++i)
  {
    contact_tasks_[contact_names_[i]] = std::make_shared<OpenSoT::tasks::velocity::Cartesian>(contact_names_[i]+"_task",q_,*robot_,contact_names_[i],WORLD_FRAME_NAME);
    contact_tasks_[contact_names_[i]]->setLambda(0.0); // mandatory value
  }
  OpenSoT::tasks::Aggregated::Ptr aggregated_tasks;
  aggregated_tasks = std::make_shared<OpenSoT::tasks::Aggregated>(contact_tasks_[contact_names_[0]]%id_XY,q_.size());
  for(unsigned int i=1;i<contact_names_.size();i++)
    aggregated_tasks = aggregated_tasks + contact_tasks_[contact_names_[i]]%id_XY;

  // external odometry task (x,y,z,r,p,y)
  // Note: we expect that the external odometry task is defined wrt base_frame_id!
  odom_task_ = std::make_shared<OpenSoT::tasks::velocity::Cartesian>("odom_task",q_,*robot_,base_frame_id_,WORLD_FRAME_NAME);

  // base height tasks (z)
  for(unsigned int i=0;i<contact_names_.size();i++)
    base_height_task_[contact_names_[i]] = std::make_shared<OpenSoT::tasks::velocity::Cartesian>(contact_names_[i]+"_height_task",q_,*robot_,contact_names_[i],base_frame_id_);

  // imu angular task (r,p,y)
  imu_ang_task_ = std::make_shared<OpenSoT::tasks::velocity::Cartesian>("imu_ang_task",q_,*robot_,imu_frame_id_,WORLD_FRAME_NAME);

  // imu linear task (xdot, ydot, zdot)
  imu_lin_task_ = std::make_shared<OpenSoT::tasks::velocity::Cartesian>("imu_lin_task",q_,*robot_,imu_frame_id_,WORLD_FRAME_NAME);
  imu_lin_task_->setLambda(0.0);  // mandatory value

  // postural task (qdot,q)
  postural_task_ = std::make_shared<OpenSoT::tasks::velocity::Postural>(q_);

  if(base_height_task_active_)
    for(unsigned int i=0;i<contact_names_.size();i++)
      aggregated_tasks = aggregated_tasks + base_height_task_[contact_names_[i]]%id_Z;

  if(odom_task_active_)
    aggregated_tasks = aggregated_tasks + odom_task_;

  if(imu_lin_task_active_)
    aggregated_tasks = aggregated_tasks + imu_lin_task_;

  // define the stack
  stack_ /= aggregated_tasks + imu_ang_task_%id_RPY << postural_task_%id_joints;
  stack_->update(q_);

  // create the solver
  solver_ = std::make_unique<OpenSoT::solvers::iHQP>(stack_->getStack(),stack_->getBounds(),1e6);
  solver_->setSolverID(CLASS_NAME);
}

double RobotOdomEstimator::estimateBaseRelativeHeight()
{
  // estimate the base relative height wrt the feet
  double delta_z = 0.0;
  int feet_in_stance = 0;
  for(unsigned int i = 0; i<contact_names_.size(); i++)
  {
    if(contact_states_[contact_names_[i]])
    {
      robot_->getPose(contact_names_[i],base_frame_id_,tmp_affine3d_1_);
      feet_in_stance++;
      delta_z += tmp_affine3d_1_.translation().z();
    }
  }
  if(feet_in_stance!=0)
    delta_z /= feet_in_stance;

  return -delta_z;
}

bool RobotOdomEstimator::isInitialized() const
{
  return initialized_;
}

unsigned int wolf_estimation::RobotOdomEstimator::getNumberOfJoints() const
{
  return n_joints_;
}

XBot::ModelInterface::Ptr RobotOdomEstimator::getRobotModel()
{
  return robot_;
}

void RobotOdomEstimator::setImuTaskLambda(const double &lambda)
{
  if(lambda >= 0.0)
    imu_task_lambda_ = lambda;
}

void RobotOdomEstimator::setOdomTaskLambda(const double &lambda)
{
  if(lambda >= 0.0)
    odom_task_lambda_ = lambda;
}

void RobotOdomEstimator::setBaseHeightTaskLambda(const double &lambda)
{
  if(lambda >= 0.0)
    base_height_task_lambda_ = lambda;
}

void RobotOdomEstimator::setPosturalTaskLambda(const double &lambda)
{
  if(lambda >= 0.0)
    postural_task_lambda_ = lambda;
}

void RobotOdomEstimator::setOdomPose(const Eigen::Affine3d &odom_pose)
{
  odom_pose_ = odom_pose;
}

void RobotOdomEstimator::setContactForces(const contact_forces_t &contact_forces)
{
  contact_forces_ = contact_forces;
}

void wolf_estimation::RobotOdomEstimator::setContactForce(const std::string &contact_name, const Eigen::Vector3d &contact_force)
{
  contact_forces_[contact_name] = contact_force;
}

void RobotOdomEstimator::setContactStates(const contact_states_t &contact_states)
{
  contact_states_ = contact_states;
}

void RobotOdomEstimator::setContactState(const string &contact_name, const bool &contact_state)
{
  contact_states_[contact_name] = contact_state;
}

double RobotOdomEstimator::getImuTaskLambda() const
{
  return imu_task_lambda_;
}

double RobotOdomEstimator::getBaseHeightTaskLambda() const
{
  return base_height_task_lambda_;
}

double RobotOdomEstimator::getPosturalTaskLambda() const
{
  return postural_task_lambda_;
}

void RobotOdomEstimator::setImuOrientation(const Eigen::Quaterniond &imu_quat)
{
  imu_quat_ = imu_quat;
}

void RobotOdomEstimator::setImuAngularVelocities(const Eigen::Vector3d &imu_ang_vel)
{
  imu_ang_vel_ = imu_ang_vel;
}

void RobotOdomEstimator::setImuLinearAccelerations(const Eigen::Vector3d &imu_lin_acc)
{
  imu_lin_acc_ = imu_lin_acc;
}

void RobotOdomEstimator::setImuCovariance(const Eigen::Matrix6d &covariance)
{
  if(covariance.trace() > 0)
    imu_cov_ = covariance;
}

void RobotOdomEstimator::setOdomCovariance(const Eigen::Matrix6d &covariance)
{
  if(covariance.trace() > 0)
    odom_cov_ = covariance;
}

void RobotOdomEstimator::setBaseHeightTaskWeight(const double &weight)
{
  if(weight >= 0)
    base_height_task_weight_ = weight;
}

void RobotOdomEstimator::setJointPosition(const Eigen::VectorXd &q_meas)
{
  if(q_meas.size() == n_joints_)
    q_meas_ = q_meas;
  else
    throw std::runtime_error("q_meas has a wrong size!");
}

void RobotOdomEstimator::setJointVelocity(const Eigen::VectorXd &qdot_meas)
{
  if(qdot_meas.size() == n_joints_)
    qdot_meas_ = qdot_meas;
  else
    throw std::runtime_error("qdot_meas has a wrong size!");
}

const Eigen::Affine3d &RobotOdomEstimator::getBasePose() const
{
  return base_pose_;
}

const Eigen::Vector6d &RobotOdomEstimator::getBaseTwist() const
{
  return base_twist_;
}

const Eigen::Matrix6d &RobotOdomEstimator::getPoseCovariance()
{
  return pose_welford_filt_.getCovariance();
}

const Eigen::Matrix6d &RobotOdomEstimator::getTwistCovariance()
{
  return twist_welford_filt_.getCovariance();
}

double RobotOdomEstimator::getNormalizedContactForce(const std::string &contact_name)
{
  return contact_forces_[contact_name].norm();
}

} // namespace

#include "wolf_estimation/estimation/kf_estimation.h"

#include <wolf_controller_utils/geometry.h>
#include <wolf_controller_utils/tools.h>

using namespace wolf_estimation;

#define GRAVITY 9.81

KalmanFilterEstimator::KalmanFilterEstimator(const double& dt)
  :relative_kin_(true)
  ,compensate_g_(false)
  ,g_(0, 0, -GRAVITY)
{
  reset(dt);

  // Initializations
  compensate_g_                = false;
  relative_kin_                = true;
  force_scaling_               = false;
  imu_process_noise_position_  = 0.02;
  imu_process_noise_velocity_  = 0.02;
  foot_process_noise_position_ = 0.002;
  foot_sensor_noise_position_  = 0.005;
  foot_sensor_noise_velocity_  = 0.1;
  foot_height_sensor_noise_    = 0.001;
}

void KalmanFilterEstimator::update(RobotState& state)
{
  wolf_controller_utils::quatToRot(state.quat_, Rbod_);

  // Process noise covariance matrix
  q_.setIdentity();
  q_.block(0, 0, 3, 3)   *= imu_process_noise_position_;
  q_.block(3, 3, 3, 3)   *= imu_process_noise_velocity_;
  q_.block(6, 6, 12, 12) *= foot_process_noise_position_;
  q_.block(18, 18, 3, 3) *= 1.0; // Bias noise already scaled in reset

  // Measurement noise covariance
  r_.setIdentity();
  r_.block(0, 0, 12, 12)    *= foot_sensor_noise_position_;
  r_.block(12, 12, 12, 12)  *= foot_sensor_noise_velocity_;
  r_.block(24, 24, 4, 4)    *= foot_height_sensor_noise_;

  pzs_.setZero();
  double w = 1.0;
  double nominal_force_z = (state.mass_ * GRAVITY) / 4.0;

  for (int i = 0; i < 4; i++)
  {
    int i1 = 3 * i;
    int q_index = 6 + i1;
    int r_index1 = i1;
    int r_index2 = 12 + i1;
    int r_index3 = 24 + i;

    if (force_scaling_)
    {
      double force_z = std::abs(state.contact_force_[i].z());
      double argument = (force_z - 2 * nominal_force_z) / (nominal_force_z);
      w = 1.0 - std::exp(-0.5 * (argument * argument));
    }

    q_.block(q_index, q_index, 3, 3) *= (state.contact_state_[i] ? 1.0 : w * high_suspect_number_);
    r_.block(r_index1, r_index1, 3, 3) *= 1.0;
    r_.block(r_index2, r_index2, 3, 3) *= (state.contact_state_[i] ? 1.0 : w * high_suspect_number_);
    r_(r_index3, r_index3)            *= (state.contact_state_[i] ? 1.0 : w * high_suspect_number_);

    if (relative_kin_)
    {
      p_rel_     = state.bfoot_pos_[i];
      dp_rel_    = state.bfoot_vel_[i];
      p_f_       = Rbod_ * p_rel_;
      omegaBody_ = state.angular_vel_;
      dp_f_      = Rbod_ * (omegaBody_.cross(p_rel_) + dp_rel_);
    }
    else
    {
      p_f_  = state.foot_pos_[i];
      dp_f_ = state.foot_vel_[i];
    }

    ps_.segment(i1, 3) = -p_f_;
    vs_.segment(i1, 3) = -dp_f_;
    if (state.contact_state_[i])
      pzs_(i) = state.foot_pos_[i].z(); // Use foot height as measurement
  }

  if (compensate_g_)
    state.accel_ += g_;

  // Measurement vector
  y_ << ps_, vs_, pzs_;

  // Extract bias from state
  Eigen::Vector3d accel_bias = x_hat_.block<3, 1>(18, 0);

  // Prediction step
  x_hat_ = a_ * x_hat_ + b_ * (state.accel_ - accel_bias);
  ct_ = c_.transpose();
  pm_ = a_ * p_ * a_.transpose() + q_;

  // Update step
  ey_ = y_ - (c_ * x_hat_);
  s_  = c_ * pm_ * ct_ + r_;
  s_ey_ = s_.lu().solve(ey_);
  x_hat_ += pm_ * ct_ * s_ey_;
  s_c_ = s_.lu().solve(c_);
  p_ = (I_ - pm_ * ct_ * s_c_) * pm_;

  // Enforce symmetry
  p_ = (p_ + p_.transpose()) / 2.0;

  // Optional covariance conditioning
  if (p_.block(0, 0, 2, 2).determinant() > 0.000001)
  {
    p_.block(0, 2, 2, 19).setZero();
    p_.block(2, 0, 19, 2).setZero();
    p_.block(0, 0, 2, 2) /= 10.;
  }

  // Output updated state
  state.pos_        = x_hat_.block(0, 0, 3, 1);
  state.linear_vel_ = x_hat_.block(3, 0, 3, 1);
}


bool KalmanFilterEstimator::computeRelativeKinematics()
{
  return relative_kin_;
}

Mat6<double> KalmanFilterEstimator::getCovariance()
{
  return p_.block<6,6>(0,0);
}

void KalmanFilterEstimator::reset(const double& dt)
{
  high_suspect_number_ = 100; // High variance value

  x_hat_.setZero(21); // Augmented state: pos(3), vel(3), foot_pos(12), accel_bias(3)
  ps_.setZero(12);
  vs_.setZero(12);

  a_.setZero(21, 21);
  a_.block(0, 0, 3, 3)   = Eigen::Matrix3d::Identity();
  a_.block(0, 3, 3, 3)   = dt * Eigen::Matrix3d::Identity();
  a_.block(3, 3, 3, 3)   = Eigen::Matrix3d::Identity();
  a_.block(6, 6, 12, 12) = Eigen::Matrix<double, 12, 12>::Identity();
  a_.block(18, 18, 3, 3) = Eigen::Matrix3d::Identity(); // Bias remains constant

  b_.setZero(21, 3);
  b_.block(0, 0, 3, 3) = 0.5 * dt * dt * Eigen::Matrix3d::Identity();
  b_.block(3, 0, 3, 3) = dt * Eigen::Matrix3d::Identity();

  // Observation matrix
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> c1(3, 6);
  c1 << Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Zero();

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> c2(3, 6);
  c2 << Eigen::Matrix3d::Zero(), Eigen::Matrix3d::Identity();

  c_.setZero(28, 21); // 28 measurements, 21 state vars
  c_.block(0, 0, 3, 6)   = c1;
  c_.block(3, 0, 3, 6)   = c1;
  c_.block(6, 0, 3, 6)   = c1;
  c_.block(9, 0, 3, 6)   = c1;
  c_.block(0, 6, 12, 12) = -Eigen::Matrix<double, 12, 12>::Identity();
  c_.block(12, 0, 3, 6)  = c2;
  c_.block(15, 0, 3, 6)  = c2;
  c_.block(18, 0, 3, 6)  = c2;
  c_.block(21, 0, 3, 6)  = c2;

  c_(27, 17) = 1.0;
  c_(26, 14) = 1.0;
  c_(25, 11) = 1.0;
  c_(24, 8)  = 1.0;

  p_.setIdentity(21, 21);
  p_ = high_suspect_number_ * p_;

  q_.setIdentity(21, 21);
  q_.block(0, 0, 3, 3)   = imu_process_noise_position_ * Eigen::Matrix3d::Identity();
  q_.block(3, 3, 3, 3)   = imu_process_noise_velocity_ * Eigen::Matrix3d::Identity();
  q_.block(6, 6, 12, 12) = foot_process_noise_position_ * Eigen::Matrix<double, 12, 12>::Identity();
  q_.block(18, 18, 3, 3) = 1e-6 * Eigen::Matrix3d::Identity(); // Small process noise for bias

  r_.setIdentity(28, 28);
  I_.setIdentity(21, 21);
}

KalmanFilterEstimatorInterface::KalmanFilterEstimatorInterface(const double& dt)
{
  reset();

  estimator_ = std::make_shared<KalmanFilterEstimator>(dt);
}

void KalmanFilterEstimatorInterface::reset()
{

  imu_flag_ = false; motor_flag_ = false; contact_state_flag_ = false; contact_force_flag_ = false; initialized_flag_ = false;

  robot_state_.pos_.setZero();
  robot_state_.linear_vel_.setZero();
  robot_state_.angular_vel_.setZero();
  robot_state_.accel_.setZero();
  robot_state_.quat_.normalize();

  for (int j = 0; j < 4; ++j)
  {
    robot_state_.foot_pos_[j].setZero();
    robot_state_.foot_vel_[j].setZero();
    robot_state_.bfoot_pos_[j].setZero();
    robot_state_.bfoot_vel_[j].setZero();
  }

  initial_yaw_ = 0.0;
  initial_rpy_.setZero();

}

void KalmanFilterEstimatorInterface::update()
{
  if(initialized_flag_)
  {
    if(imu_flag_ & motor_flag_ & contact_state_flag_ & contact_force_flag_)
    {

      if(estimator_->computeRelativeKinematics())
        updateBodyKinematics();
      else
        updateKinematics();

      if (estimator_ != nullptr)
        estimator_->update(robot_state_);
    }
  }
  else
    throw std::runtime_error("Can not update the kalman filter, did you call init first?");

}

void KalmanFilterEstimatorInterface::init(const Eigen::VectorXd &joint_pos, const Eigen::VectorXd &joint_vel, const Eigen::Affine3d &pose)
{
  reset();
  robot_state_.pos_ = pose.translation();
  wolf_controller_utils::rotToQuat(pose.linear(),robot_state_.quat_);
  updateJoints(joint_pos,joint_vel);

  initialized_flag_ = true;
}

void KalmanFilterEstimatorInterface::updateContacts(const std::vector<bool>& contacts)
{
  for (size_t j = 0; j < 4; ++j)
    robot_state_.contact_state_[j] = contacts[j];
  contact_state_flag_ = true;
}

void KalmanFilterEstimatorInterface::updateContact(unsigned int id, bool contact)
{
  robot_state_.contact_state_[id] = contact;
  contact_state_flag_ = true;
}

void KalmanFilterEstimatorInterface::updateContactForce(unsigned int id, const Eigen::Vector3d& force)
{
  robot_state_.contact_force_[id] = force;
  contact_force_flag_ = true;
}

void KalmanFilterEstimatorInterface::updateContactForces(const std::vector<Eigen::Vector3d>& forces)
{
  for (size_t j = 0; j < 4; ++j)
    robot_state_.contact_force_[j] = forces[j];
  contact_force_flag_ = true;
}

bool KalmanFilterEstimatorInterface::isInitialized()
{
  return initialized_flag_;
}

const Eigen::Quaterniond& KalmanFilterEstimatorInterface::getOrientation()
{
  return robot_state_.quat_;
}

const Eigen::Vector3d& KalmanFilterEstimatorInterface::getAngularVelocity()
{
  return robot_state_.angular_vel_;
}

Mat6<double> KalmanFilterEstimatorInterface::getCovariance()
{
  return estimator_->getCovariance();
}

void KalmanFilterEstimatorInterface::setCompensateG(const bool &on)
{
  estimator_->compensate_g_ = on;
}

void KalmanFilterEstimatorInterface::setRelativeKin(const bool &on)
{
  estimator_->relative_kin_ = on;
}

void KalmanFilterEstimatorInterface::setForceScaling(const bool &on)
{
  estimator_->force_scaling_ = on;
}

void KalmanFilterEstimatorInterface::setImuProcessNoisePosition(const double &value)
{
  if(value>=0.0)
    estimator_->imu_process_noise_position_ = value;
}

void KalmanFilterEstimatorInterface::setImuProcessNoiseVelocity(const double &value)
{
  if(value>=0.0)
    estimator_->imu_process_noise_velocity_ = value;
}

void KalmanFilterEstimatorInterface::setFootProcessNoisePosition(const double &value)
{
  if(value>=0.0)
    estimator_->foot_process_noise_position_ = value;
}

void KalmanFilterEstimatorInterface::setFootSensorNoisePosition(const double &value)
{
  if(value>=0.0)
    estimator_->foot_sensor_noise_position_ = value;
}

void KalmanFilterEstimatorInterface::setFootSensorNoiseVelocity(const double &value)
{
  if(value>=0.0)
    estimator_->foot_sensor_noise_velocity_ = value;
}

void KalmanFilterEstimatorInterface::setFootHeightSensorNoise(const double &value)
{
  if(value>=0.0)
    estimator_->foot_height_sensor_noise_ = value;
}

const Eigen::Vector3d& KalmanFilterEstimatorInterface::getPosition()
{
  return robot_state_.pos_;
}

const Eigen::Vector3d& KalmanFilterEstimatorInterface::getLinearVelocity()
{
  return robot_state_.linear_vel_;
}

void KalmanFilterEstimatorInterface::updateJoints(const Eigen::VectorXd& joint_pos, const Eigen::VectorXd& joint_vel)
{
  assert(joint_pos.size() == joint_vel.size());
  for(size_t leg = 0; leg < 4; ++leg)
    for (size_t joint = 0; joint < 3; ++joint)
    {
      leg_joints_[leg].joints_[joint].pos_ = joint_pos(6 + (3 * leg) + joint);
      leg_joints_[leg].joints_[joint].vel_ = joint_vel(6 + (3 * leg) + joint);
    }

  motor_flag_ = true;
}

void KalmanFilterEstimatorInterface::updateJoints(const std::vector<double>& joint_pos, const std::vector<double>& joint_vel)
{
  assert(joint_pos.size() == joint_vel.size());
  for(size_t leg = 0; leg < 4; ++leg)
    for (size_t joint = 0; joint < 3; ++joint)
    {
      leg_joints_[leg].joints_[joint].pos_ = joint_pos[6 + (3 * leg) + joint];
      leg_joints_[leg].joints_[joint].vel_ = joint_vel[6 + (3 * leg) + joint];
    }

  motor_flag_ = true;
}


void KalmanFilterEstimatorInterface::updateImu(const Eigen::Quaterniond& orientation, const Eigen::Vector3d& angular_vel, const Eigen::Vector3d& linear_acc, bool relative_meas)
{

  robot_state_.quat_ = orientation;

  if(relative_meas)
    wolf_controller_utils::quatToRot(robot_state_.quat_,Rbod_);
  else
    Rbod_.setIdentity();

  if (initial_yaw_ == 0.0)
  {
    wolf_controller_utils::quatToRpy(robot_state_.quat_,initial_rpy_);
    initial_yaw_ = initial_rpy_(2);
  }

  wolf_controller_utils::rpyToQuat(0,0,-initial_yaw_,yaw_);

  robot_state_.quat_ *= yaw_;
  robot_state_.angular_vel_ = Rbod_ * angular_vel;
  robot_state_.accel_ = Rbod_ * linear_acc;

  imu_flag_ = true;
}

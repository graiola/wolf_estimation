#include "wolf_estimation/estimation/kf_estimation.h"

#include <wolf_controller_utils/geometry.h>
#include <wolf_controller_utils/tools.h>

#define WORLD_FRAME "world"
#define TARGET_FRAME "kf_estimated_pose"

using namespace wolf_estimation;

#define GRAVITY 9.81

KalmanFilterEstimatorRos::KalmanFilterEstimatorRos(const std::string& robot_name, const double& dt)
  :KalmanFilterEstimator(dt)
  ,visualize_(false)
  ,tf_prefix_("")
{

  ros::NodeHandle nh = ros::NodeHandle(robot_name);

  // Load params
  nh.param<bool>("visualize",        visualize_,     false);
  nh.param<bool>("compensate_g",     compensate_g_,  false);
  nh.param<bool>("relative_kin",     relative_kin_,  true);
  nh.param<bool>("force_scaling",    force_scaling_, false);
  nh.param<std::string>("tf_prefix", tf_prefix_,    "");
  nh.param<double>("imu_process_noise_position",  imu_process_noise_position_,  0.02);
  nh.param<double>("imu_process_noise_velocity",  imu_process_noise_velocity_,  0.02);
  nh.param<double>("foot_process_noise_position", foot_process_noise_position_, 0.002);
  nh.param<double>("foot_sensor_noise_position",  foot_sensor_noise_position_,  0.005);
  nh.param<double>("foot_sensor_noise_velocity",  foot_sensor_noise_velocity_,  0.1);
  nh.param<double>("foot_height_sensor_noise",    foot_height_sensor_noise_,    0.001);

  wolf_controller_utils::fixTFprefix(tf_prefix_);

  if(visualize_)
  {
    odom_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::Odometry>>(nh, "kf_odom", 100);
    path_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::Path>>(nh, "kf_path", 100);
  }
}

void KalmanFilterEstimatorRos::update(RobotState& state)
{
  KalmanFilterEstimator::update(state);

  if(visualize_)
  {
    ros::Time time = ros::Time::now();
    if (time < ros::Time(0.01))  // When simulate time reset
      last_publish_ = time;
    if (time - last_publish_ > ros::Duration(0.01))  // 100Hz
    {
      last_publish_ = time;
      if (odom_pub_->trylock())
      {
        odom_pub_->msg_.header.stamp = time;
        odom_pub_->msg_.header.frame_id = tf_prefix_ + WORLD_FRAME;
        odom_pub_->msg_.child_frame_id  = tf_prefix_ + TARGET_FRAME;
        odom_pub_->msg_.pose.pose.orientation.x = state.quat_.x();
        odom_pub_->msg_.pose.pose.orientation.y = state.quat_.y();
        odom_pub_->msg_.pose.pose.orientation.z = state.quat_.z();
        odom_pub_->msg_.pose.pose.orientation.w = state.quat_.w();
        odom_pub_->msg_.pose.pose.position.x = state.pos_[0];
        odom_pub_->msg_.pose.pose.position.y = state.pos_[1];
        odom_pub_->msg_.pose.pose.position.z = state.pos_[2];
        odom_pub_->msg_.twist.twist.angular.x = state.angular_vel_[0];
        odom_pub_->msg_.twist.twist.angular.y = state.angular_vel_[1];
        odom_pub_->msg_.twist.twist.angular.z = state.angular_vel_[2];
        odom_pub_->msg_.twist.twist.linear.x = state.linear_vel_[0];
        odom_pub_->msg_.twist.twist.linear.y = state.linear_vel_[1];
        odom_pub_->msg_.twist.twist.linear.z = state.linear_vel_[2];

        auto cov = getCovariance();

        // Reset
        for(unsigned int i = 0; i < 36; ++i)
        {
          odom_pub_->msg_.twist.covariance[i] = 0.0;
          odom_pub_->msg_.pose.covariance[i]  = 0.0;
        }

        // Assign covariance related to position
        for(unsigned int i = 0; i < 3; ++i) {
          for(unsigned int j = 0; j < 3; ++j) {
            odom_pub_->msg_.pose.covariance[i * 6 + j] = cov(i, j);
          }
        }

        // Assign covariance related to velocities
        for(unsigned int i = 3; i < 6; ++i) {
          for(unsigned int j = 3; j < 6; ++j) {
            odom_pub_->msg_.twist.covariance[(i - 3) * 6 + (j - 3)] = cov(i, j);
          }
        }

        odom_pub_->unlockAndPublish();
      }

      // tf
      geometry_msgs::TransformStamped transform_stamped;
      transform_stamped.header.stamp = time;
      transform_stamped.header.frame_id = tf_prefix_ + WORLD_FRAME;
      transform_stamped.child_frame_id =  tf_prefix_ + TARGET_FRAME;
      transform_stamped.transform.translation.x = state.pos_[0];
      transform_stamped.transform.translation.y = state.pos_[1];
      transform_stamped.transform.translation.z = state.pos_[2];
      transform_stamped.transform.rotation.x = state.quat_.x();
      transform_stamped.transform.rotation.y = state.quat_.y();
      transform_stamped.transform.rotation.z = state.quat_.z();
      transform_stamped.transform.rotation.w = state.quat_.w();
      tf_br_.sendTransform(transform_stamped);

      // path
      Eigen::Vector3d current_position = Eigen::Vector3d(state.pos_[0],
          state.pos_[1],
          state.pos_[2]);
      if((last_position_ - current_position).norm() > 0.1)
      {
        last_position_ = current_position;
        if (path_pub_->trylock()) {
          geometry_msgs::PoseStamped legged_pose;
          legged_pose.header.stamp = time;
          legged_pose.header.frame_id = tf_prefix_ + WORLD_FRAME;
          legged_pose.pose.position.x = state.pos_[0];
          legged_pose.pose.position.y = state.pos_[1];
          legged_pose.pose.position.z = state.pos_[2];

          legged_pose.pose.orientation.x = state.quat_.x();
          legged_pose.pose.orientation.y = state.quat_.y();
          legged_pose.pose.orientation.z = state.quat_.z();
          legged_pose.pose.orientation.w = state.quat_.w();

          path_pub_->msg_.header.stamp = ros::Time::now();
          path_pub_->msg_.header.frame_id = tf_prefix_ + WORLD_FRAME;
          path_pub_->msg_.poses.push_back(legged_pose);

          path_pub_->unlockAndPublish();
        }
      }
    }
  }
}

KalmanFilterEstimator::KalmanFilterEstimator(const double& dt)
  :relative_kin_(true)
  ,compensate_g_(false)
  ,g_(0, 0, -GRAVITY)
{
  reset(dt);
}

void KalmanFilterEstimator::update(RobotState& state)
{

  // Initialization of Kalman filter parameters and state variables
  wolf_controller_utils::quatToRot(state.quat_,Rbod_); // Convert quaternion to rotation matrix

  // Initialize process noise covariance matrix
  q_.setIdentity(); // Set Q to identity matrix
  q_.block(0, 0, 3, 3)   = q_.block(0, 0, 3, 3)   * imu_process_noise_position_;
  q_.block(3, 3, 3, 3)   = q_.block(3, 3, 3, 3)   * imu_process_noise_velocity_;
  q_.block(6, 6, 12, 12) = q_.block(6, 6, 12, 12) * foot_process_noise_position_;

  // Initialize measurement noise covariance matrix
  r_.setIdentity(); // Set R to identity matrix
  r_.block(0, 0, 12, 12)   = r_.block(0, 0, 12, 12)   * foot_sensor_noise_position_;
  r_.block(12, 12, 12, 12) = r_.block(12, 12, 12, 12) * foot_sensor_noise_velocity_;
  r_.block(24, 24, 4, 4)   = r_.block(24, 24, 4, 4)   * foot_height_sensor_noise_;

  // Initialize other variables
  pzs_.setZero(); // Initialize a zero vector
  double w = 1.0;
  double nominal_force_z = (state.mass_*GRAVITY)/4.0;

  // Loop through each foot (4 feet)
  for (int i = 0; i < 4; i++)
  {
    // Compute indices for accessing matrices
    int i1 = 3 * i;
    int q_index = 6 + i1;
    int r_index1 = i1;
    int r_index2 = 12 + i1;
    int r_index3 = 24 + i;

    if(force_scaling_)
    {
      double force_z = std::abs(state.contact_force_[i].z());
      double argument = (force_z-2*nominal_force_z)/(nominal_force_z);
      w = 1.0-std::exp(-0.5 * (argument*argument));
    }

    // Set process noise covariance based on contact state
    q_.block(q_index,  q_index,  3, 3) = (state.contact_state_[i] ? 1. : w*high_suspect_number_) * q_.block(q_index, q_index, 3, 3);

    // Set measurement noise covariance based on contact state
    r_.block(r_index1, r_index1, 3, 3) = 1. * r_.block(r_index1, r_index1, 3, 3);
    r_.block(r_index2, r_index2, 3, 3) = (state.contact_state_[i] ? 1. : w*high_suspect_number_) * r_.block(r_index2, r_index2, 3, 3);
    r_(r_index3, r_index3)             = (state.contact_state_[i] ? 1. : w*high_suspect_number_) * r_(r_index3, r_index3);

    // Compute relative or absolute foot position and velocity
    if(relative_kin_)
    {
      // Relative kinematics
      p_rel_     = state.bfoot_pos_[i]; // b_pfoot
      dp_rel_    = state.bfoot_vel_[i]; // b_vfoot
      p_f_       = Rbod_ * p_rel_; // Transform relative position to body frame
      omegaBody_ = state.angular_vel_; // Body angular velocity
      dp_f_      = Rbod_ * (omegaBody_.cross(p_rel_) + dp_rel_); // Transform relative velocity to body frame
    }
    else
    {
      // Absolute kinematics
      p_f_  = state.foot_pos_[i];
      dp_f_ = state.foot_vel_[i];
    }

    // Update position and velocity vectors
    ps_.segment(i1, 3) = -p_f_; // Negative of foot position
    vs_.segment(i1, 3) = -dp_f_; // Negative of foot velocity
  }

  // Compensation for gravity if required
  if(compensate_g_)
    state.accel_ = state.accel_ + g_; // Add gravity acceleration to measured acceleration

  // Construct measurement vector y_
  y_ << ps_, vs_, pzs_;

  // Prediction step
  x_hat_ = a_ * x_hat_ + b_ * state.accel_; // Predicted state update
  ct_ = c_.transpose(); // Transpose of observation matrix
  pm_ = a_ * p_ * a_.transpose() + q_; // Predicted covariance update

  // Update step
  ey_ = y_ - (c_ * x_hat_); // Compute innovation
  s_  = c_ * pm_ * ct_ + r_; // Compute innovation covariance
  s_ey_  = s_.lu().solve(ey_); // Compute Kalman gain
  x_hat_ += pm_ * ct_ * s_ey_; // Update state estimate
  s_c_ = s_.lu().solve(c_); // Compute intermediate matrix for covariance update
  p_ = (I_ - pm_ * ct_ * s_c_) * pm_; // Update covariance matrix

  // Ensure symmetry and adjust small determinants
  p_ = (p_ + p_.transpose()) / 2.0; // Ensure symmetry of covariance matrix
  if (p_.block(0, 0, 2, 2).determinant() > 0.000001) // Check determinant of submatrix
  {
    // Adjust covariance matrix
    p_.block(0, 2, 2, 16).setZero();
    p_.block(2, 0, 16, 2).setZero();
    p_.block(0, 0, 2, 2) /= 10.;
  }

  // Update estimated position and velocity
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

  x_hat_.setZero(); // w_pcom, w_vcom, w_pfoot
  ps_.setZero();
  vs_.setZero();
  a_.setZero();
  a_.block(0, 0, 3, 3) = Eigen::Matrix<double, 3, 3>::Identity();
  a_.block(0, 3, 3, 3) = dt * Eigen::Matrix<double, 3, 3>::Identity();
  a_.block(3, 3, 3, 3) = Eigen::Matrix<double, 3, 3>::Identity();
  a_.block(6, 6, 12, 12) = Eigen::Matrix<double, 12, 12>::Identity();
  b_.setZero();
  b_.block(0, 0, 3, 3) = 0.5 * dt * dt * Eigen::Matrix<double, 3, 3>::Identity();
  b_.block(3, 0, 3, 3) = dt * Eigen::Matrix<double, 3, 3>::Identity();

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> c1(3, 6);
  c1 << Eigen::Matrix<double, 3, 3>::Identity(), Eigen::Matrix<double, 3, 3>::Zero();
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> c2(3, 6);
  c2 << Eigen::Matrix<double, 3, 3>::Zero(), Eigen::Matrix<double, 3, 3>::Identity();
  c_.setZero();
  c_.block(0, 0, 3, 6) = c1;
  c_.block(3, 0, 3, 6) = c1;
  c_.block(6, 0, 3, 6) = c1;
  c_.block(9, 0, 3, 6) = c1;
  c_.block(0, 6, 12, 12) = - Eigen::Matrix<double, 12, 12>::Identity();
  c_.block(12, 0, 3, 6) = c2;
  c_.block(15, 0, 3, 6) = c2;
  c_.block(18, 0, 3, 6) = c2;
  c_.block(21, 0, 3, 6) = c2;
  c_(27, 17) = 1.0;
  c_(26, 14) = 1.0;
  c_(25, 11) = 1.0;
  c_(24, 8) = 1.0;
  p_.setIdentity();
  p_ = high_suspect_number_ * p_;
  q_.setIdentity();
  q_.block(0, 0, 3, 3) = (dt / 20.) * Eigen::Matrix<double, 3, 3>::Identity();
  q_.block(3, 3, 3, 3) = (dt * GRAVITY / 20.) * Eigen::Matrix<double, 3, 3>::Identity();
  q_.block(6, 6, 12, 12) = dt * Eigen::Matrix<double, 12, 12>::Identity();
  r_.setIdentity();
  I_.setIdentity();
}

KalmanFilterEstimatorInterface::KalmanFilterEstimatorInterface(const std::string& robot_name, const double& dt)
{
  reset();

  estimator_ = std::make_shared<KalmanFilterEstimatorRos>(robot_name,dt);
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

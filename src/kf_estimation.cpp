#include <pinocchio/fwd.hpp>

#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

#include "wolf_estimation/kf_estimation.h"

#include <wolf_controller_utils/geometry.h>

using namespace wolf_estimation;

static std::shared_ptr<pinocchio::Model> _pin_bmodel, _pin_model;
static std::shared_ptr<pinocchio::Data> _pin_bdata, _pin_data;

// Rotation Matrix
template <typename T>
using RotMat = typename Eigen::Matrix<T, 3, 3>;

// 2x1 Vector
template <typename T>
using Vec2 = typename Eigen::Matrix<T, 2, 1>;

// 3x1 Vector
template <typename T>
using Vec3 = typename Eigen::Matrix<T, 3, 1>;

// 4x1 Vector
template <typename T>
using Vec4 = typename Eigen::Matrix<T, 4, 1>;

// 6x1 Vector
template <typename T>
using Vec6 = Eigen::Matrix<T, 6, 1>;

// 10x1 Vector
template <typename T>
using Vec10 = Eigen::Matrix<T, 10, 1>;

// 12x1 Vector
template <typename T>
using Vec12 = Eigen::Matrix<T, 12, 1>;

// 18x1 Vector
template <typename T>
using Vec18 = Eigen::Matrix<T, 18, 1>;

// 28x1 vector
template <typename T>
using Vec28 = Eigen::Matrix<T, 28, 1>;

// 3x3 Matrix
template <typename T>
using Mat3 = typename Eigen::Matrix<T, 3, 3>;

// 4x1 Vector
template <typename T>
using Quat = typename Eigen::Matrix<T, 4, 1>;

// Spatial Vector (6x1, all subspaces)
template <typename T>
using SVec = typename Eigen::Matrix<T, 6, 1>;

// Spatial Transform (6x6)
template <typename T>
using SXform = typename Eigen::Matrix<T, 6, 6>;

// 6x6 Matrix
template <typename T>
using Mat6 = typename Eigen::Matrix<T, 6, 6>;

// 12x12 Matrix
template <typename T>
using Mat12 = typename Eigen::Matrix<T, 12, 12>;

// 18x18 Matrix
template <typename T>
using Mat18 = Eigen::Matrix<T, 18, 18>;

// 28x28 Matrix
template <typename T>
using Mat28 = Eigen::Matrix<T, 28, 28>;

// 3x4 Matrix
template <typename T>
using Mat34 = Eigen::Matrix<T, 3, 4>;

// 4x4 Matrix
template <typename T>
using Mat4 = typename Eigen::Matrix<T, 4, 4>;

enum LegPrefix
{
  LF = 0,
  LH,
  RF,
  RH
};

const static std::string LEG_PREFIX[4] = { "lf", "lh", "rf", "rh" };

KalmanFilterEstimatorRos::KalmanFilterEstimatorRos(const ros::NodeHandle &nh, const double& dt, bool visualize)
  :visualize_(visualize)
{
  kf_ = std::make_shared<KalmanFilterEstimator>(dt);
  if(visualize_)
  {
    odom_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::Odometry>>(nh, "/kf_odom", 100);
    path_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::Path>>(nh, "/kf_path", 100);
  }
}

void KalmanFilterEstimatorRos::update(RobotState& state)
{
  kf_->update(state);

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
        odom_pub_->unlockAndPublish();
      }

      // tf
      geometry_msgs::TransformStamped transform_stamped;
      transform_stamped.header.stamp = time;
      transform_stamped.header.frame_id = "world";
      transform_stamped.child_frame_id = "base_link_kf";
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
          legged_pose.header.frame_id = "world";
          legged_pose.pose.position.x = state.pos_[0];
          legged_pose.pose.position.y = state.pos_[1];
          legged_pose.pose.position.z = state.pos_[2];

          legged_pose.pose.orientation.x = state.quat_.x();
          legged_pose.pose.orientation.y = state.quat_.y();
          legged_pose.pose.orientation.z = state.quat_.z();
          legged_pose.pose.orientation.w = state.quat_.w();

          path_pub_->msg_.header.stamp = ros::Time::now();
          path_pub_->msg_.header.frame_id = "world";
          path_pub_->msg_.poses.push_back(legged_pose);

          path_pub_->unlockAndPublish();
        }
      }
    }
  }
}

KalmanFilterEstimator::KalmanFilterEstimator(const double& dt)
{
  reset(dt);
}

void KalmanFilterEstimator::update(RobotState& state)
{
  // FIXME Export!
  // predict
  double imu_process_noise_position = 0.02;
  double imu_process_noise_velocity = 0.02;
  double foot_process_noise_position = 0.002;
  // observer
  double foot_sensor_noise_position = 0.005; // 0.001
  double foot_sensor_noise_velocity = 0.1;
  double foot_height_sensor_noise = 0.001;

  Mat3<double> Rbod;

  wolf_controller_utils::quatToRot(state.quat_,Rbod);

  Eigen::Matrix<double, 18, 18> q = Eigen::Matrix<double, 18, 18>::Identity();
  q.block(0, 0, 3, 3) = q_.block(0, 0, 3, 3) * imu_process_noise_position;
  q.block(3, 3, 3, 3) = q_.block(3, 3, 3, 3) * imu_process_noise_velocity;
  q.block(6, 6, 12, 12) = q_.block(6, 6, 12, 12) * foot_process_noise_position;

  Eigen::Matrix<double, 28, 28> r = Eigen::Matrix<double, 28, 28>::Identity();
  r.block(0, 0, 12, 12) = r_.block(0, 0, 12, 12) * foot_sensor_noise_position;
  r.block(12, 12, 12, 12) = r_.block(12, 12, 12, 12) * foot_sensor_noise_velocity;
  r.block(24, 24, 4, 4) = r_.block(24, 24, 4, 4) * foot_height_sensor_noise;

  Vec4<double> pzs = Vec4<double>::Zero();

  for (int i = 0; i < 4; i++)
  {
    int i1 = 3 * i;

    int q_index = 6 + i1;
    int r_index1 = i1;
    int r_index2 = 12 + i1;
    int r_index3 = 24 + i;

    double high_suspect_number(100);
    q.block(q_index, q_index, 3, 3) =
        (state.contact_state_[i] ? 1. : high_suspect_number) * q.block(q_index, q_index, 3, 3);
    r.block(r_index1, r_index1, 3, 3) = 1. * r.block(r_index1, r_index1, 3, 3);
    r.block(r_index2, r_index2, 3, 3) =
        (state.contact_state_[i] ? 1. : high_suspect_number) * r.block(r_index2, r_index2, 3, 3);
    r(r_index3, r_index3) = (state.contact_state_[i] ? 1. : high_suspect_number) * r(r_index3, r_index3);

    // Non usare questi valori relativi
    Vec3<double> p_rel = state.bfoot_pos_[i]; // b_pfoot
    Vec3<double> dp_rel = state.bfoot_vel_[i]; // b_vfoot
    Vec3<double> p_f = Rbod * p_rel;
    Vec3<double> omegaBody = state.angular_vel_;
    Vec3<double> dp_f = Rbod * (omegaBody.cross(p_rel) + dp_rel);

    //Vec3<double> p_f = state.foot_pos_[i];
    //Vec3<double> dp_f = state.foot_vel_[i];

    ps_.segment(i1, 3) = -p_f;
    vs_.segment(i1, 3) = -dp_f;

    // test
    //        pzs(i) = state.foot_pos_[i].z();

    // wrong!
    //        ps_.segment(3 * i, 3) = state.pos_ - state.foot_pos_[i];
    //        vs_.segment(3 * i, 3) = state.linear_vel_ - state.foot_vel_[i];
  }

  Vec3<double> g(0, 0, -9.81);
  Vec3<double> accel = state.accel_;// + g;

  Eigen::Matrix<double, 28, 1> y;
  y << ps_, vs_, pzs;
  x_hat_ = a_ * x_hat_ + b_ * accel;
  Eigen::Matrix<double, 18, 18> at = a_.transpose();
  Eigen::Matrix<double, 18, 18> pm = a_ * p_ * at + q;
  Eigen::Matrix<double, 18, 28> ct = c_.transpose();
  Eigen::Matrix<double, 28, 1> y_model = c_ * x_hat_;
  Eigen::Matrix<double, 28, 1> ey = y - y_model;
  Eigen::Matrix<double, 28, 28> s = c_ * pm * ct + r;

  Eigen::Matrix<double, 28, 1> s_ey = s.lu().solve(ey);
  x_hat_ += pm * ct * s_ey;

  Eigen::Matrix<double, 28, 18> s_c = s.lu().solve(c_);
  p_ = (Eigen::Matrix<double, 18, 18>::Identity() - pm * ct * s_c) * pm;

  Eigen::Matrix<double, 18, 18> pt = p_.transpose();
  p_ = (p_ + pt) / 2.0;

  if (p_.block(0, 0, 2, 2).determinant() > 0.000001)
  {
    p_.block(0, 2, 2, 16).setZero();
    p_.block(2, 0, 16, 2).setZero();
    p_.block(0, 0, 2, 2) /= 10.;
  }

  state.pos_ = x_hat_.block(0, 0, 3, 1);
  state.linear_vel_ = x_hat_.block(3, 0, 3, 1);
}

void KalmanFilterEstimator::reset(const double& dt)
{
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
  p_ = 100. * p_;
  q_.setIdentity();
  q_.block(0, 0, 3, 3) = (dt / 20.f) * Eigen::Matrix<double, 3, 3>::Identity();
  q_.block(3, 3, 3, 3) = (dt * 9.81f / 20.f) * Eigen::Matrix<double, 3, 3>::Identity();
  q_.block(6, 6, 12, 12) = dt * Eigen::Matrix<double, 12, 12>::Identity();
  r_.setIdentity();
}

KalmanFilterEstimatorPinoccchio::KalmanFilterEstimatorPinoccchio(const ros::NodeHandle& node_handle, const double& dt, bool visualize)
{
  // Get the URDF on param server, then build model and data
  std::string urdf_string;
  node_handle.getParam("gazebo_robot_description", urdf_string);
  if (urdf_string.empty())
    throw std::runtime_error("Can't find urdf_string");

  _pin_bmodel = std::make_shared<pinocchio::Model>();
  _pin_model = std::make_shared<pinocchio::Model>();

  urdf_ = urdf::parseURDF(urdf_string);
  pinocchio::urdf::buildModel(urdf_, *_pin_bmodel);
  pinocchio::urdf::buildModel(urdf_, pinocchio::JointModelFreeFlyer(), *_pin_model);
  _pin_bdata = std::make_shared<pinocchio::Data>(*_pin_bmodel);
  _pin_data = std::make_shared<pinocchio::Data>(*_pin_model);

  auto joint_names = _pin_model->names;
  for(unsigned int i=0;i<joint_names.size();i++)
    ROS_INFO_STREAM("[KalmanFilterEstimatorPinoccchio] Model loading joint["<<i<<"]: "<<joint_names[i]);
  ROS_INFO_STREAM("[KalmanFilterEstimatorPinoccchio] Model joints vector size: "<<_pin_model->nq);

  auto bjoint_names = _pin_bmodel->names;
  for(unsigned int i=0;i<bjoint_names.size();i++)
    ROS_INFO_STREAM("[KalmanFilterEstimatorPinoccchio] Body model loading joint["<<i<<"]: "<<bjoint_names[i]);
  ROS_INFO_STREAM("[KalmanFilterEstimatorPinoccchio] Body model joints vector size: "<<_pin_bmodel->nq);

  reset();

  linear_estimate_ = std::make_shared<KalmanFilterEstimatorRos>(node_handle,dt,visualize);
}

void KalmanFilterEstimatorPinoccchio::reset() {

  imu_flag_ = false; motor_flag_ = false; contact_flag_ = false;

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


void KalmanFilterEstimatorPinoccchio::update()
{
  if(imu_flag_ & motor_flag_ & contact_flag_)
  {
    if (linear_estimate_ != nullptr)
      linear_estimate_->update(robot_state_);

    updateBodyKinematics();
    updateKinematics();

  }
}


void KalmanFilterEstimatorPinoccchio::updateBodyKinematics()
{
  Eigen::VectorXd q(_pin_bmodel->nq), v(_pin_bmodel->nv);
  // body frame
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint)
    {
      q(leg * 3 + joint) = leg_joints_[leg].joints_[joint].pos;
      v(leg * 3 + joint) = leg_joints_[leg].joints_[joint].vel;
    }

  pinocchio::forwardKinematics(*_pin_bmodel, *_pin_bdata, q, v);
  pinocchio::computeJointJacobians(*_pin_bmodel, *_pin_bdata);
  pinocchio::updateFramePlacements(*_pin_bmodel, *_pin_bdata);

  for (int leg = 0; leg < 4; ++leg)
  {
    pinocchio::FrameIndex frame_id = _pin_bmodel->getFrameId(LEG_PREFIX[leg] + "_foot");
    robot_state_.bfoot_pos_[leg] = _pin_bdata->oMf[frame_id].translation();
    robot_state_.bfoot_vel_[leg] =
        pinocchio::getFrameVelocity(*_pin_bmodel, *_pin_bdata, frame_id, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED)
        .linear();
  }
}

void KalmanFilterEstimatorPinoccchio::updateKinematics()
{

  // Sostituisci con il mio QP

  Eigen::VectorXd q(_pin_model->nq), v(_pin_model->nv);
  // world frame
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint)
    {
      q(7 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].pos;
      v(6 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].vel;
    }

  q.head(7) << robot_state_.pos_, robot_state_.quat_.coeffs();
  v.head(6) << robot_state_.linear_vel_, robot_state_.angular_vel_;

  pinocchio::forwardKinematics(*_pin_model, *_pin_data, q, v);
  pinocchio::computeJointJacobians(*_pin_model, *_pin_data);
  pinocchio::updateFramePlacements(*_pin_model, *_pin_data);

  for (int leg = 0; leg < 4; ++leg)
  {
    pinocchio::FrameIndex frame_id = _pin_model->getFrameId(LEG_PREFIX[leg] + "_foot");
    robot_state_.foot_pos_[leg] = _pin_data->oMf[frame_id].translation();
    robot_state_.foot_vel_[leg] =
        pinocchio::getFrameVelocity(*_pin_model, *_pin_data, frame_id, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED)
        .linear();
  }

}

void KalmanFilterEstimatorPinoccchio::updateContacts(const std::vector<bool>& contacts)
{
  for (size_t j = 0; j < 4; ++j)
    robot_state_.contact_state_[j] = contacts[j];

  contact_flag_ = true;
}

void KalmanFilterEstimatorPinoccchio::updateContact(unsigned int id, bool contact)
{
  robot_state_.contact_state_[id] = contact;
  contact_flag_ = true;
}

void KalmanFilterEstimatorPinoccchio::updateJoints(const Eigen::VectorXd& joint_pos, const Eigen::VectorXd& joint_vel)
{
  assert(joint_pos.size() == joint_vel.size());
  for(size_t leg = 0; leg < 4; ++leg)
    for (size_t joint = 0; joint < 3; ++joint)
    {
      leg_joints_[leg].joints_[joint].pos = joint_pos(6 + (3 * leg) + joint);
      leg_joints_[leg].joints_[joint].vel = joint_vel(6 + (3 * leg) + joint);
    }

  motor_flag_ = true;
}

void KalmanFilterEstimatorPinoccchio::updateJoints(const std::vector<double>& joint_pos, const std::vector<double>& joint_vel)
{
  assert(joint_pos.size() == joint_vel.size());
  for(size_t leg = 0; leg < 4; ++leg)
    for (size_t joint = 0; joint < 3; ++joint)
    {
      leg_joints_[leg].joints_[joint].pos = joint_pos[6 + (3 * leg) + joint];
      leg_joints_[leg].joints_[joint].vel = joint_vel[6 + (3 * leg) + joint];
    }

  motor_flag_ = true;
}


void KalmanFilterEstimatorPinoccchio::updateImu(const Eigen::Quaterniond& orientation, const Eigen::Vector3d& angular_vel, const Eigen::Vector3d& linear_acc)
{

  robot_state_.quat_ = orientation;

  Mat3<double> Rbod;

  wolf_controller_utils::quatToRot(robot_state_.quat_,Rbod);

  if (initial_yaw_ == 0.0)
  {
    wolf_controller_utils::quatToRpy(robot_state_.quat_,initial_rpy_);
    initial_yaw_ = initial_rpy_(2);
  }

  Eigen::Quaterniond yaw;

  wolf_controller_utils::rpyToQuat(0,0,-initial_yaw_,yaw);

  robot_state_.quat_ *= yaw;
  robot_state_.angular_vel_ = Rbod * angular_vel;
  robot_state_.accel_ = Rbod * linear_acc;

  imu_flag_ = true;
}

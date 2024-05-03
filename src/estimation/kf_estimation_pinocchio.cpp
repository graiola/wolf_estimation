#include <pinocchio/fwd.hpp>

#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

#include "wolf_estimation/estimation/kf_estimation_pinocchio.h"

#include <wolf_controller_utils/geometry.h>

using namespace wolf_estimation;

static std::shared_ptr<pinocchio::Model> _pin_bmodel, _pin_model;
static std::shared_ptr<pinocchio::Data> _pin_bdata, _pin_data;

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

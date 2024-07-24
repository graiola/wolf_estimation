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

KalmanFilterEstimatorPinocchio::KalmanFilterEstimatorPinocchio(const std::string& robot_name, const double& dt)
  :KalmanFilterEstimatorInterface(robot_name,dt)
{

  ros::NodeHandle nh = ros::NodeHandle(robot_name);
  // Get the URDF on param server, then build model and data
  std::string urdf_string;
  nh.getParam("gazebo_robot_description", urdf_string);
  if (urdf_string.empty())
    throw std::runtime_error("Can't find urdf_string");

  _pin_bmodel = std::make_shared<pinocchio::Model>();
  _pin_model = std::make_shared<pinocchio::Model>();

  urdf_ = urdf::parseURDF(urdf_string);
  pinocchio::urdf::buildModel(urdf_, *_pin_bmodel);
  pinocchio::urdf::buildModel(urdf_, pinocchio::JointModelFreeFlyer(), *_pin_model);
  _pin_bdata = std::make_shared<pinocchio::Data>(*_pin_bmodel);
  _pin_data = std::make_shared<pinocchio::Data>(*_pin_model);

  robot_state_.mass_ = _pin_data->mass[0];

  auto joint_names = _pin_model->names;
  for(unsigned int i=0;i<joint_names.size();i++)
    ROS_INFO_STREAM("[KalmanFilterEstimatorPinocchio] Model loading joint["<<i<<"]: "<<joint_names[i]);
  ROS_INFO_STREAM("[KalmanFilterEstimatorPinocchio] Model joints vector size: "<<_pin_model->nq);

  auto bjoint_names = _pin_bmodel->names;
  for(unsigned int i=0;i<bjoint_names.size();i++)
    ROS_INFO_STREAM("[KalmanFilterEstimatorPinocchio] Body model loading joint["<<i<<"]: "<<bjoint_names[i]);
  ROS_INFO_STREAM("[KalmanFilterEstimatorPinocchio] Body model joints vector size: "<<_pin_bmodel->nq);

  q_.resize(_pin_model->nq);
  v_.resize(_pin_model->nv);

  qb_.resize(_pin_bmodel->nq);
  vb_.resize(_pin_bmodel->nv);
}

void KalmanFilterEstimatorPinocchio::updateBodyKinematics()
{

  qb_.setZero();
  vb_.setZero();

  // body frame
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint)
    {
      qb_(leg * 3 + joint) = leg_joints_[leg].joints_[joint].pos_;
      vb_(leg * 3 + joint) = leg_joints_[leg].joints_[joint].vel_;
    }

  pinocchio::forwardKinematics(*_pin_bmodel, *_pin_bdata, qb_, vb_);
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

void KalmanFilterEstimatorPinocchio::updateKinematics()
{
  q_.setZero();
  v_.setZero();

  // world frame
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint)
    {
      q_(7 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].pos_;
      v_(6 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].vel_;
    }

  q_.head(7) << robot_state_.pos_, robot_state_.quat_.coeffs();
  v_.head(6) << robot_state_.linear_vel_, robot_state_.angular_vel_;

  pinocchio::forwardKinematics(*_pin_model, *_pin_data, q_, v_);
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

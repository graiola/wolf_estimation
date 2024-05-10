#include "wolf_estimation/estimation/kf_estimation_rbdl.h"

using namespace wolf_estimation;

KalmanFilterEstimatorRbdl::KalmanFilterEstimatorRbdl(const ros::NodeHandle& node_handle, const double& dt)
  :KalmanFilterEstimatorInterface(node_handle,dt)
{

  parser_.parseSRDF(node_handle.getNamespace());

  // create the ModelInterface from XBot
  std::string robot_urdf, robot_srdf;
  robot_urdf = parser_.getURDFString();
  robot_srdf = parser_.getSRDFString();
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

  robot_state_.mass_ = robot_->getMass();

  q_.resize(robot_->getEnabledJointNames().size());
  v_.resize(robot_->getEnabledJointNames().size());
}

void KalmanFilterEstimatorRbdl::updateBodyKinematics()
{
  q_.setZero();
  v_.setZero();

  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint)
    {
      q_(6 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].pos_;
      v_(6 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].vel_;
    }

  robot_->setJointVelocity(v_);
  robot_->setJointPosition(q_);
  robot_->update();

  for (int leg = 0; leg < 4; ++leg)
  {
    robot_->getPose(LEG_PREFIX[leg] + "_foot", parser_.getBaseLinkName(), foot_pose_);
    robot_->getVelocityTwist(LEG_PREFIX[leg] + "_foot", parser_.getBaseLinkName(), foot_twist_);

    robot_state_.bfoot_pos_[leg] = foot_pose_.translation();
    robot_state_.bfoot_vel_[leg] = foot_twist_.head(3);
  }
}

void KalmanFilterEstimatorRbdl::updateKinematics()
{
  q_.setZero();
  v_.setZero();

  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint)
    {
      q_(6 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].pos_;
      v_(6 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].vel_;
    }

  wolf_controller_utils::quatToRpy(robot_state_.quat_,rpy_);

  q_.head(6) << robot_state_.pos_, rpy_;
  v_.head(6) << robot_state_.linear_vel_, robot_state_.angular_vel_;

  floating_base_pose_.translation() = q_.head(3);
  floating_base_pose_.linear() = robot_state_.quat_.toRotationMatrix();

  floating_base_twist_.head(3) = robot_state_.linear_vel_;
  floating_base_twist_.tail(3) = robot_state_.angular_vel_;

  robot_->setJointVelocity(v_);
  robot_->setJointPosition(q_);
  robot_->setFloatingBaseState(floating_base_pose_,floating_base_twist_);
  robot_->update();


  for (int leg = 0; leg < 4; ++leg)
  {
    robot_->getPose(LEG_PREFIX[leg] + "_foot", foot_pose_);
    robot_->getVelocityTwist(LEG_PREFIX[leg] + "_foot", foot_twist_);

    robot_state_.foot_pos_[leg] = foot_pose_.translation();
    robot_state_.foot_vel_[leg] = foot_twist_.head(3);
  }
}

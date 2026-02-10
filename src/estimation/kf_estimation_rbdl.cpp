#include "wolf_estimation/estimation/kf_estimation_rbdl.h"

#include <stdexcept>
#include <memory>

using namespace wolf_estimation;

KalmanFilterEstimatorRbdl::KalmanFilterEstimatorRbdl(const std::string& urdf, const std::string& srdf, const double& dt)
  :KalmanFilterEstimatorInterface(dt)
{
  parser_.parseSRDF(urdf, srdf);

  const std::string robot_name = parser_.getRobotModelName().empty() ? "robot" : parser_.getRobotModelName();
  robot_ = std::make_shared<wolf_wbid::QuadrupedRobotRBDL>(robot_name, urdf, srdf);

  base_link_name_ = parser_.getBaseLinkName();
  if(base_link_name_.empty()) {
    base_link_name_ = robot_->getBaseLinkName();
  }

  const auto& leg_map = parser_.getJointLegNames();
  for(size_t i = 0; i < leg_joint_names_.size(); ++i) {
    auto it = leg_map.find(LEG_PREFIX[i]);
    if(it != leg_map.end()) {
      leg_joint_names_[i] = it->second;
    }
  }

  robot_state_.mass_ = robot_->getMass();

  q_.resize(robot_->getJointNum());
  v_.resize(robot_->getJointNum());
}

void KalmanFilterEstimatorRbdl::updateBodyKinematics()
{
  q_.setZero();
  v_.setZero();

  for (int leg = 0; leg < 4; ++leg) {
    for (int joint = 0; joint < 3; ++joint) {
      int idx = -1;
      if(joint < static_cast<int>(leg_joint_names_[leg].size())) {
        idx = robot_->getJointIndex(leg_joint_names_[leg][joint]);
      }
      if(idx < 0) {
        idx = 6 + leg * 3 + joint;
      }
      if(idx >= 0 && idx < q_.size()) {
        q_(idx) = leg_joints_[leg].joints_[joint].pos_;
        v_(idx) = leg_joints_[leg].joints_[joint].vel_;
      }
    }
  }

  robot_->setJointPosition(q_);
  robot_->setJointVelocity(v_);
  robot_->update();

  for (int leg = 0; leg < 4; ++leg)
  {
    robot_->getPose(LEG_PREFIX[leg] + "_foot", base_link_name_, foot_pose_);
    robot_->getVelocityTwist(LEG_PREFIX[leg] + "_foot", base_link_name_, foot_twist_);

    robot_state_.bfoot_pos_[leg] = foot_pose_.translation();
    robot_state_.bfoot_vel_[leg] = foot_twist_.head(3);
  }
}

void KalmanFilterEstimatorRbdl::updateKinematics()
{
  q_.setZero();
  v_.setZero();

  for (int leg = 0; leg < 4; ++leg) {
    for (int joint = 0; joint < 3; ++joint) {
      int idx = -1;
      if(joint < static_cast<int>(leg_joint_names_[leg].size())) {
        idx = robot_->getJointIndex(leg_joint_names_[leg][joint]);
      }
      if(idx < 0) {
        idx = 6 + leg * 3 + joint;
      }
      if(idx >= 0 && idx < q_.size()) {
        q_(idx) = leg_joints_[leg].joints_[joint].pos_;
        v_(idx) = leg_joints_[leg].joints_[joint].vel_;
      }
    }
  }

  wolf_controller_utils::quatToRpy(robot_state_.quat_,rpy_);

  q_.head(6) << robot_state_.pos_, rpy_;
  v_.head(6) << robot_state_.linear_vel_, robot_state_.angular_vel_;

  floating_base_pose_.translation() = q_.head(3);
  floating_base_pose_.linear() = robot_state_.quat_.toRotationMatrix();

  floating_base_twist_.head(3) = robot_state_.linear_vel_;
  floating_base_twist_.tail(3) = robot_state_.angular_vel_;

  robot_->setJointPosition(q_);
  robot_->setJointVelocity(v_);
  robot_->setFloatingBaseState(floating_base_pose_, floating_base_twist_);
  robot_->update();


  for (int leg = 0; leg < 4; ++leg)
  {
    robot_->getPose(LEG_PREFIX[leg] + "_foot", foot_pose_);
    robot_->getVelocityTwist(LEG_PREFIX[leg] + "_foot", foot_twist_);

    robot_state_.foot_pos_[leg] = foot_pose_.translation();
    robot_state_.foot_vel_[leg] = foot_twist_.head(3);
  }
}

#include "wolf_estimation/estimation/kf_estimation_rbdl.h"

using namespace wolf_estimation;

KalmanFilterEstimatorRbdl::KalmanFilterEstimatorRbdl(const ros::NodeHandle& node_handle, const double& dt, bool visualize)
  :KalmanFilterEstimatorInterface (node_handle,dt,visualize)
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
}

void KalmanFilterEstimatorRbdl::updateBodyKinematics() // FIXME
{
  Eigen::VectorXd q(robot_->getEnabledJointNames().size()), v(robot_->getEnabledJointNames().size());

  q.setZero();
  v.setZero();

  // body frame
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint)
    {
      q(6 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].pos;
      v(6 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].vel;
    }

  robot_->setJointVelocity(v);
  robot_->setJointPosition(q);
  //robot_->setFloatingBaseOrientation(floating_base_pose_.linear());
  //robot_->setFloatingBaseAngularVelocity(floating_base_velocity_.segment(3,3));
  //robot_->setFloatingBaseState(floating_base_pose_,floating_base_velocity_); // This should trigger the update of the model
  robot_->update();

  Eigen::Affine3d foot_pose;
  Eigen::Vector6d foot_twist;

  for (int leg = 0; leg < 4; ++leg)
  {
    robot_->getPose(LEG_PREFIX[leg] + "_foot", parser_.getBaseLinkName(), foot_pose);
    robot_->getVelocityTwist(LEG_PREFIX[leg] + "_foot", parser_.getBaseLinkName(), foot_twist);

    robot_state_.bfoot_pos_[leg] = foot_pose.translation();
    robot_state_.bfoot_vel_[leg] = foot_twist.head(3);
  }
}

void KalmanFilterEstimatorRbdl::updateKinematics()
{
  Eigen::VectorXd q(robot_->getEnabledJointNames().size()), v(robot_->getEnabledJointNames().size());

  q.setZero();
  v.setZero();

  // body frame
  for (int leg = 0; leg < 4; ++leg)
    for (int joint = 0; joint < 3; ++joint)
    {
      q(6 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].pos;
      v(6 + leg * 3 + joint) = leg_joints_[leg].joints_[joint].vel;
    }

  Eigen::Vector3d rpy;
  Eigen::Affine3d floating_base_pose;
  Eigen::Vector6d floating_base_twist;

  wolf_controller_utils::quatToRpy(robot_state_.quat_,rpy);

  q.head(6) << robot_state_.pos_, rpy;
  v.head(6) << robot_state_.linear_vel_, robot_state_.angular_vel_;

  floating_base_pose.translation() = q.head(3);
  floating_base_pose.linear() = robot_state_.quat_.toRotationMatrix();

  floating_base_twist.head(3) = robot_state_.linear_vel_;
  floating_base_twist.tail(3) = robot_state_.angular_vel_;

  robot_->setJointVelocity(v);
  robot_->setJointPosition(q);
  robot_->setFloatingBaseState(floating_base_pose,floating_base_twist); // This should trigger the update of the model
  robot_->update();

  Eigen::Affine3d foot_pose;
  Eigen::Vector6d foot_twist;

  for (int leg = 0; leg < 4; ++leg)
  {
    robot_->getPose(LEG_PREFIX[leg] + "_foot", foot_pose);
    robot_->getVelocityTwist(LEG_PREFIX[leg] + "_foot", foot_twist);

    robot_state_.foot_pos_[leg] = foot_pose.translation();
    robot_state_.foot_vel_[leg] = foot_twist.head(3);
  }
}

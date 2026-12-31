/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef KF_ESTIMATION_H
#define KF_ESTIMATION_H

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <wolf_controller_utils/eigen_types.h>

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace wolf_estimation {

template <typename T>
using RotMat = wolf_controller_utils::eigen::RotMat<T>;
template <typename T>
using Vec2 = wolf_controller_utils::eigen::Vec2<T>;
template <typename T>
using Vec3 = wolf_controller_utils::eigen::Vec3<T>;
template <typename T>
using Vec4 = wolf_controller_utils::eigen::Vec4<T>;
template <typename T>
using Vec6 = wolf_controller_utils::eigen::Vec6<T>;
template <typename T>
using Vec10 = wolf_controller_utils::eigen::Vec10<T>;
template <typename T>
using Vec12 = wolf_controller_utils::eigen::Vec12<T>;
template <typename T>
using Vec18 = wolf_controller_utils::eigen::Vec18<T>;
template <typename T>
using Vec28 = wolf_controller_utils::eigen::Vec28<T>;
template <typename T>
using Mat3 = wolf_controller_utils::eigen::Mat3<T>;
template <typename T>
using Quat = wolf_controller_utils::eigen::Quat<T>;
template <typename T>
using SVec = wolf_controller_utils::eigen::SVec<T>;
template <typename T>
using SXform = wolf_controller_utils::eigen::SXform<T>;
template <typename T>
using Mat6 = wolf_controller_utils::eigen::Mat6<T>;
template <typename T>
using Mat12 = wolf_controller_utils::eigen::Mat12<T>;
template <typename T>
using Mat18 = wolf_controller_utils::eigen::Mat18<T>;
template <typename T>
using Mat28 = wolf_controller_utils::eigen::Mat28<T>;
template <typename T>
using Mat34 = wolf_controller_utils::eigen::Mat34<T>;
template <typename T>
using Mat4 = wolf_controller_utils::eigen::Mat4<T>;

enum LegPrefix
{
  LF = 0,
  LH,
  RF,
  RH
};

const static std::string LEG_PREFIX[4] = { "lf", "lh", "rf", "rh" };

struct RobotState
{
  Eigen::Quaterniond quat_;
  Eigen::Vector3d pos_, linear_vel_, angular_vel_, accel_;
  Eigen::Vector3d foot_pos_[4], foot_vel_[4];
  Eigen::Vector3d bfoot_pos_[4], bfoot_vel_[4];
  bool contact_state_[4];
  Eigen::Vector3d contact_force_[4];
  double mass_;
};

struct LegJoint
{
  double pos_;
  double vel_;
};

struct LegJoints
{
  LegJoint joints_[3];
};

// Forward class declaration
class KalmanFilterEstimatorInterface;

class KalmanFilterEstimator
{
public:

  friend class KalmanFilterEstimatorInterface;

  typedef std::shared_ptr<KalmanFilterEstimator> Ptr;

  KalmanFilterEstimator(const double& dt);
  void update(RobotState& state);

  bool computeRelativeKinematics();

  Mat6<double> getCovariance();

protected:

  bool relative_kin_;
  bool compensate_g_;
  bool force_scaling_;

  double imu_process_noise_position_;
  double imu_process_noise_velocity_;
  double foot_process_noise_position_;

  double foot_sensor_noise_position_;
  double foot_sensor_noise_velocity_;
  double foot_height_sensor_noise_;

private:

  void reset(const double& dt);

  Vec3<double> p_rel_;
  Vec3<double> dp_rel_;
  Vec3<double> p_f_;
  Vec3<double> dp_f_;
  Vec3<double> omegaBody_;
  Vec3<double> g_;
  Mat3<double> Rbod_;
  Vec4<double> pzs_;

  // 18-state vector: world base position, world base linear velocity, and four world foot positions (LF, LH, RF, RH).
  Eigen::Matrix<double, 18, 1>  x_hat_;
  Eigen::Matrix<double, 12, 1>  ps_;
  Eigen::Matrix<double, 12, 1>  vs_;
  Eigen::Matrix<double, 18, 18> a_;
  Eigen::Matrix<double, 18, 18> q_;
  Eigen::Matrix<double, 18, 18> p_;
  Eigen::Matrix<double, 28, 28> r_;
  Eigen::Matrix<double, 18, 3>  b_;
  Eigen::Matrix<double, 28, 18> c_;
  Eigen::Matrix<double, 18, 28> ct_;
  Eigen::Matrix<double, 28, 1>  y_;

  Eigen::Matrix<double, 18, 18> pm_;
  Eigen::Matrix<double, 28, 1>  ey_;
  Eigen::Matrix<double, 28, 28> s_;

  Eigen::Matrix<double, 28, 1>  s_ey_;
  Eigen::Matrix<double, 28, 18> s_c_;

  Eigen::Matrix<double, 18, 18> I_;

  double high_suspect_number_;

};

class KalmanFilterEstimatorInterface
{

public:

  typedef std::shared_ptr<KalmanFilterEstimatorInterface> Ptr;

  KalmanFilterEstimatorInterface(const double& dt);

  virtual ~KalmanFilterEstimatorInterface() {}

  void reset();

  void update();

  void init(const Eigen::VectorXd &joint_pos, const Eigen::VectorXd &joint_vel, const Eigen::Affine3d &pose);

  void updateImu(const Eigen::Quaterniond &orientation, const Eigen::Vector3d &angular_vel, const Eigen::Vector3d &linear_acc, bool relative_meas = true);

  // Generic callers use the six-base + LF/LH/RF/RH layout. Model-backed
  // estimators resolve leg coordinates in their generalized joint vectors.
  void updateJoints(const Eigen::VectorXd& joint_pos, const Eigen::VectorXd& joint_vel);

  void updateJoints(const std::vector<double>& joint_pos, const std::vector<double>& joint_vel);

  void updateContacts(const std::vector<bool>& contacts);

  void updateContact(unsigned int id, bool contact);

  void updateContactForce(unsigned int id, const Eigen::Vector3d& force);

  void updateContactForces(const std::vector<Eigen::Vector3d>& forces);

  bool isInitialized();

  const Eigen::Vector3d& getPosition();

  const Eigen::Vector3d& getLinearVelocity();

  const Eigen::Quaterniond& getOrientation();

  const Eigen::Vector3d& getAngularVelocity();

  Mat6<double> getCovariance();

  void setCompensateG(const bool& on);

  void setRelativeKin(const bool& on);

  void setForceScaling(const bool& on);

  void setImuProcessNoisePosition(const double& value);

  void setImuProcessNoiseVelocity(const double& value);

  void setFootProcessNoisePosition(const double& value);

  void setFootSensorNoisePosition(const double& value);

  void setFootSensorNoiseVelocity(const double& value);

  void setFootHeightSensorNoise(const double& value);

protected:

  virtual void updateBodyKinematics() = 0;
  virtual void updateKinematics() = 0;

  RobotState robot_state_;

  bool imu_flag_, motor_flag_, contact_state_flag_, contact_force_flag_, initialized_flag_;

  Mat3<double> Rbod_;
  Eigen::Quaterniond yaw_;

  double initial_yaw_;

  KalmanFilterEstimator::Ptr estimator_ = nullptr;

  std::array<std::array<int, 3>, 4> leg_joint_indices_{{
    {{6, 7, 8}}, {{9, 10, 11}}, {{12, 13, 14}}, {{15, 16, 17}},
  }};
  LegJoints leg_joints_[4];

  Eigen::Vector3d initial_rpy_;
};

} // namespace


#endif //KF_ESTIMATION_H

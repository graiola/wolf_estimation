#ifndef KF_ESTIMATION_H
#define KF_ESTIMATION_H

#include <ros/ros.h>
#include <realtime_tools/realtime_publisher.h>
#include <realtime_tools/realtime_buffer.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <tf2_ros/transform_broadcaster.h>
#include <urdf_parser/urdf_parser.h>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace wolf_estimation {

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

class KalmanFilterEstimator
{
public:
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

  // state: [ x y z xd yd zd feet_pos, feet_vel]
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

class KalmanFilterEstimatorRos : public KalmanFilterEstimator
{
public:

  typedef std::shared_ptr<KalmanFilterEstimatorRos> Ptr;

  KalmanFilterEstimatorRos(const ros::NodeHandle& nh, const double& dt);
  ~KalmanFilterEstimatorRos(){};
  void update(RobotState& state);

private:
  std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::Odometry>> odom_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::Path>> path_pub_;

  ros::Time last_publish_;
  Eigen::Vector3d last_position_;
  tf2_ros::TransformBroadcaster tf_br_;

  bool visualize_;
  std::string tf_prefix_;
};

class KalmanFilterEstimatorInterface
{

public:

  typedef std::shared_ptr<KalmanFilterEstimatorInterface> Ptr;

  KalmanFilterEstimatorInterface(const ros::NodeHandle& node_handle, const double& dt);

  virtual ~KalmanFilterEstimatorInterface() {}

  void reset();

  void update();

  void init(const Eigen::VectorXd &joint_pos, const Eigen::VectorXd &joint_vel, const Eigen::Affine3d &pose);

  void updateImu(const Eigen::Quaterniond &orientation, const Eigen::Vector3d &angular_vel, const Eigen::Vector3d &linear_acc, bool relative_meas = true);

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

protected:

  virtual void updateBodyKinematics() = 0;
  virtual void updateKinematics() = 0;

  RobotState robot_state_;

  bool imu_flag_, motor_flag_, contact_state_flag_, contact_force_flag_, initialized_flag_;

  Mat3<double> Rbod_;
  Eigen::Quaterniond yaw_;

  double initial_yaw_;

  KalmanFilterEstimatorRos::Ptr estimator_ = nullptr;

  LegJoints leg_joints_[4];

  Eigen::Vector3d initial_rpy_;
};

} // namespace


#endif //KF_ESTIMATION_H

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

struct RobotState
{
    Eigen::Quaterniond quat_;
    Eigen::Vector3d pos_, linear_vel_, angular_vel_, accel_;
    Eigen::Vector3d foot_pos_[4], foot_vel_[4];
    Eigen::Vector3d bfoot_pos_[4], bfoot_vel_[4];
    bool contact_state_[4];
};

struct LegJoint
{
    double pos;
    double vel;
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

private:

    void reset(const double& dt);

    Eigen::Matrix<double, 18, 1> x_hat_;
    Eigen::Matrix<double, 12, 1> ps_;
    Eigen::Matrix<double, 12, 1> vs_;
    Eigen::Matrix<double, 18, 18> a_;
    Eigen::Matrix<double, 18, 18> q_;
    Eigen::Matrix<double, 18, 18> p_;
    Eigen::Matrix<double, 28, 28> r_;
    Eigen::Matrix<double, 18, 3> b_;
    Eigen::Matrix<double, 28, 18> c_;
};


class KalmanFilterEstimatorRos
{
public:

    typedef std::shared_ptr<KalmanFilterEstimatorRos> Ptr;

    KalmanFilterEstimatorRos(const ros::NodeHandle& nh, const double& dt, bool visualize = false);
    ~KalmanFilterEstimatorRos(){};
    void update(RobotState& state);

private:
    std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::Odometry>> odom_pub_;
    std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::Path>> path_pub_;

    ros::Time last_publish_;
    Eigen::Vector3d last_position_;
    tf2_ros::TransformBroadcaster tf_br_;

    KalmanFilterEstimator::Ptr kf_;

    bool visualize_;
};

class KalmanFilterEstimatorPinoccchio
{

public:

    typedef std::shared_ptr<KalmanFilterEstimatorPinoccchio> Ptr;

    KalmanFilterEstimatorPinoccchio(const ros::NodeHandle& node_handle, const double& dt = 0.001, bool visualize = false);

    void reset();

    void update();

    void updateImu(const Eigen::Quaterniond &orientation, const Eigen::Vector3d &angular_vel, const Eigen::Vector3d &linear_acc);

    void updateJoints(const Eigen::VectorXd& joint_pos, const Eigen::VectorXd& joint_vel);

    void updateJoints(const std::vector<double>& joint_pos, const std::vector<double>& joint_vel);

    void updateContacts(const std::vector<bool>& contacts);

    void updateContact(unsigned int id, bool contact);

    RobotState robot_state_;

private:

    void updateBodyKinematics();
    void updateKinematics();
    void publishState();

    bool imu_flag_, motor_flag_, contact_flag_;

    double initial_yaw_;

    std::shared_ptr<urdf::ModelInterface> urdf_ = nullptr;

    std::shared_ptr<KalmanFilterEstimatorRos> linear_estimate_ = nullptr;

    LegJoints leg_joints_[4];

    Eigen::Vector3d initial_rpy_;
};

} // namespace


#endif //KF_ESTIMATION_H

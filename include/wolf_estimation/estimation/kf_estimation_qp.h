#ifndef KF_ESTIMATION_QP_H
#define KF_ESTIMATION_QP_H

#include <ros/ros.h>
#include <urdf_parser/urdf_parser.h>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include "wolf_estimation/robot_odom/robot_odom.h"

namespace wolf_estimation {

class KalmanFilterEstimatorQp
{

public:

    typedef std::shared_ptr<KalmanFilterEstimatorQp> Ptr;

    KalmanFilterEstimatorQp(const ros::NodeHandle& node_handle, const double& dt = 0.001, bool visualize = false);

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

    std::shared_ptr<RobotOdomEstimator> odom_estimator_ = nullptr;

    LegJoints leg_joints_[4];

    Eigen::Vector3d initial_rpy_;
};

} // namespace


#endif //KF_ESTIMATION_QP_H

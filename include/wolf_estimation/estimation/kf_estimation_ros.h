/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */


#ifndef KF_ESTIMATION_ROS_H
#define KF_ESTIMATION_ROS_H

#include <realtime_tools/realtime_publisher.h>
#include <realtime_tools/realtime_buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <wolf_estimation/estimation/kf_estimation.h>

namespace wolf_estimation {

template <class odom_msg_t, class path_msg_t>
class KalmanFilterEstimatorRos
{
public:

  typedef std::shared_ptr<KalmanFilterEstimatorRos> Ptr;

  KalmanFilterEstimatorRos(const std::string& urdf, const std::string& srdf, const double& dt);
  ~KalmanFilterEstimatorRos(){};
  void update(RobotState& state);

private:

  std::string model_;

  KalmanFilterEstimatorInterface::Ptr estimator_ = nullptr;

  std::shared_ptr<realtime_tools::RealtimePublisher<odom_msg_t>> odom_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<path_msg_t>> path_pub_;

  Eigen::Vector3d last_position_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_br_;

  bool visualize_;
  std::string tf_prefix_;
};

} // namespace

#endif //KF_ESTIMATION_ROS_H

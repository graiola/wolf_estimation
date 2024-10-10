/*
 * Copyright (C) 2022 Gennaro Raiola
 * Author: Gennaro Raiola, Federico Rollo
 * email:  gennaro.raiola@gmail.com
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>
*/

#ifndef VISUAL_ODOM_H
#define VISUAL_ODOM_H

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <memory>
#include <vector>
#include <iostream>

// WoLF utils
#include <wolf_controller_utils/filters.h>
#include <wolf_controller_utils/geometry.h>
#include <wolf_controller_utils/converters.h>

namespace wolf_estimation
{

inline Eigen::Vector6d weightedAverage(const Eigen::Vector6d& mean1, const Eigen::Vector6d mean2, const Eigen::Matrix6d& cov1, const Eigen::Matrix6d& cov2)
{
  Eigen::Vector6d out;
  double den = (cov1.trace() + cov2.trace());
  if (den >= 0.00001)
    out = (cov1.trace() * mean1 + cov2.trace() * mean2) / den;
  else
    out = (mean1 + mean2) / 2.0;
  return out;
}

inline Eigen::Matrix6d weightedAverage(const Eigen::Matrix6d& cov1, const Eigen::Matrix6d& cov2)
{
  Eigen::Matrix6d out;
  double den = (cov1.trace() + cov2.trace());
  if (den >= 0.00001)
    out = std::pow(cov1.trace() / den, 2) * cov1 + std::pow(cov2.trace() / den, 2) * cov2;
  else
    out = (cov1 + cov2) / 4.0;
  return out;
}

// The tracking camera provides us the following transform: odom_T_trackingcamera
// We need to report everything wrt the robot's base (or basefootprint) i.e.: odom_T_base = odom_T_trackingcamera * trackingcamera_T_base
class VisualEstimator
{

public:

    const std::string CLASS_NAME = "VisualEstimator";

    /**
   * @brief Shared pointer to VisualEstimator
   */
    typedef std::shared_ptr<VisualEstimator> Ptr;

    /**
   * @brief Shared pointer to const VisualEstimator
   */
    typedef std::shared_ptr<const VisualEstimator> ConstPtr;

    VisualEstimator(bool twist_in_local_frame = false);

    ~VisualEstimator() {}

    // Sets
    void setBasePoseInCamera(const Eigen::Isometry3d& trackingcamera_T_base);
    void setCameraPoseInOdom(const Eigen::Isometry3d& odom_T_trackingcamera);
    void setCameraTwist(const Eigen::Vector6d &trackingcamera_twist);
    void setCameraLinearTwist(const Eigen::Vector3d& trackingcamera_v);
    void setCameraAngularTwist(const Eigen::Vector3d& trackingcamera_omega);
    void setCameraPoseCovariance(const Eigen::Matrix6d& cov);
    void setCameraTwistCovariance(const Eigen::Matrix6d& cov);

    // Gets
    const Eigen::Isometry3d& getBasePoseInOdom();
    const Eigen::Vector6d& getBaseTwist();
    Eigen::Vector3d getBaseLinearTwist();
    Eigen::Vector3d getBaseAngularTwist();
    Eigen::Matrix6d getBasePoseCovariance();
    Eigen::Matrix6d getBaseTwistCovariance();
    const Eigen::Vector6d &getBasePose6dInOdom();

    void update();


private:

    Eigen::Isometry3d trackingcamera_T_base_; // transform
    Eigen::Isometry3d odom_T_trackingcamera_; // transform
    Eigen::Isometry3d odom_T_base_; // transform
    Eigen::Vector6d trackingcamera_twist_; // twist
    Eigen::Vector6d base_twist_; // twist
    Eigen::Matrix3d base_R_odom_; // rotation matrix
    Eigen::Matrix3d base_R_trackingcamera_; // rotation matrix
    Eigen::Matrix6d base_pose_cov_;
    Eigen::Matrix6d base_twist_cov_;
    Eigen::Matrix6d trackingcamera_pose_cov_;
    Eigen::Matrix6d trackingcamera_twist_cov_;
    Eigen::Vector6d odom_X_base_; // pose6d

    bool twist_in_local_frame_;

};

} // namespace

#endif

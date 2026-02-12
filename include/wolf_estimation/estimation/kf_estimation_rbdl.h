/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */


#ifndef KF_ESTIMATION_RBDL_H
#define KF_ESTIMATION_RBDL_H

#include "wolf_estimation/estimation/kf_estimation.h"

#include <wolf_controller_utils/srdf_parser.h>
#include <wolf_controller_utils/geometry.h>

#include <wolf_wbid/core/quadruped_robot_rbdl.h>

#include <array>

namespace wolf_estimation {

class KalmanFilterEstimatorRbdl : public KalmanFilterEstimatorInterface
{

public:

    typedef std::shared_ptr<KalmanFilterEstimatorRbdl> Ptr;

    KalmanFilterEstimatorRbdl(const std::string& urdf, const std::string& srdf, const double& dt);

    virtual ~KalmanFilterEstimatorRbdl() {}

private:

    virtual void updateBodyKinematics();
    virtual void updateKinematics();

    wolf_wbid::QuadrupedRobot::Ptr robot_;
    wolf_controller_utils::SRDFParser parser_;
    std::array<std::vector<std::string>, 4> leg_joint_names_;
    std::string base_link_name_;

    Eigen::VectorXd q_;
    Eigen::VectorXd v_;

    Eigen::Vector3d rpy_;
    Eigen::Affine3d floating_base_pose_;
    Eigen::Vector6d floating_base_twist_;
    Eigen::Affine3d foot_pose_;
    Eigen::Vector6d foot_twist_;

};

} // namespace


#endif //KF_ESTIMATION_RBDL_H

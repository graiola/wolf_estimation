/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef KF_ESTIMATION_PINOCCHIO_H
#define KF_ESTIMATION_PINOCCHIO_H

#include "wolf_estimation/estimation/kf_estimation.h"

#include <wolf_controller_utils/srdf_parser.h>

namespace wolf_estimation {

class KalmanFilterEstimatorPinocchio : public KalmanFilterEstimatorInterface
{

public:

    typedef std::shared_ptr<KalmanFilterEstimatorPinocchio> Ptr;

    KalmanFilterEstimatorPinocchio(const std::string& urdf, const std::string& srdf, const double& dt);

    virtual ~KalmanFilterEstimatorPinocchio() {}

private:

    virtual void updateBodyKinematics();
    virtual void updateKinematics();

    std::shared_ptr<urdf::ModelInterface> urdf_ = nullptr;
    wolf_controller_utils::SRDFParser::Ptr parser_;

    Eigen::VectorXd q_;
    Eigen::VectorXd v_;

    Eigen::VectorXd qb_;
    Eigen::VectorXd vb_;

};

} // namespace


#endif //KF_ESTIMATION_PINOCCHIO_H

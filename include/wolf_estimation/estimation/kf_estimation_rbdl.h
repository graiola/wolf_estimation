#ifndef KF_ESTIMATION_RBDL_H
#define KF_ESTIMATION_RBDL_H

#include "wolf_estimation/estimation/kf_estimation.h"

#include <wolf_controller_utils/srdf_parser.h>
#include <wolf_controller_utils/geometry.h>

#include <ModelInterfaceRBDL/ModelInterfaceRBDL.h>
#include <XBotInterface/Utils.h>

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

    XBot::ModelInterface::Ptr robot_;
    wolf_controller_utils::SRDFParser parser_;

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

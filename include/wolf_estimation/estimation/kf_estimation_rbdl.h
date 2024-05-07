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

    KalmanFilterEstimatorRbdl(const ros::NodeHandle& node_handle, const double& dt = 0.001, bool visualize = false);

    virtual ~KalmanFilterEstimatorRbdl() {}

private:

    virtual void updateBodyKinematics();
    virtual void updateKinematics();

    XBot::ModelInterface::Ptr robot_;
    wolf_controller_utils::SRDFParser parser_;

};

} // namespace


#endif //KF_ESTIMATION_RBDL_H

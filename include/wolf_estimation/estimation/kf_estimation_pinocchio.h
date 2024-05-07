#ifndef KF_ESTIMATION_PINOCCHIO_H
#define KF_ESTIMATION_PINOCCHIO_H

#include "wolf_estimation/estimation/kf_estimation.h"

namespace wolf_estimation {

class KalmanFilterEstimatorPinocchio : public KalmanFilterEstimatorInterface
{

public:

    typedef std::shared_ptr<KalmanFilterEstimatorPinocchio> Ptr;

    KalmanFilterEstimatorPinocchio(const ros::NodeHandle& node_handle, const double& dt = 0.001, bool visualize = false);

    virtual ~KalmanFilterEstimatorPinocchio() {}

private:

    virtual void updateBodyKinematics();
    virtual void updateKinematics();

    std::shared_ptr<urdf::ModelInterface> urdf_ = nullptr;

};

} // namespace


#endif //KF_ESTIMATION_PINOCCHIO_H

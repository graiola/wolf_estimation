/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef QP_ESTIMATION_H
#define QP_ESTIMATION_H

#include <Eigen/Core>
#include <memory>
#include <vector>

namespace wolf_estimation {

class QPEstimatorInterface
{
public:
  typedef std::shared_ptr<QPEstimatorInterface> Ptr;

  QPEstimatorInterface() = default;
  virtual ~QPEstimatorInterface() = default;

  // Negative mean world-oriented height of stance feet relative to the base; zero if none are in stance.
  double estimateBaseHeight(const Eigen::Matrix3d& world_R_base,
                            const std::vector<Eigen::Vector3d>& foot_positions_in_base,
                            const std::vector<bool>& contacts) const;

  // Least-squares stance-foot constraint; invalid-size Jacobians are skipped and no usable stance returns zero.
  // zero_vz suppresses the estimated vertical component.
  Eigen::Vector3d estimateBaseLinearVelocity(const std::vector<Eigen::MatrixXd>& contact_jacobians,
                                             const std::vector<bool>& contacts,
                                             const Eigen::VectorXd& qdot,
                                             bool zero_vz = true) const;
};

} // namespace wolf_estimation

#endif // QP_ESTIMATION_H

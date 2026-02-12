#include "wolf_estimation/estimation/qp_estimation.h"

#include <Eigen/QR>
#include <stdexcept>

namespace wolf_estimation {

double QPEstimatorInterface::estimateBaseHeight(const Eigen::Matrix3d& world_R_base,
                                                const std::vector<Eigen::Vector3d>& foot_positions_in_base,
                                                const std::vector<bool>& contacts) const
{
  if (foot_positions_in_base.size() != contacts.size()) {
    throw std::runtime_error("QPEstimatorInterface::estimateBaseHeight(): size mismatch.");
  }

  double avg_feet_z_world = 0.0;
  int feet_in_stance = 0;
  for (size_t i = 0; i < foot_positions_in_base.size(); ++i) {
    if (!contacts[i]) {
      continue;
    }
    ++feet_in_stance;
    avg_feet_z_world += (world_R_base * foot_positions_in_base[i]).z();
  }

  if (feet_in_stance == 0) {
    return 0.0;
  }

  avg_feet_z_world /= static_cast<double>(feet_in_stance);
  return -avg_feet_z_world;
}

Eigen::Vector3d QPEstimatorInterface::estimateBaseLinearVelocity(const std::vector<Eigen::MatrixXd>& contact_jacobians,
                                                                 const std::vector<bool>& contacts,
                                                                 const Eigen::VectorXd& qdot,
                                                                 bool zero_vz) const
{
  if (contact_jacobians.size() != contacts.size()) {
    throw std::runtime_error("QPEstimatorInterface::estimateBaseLinearVelocity(): size mismatch.");
  }

  std::vector<Eigen::Matrix3d> a_blocks;
  std::vector<Eigen::Vector3d> b_blocks;
  a_blocks.reserve(contact_jacobians.size());
  b_blocks.reserve(contact_jacobians.size());

  for (size_t i = 0; i < contact_jacobians.size(); ++i) {
    if (!contacts[i]) {
      continue;
    }

    const Eigen::MatrixXd& J = contact_jacobians[i];
    if (J.rows() < 3 || J.cols() < 6 || qdot.size() != J.cols()) {
      continue;
    }

    // Stance-foot velocity constraint in world frame:
    // J_lin * qdot = 0, with unknowns qdot[0:3] (base linear rates).
    const Eigen::Matrix3d A = J.topRows(3).leftCols(3);
    const Eigen::Vector3d b = -(J.topRows(3).rightCols(J.cols() - 3) * qdot.tail(J.cols() - 3));
    a_blocks.push_back(A);
    b_blocks.push_back(b);
  }

  if (a_blocks.empty()) {
    return Eigen::Vector3d::Zero();
  }

  Eigen::MatrixXd A_stacked(3 * static_cast<int>(a_blocks.size()), 3);
  Eigen::VectorXd b_stacked(3 * static_cast<int>(b_blocks.size()));
  for (size_t i = 0; i < a_blocks.size(); ++i) {
    A_stacked.block<3, 3>(3 * static_cast<int>(i), 0) = a_blocks[i];
    b_stacked.segment<3>(3 * static_cast<int>(i)) = b_blocks[i];
  }

  Eigen::Vector3d v_base = A_stacked.colPivHouseholderQr().solve(b_stacked);
  if (zero_vz) {
    v_base.z() = 0.0;
  }

  return v_base;
}

} // namespace wolf_estimation

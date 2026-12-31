#include <wolf_estimation/estimation/kf_estimation.h>

#include <iostream>

namespace {

class TestEstimator : public wolf_estimation::KalmanFilterEstimatorInterface
{
public:
  using JointIndices = std::array<std::array<int, 3>, 4>;

  TestEstimator() : KalmanFilterEstimatorInterface(0.001) {}

  void setIndices(const JointIndices& indices) { leg_joint_indices_ = indices; }

  bool matches(const JointIndices& indices) const
  {
    for (std::size_t leg = 0; leg < indices.size(); ++leg) {
      for (std::size_t joint = 0; joint < indices[leg].size(); ++joint) {
        const auto& state = leg_joints_[leg].joints_[joint];
        if (state.pos_ != indices[leg][joint] || state.vel_ != -indices[leg][joint]) {
          return false;
        }
      }
    }
    return true;
  }

private:
  void updateBodyKinematics() override {}
  void updateKinematics() override {}
};

}  // namespace

int main()
{
  TestEstimator estimator;
  Eigen::VectorXd positions(22), velocities(22);
  std::vector<double> position_samples(22), velocity_samples(22);
  for (int i = 0; i < positions.size(); ++i) {
    positions(i) = position_samples[i] = i;
    velocities(i) = velocity_samples[i] = -i;
  }

  const TestEstimator::JointIndices leg_only{{
    {{6, 7, 8}}, {{9, 10, 11}}, {{12, 13, 14}}, {{15, 16, 17}},
  }};
  estimator.updateJoints(Eigen::VectorXd(positions.head(18)), Eigen::VectorXd(velocities.head(18)));
  if (!estimator.matches(leg_only)) {
    std::cerr << "The leg-only generalized-coordinate layout changed\n";
    return 1;
  }

  // Four arm coordinates precede the legs and model traversal interchanges the left legs.
  const TestEstimator::JointIndices arm_model{{
    {{13, 14, 15}}, {{10, 11, 12}}, {{16, 17, 18}}, {{19, 20, 21}},
  }};
  estimator.setIndices(arm_model);
  estimator.updateJoints(positions, velocities);
  if (!estimator.matches(arm_model)) {
    std::cerr << "Eigen joint samples used the packed leg order\n";
    return 1;
  }
  TestEstimator vector_estimator;
  vector_estimator.setIndices(arm_model);
  vector_estimator.updateJoints(position_samples, velocity_samples);
  if (!vector_estimator.matches(arm_model)) {
    std::cerr << "Vector joint samples used the packed leg order\n";
    return 1;
  }
}

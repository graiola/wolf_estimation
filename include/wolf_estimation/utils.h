/*
 * Copyright (C) 2022 multidof
 * Author: Gennaro Raiola, Enrico Mingo Hoffman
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

#ifndef WOLF_ESTIMATION_UTILS_H
#define WOLF_ESTIMATION_UTILS_H

// ROS
#include <ros/ros.h>

// Std
#include <math.h>

namespace wolf_estimation {

// NOTE: code taken from https://github.com/graiola/wolf_navigation/blob/master/wolf_navigation_utils/src/odom/odom_publisher.cpp
inline void covarianceToEigen(const boost::array<double, 36>& in, Eigen::Matrix6d& out)
{
  //out = Eigen::Map<Eigen::Matrix<double,6,6> >(in.data());
  for(unsigned int i=0;i<6;i++)
    for(unsigned int j=0;j<6;j++)
      out(i,j) = in[i*6 + j];
}
inline void eigenToCovariance(const Eigen::Matrix6d& in, boost::array<double, 36>& out)
{
  //out = Eigen::Map<Eigen::Matrix<double,6,6> >(in.data());
  for(unsigned int i=0;i<6;i++)
    for(unsigned int j=0;j<6;j++)
      out[i*6 + j] = in(i,j);
}

inline void rotToRpy(const Eigen::Matrix3d& R, Eigen::Vector3d& rpy)
{
  rpy(0) = std::atan2(R(2,1),R(2,2));
  rpy(1) = std::atan2(-R(2,0),std::sqrt(R(2,1)*R(2,1)+R(2,2)*R(2,2)));
  rpy(2) = std::atan2(R(1,0),R(0,0));
}

template<class T>
class Welford
{
public:
  void addValue(T x) {
    n++;
    T delta = x - m;
    m += delta / T(n);
    T delta2 = x - m;
    ss += delta * delta2;
  }

  T mean()
  {
    return m;
  }

  T var()
  {
    // Unbiased estimate
    return ss / T(n - 1);
  }

  T sd()
  {
    // Standard deviation
    return sqrt(ss / T(n - 1));
  }

private:
  // Mean
  T m = 0;
  // Sum-of-squares
  T ss = 0;
  // N.
  T n = 0;
};

class Welford6d
{
public:

  Welford6d()
  {
    w_.resize(6);
    lin_.setZero();
    rot_.setZero();
  }

  void addValue(const Eigen::Vector6d& v)
  {
    lin_ = v.head(3);
    rot_ = v.tail(3);
    w_[0].addValue(lin_.x());
    w_[1].addValue(lin_.y());
    w_[2].addValue(lin_.z());
    w_[3].addValue(rot_.x());
    w_[4].addValue(rot_.y());
    w_[5].addValue(rot_.z());
  }

  void addValue(const Eigen::Affine3d& T)
  {
    lin_ = T.translation();
    rotToRpy(T.linear(),rot_);
    w_[0].addValue(lin_.x());
    w_[1].addValue(lin_.y());
    w_[2].addValue(lin_.z());
    w_[3].addValue(rot_.x());
    w_[4].addValue(rot_.y());
    w_[5].addValue(rot_.z());
  }

  const Eigen::Vector6d& getMean()
  {
    mean_.setZero();
    for(unsigned int i=0; i < 6; i++)
      mean_(i) = w_[i].mean();
    return mean_;
  }

  const Eigen::Matrix6d& getCovariance()
  {
    cov_.setZero();
    for(unsigned int i=0; i < 6; i++)
      cov_(i,i) = w_[i].var();
    return cov_;
  }

private:
  std::vector<Welford<double> > w_;
  Eigen::Vector3d lin_;
  Eigen::Vector3d rot_;
  Eigen::Vector6d mean_;
  Eigen::Matrix6d cov_;
};

} // namespace

#endif

#ifdef ROS
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#elif defined(ROS2)
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#endif

#include <wolf_estimation/estimation/kf_estimation_ros.h>
#ifdef COMPILE_KF_ESTIMATION_RBDL
#include <wolf_estimation/estimation/kf_estimation_rbdl.h>
#endif
#ifdef COMPILE_KF_ESTIMATION_PINOCCHIO
#include <wolf_estimation/estimation/kf_estimation_pinocchio.h>
#endif

#include <wolf_controller_utils/tools.h>

#define WORLD_FRAME "world"
#define TARGET_FRAME "kf_estimated_pose"

using namespace wolf_estimation;

#ifdef ROS

static ros::NodeHandle _nh;
static ros::Time _last_publish;

typedef KalmanFilterEstimatorRos<nav_msgs::Odometry,nav_msgs::Path> KalmanFilterEstimatorRosImpl;

template <>
KalmanFilterEstimatorRosImpl::KalmanFilterEstimatorRos(const std::string& urdf, const std::string& srdf, const double& dt)
  :visualize_(false)
  ,tf_prefix_("")
{

  _nh = ros::NodeHandle();

  tf_br_ = std::make_shared<tf2_ros::TransformBroadcaster>();

  // Load params
  _nh.param<bool>("visualize",        visualize_,    false);
  _nh.param<std::string>("model",     model_,        "rbdl");
  _nh.param<std::string>("tf_prefix", tf_prefix_,    "");

  if(model_ == "rbdl")
  {
    estimator_ = nullptr;
    #ifdef COMPILE_KF_ESTIMATION_RBDL
    estimator_ = std::make_shared<KalmanFilterEstimatorRbdl>(urdf,srdf,dt);
    #endif
  }
  else if (model_ == "pinocchio")
  {
    estimator_ = nullptr;
    #ifdef COMPILE_KF_ESTIMATION_PINOCCHIO
    estimator_ = std::make_shared<KalmanFilterEstimatorPinocchio>(urdf,srdf,dt);
    #endif
  }
  else {
    ROS_ERROR("Wrong model!");
    return;
  }

  bool compensate_g, relative_kin, force_scaling;
  double imu_process_noise_position, imu_process_noise_velocity, foot_process_noise_position, foot_sensor_noise_position,
      foot_sensor_noise_velocity, foot_height_sensor_noise;

  _nh.param<bool>("compensate_g",  compensate_g,  false);
  _nh.param<bool>("relative_kin",  relative_kin,  true);
  _nh.param<bool>("force_scaling", force_scaling, false);

  _nh.param<double>("imu_process_noise_position",  imu_process_noise_position,  0.02);
  _nh.param<double>("imu_process_noise_velocity",  imu_process_noise_velocity,  0.02);
  _nh.param<double>("foot_process_noise_position", foot_process_noise_position, 0.002);
  _nh.param<double>("foot_sensor_noise_position",  foot_sensor_noise_position,  0.005);
  _nh.param<double>("foot_sensor_noise_velocity",  foot_sensor_noise_velocity,  0.1);
  _nh.param<double>("foot_height_sensor_noise",    foot_height_sensor_noise,    0.001);

  estimator_->setCompensateG(compensate_g);
  estimator_->setRelativeKin(relative_kin);
  estimator_->setForceScaling(force_scaling);
  estimator_->setImuProcessNoisePosition(imu_process_noise_position);
  estimator_->setImuProcessNoiseVelocity(imu_process_noise_velocity);
  estimator_->setFootProcessNoisePosition(foot_process_noise_position);
  estimator_->setFootSensorNoisePosition(foot_sensor_noise_position);
  estimator_->setFootSensorNoiseVelocity(foot_sensor_noise_velocity);
  estimator_->setFootHeightSensorNoise(foot_height_sensor_noise);

  wolf_controller_utils::fixTFprefix(tf_prefix_);

  if(visualize_)
  {
    odom_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::Odometry>>(_nh, "kf_odom", 100);
    path_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::Path>>(_nh, "kf_path", 100);
  }
}

template <>
void KalmanFilterEstimatorRosImpl::update(RobotState& state)
{
  estimator_->update();

  if(visualize_)
  {
    ros::Time time = ros::Time::now();
    if (time < ros::Time(0.01))  // When simulate time reset
      _last_publish = time;
    if (time - _last_publish > ros::Duration(0.01))  // 100Hz
    {
      _last_publish = time;
      if (odom_pub_->trylock())
      {
        odom_pub_->msg_.header.stamp = time;
        odom_pub_->msg_.header.frame_id = tf_prefix_ + WORLD_FRAME;
        odom_pub_->msg_.child_frame_id  = tf_prefix_ + TARGET_FRAME;
        odom_pub_->msg_.pose.pose.orientation.x = state.quat_.x();
        odom_pub_->msg_.pose.pose.orientation.y = state.quat_.y();
        odom_pub_->msg_.pose.pose.orientation.z = state.quat_.z();
        odom_pub_->msg_.pose.pose.orientation.w = state.quat_.w();
        odom_pub_->msg_.pose.pose.position.x = state.pos_[0];
        odom_pub_->msg_.pose.pose.position.y = state.pos_[1];
        odom_pub_->msg_.pose.pose.position.z = state.pos_[2];
        odom_pub_->msg_.twist.twist.angular.x = state.angular_vel_[0];
        odom_pub_->msg_.twist.twist.angular.y = state.angular_vel_[1];
        odom_pub_->msg_.twist.twist.angular.z = state.angular_vel_[2];
        odom_pub_->msg_.twist.twist.linear.x = state.linear_vel_[0];
        odom_pub_->msg_.twist.twist.linear.y = state.linear_vel_[1];
        odom_pub_->msg_.twist.twist.linear.z = state.linear_vel_[2];

        auto cov = estimator_->getCovariance();

        // Reset
        for(unsigned int i = 0; i < 36; ++i)
        {
          odom_pub_->msg_.twist.covariance[i] = 0.0;
          odom_pub_->msg_.pose.covariance[i]  = 0.0;
        }

        // Assign covariance related to position
        for(unsigned int i = 0; i < 3; ++i) {
          for(unsigned int j = 0; j < 3; ++j) {
            odom_pub_->msg_.pose.covariance[i * 6 + j] = cov(i, j);
          }
        }

        // Assign covariance related to velocities
        for(unsigned int i = 3; i < 6; ++i) {
          for(unsigned int j = 3; j < 6; ++j) {
            odom_pub_->msg_.twist.covariance[(i - 3) * 6 + (j - 3)] = cov(i, j);
          }
        }

        odom_pub_->unlockAndPublish();
      }

      // tf
      geometry_msgs::TransformStamped transform_stamped;
      transform_stamped.header.stamp = time;
      transform_stamped.header.frame_id = tf_prefix_ + WORLD_FRAME;
      transform_stamped.child_frame_id =  tf_prefix_ + TARGET_FRAME;
      transform_stamped.transform.translation.x = state.pos_[0];
      transform_stamped.transform.translation.y = state.pos_[1];
      transform_stamped.transform.translation.z = state.pos_[2];
      transform_stamped.transform.rotation.x = state.quat_.x();
      transform_stamped.transform.rotation.y = state.quat_.y();
      transform_stamped.transform.rotation.z = state.quat_.z();
      transform_stamped.transform.rotation.w = state.quat_.w();
      tf_br_->sendTransform(transform_stamped);

      // path
      Eigen::Vector3d current_position = Eigen::Vector3d(state.pos_[0],
          state.pos_[1],
          state.pos_[2]);
      if((last_position_ - current_position).norm() > 0.1)
      {
        last_position_ = current_position;
        if (path_pub_->trylock()) {
          geometry_msgs::PoseStamped legged_pose;
          legged_pose.header.stamp = time;
          legged_pose.header.frame_id = tf_prefix_ + WORLD_FRAME;
          legged_pose.pose.position.x = state.pos_[0];
          legged_pose.pose.position.y = state.pos_[1];
          legged_pose.pose.position.z = state.pos_[2];

          legged_pose.pose.orientation.x = state.quat_.x();
          legged_pose.pose.orientation.y = state.quat_.y();
          legged_pose.pose.orientation.z = state.quat_.z();
          legged_pose.pose.orientation.w = state.quat_.w();

          path_pub_->msg_.header.stamp = ros::Time::now();
          path_pub_->msg_.header.frame_id = tf_prefix_ + WORLD_FRAME;
          path_pub_->msg_.poses.push_back(legged_pose);

          path_pub_->unlockAndPublish();
        }
      }
    }
  }
}

#elif defined(ROS2)

static rclcpp::Node::SharedPtr _nh;
static rclcpp::Time _last_publish;

typedef KalmanFilterEstimatorRos<nav_msgs::msg::Odometry, nav_msgs::msg::Path> KalmanFilterEstimatorRosImpl;

template <>
KalmanFilterEstimatorRosImpl::KalmanFilterEstimatorRos(const std::string& urdf, const std::string& srdf, const double& dt)
  :visualize_(false)
  ,tf_prefix_("")
{
  _nh = std::make_shared<rclcpp::Node>("kalman_filter_ros_node");

  tf_br_ = std::make_shared<tf2_ros::TransformBroadcaster>(_nh);

  // Declare parameters with default values
  _nh->declare_parameter("visualize", false);
  _nh->declare_parameter("model", "rbdl");
  _nh->declare_parameter("tf_prefix", "");

  // Get parameters
  _nh->get_parameter("visualize", visualize_);
  _nh->get_parameter("model", model_);
  _nh->get_parameter("tf_prefix", tf_prefix_);

  // Create estimator based on model type
  if(model_ == "rbdl")
  {
    estimator_ = nullptr;
    #ifdef COMPILE_KF_ESTIMATION_RBDL
    estimator_ = std::make_shared<KalmanFilterEstimatorRbdl>(urdf,srdf, dt);
    #endif
  }
  else if (model_ == "pinocchio")
  {
    estimator_ = nullptr;
    #ifdef COMPILE_KF_ESTIMATION_PINOCCHIO
    estimator_ = std::make_shared<KalmanFilterEstimatorPinocchio>(urdf,srdf, dt);
    #endif
  }
  else {
    RCLCPP_ERROR(_nh->get_logger(), "Wrong model!");
    return;
  }

  // Load additional parameters
  bool compensate_g, relative_kin, force_scaling;
  double imu_process_noise_position, imu_process_noise_velocity, foot_process_noise_position,
         foot_sensor_noise_position, foot_sensor_noise_velocity, foot_height_sensor_noise;

  _nh->declare_parameter("compensate_g", false);
  _nh->declare_parameter("relative_kin", true);
  _nh->declare_parameter("force_scaling", false);
  _nh->declare_parameter("imu_process_noise_position", 0.02);
  _nh->declare_parameter("imu_process_noise_velocity", 0.02);
  _nh->declare_parameter("foot_process_noise_position", 0.002);
  _nh->declare_parameter("foot_sensor_noise_position", 0.005);
  _nh->declare_parameter("foot_sensor_noise_velocity", 0.1);
  _nh->declare_parameter("foot_height_sensor_noise", 0.001);

  _nh->get_parameter("compensate_g", compensate_g);
  _nh->get_parameter("relative_kin", relative_kin);
  _nh->get_parameter("force_scaling", force_scaling);
  _nh->get_parameter("imu_process_noise_position", imu_process_noise_position);
  _nh->get_parameter("imu_process_noise_velocity", imu_process_noise_velocity);
  _nh->get_parameter("foot_process_noise_position", foot_process_noise_position);
  _nh->get_parameter("foot_sensor_noise_position", foot_sensor_noise_position);
  _nh->get_parameter("foot_sensor_noise_velocity", foot_sensor_noise_velocity);
  _nh->get_parameter("foot_height_sensor_noise", foot_height_sensor_noise);

  estimator_->setCompensateG(compensate_g);
  estimator_->setRelativeKin(relative_kin);
  estimator_->setForceScaling(force_scaling);
  estimator_->setImuProcessNoisePosition(imu_process_noise_position);
  estimator_->setImuProcessNoiseVelocity(imu_process_noise_velocity);
  estimator_->setFootProcessNoisePosition(foot_process_noise_position);
  estimator_->setFootSensorNoisePosition(foot_sensor_noise_position);
  estimator_->setFootSensorNoiseVelocity(foot_sensor_noise_velocity);
  estimator_->setFootHeightSensorNoise(foot_height_sensor_noise);

  wolf_controller_utils::fixTFprefix(tf_prefix_);

  // Publishers for visualization
  if(visualize_)
  {
    auto odom_pub = _nh->create_publisher<nav_msgs::msg::Odometry>("kf_odom", 100);
    auto path_pub = _nh->create_publisher<nav_msgs::msg::Path>("kf_path", 100);

    odom_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(odom_pub);
    path_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Path>>(path_pub);
  }
}

template <>
void KalmanFilterEstimatorRosImpl::update(RobotState& state)
{
  estimator_->update();

  if(visualize_)
  {
    rclcpp::Time time = _nh->now();
    if (time.nanoseconds() < 1e7)  // When simulate time resets
      _last_publish = time;

    if (time - _last_publish > rclcpp::Duration::from_seconds(0.01))  // 100Hz
    {
      _last_publish = time;

      // Publishing Odometry
      if (odom_pub_->trylock())
      {
        auto& msg = odom_pub_->msg_;
        msg.header.stamp = time;
        msg.header.frame_id = tf_prefix_ + WORLD_FRAME;
        msg.child_frame_id  = tf_prefix_ + TARGET_FRAME;
        msg.pose.pose.orientation.x = state.quat_.x();
        msg.pose.pose.orientation.y = state.quat_.y();
        msg.pose.pose.orientation.z = state.quat_.z();
        msg.pose.pose.orientation.w = state.quat_.w();
        msg.pose.pose.position.x = state.pos_[0];
        msg.pose.pose.position.y = state.pos_[1];
        msg.pose.pose.position.z = state.pos_[2];
        msg.twist.twist.angular.x = state.angular_vel_[0];
        msg.twist.twist.angular.y = state.angular_vel_[1];
        msg.twist.twist.angular.z = state.angular_vel_[2];
        msg.twist.twist.linear.x = state.linear_vel_[0];
        msg.twist.twist.linear.y = state.linear_vel_[1];
        msg.twist.twist.linear.z = state.linear_vel_[2];

        auto cov = estimator_->getCovariance();

        // Reset covariance
        std::fill(msg.twist.covariance.begin(), msg.twist.covariance.end(), 0.0);
        std::fill(msg.pose.covariance.begin(), msg.pose.covariance.end(), 0.0);

        // Assign covariance related to position
        for (unsigned int i = 0; i < 3; ++i) {
          for (unsigned int j = 0; j < 3; ++j) {
            msg.pose.covariance[i * 6 + j] = cov(i, j);
          }
        }

        // Assign covariance related to velocities
        for (unsigned int i = 3; i < 6; ++i) {
          for (unsigned int j = 3; j < 6; ++j) {
            msg.twist.covariance[(i - 3) * 6 + (j - 3)] = cov(i, j);
          }
        }

        odom_pub_->unlockAndPublish();
      }

      // tf broadcasting
      geometry_msgs::msg::TransformStamped transform_stamped;
      transform_stamped.header.stamp = time;
      transform_stamped.header.frame_id = tf_prefix_ + WORLD_FRAME;
      transform_stamped.child_frame_id =  tf_prefix_ + TARGET_FRAME;
      transform_stamped.transform.translation.x = state.pos_[0];
      transform_stamped.transform.translation.y = state.pos_[1];
      transform_stamped.transform.translation.z = state.pos_[2];
      transform_stamped.transform.rotation.x = state.quat_.x();
      transform_stamped.transform.rotation.y = state.quat_.y();
      transform_stamped.transform.rotation.z = state.quat_.z();
      transform_stamped.transform.rotation.w = state.quat_.w();
      tf_br_->sendTransform(transform_stamped);

      // Publish path
      Eigen::Vector3d current_position(state.pos_[0], state.pos_[1], state.pos_[2]);
      if((last_position_ - current_position).norm() > 0.1)
      {
        last_position_ = current_position;
        if (path_pub_->trylock()) {
          geometry_msgs::msg::PoseStamped legged_pose;
          legged_pose.header.stamp = time;
          legged_pose.header.frame_id = tf_prefix_ + WORLD_FRAME;
          legged_pose.pose.position.x = state.pos_[0];
          legged_pose.pose.position.y = state.pos_[1];
          legged_pose.pose.position.z = state.pos_[2];

          legged_pose.pose.orientation.x = state.quat_.x();
          legged_pose.pose.orientation.y = state.quat_.y();
          legged_pose.pose.orientation.z = state.quat_.z();
          legged_pose.pose.orientation.w = state.quat_.w();

          path_pub_->msg_.header.stamp = time;
          path_pub_->msg_.header.frame_id = tf_prefix_ + WORLD_FRAME;
          path_pub_->msg_.poses.push_back(legged_pose);

          path_pub_->unlockAndPublish();
        }
      }
    }
  }
}

#endif


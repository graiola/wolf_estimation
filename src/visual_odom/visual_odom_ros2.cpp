#include "wolf_estimation/visual_odom/visual_odom_ros2.h"
#include <wolf_controller_utils/tools.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
  #include <tf2_geometry_msgs/tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#elif __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
  #include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
  #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/exact_time.h>  // Include this for ExactTime policy
#include <Eigen/Dense>

using namespace wolf_estimation;
using namespace wolf_controller_utils;

VisualEstimatorRos::VisualEstimatorRos(rclcpp::Node::SharedPtr node)
  : basefoot_estimation_on_(false)
  , initial_height_offset_on_(false)
  , initial_height_(0.0)
  , tf_buffer_(node->get_clock()) // Pass the clock to the tf_buffer_ constructor
  , tf_listener_(tf_buffer_) // Initialize the listener with the buffer
  , tf_broadcaster_(node) // Initialize broadcaster with the node
{
  odom_pub_t_ = odom_pub_t_prev_ = basefoot_pub_t_ = basefoot_pub_t_prev_ = node->now();
  node_ = node;
}

void VisualEstimatorRos::init()
{
  // get ROS2 params
  std::vector<std::string> trackingcamera_topics = {"/t265/odom"};
  std::string base_frame_id = "base_link";
  std::string basefoot_frame_id = "base_footprint";
  std::string odom_frame_id = "odom";
  std::string odom_topic = "/odom";
  bool twist_in_local_frame = false;
  bool initial_height_offset = false;
  bool publish_tf_odom = true;
  std::vector<std::string> contact_names;
  std::string tf_prefix = "";
  
  node_->get_parameter("tf_prefix", tf_prefix);
  node_->get_parameter("trackingcamera_topics", trackingcamera_topics);
  node_->get_parameter("base_frame_id", base_frame_id);
  node_->get_parameter("basefoot_frame_id", basefoot_frame_id);
  node_->get_parameter("odom_frame_id", odom_frame_id);
  node_->get_parameter("twist_in_local_frame", twist_in_local_frame);
  node_->get_parameter("contact_names", contact_names);
  node_->get_parameter("initial_height_offset", initial_height_offset);
  node_->get_parameter("odom_topic", odom_topic);
  node_->get_parameter("publish_tf_odom", publish_tf_odom);

  // Check and fix tf_prefix
  fixTFprefix(tf_prefix);

  tf_prefix_ = tf_prefix;
  base_frame_id_ = tf_prefix_ + base_frame_id;
  basefoot_frame_id_ = tf_prefix_ + basefoot_frame_id;
  odom_frame_id_ = tf_prefix_ + odom_frame_id;
  odom_topic_ = odom_topic;
  initial_height_offset_on_ = initial_height_offset;
  publish_tf_odom_ = publish_tf_odom;

  odom_publisher_ = node_->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 20);

  if (base_frame_id_ != basefoot_frame_id_)
  {
    RCLCPP_INFO(node_->get_logger(), "Publish base_footprint");

    if (contact_names.empty())
      throw std::runtime_error("VisualEstimatorRos: in order to publish the base_footprint it is necessary to provide the contact names.");

    contact_names_ = contact_names;
    contacts_.resize(contact_names.size());
    heights_.resize(contact_names.size());
    basefoot_estimation_on_ = true;
  }

  size_t n_trackingcameras = trackingcamera_topics.size();

  if (n_trackingcameras == 1)
  {
    camera_estimators_.push_back(std::make_shared<VisualEstimator>(twist_in_local_frame));
    single_camera_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
          trackingcamera_topics[0], 20, std::bind(&VisualEstimatorRos::singleCameraCallback, this, std::placeholders::_1));
  }
  else if (n_trackingcameras == 2)
  {
    // Extract rmw_qos_profile_t from QoS
    auto sensor_data_qos = rclcpp::SensorDataQoS().get_rmw_qos_profile();

    camera_estimators_.push_back(std::make_shared<VisualEstimator>(twist_in_local_frame)); // 0
    camera_estimators_.push_back(std::make_shared<VisualEstimator>(twist_in_local_frame)); // 1
    multi_camera_0_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(node_, trackingcamera_topics[0], sensor_data_qos);
    multi_camera_1_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(node_, trackingcamera_topics[1], sensor_data_qos);

    //multi_camera_sync_ = std::make_shared<message_filters::TimeSynchronizer<nav_msgs::msg::Odometry, nav_msgs::msg::Odometry>>(
    //      *multi_camera_0_sub_, *multi_camera_1_sub_, 20);
    //multi_camera_sync_->registerCallback(std::bind(&VisualEstimatorRos::multiCameraCallback, this, std::placeholders::_1, std::placeholders::_2));
    // Define the sync policy type

    // Initialize the Synchronizer with the ExactTime policy and the two subscribers
    multi_camera_sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), *multi_camera_0_sub_, *multi_camera_1_sub_);

    // Register the callback for synchronized messages
    multi_camera_sync_->registerCallback(std::bind(&VisualEstimatorRos::multiCameraCallback, this, std::placeholders::_1, std::placeholders::_2));
  }
  else
    throw std::runtime_error("VisualEstimatorRos: it supports maximum 2 tracking cameras.");

  // Calculate the initial height
  if (!basefoot_estimation_on_) // In this case the transform between base and basefoot is given externally
  {
    try
    {
      while (!tf_buffer_.canTransform(base_frame_id_, basefoot_frame_id_, rclcpp::Time(0)))
        rclcpp::sleep_for(std::chrono::seconds(1));
      tmp_isometry3d_ = tf2::transformToEigen(tf_buffer_.lookupTransform(base_frame_id_, basefoot_frame_id_, rclcpp::Time(0))); // basefoot_T_base
    }
    catch (tf2::TransformException &ex)
    {
      RCLCPP_WARN(node_->get_logger(), "%s", ex.what());
    }
    initial_height_ = tmp_isometry3d_.translation().z();
  }
  else
  {
    tmp_isometry3d_.setIdentity(); // We don't need odom_T_base at the moment
    updateBasefoot(tmp_isometry3d_);
    initial_height_ = basefoot_T_base_.translation().z();
  }

  RCLCPP_INFO(node_->get_logger(), "Initial robot height is: %f", initial_height_);
}

void VisualEstimatorRos::updateCamera(const unsigned int& camera_id, const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg)
{
  tmp_isometry3d_.translation() = Eigen::Vector3d(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y, odom_msg->pose.pose.position.z);
  tmp_isometry3d_.linear() = Eigen::Quaterniond(odom_msg->pose.pose.orientation.w, odom_msg->pose.pose.orientation.x, odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z).toRotationMatrix();
  tf2::fromMsg(odom_msg->twist.twist, tmp_vector6d_);
  camera_estimators_[camera_id]->setCameraTwist(tmp_vector6d_);
  camera_estimators_[camera_id]->setCameraPoseInOdom(tmp_isometry3d_);

  wolf_controller_utils::covarianceToEigen(odom_msg->pose.covariance, tmp_matrix6d_);
  camera_estimators_[camera_id]->setCameraPoseCovariance(tmp_matrix6d_);

  wolf_controller_utils::covarianceToEigen(odom_msg->twist.covariance, tmp_matrix6d_);
  camera_estimators_[camera_id]->setCameraTwistCovariance(tmp_matrix6d_);

  camera_estimators_[camera_id]->update();
}

void VisualEstimatorRos::publishOdom(const Eigen::Isometry3d& pose, const Eigen::Matrix6d& pose_cov, const Eigen::Vector6d twist, const Eigen::Matrix6d& twist_cov)
{
  // Get current ROS time
  rclcpp::Time current_time = node_->now();

  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = current_time;
  odom_msg.header.frame_id = odom_frame_id_;
  odom_msg.child_frame_id = base_frame_id_;
  odom_msg.pose.pose.position.x = pose.translation().x();
  odom_msg.pose.pose.position.y = pose.translation().y();
  odom_msg.pose.pose.position.z = pose.translation().z();
  Eigen::Quaterniond q(pose.linear());
  odom_msg.pose.pose.orientation.x = q.x();
  odom_msg.pose.pose.orientation.y = q.y();
  odom_msg.pose.pose.orientation.z = q.z();
  odom_msg.pose.pose.orientation.w = q.w();
  odom_msg.twist.twist.linear.x = twist(0);
  odom_msg.twist.twist.linear.y = twist(1);
  odom_msg.twist.twist.linear.z = twist(2);
  odom_msg.twist.twist.angular.x = twist(3);
  odom_msg.twist.twist.angular.y = twist(4);
  odom_msg.twist.twist.angular.z = twist(5);

  // Publish odometry message
  odom_publisher_->publish(odom_msg);

  // Broadcast TF
  if (publish_tf_odom_)
  {
    geometry_msgs::msg::TransformStamped odom_tf;
    odom_tf.header.stamp = current_time;
    odom_tf.header.frame_id = odom_frame_id_;
    odom_tf.child_frame_id = base_frame_id_;
    odom_tf.transform.translation.x = pose.translation().x();
    odom_tf.transform.translation.y = pose.translation().y();
    odom_tf.transform.translation.z = pose.translation().z();
    odom_tf.transform.rotation.x = q.x();
    odom_tf.transform.rotation.y = q.y();
    odom_tf.transform.rotation.z = q.z();
    odom_tf.transform.rotation.w = q.w();
    tf_broadcaster_.sendTransform(odom_tf);
  }
}

void VisualEstimatorRos::publishBasefoot(const Eigen::Isometry3d &pose)
{
  // Get current ROS time
  basefoot_pub_t_ = node_->get_clock()->now();

  geometry_msgs::msg::TransformStamped transform_msg_out;

  if(basefoot_pub_t_ != basefoot_pub_t_prev_)
  {
    // Publish TF msg
    transform_msg_out = tf2::eigenToTransform(pose);
    transform_msg_out.header.stamp = basefoot_pub_t_;
    transform_msg_out.header.frame_id = basefoot_frame_id_;
    transform_msg_out.child_frame_id = base_frame_id_;
    tf_broadcaster_.sendTransform(transform_msg_out);
  }
  basefoot_pub_t_prev_ = basefoot_pub_t_;
}

void VisualEstimatorRos::updateBasefoot(const Eigen::Isometry3d& odom_T_base)
{
  for(unsigned int i=0; i<contact_names_.size(); i++)
  {
    try
    {
      while(!tf_buffer_.canTransform(contact_names_[i], base_frame_id_, tf2::TimePointZero))
      {
        rclcpp::sleep_for(std::chrono::seconds(1));
      }

      tmp_isometry3d_ = tf2::transformToEigen(tf_buffer_.lookupTransform(contact_names_[i], base_frame_id_, tf2::TimePointZero));
    }
    catch (const tf2::TransformException &ex)
    {
      RCLCPP_WARN(node_->get_logger(), "%s", ex.what());
    }

    contacts_.push_back(true); // FIXME get contact status from outside
    heights_.push_back(tmp_isometry3d_.translation().z());
  }

  basefoot_estimator_.setContacts(contacts_, heights_);
  basefoot_estimator_.setBasePoseInOdom(odom_T_base);
  basefoot_estimator_.update();

  basefoot_T_base_ = basefoot_estimator_.getBasefootPoseInBase().inverse();
  odom_T_basefoot_ = basefoot_estimator_.getBasefootPoseInOdom();
}

void VisualEstimatorRos::multiCameraCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg_0, const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg_1)
{
  std::string child_frame_id;
  if(basefoot_estimation_on_)
    child_frame_id = base_frame_id_;
  else
    child_frame_id = basefoot_frame_id_;

  try
  {
    camera_estimators_[0]->setBasePoseInCamera(tf2::transformToEigen(tf_buffer_.lookupTransform(tf_prefix_ + odom_msg_0->child_frame_id, child_frame_id, tf2::TimePointZero)));
    camera_estimators_[1]->setBasePoseInCamera(tf2::transformToEigen(tf_buffer_.lookupTransform(tf_prefix_ + odom_msg_1->child_frame_id, child_frame_id, tf2::TimePointZero)));
  }
  catch (const tf2::TransformException &ex)
  {
    RCLCPP_WARN(node_->get_logger(), "%s", ex.what());
  }

  // Camera 0
  updateCamera(0, odom_msg_0);

  // Camera 1
  updateCamera(1, odom_msg_1);

  // Pose
  tmp_vector6d_ = weightedAverage(camera_estimators_[0]->getBasePose6dInOdom(), camera_estimators_[1]->getBasePose6dInOdom(),
      camera_estimators_[0]->getBasePoseCovariance(), camera_estimators_[1]->getBasePoseCovariance());

  odom_T_base_.translation() = tmp_vector6d_.head(3);
  odom_T_base_.linear() = rpyToRot(tmp_vector6d_.tail(3));

  // Apply initial robot height offset
  if (initial_height_offset_on_)
    odom_T_base_.translation().z() += initial_height_;

  // Twist
  tmp_vector6d_ = weightedAverage(camera_estimators_[0]->getBaseTwist(), camera_estimators_[1]->getBaseTwist(),
      camera_estimators_[0]->getBaseTwistCovariance(), camera_estimators_[1]->getBaseTwistCovariance());

  // New covariance matrices
  tmp_matrix6d_   = weightedAverage(camera_estimators_[0]->getBasePoseCovariance(), camera_estimators_[1]->getBasePoseCovariance());
  tmp_matrix6d_1_ = weightedAverage(camera_estimators_[0]->getBaseTwistCovariance(), camera_estimators_[1]->getBaseTwistCovariance());

  if(basefoot_estimation_on_)
  {
    updateBasefoot(odom_T_base_);
    publishBasefoot(basefoot_T_base_);
    publishOdom(odom_T_basefoot_, tmp_matrix6d_, tmp_vector6d_, tmp_matrix6d_1_);
  }
  else
    publishOdom(odom_T_base_, tmp_matrix6d_, tmp_vector6d_, tmp_matrix6d_1_);
}

void VisualEstimatorRos::singleCameraCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg)
{
  std::string child_frame_id;
  if(basefoot_estimation_on_)
    child_frame_id = base_frame_id_;
  else
    child_frame_id = basefoot_frame_id_;

  try
  {
    camera_estimators_[0]->setBasePoseInCamera(tf2::transformToEigen(tf_buffer_.lookupTransform(tf_prefix_ + odom_msg->child_frame_id, child_frame_id, tf2::TimePointZero)));
  }
  catch (const tf2::TransformException &ex)
  {
    RCLCPP_WARN(node_->get_logger(), "%s", ex.what());
  }

  updateCamera(0, odom_msg);

  odom_T_base_ = camera_estimators_[0]->getBasePoseInOdom();

  // Apply initial robot height offset
  if(initial_height_offset_on_)
    odom_T_base_.translation().z() += initial_height_;

  if(basefoot_estimation_on_)
  {
    updateBasefoot(odom_T_base_);
    publishBasefoot(basefoot_T_base_);
    publishOdom(odom_T_basefoot_, camera_estimators_[0]->getBasePoseCovariance(), camera_estimators_[0]->getBaseTwist(), camera_estimators_[0]->getBaseTwistCovariance());
  }
  else
    publishOdom(odom_T_base_, camera_estimators_[0]->getBasePoseCovariance(), camera_estimators_[0]->getBaseTwist(), camera_estimators_[0]->getBaseTwistCovariance());
}

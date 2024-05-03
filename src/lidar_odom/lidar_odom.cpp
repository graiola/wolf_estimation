#include "wolf_estimation/lidar_odom/lidar_odom.h"

namespace wolf_estimation {

LidarOdometry::LidarOdometry()
  :nh_("~")
  ,odom_T_pc_(Eigen::Affine3d::Identity())
  ,pc_T_target_(Eigen::Affine3d::Identity())
  ,odom_T_target_(Eigen::Affine3d::Identity())
{

  // Set up parameters
  nh_.param<bool>("use_icp", use_icp_, true);
  nh_.param<bool>("publish_tf", publish_tf_, false);
  nh_.param<std::string>("target_frame", target_frame_, "base_footprint");
  nh_.param<std::string>("odom_frame", odom_frame_, "odom");
  nh_.param<std::string>("tf_prefix", tf_prefix_, "");

  // Read covariance matrix values from ROS parameters
  nh_.param<double>("odom_covariance_x",     cov_x_,     0.01);
  nh_.param<double>("odom_covariance_y",     cov_y_,     0.01);
  nh_.param<double>("odom_covariance_z",     cov_z_,     0.01);
  nh_.param<double>("odom_covariance_roll",  cov_roll_,  0.01);
  nh_.param<double>("odom_covariance_pitch", cov_pitch_, 0.01);
  nh_.param<double>("odom_covariance_yaw",   cov_yaw_,   0.01);

  wolf_controller_utils::fixTFprefix(tf_prefix_);
  target_frame_ = tf_prefix_ + target_frame_;
  odom_frame_ = tf_prefix_ + odom_frame_;

  // Create services
  set_initial_pose_srv_ = nh_.advertiseService("set_initial_pose", &LidarOdometry::setInitialPoseCallback, this);
  reset_odometry_srv_   = nh_.advertiseService("reset_odometry",   &LidarOdometry::resetOdometryCallback, this);

  // Advertise output point cloud topic
  odometry_pub_ = nh_.advertise<nav_msgs::Odometry>("/odometry/lidar", 1);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>();
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>();

  // Subscribe to input point cloud topic
  cloud_sub_ = nh_.subscribe("/lidar_points", 1, &LidarOdometry::cloudCallback, this);
}

void LidarOdometry::resetOdometry()
{
  // Reset the odometry transformation
  odom_T_pc_     = Eigen::Affine3d::Identity();
  odom_T_target_ = Eigen::Affine3d::Identity();
}

void LidarOdometry::cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
{

  // Convert ROS point cloud to PCL point cloud
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::fromROSMsg(*cloud_msg, *cloud);

  std::vector<int> indices;
  pcl::removeNaNFromPointCloud(*cloud, *cloud, indices);

  if(!previous_cloud_)
  {
    previous_cloud_ = cloud;
    return;
  }

  // Perform odometry computation
  pcl::PointCloud<pcl::PointXYZ>::Ptr odometry_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  Eigen::Matrix4f transformation_matrix; // Define a transformation matrix
  if (use_icp_)
  {
    // Perform ICP (Iterative Closest Point) registration
    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    icp.setInputSource(cloud);
    icp.setInputTarget(previous_cloud_);
    icp.align(*odometry_cloud);
    transformation_matrix = icp.getFinalTransformation(); // Get the transformation matrix
  }
  else
  {
    // Perform NDT (Normal Distributions Transform) registration
    pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
    ndt.setInputSource(cloud);
    ndt.setInputTarget(previous_cloud_);
    ndt.align(*odometry_cloud);
    transformation_matrix = ndt.getFinalTransformation(); // Get the transformation matrix
  }

  *previous_cloud_ = *cloud;

  auto new_odom_T_pc = Eigen::Affine3d(transformation_matrix.cast<double>());

  odom_T_pc_ = odom_T_pc_ * new_odom_T_pc;

  // Apply the transformation matrix to the source cloud to generate the transformed cloud
  //pcl::transformPointCloud(*cloud, *odometry_cloud, transformation_matrix);

  try
  {
    pc_T_target_ = tf2::transformToEigen(tf_buffer_->lookupTransform(target_frame_, cloud_msg->header.frame_id, cloud_msg->header.stamp));
  }
  catch (tf2::TransformException& ex)
  {
    ROS_ERROR("Transform failed: %s", ex.what());
    return;
  }

  odom_T_target_ = odom_T_pc_ * pc_T_target_;

  // Publish transformed odometry result

  // Publish transformed odometry result
  nav_msgs::Odometry odom_msg = wolf_controller_utils::affine3dToOdometry(odom_T_target_,odom_frame_,target_frame_);

  // Define covariance matrix (example values)
  odom_msg.pose.covariance[0]  = cov_x_; // x
  odom_msg.pose.covariance[7]  = cov_y_; // y
  odom_msg.pose.covariance[14] = cov_z_; // z
  odom_msg.pose.covariance[21] = cov_roll_; // roll
  odom_msg.pose.covariance[28] = cov_pitch_; // pitch
  odom_msg.pose.covariance[35] = cov_yaw_; // yaw

  odometry_pub_.publish(odom_msg);

  // Publish TF transform if enabled
  if (publish_tf_)
    tf_broadcaster_->sendTransform(wolf_controller_utils::affine3dToTransformStamped(odom_T_target_,odom_frame_,target_frame_,cloud_msg->header.stamp));

}

bool LidarOdometry::setInitialPoseCallback(wolf_msgs::SetPose::Request &req, wolf_msgs::SetPose::Response &res)
{
  Eigen::Affine3d initial_pose = Eigen::Affine3d::Identity();
  initial_pose.translation() << req.x, req.y, req.z;
  Eigen::AngleAxisd rollAngle(req.roll, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd pitchAngle(req.pitch, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yawAngle(req.yaw, Eigen::Vector3d::UnitZ());
  Eigen::Quaterniond quat = yawAngle * pitchAngle * rollAngle;
  initial_pose.rotate(quat);

  // Set the initial odometry transformation
  odom_T_pc_ = initial_pose;

  res.success = true;
  return true;
}

bool LidarOdometry::resetOdometryCallback(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res)
{
  resetOdometry();
  return true;
}

} // namespace


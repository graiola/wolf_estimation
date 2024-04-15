#ifndef LIDAR_ODOM_H
#define LIDAR_ODOM_H

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <tf/transform_datatypes.h>

#include <tf/transform_listener.h>

class LidarOdometry {
public:
  LidarOdometry()
     : nh_("~")
     , initial_pose_(Eigen::Affine3d::Identity())
  {

    // Set up parameters
    nh_.param<bool>("use_icp", use_icp_, true);
    nh_.param<bool>("publish_tf", publish_tf_, "publish_tf");
    nh_.param<std::string>("target_frame", target_frame_, "base_footprint");

    // Advertise output point cloud topic
    pub_odometry_ = nh_.advertise<nav_msgs::Odometry>("/odometry/lidar", 1);

    // Initialize transform listener
    tf_listener_.reset(new tf::TransformListener());

    // Subscribe to input point cloud topic
    sub_cloud_ = nh_.subscribe("/lidar_points", 1, &LidarOdometry::cloudCallback, this);
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
  {

    // Convert ROS point cloud to PCL point cloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*cloud_msg, *cloud);

    std::vector<int> indices;
    pcl::removeNaNFromPointCloud(*cloud, *cloud, indices);

    if(previous_cloud_ == nullptr)
    {
      previous_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>);
      *previous_cloud_ = *cloud;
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

    // Convert Matrix4f to Affine3d
    Eigen::Affine3d final_pose(transformation_matrix.cast<double>());

    // Apply the transformation matrix to the source cloud to generate the transformed cloud
    pcl::transformPointCloud(*cloud, *odometry_cloud, transformation_matrix);

    // Compute distance moved
    double distance_moved = (final_pose.translation() - initial_pose_.translation()).norm();
    initial_pose_ = final_pose;

    // Transform odometry pose into the specified frame
    geometry_msgs::PoseStamped pose_in, pose_out;
    pose_in.header = cloud_msg->header;
    // Extract translation components
    pose_in.pose.position.x = final_pose.translation().x();
    pose_in.pose.position.y = final_pose.translation().y();
    pose_in.pose.position.z = final_pose.translation().z();

    // Extract rotation components
    Eigen::Quaterniond quaternion(final_pose.rotation());
    pose_in.pose.orientation.w = quaternion.w();
    pose_in.pose.orientation.x = quaternion.x();
    pose_in.pose.orientation.y = quaternion.y();
    pose_in.pose.orientation.z = quaternion.z();

    try {
      tf_listener_->waitForTransform(target_frame_, pose_in.header.frame_id, ros::Time(0), ros::Duration(1.0));
      tf_listener_->transformPose(target_frame_, pose_in, pose_out);
    } catch (tf::TransformException& ex) {
      ROS_ERROR("Transform failed: %s", ex.what());
      return;
    }

    // Publish transformed odometry result
    nav_msgs::Odometry odometry_msg;
    odometry_msg.header    = pose_out.header;
    odometry_msg.pose.pose = pose_out.pose;
    pub_odometry_.publish(odometry_msg);

    ROS_INFO("Distance moved: %f meters", distance_moved);
  }

private:
  ros::NodeHandle nh_;
  ros::Subscriber sub_cloud_;
  ros::Publisher pub_odometry_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr previous_cloud_;
  bool use_icp_;
  bool publish_tf_;
  Eigen::Affine3d initial_pose_;
  std::string target_frame_;
  boost::shared_ptr<tf::TransformListener> tf_listener_;
};

#endif

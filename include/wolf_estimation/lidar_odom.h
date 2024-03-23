#ifndef LIDAR_ODOM_H
#define LIDAR_ODOM_H

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <tf/transform_datatypes.h>

class LidarOdometry {
public:
    LidarOdometry() : nh_("~"), initial_pose_(Eigen::Affine3d::Identity()) {
        // Subscribe to input point cloud topic
        sub_cloud_ = nh_.subscribe("/lidar_points", 1, &LidarOdometry::cloudCallback, this);

        // Advertise output point cloud topic
        pub_odometry_ = nh_.advertise<geometry_msgs::PoseStamped>("/lidar_odometry", 1);

        // Set up parameters
        nh_.param("use_icp", use_icp_, true);
    }

    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
        // Convert ROS point cloud to PCL point cloud
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*cloud_msg, *cloud);

        // Perform odometry computation
        pcl::PointCloud<pcl::PointXYZ>::Ptr odometry_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        if (use_icp_) {
            // Perform ICP (Iterative Closest Point) registration
            pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
            icp.setInputSource(cloud);
            icp.setInputTarget(previous_cloud_);
            icp.align(*odometry_cloud);
            previous_cloud_ = cloud;
        } else {
            // Perform NDT (Normal Distributions Transform) registration
            pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
            ndt.setInputSource(cloud);
            ndt.setInputTarget(previous_cloud_);
            ndt.align(*odometry_cloud);
            previous_cloud_ = cloud;
        }

        // Compute odometry
        /*Eigen::Affine3d transformation_matrix;
        pcl::registration::TransformationEstimation<pcl::PointXYZ, pcl::PointXYZ>::Matrix4 transformation = odometry_cloud->sensor_origin_ + odometry_cloud->sensor_orientation_;
        transformation_matrix.matrix() = transformation;

        // Compute distance moved
        double distance_moved = (transformation_matrix.translation() - initial_pose_.translation()).norm();
        initial_pose_ = transformation_matrix;*/

        // Compute odometry
        Eigen::Affine3d transformation_matrix;
        Eigen::Translation3d translation(odometry_cloud->sensor_origin_.x(), odometry_cloud->sensor_origin_.y(), odometry_cloud->sensor_origin_.z());
        Eigen::Quaterniond rotation(odometry_cloud->sensor_orientation_.w(), odometry_cloud->sensor_orientation_.x(),
                                    odometry_cloud->sensor_orientation_.y(), odometry_cloud->sensor_orientation_.z());
        transformation_matrix = translation * rotation;

        // Compute distance moved
        double distance_moved = (transformation_matrix.translation() - initial_pose_.translation()).norm();
        initial_pose_ = transformation_matrix;

        // Publish odometry result
        geometry_msgs::PoseStamped odometry_msg;
        odometry_msg.header = cloud_msg->header;
        odometry_msg.pose.position.x = transformation_matrix.translation().x();
        odometry_msg.pose.position.y = transformation_matrix.translation().y();
        odometry_msg.pose.position.z = transformation_matrix.translation().z();
        pub_odometry_.publish(odometry_msg);

        ROS_INFO("Distance moved: %f meters", distance_moved);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_cloud_;
    ros::Publisher pub_odometry_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr previous_cloud_;
    bool use_icp_;
    Eigen::Affine3d initial_pose_;
};

#endif

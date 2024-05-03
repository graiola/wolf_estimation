#include "wolf_estimation/lidar_odom/lidar_odom.h"

int main(int argc, char** argv) {
    ros::init(argc, argv, "lidar_odom_node");

    wolf_estimation::LidarOdometry lidar_odometry;

    ros::spin();

    return 0;
}


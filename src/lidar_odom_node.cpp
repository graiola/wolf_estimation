#include <wolf_estimation/lidar_odom.h>

int main(int argc, char** argv) {
    ros::init(argc, argv, "lidar_odom_node");

    LidarOdometry lidar_odometry;

    ros::spin();

    return 0;
}


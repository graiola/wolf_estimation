cmake_minimum_required(VERSION 3.5)
project(wolf_estimation)

include(CheckCXXCompilerFlag)
check_cxx_compiler_flag("-std=c++17" COMPILER_SUPPORTS_CXX17)
check_cxx_compiler_flag("-std=c++14" COMPILER_SUPPORTS_CXX14)
check_cxx_compiler_flag("-std=c++11" COMPILER_SUPPORTS_CXX11)
check_cxx_compiler_flag("-std=c++0x" COMPILER_SUPPORTS_CXX0X)
if(COMPILER_SUPPORTS_CXX17)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -Wmaybe-uninitialized -Wuninitialized")
elseif(COMPILER_SUPPORTS_CXX14)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14 -Wmaybe-uninitialized -Wuninitialized")
elseif(COMPILER_SUPPORTS_CXX11)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11 -Wmaybe-uninitialized -Wuninitialized")
elseif(COMPILER_SUPPORTS_CXX0X)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++0x -Wmaybe-uninitialized -Wuninitialized")
else()
    message(FATAL_ERROR "The compiler ${CMAKE_CXX_COMPILER} has no C++11 nor C++14 support. Please use a different C++ compiler.")
endif()

# Packages
find_package(wolf_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(message_filters REQUIRED)
find_package(wolf_controller_utils REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(wolf_wbid REQUIRED)

# Pinocchio
find_package(pinocchio QUIET)
# RT_GUI
find_package(rt_logger QUIET)
# DDYNAMIC RECONFIGURE
find_package(ddynamic_reconfigure QUIET)

if (${rt_logger_FOUND})
    add_definitions(-DLOGGER_ON)
    message(STATUS "${Yellow}RT_LOGGER found, add logger${ColorReset}")
endif()

if (${ddynamic_reconfigure_FOUND})
    add_definitions(-DDDYNAMIC_RECONFIGURE_ON)
    message(STATUS "${Yellow}DDYNAMIC_RECONFIGURE found, add ddynamic_reconfigure${ColorReset}")
endif()

# Create lists
#list(APPEND EXPORT_LIBS "kf_estimation" "kf_estimation_ros" "visual_odom" "visual_odom_ros" "lidar_odom")
list(APPEND EXPORT_LIBS "kf_estimation" "kf_estimation_ros" "visual_odom" "visual_odom_ros")
list(APPEND CATKIN_DEPS "wolf_msgs")

if (${wolf_wbid_FOUND})
    list(APPEND EXPORT_LIBS "qp_estimation" "robot_odom" "robot_odom_ros" "kf_estimation_rbdl")
    add_definitions(-DCOMPILE_KF_ESTIMATION_RBDL)
    list(APPEND CATKIN_DEPS "wolf_wbid")
else()
    message(STATUS "wolf_wbid not found.")
endif()

if (${pinocchio_FOUND})
    list(APPEND EXPORT_LIBS "kf_estimation_pinocchio")
    add_definitions(-DCOMPILE_KF_ESTIMATION_PINOCCHIO)
else()
    message(STATUS "Pinocchio not found.")
endif()

# ROS
find_package(catkin QUIET)
find_package(ament_cmake QUIET)
if(${catkin_FOUND})
    catkin_package(INCLUDE_DIRS include LIBRARIES ${EXPORT_LIBS} CATKIN_DEPENDS ${CATKIN_DEPS})
    add_definitions(-DROS)
    set(ROS_VERSION "ros")
    message(STATUS "Add ROS definition")
    find_package(roscpp REQUIRED)
    set(ROS_LIBS ${roscpp_LIBRARIES})
    set(ROS_HEADERS ${roscpp_INCLUDE_DIRS})
elseif(${ament_cmake_FOUND})
    ament_export_include_directories(include)
    ament_export_libraries(${EXPORT_LIBS})
    ament_package()
    add_definitions(-DROS2)
    set(ROS_VERSION "ros2")
    message(STATUS "Add ROS2 definition")
    find_package(rclcpp REQUIRED)
    set(ROS_LIBS ${rclcpp_LIBRARIES})
    set(ROS_HEADERS ${rclcpp_INCLUDE_DIRS})
endif()

include_directories(
  include
  /opt/ros/$ENV{ROS_DISTRO}/include/kdl_parser/  # FIX FOR ROS HUMBLE
  ${ROS_HEADERS}
  ${wolf_msgs_INCLUDE_DIRS}
  ${tf2_INCLUDE_DIRS}
  ${tf2_eigen_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
  ${message_filters_INCLUDE_DIRS}
  ${wolf_controller_utils_INCLUDE_DIRS}
  ${pcl_conversions_INCLUDE_DIRS}
  ${pcl_ros_INCLUDE_DIRS}
  ${pinocchio_INCLUDE_DIRS}
  ${wolf_wbid_INCLUDE_DIRS}
  ${rt_logger_INCLUDE_DIRS}
  ${ddynamic_reconfigure_INCLUDE_DIRS}
  ${realtime_tools_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${nav_msgs_INCLUDE_DIRS})

link_directories(
  ${pinocchio_LIBRARY_DIRS}
)

add_library(visual_odom SHARED src/visual_odom/visual_odom.cpp)
target_link_libraries(visual_odom ${message_filters_LIBRARIES})

add_library(visual_odom_ros SHARED src/visual_odom/visual_odom_${ROS_VERSION}.cpp)
target_link_libraries(visual_odom_ros visual_odom ${tf2_LIBRARIES} ${tf2_eigen_LIBRARIES} ${nav_msgs_LIBRARIES} ${tf2_ros_LIBRARIES} ${wolf_controller_utils_LIBRARIES} ${message_filters_LIBRARIES})

add_executable(visual_odom_node src/visual_odom/visual_odom_node.cpp)
target_link_libraries(visual_odom_node visual_odom_ros ${tf2_LIBRARIES} ${nav_msgs_LIBRARIES} ${wolf_controller_utils_LIBRARIES} ${message_filters_LIBRARIES} ${rt_logger_LIBRARIES})

#add_library(lidar_odom SHARED src/lidar_odom/lidar_odom.cpp)
#target_link_libraries(lidar_odom ${pcl_ros_LIBRARIES} ${pcl_conversions_LIBRARIES})

#add_executable(lidar_odom_node src/lidar_odom/lidar_odom_node.cpp)
#target_link_libraries(lidar_odom_node lidar_odom ${pcl_ros_LIBRARIES} ${pcl_conversions_LIBRARIES} ${rt_logger_LIBRARIES})

add_library(kf_estimation SHARED src/estimation/kf_estimation.cpp)
target_link_libraries(kf_estimation ${wolf_controller_utils_LIBRARIES})

add_library(kf_estimation_ros SHARED src/estimation/kf_estimation_ros.cpp)
target_link_libraries(kf_estimation_ros ${ROS_LIBS} ${realtime_tools_LIBRARIES} ${tf2_LIBRARIES} ${wolf_controller_utils_LIBRARIES} ${rt_logger_LIBRARIES})

if (${wolf_wbid_FOUND})

    add_library(qp_estimation SHARED src/estimation/qp_estimation.cpp)
    target_link_libraries(qp_estimation ${wolf_wbid_LIBRARIES})

    add_library(robot_odom SHARED src/robot_odom/robot_odom.cpp)
    target_link_libraries(robot_odom ${wolf_wbid_LIBRARIES})

    add_library(robot_odom_ros SHARED src/robot_odom/robot_odom_${ROS_VERSION}.cpp)
    target_link_libraries(robot_odom_ros PRIVATE robot_odom ${wolf_msgs_LIBRARIES} ${tf2_LIBRARIES})

    #add_executable(robot_odom_node src/robot_odom/robot_odom_node.cpp)
    #target_link_libraries(robot_odom_node robot_odom_ros ${wolf_msgs_LIBRARIES} ${nav_msgs_LIBRARIES} ${sensor_msgs_LIBRARIES} ${tf2_LIBRARIES} ${tf2_ros_LIBRARIES} ${message_filters_LIBRARIES} ${wolf_controller_utils_LIBRARIES} ${rt_logger_LIBRARIES})

    add_library(kf_estimation_rbdl SHARED src/estimation/kf_estimation_rbdl.cpp)
    target_link_libraries(kf_estimation_rbdl kf_estimation robot_odom ${wolf_controller_utils_LIBRARIES} ${wolf_wbid_LIBRARIES})

    install(TARGETS
            qp_estimation
            robot_odom
            robot_odom_ros
            #robot_odom_node
            kf_estimation_rbdl
            DESTINATION lib/${PROJECT_NAME}
            LIBRARY DESTINATION lib
    )
            
endif()

if (${pinocchio_FOUND})

    add_library(kf_estimation_pinocchio src/estimation/kf_estimation_pinocchio.cpp)
    target_link_libraries(kf_estimation_pinocchio kf_estimation ${pinocchio_LIBRARIES} ${catkin_LIBRARIES})
    target_compile_definitions(kf_estimation_pinocchio PRIVATE ${PINOCCHIO_CFLAGS_OTHER})

    install(TARGETS
            kf_estimation_pinocchio
            DESTINATION lib/${PROJECT_NAME}
            LIBRARY DESTINATION lib
    )

endif()

install(DIRECTORY include/${PROJECT_NAME}
        DESTINATION ${CMAKE_INSTALL_PREFIX}/include)

#install(DIRECTORY launch/
#        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
#        PATTERN ".svn" EXCLUDE)
#
#install(DIRECTORY plotjuggler/
#        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/plotjuggler
#        PATTERN ".svn" EXCLUDE)

install(TARGETS
        kf_estimation
        kf_estimation_ros
        visual_odom
        visual_odom_ros
        visual_odom_node
        DESTINATION lib/${PROJECT_NAME}
        LIBRARY DESTINATION lib
)

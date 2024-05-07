cmake_minimum_required(VERSION 3.0.0)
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

# ROS
find_package(catkin REQUIRED COMPONENTS
    roscpp
    wolf_msgs
    tf2
    tf2_ros
    tf2_eigen
    message_filters
    ddynamic_reconfigure
    wolf_controller_utils
    pcl_conversions
    pcl_ros)
# ADVR Packages
find_package(OpenSoT QUIET)
find_package(XBotInterface QUIET)
find_package(ModelInterfaceRBDL QUIET)
# Pinocchio
find_package(pinocchio QUIET)
# RT_GUI
find_package(rt_logger QUIET)

if (${rt_logger_FOUND})
    add_definitions(-DLOGGER_ON)
    message(STATUS "${Yellow}RT_LOGGER found, add logger${ColorReset}")
endif()

# Create list
list(APPEND EXPORT_LIBS "kf_estimation" "visual_odom" "visual_odom_ros" "lidar_odom")

if (${OpenSoT_FOUND} AND ${XBotInterface_FOUND} AND ${ModelInterfaceRBDL_FOUND})
    list(APPEND EXPORT_LIBS "qp_estimation" "robot_odom" "robot_odom_ros" "kf_estimation_rbdl")
    set(COMPILE_ROBOT_ODOM true)
    set(COMPILE_KF_ESTIMATION_QP true)
else()
    message(STATUS "OpenSoT not found.")
endif()

if (${pinocchio_FOUND})
    list(APPEND EXPORT_LIBS "kf_estimation_pinocchio")
    set(COMPILE_KF_ESTIMATION_PINOCCHIO true)
else()
    message(STATUS "Pinocchio not found.")
endif()

include_directories(
  include
  ${pinocchio_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
  ${OpenSoT_INCLUDE_DIRS}
  ${XBotInterface_INCLUDE_DIRS}
  ${ModelInterfaceRBDL_INCLUDE_DIRS}
  ${rt_logger_INCLUDE_DIRS})

link_directories(
  ${pinocchio_LIBRARY_DIRS}
)

catkin_package(
  LIBRARIES ${EXPORT_LIBS}
  CATKIN_DEPENDS wolf_msgs
  INCLUDE_DIRS include)

add_library(visual_odom src/visual_odom/visual_odom.cpp)
target_link_libraries(visual_odom ${catkin_LIBRARIES})

add_library(visual_odom_ros src/visual_odom/visual_odom_ros.cpp)
target_link_libraries(visual_odom_ros visual_odom ${catkin_LIBRARIES})

add_executable(visual_odom_node src/visual_odom/visual_odom_node.cpp)
target_link_libraries(visual_odom_node visual_odom_ros ${catkin_LIBRARIES} ${rt_logger_LIBRARIES})

add_library(lidar_odom src/lidar_odom/lidar_odom.cpp)
target_link_libraries(lidar_odom ${catkin_LIBRARIES})

add_executable(lidar_odom_node src/lidar_odom/lidar_odom_node.cpp)
target_link_libraries(lidar_odom_node lidar_odom ${catkin_LIBRARIES} ${rt_logger_LIBRARIES})

add_library(kf_estimation src/estimation/kf_estimation.cpp)
target_link_libraries(kf_estimation ${catkin_LIBRARIES} ${rt_logger_LIBRARIES})

if (${COMPILE_ROBOT_ODOM})

    add_library(qp_estimation src/estimation/qp_estimation.cpp)
    target_link_libraries(qp_estimation ${OpenSoT_LIBRARIES} ${XBotInterface_LIBRARIES} ${ModelInterfaceRBDL_LIBRARIES})

    add_library(robot_odom src/robot_odom/robot_odom.cpp)
    target_link_libraries(robot_odom ${OpenSoT_LIBRARIES} ${XBotInterface_LIBRARIES} ${ModelInterfaceRBDL_LIBRARIES})

    add_library(robot_odom_ros src/robot_odom/robot_odom_ros.cpp)
    target_link_libraries(robot_odom_ros robot_odom ${catkin_LIBRARIES} ${rt_logger_LIBRARIES})

    add_executable(robot_odom_node src/robot_odom/robot_odom_node.cpp)
    target_link_libraries(robot_odom_node robot_odom_ros ${catkin_LIBRARIES} ${rt_logger_LIBRARIES})

    add_library(kf_estimation_rbdl src/estimation/kf_estimation_rbdl.cpp)
    target_link_libraries(kf_estimation_rbdl kf_estimation robot_odom ${catkin_LIBRARIES})

    install(TARGETS qp_estimation robot_odom robot_odom_ros robot_odom_node kf_estimation_rbdl
            ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
            LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
            RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
            
endif()

if (${COMPILE_KF_ESTIMATION_PINOCCHIO})

    add_library(kf_estimation_pinocchio src/estimation/kf_estimation_pinocchio.cpp)
    target_link_libraries(kf_estimation_pinocchio kf_estimation ${pinocchio_LIBRARIES} ${catkin_LIBRARIES})
    target_compile_definitions(kf_estimation_pinocchio PRIVATE ${PINOCCHIO_CFLAGS_OTHER})

    install(TARGETS kf_estimation_pinocchio
            ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
            LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
            RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

endif()

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

install(DIRECTORY launch/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
        PATTERN ".svn" EXCLUDE)

install(DIRECTORY plotjuggler/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/plotjuggler
        PATTERN ".svn" EXCLUDE)

install(TARGETS
    kf_estimation
    visual_odom
    visual_odom_ros
    visual_odom_node
    lidar_odom
    lidar_odom_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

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
    ddynamic_reconfigure)
# ADVR Packages
find_package(OpenSoT REQUIRED)
find_package(XBotInterface REQUIRED)
find_package(ModelInterfaceRBDL REQUIRED)
find_package(rt_logger QUIET)

if (${rt_logger_FOUND})
    add_definitions(-DLOGGER_ON)
    message(STATUS "${Yellow}RT_LOGGER found, add logger${ColorReset}")
endif()

catkin_package(
  LIBRARIES wolf_estimation wolf_estimation_ros
  CATKIN_DEPENDS wolf_msgs
  INCLUDE_DIRS include)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenSoT_INCLUDE_DIRS}
  ${XBotInterface_INCLUDE_DIRS}
  ${ModelInterfaceRBDL_INCLUDE_DIRS}
  ${rt_logger_INCLUDE_DIRS})

## Libraries
add_library(wolf_estimation src/wolf_estimation.cpp)
target_link_libraries(wolf_estimation ${OpenSoT_LIBRARIES} ${XBotInterface_LIBRARIES} ${ModelInterfaceRBDL_LIBRARIES})

add_library(wolf_estimation_ros src/wolf_estimation_ros.cpp)
target_link_libraries(wolf_estimation_ros wolf_estimation ${catkin_LIBRARIES} ${rt_logger_LIBRARIES})

## Binaries
add_executable(wolf_estimation_node src/wolf_estimation_node.cpp)
target_link_libraries(wolf_estimation_node wolf_estimation_ros ${catkin_LIBRARIES} ${rt_logger_LIBRARIES})

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

install(DIRECTORY launch/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
        PATTERN ".svn" EXCLUDE)

install(DIRECTORY plotjuggler/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/plotjuggler
        PATTERN ".svn" EXCLUDE)

install(TARGETS wolf_estimation wolf_estimation_ros wolf_estimation_node
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})


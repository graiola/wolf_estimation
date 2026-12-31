cmake_minimum_required(VERSION 3.16)
project(wolf_estimation)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(ament_cmake REQUIRED)

find_package(Eigen3 REQUIRED)
set(dependencies wolf_controller_utils wolf_wbid)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()
# The supported controller uses these model/estimation libraries directly.
add_library(kf_estimation SHARED src/estimation/kf_estimation.cpp)
add_library(qp_estimation SHARED src/estimation/qp_estimation.cpp)
add_library(kf_estimation_rbdl SHARED src/estimation/kf_estimation_rbdl.cpp)
set(libraries kf_estimation qp_estimation kf_estimation_rbdl)

foreach(target IN LISTS libraries)
  target_include_directories(${target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(${target} Eigen3::Eigen)
  ament_target_dependencies(${target} ${dependencies})
endforeach()
target_link_libraries(kf_estimation_rbdl kf_estimation)

install(DIRECTORY include/${PROJECT_NAME} DESTINATION include)
install(TARGETS ${libraries}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_dependencies(Eigen3 ${dependencies})
ament_export_include_directories(include)
ament_export_libraries(${libraries})
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_estimator_joint_mapping test/joint_mapping.cpp)
  target_link_libraries(test_estimator_joint_mapping kf_estimation)
  add_test(NAME estimator_joint_mapping COMMAND test_estimator_joint_mapping)
endif()

ament_package()

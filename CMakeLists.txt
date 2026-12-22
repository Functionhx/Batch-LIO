cmake_minimum_required(VERSION 3.8)
project(batch_lio)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wno-unused-parameter;-Wno-unused-but-set-variable>")
option(BATCH_LIO_ENABLE_CUDA "Build the experimental CUDA map and measurement reduction" OFF)

add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")

# ---- OpenMP (preserved from ROS1: auto thread count by core count) ----
message("Current CPU archtecture: ${CMAKE_SYSTEM_PROCESSOR}")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)")
  include(ProcessorCount)
  ProcessorCount(N)
  message("Processer number: ${N}")
  if(N GREATER 5)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=4)
  elseif(N GREATER 3)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=4)
  else()
    add_definitions(-DMP_PROC_NUM=1)
  endif()
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()
find_package(OpenMP REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

include_directories(
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  include
  src
)

link_directories(${PCL_LIBRARY_DIRS})

# ---- the odometry node ----
add_executable(batchlio_mapping
  src/laserMapping.cpp
  src/li_initialization.cpp
  src/parameters.cpp
  src/preprocess.cpp
  src/Estimator.cpp
  src/IMU_Processing.cpp
  src/sparse_gicp.cpp
  src/stage_profiler.cpp)
target_link_libraries(batchlio_mapping
  ${PCL_LIBRARIES} Eigen3::Eigen OpenMP::OpenMP_CXX)
ament_target_dependencies(batchlio_mapping
  rclcpp sensor_msgs nav_msgs geometry_msgs visualization_msgs tf2 tf2_ros pcl_conversions livox_ros_driver2)

if(BATCH_LIO_ENABLE_CUDA)
  enable_language(CUDA)
  add_library(batch_lio_cuda STATIC src/cuda/cuda_representative_ivox.cu)
  set_target_properties(batch_lio_cuda PROPERTIES CUDA_STANDARD 14 CUDA_STANDARD_REQUIRED ON)
  target_sources(batchlio_mapping PRIVATE src/cuda/measurement_bridge.cpp)
  target_compile_definitions(batchlio_mapping PRIVATE BATCH_LIO_ENABLE_CUDA=1)
  target_link_libraries(batchlio_mapping batch_lio_cuda)
endif()

install(TARGETS batchlio_mapping
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config rviz_cfg
  DESTINATION share/${PROJECT_NAME})

# ---- unit tests and optional Avia replay ----
if(BUILD_TESTING)
  if(BATCH_LIO_ENABLE_CUDA)
    add_executable(test_cuda_map test/test_cuda_representative_ivox.cpp)
    target_link_libraries(test_cuda_map batch_lio_cuda)
    add_test(NAME cuda_map COMMAND test_cuda_map)
    set_tests_properties(cuda_map PROPERTIES SKIP_RETURN_CODE 77)
  endif()
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sparse_gicp test/test_sparse_gicp.cpp src/sparse_gicp.cpp)
  target_link_libraries(test_sparse_gicp Eigen3::Eigen)

  ament_add_gtest(test_deskew test/test_deskew.cpp)
  target_include_directories(test_deskew PRIVATE ${EIGEN3_INCLUDE_DIR} src)
  target_link_libraries(test_deskew Eigen3::Eigen)

  ament_add_gtest(test_representative_ivox test/test_representative_ivox.cpp)
  target_include_directories(test_representative_ivox PRIVATE include)

  ament_add_gtest(test_information_update test/test_information_update.cpp)
  target_include_directories(test_information_update PRIVATE include ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_information_update Eigen3::Eigen)

  ament_add_gtest(test_adaptive_measurement test/test_adaptive_measurement.cpp)
  target_include_directories(test_adaptive_measurement PRIVATE include)

  ament_add_gtest(test_preprocess_utils test/test_preprocess_utils.cpp)
  target_include_directories(test_preprocess_utils PRIVATE include)

  ament_add_gtest(test_config_validation test/test_config_validation.cpp)
  target_include_directories(test_config_validation PRIVATE include)

  ament_add_gtest(test_ivox test/test_ivox.cpp)
  target_include_directories(test_ivox PRIVATE include ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_ivox ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)

  ament_add_gtest(test_gravity_alignment test/test_gravity_alignment.cpp)
  target_include_directories(test_gravity_alignment PRIVATE include ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_gravity_alignment Eigen3::Eigen)

  ament_add_gtest(test_common_utils test/test_common_utils.cpp)
  target_include_directories(test_common_utils PRIVATE include ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_common_utils ${PCL_LIBRARIES} Eigen3::Eigen)
  ament_target_dependencies(test_common_utils rclcpp sensor_msgs)

  ament_add_gtest(test_stage_profiler
    test/test_stage_profiler.cpp src/stage_profiler.cpp)
  target_include_directories(test_stage_profiler PRIVATE include)
  target_link_libraries(test_stage_profiler OpenMP::OpenMP_CXX)

  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME jetson_telemetry COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_jetson_telemetry.py)

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_smoke.py TIMEOUT 180)
endif()

ament_package()

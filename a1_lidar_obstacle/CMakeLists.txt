cmake_minimum_required(VERSION 3.8)
project(a1_lidar_obstacle)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)   # not -Wpedantic: PCL's own headers trip it
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(autoware_perception_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(lanelet2_core REQUIRED)
find_package(lanelet2_io REQUIRED)
find_package(lanelet2_projection REQUIRED)

add_executable(lidar_obstacle_node src/lidar_obstacle_node.cpp)
target_include_directories(lidar_obstacle_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(lidar_obstacle_node
  rclcpp std_msgs sensor_msgs geometry_msgs nav_msgs vision_msgs visualization_msgs
  autoware_perception_msgs pcl_conversions pcl_ros tf2_geometry_msgs tf2_ros tf2_eigen Eigen3
  lanelet2_core lanelet2_io lanelet2_projection)

install(TARGETS lidar_obstacle_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

# camera_projection: the obstacles in the camera images (Python)
ament_python_install_package(a1_lidar_obstacle_py)
install(PROGRAMS scripts/camera_projection.py scripts/camera_classifier.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lidar_obstacle test/test_lidar_obstacle.cpp)
  target_include_directories(test_lidar_obstacle PRIVATE include)
  target_link_libraries(test_lidar_obstacle Eigen3::Eigen)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_camera_geometry test/test_camera_geometry.py)
  ament_add_pytest_test(test_classify test/test_classify.py)
endif()

ament_package()

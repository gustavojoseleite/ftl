cmake_minimum_required(VERSION 3.8)
project(ftl_localization)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(gnss_odometry_component SHARED src/gnss_odometry.cpp)
target_compile_features(gnss_odometry_component PUBLIC cxx_std_17)
target_include_directories(gnss_odometry_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(gnss_odometry_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  tf2_ros::tf2_ros
  ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS})
rclcpp_components_register_node(gnss_odometry_component
  PLUGIN "ftl_localization::GnssOdometry" EXECUTABLE gnss_odometry)

install(TARGETS gnss_odometry_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_gnss_math test/test_gnss_math.cpp)
  target_include_directories(test_gnss_math PRIVATE include)
  foreach(t test_config test_flake8 test_pep257 test_localization test_gnss_odometry_node
      test_readme_gnss_cpu)
    ament_add_pytest_test(${t} test/${t}.py)
  endforeach()
endif()

ament_package()

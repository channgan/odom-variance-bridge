cmake_minimum_required(VERSION 3.0.2)
project(odom_variance_bridge)

find_package(catkin REQUIRED COMPONENTS rospy nav_msgs std_msgs diagnostic_msgs)
find_package(Eigen3 REQUIRED)
catkin_python_setup()
catkin_package(INCLUDE_DIRS include DEPENDS EIGEN3 CATKIN_DEPENDS rospy nav_msgs std_msgs diagnostic_msgs)
catkin_install_python(PROGRAMS scripts/odom_variance_bridge
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  add_executable(test_flight_residual_monitor tests/test_flight_residual_monitor.cpp)
  target_compile_features(test_flight_residual_monitor PRIVATE cxx_std_17)
  target_include_directories(test_flight_residual_monitor PRIVATE include)
  target_link_libraries(test_flight_residual_monitor Eigen3::Eigen)
  add_test(NAME flight_residual_monitor COMMAND test_flight_residual_monitor)
endif()

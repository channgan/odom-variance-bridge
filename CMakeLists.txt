cmake_minimum_required(VERSION 3.8)
project(odom_variance_bridge)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_flight_residual_monitor tests/test_flight_residual_monitor.cpp)
  target_compile_features(test_flight_residual_monitor PRIVATE cxx_std_17)
  target_include_directories(test_flight_residual_monitor PRIVATE include)
  target_link_libraries(test_flight_residual_monitor Eigen3::Eigen)
  add_test(NAME flight_residual_monitor COMMAND test_flight_residual_monitor)
endif()

ament_package()

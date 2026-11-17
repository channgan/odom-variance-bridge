cmake_minimum_required(VERSION 3.0.2)
project(odom_variance_bridge)

find_package(catkin REQUIRED COMPONENTS rospy nav_msgs std_msgs diagnostic_msgs)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS rospy nav_msgs std_msgs diagnostic_msgs)
catkin_install_python(PROGRAMS scripts/odom_variance_bridge
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

cmake_minimum_required(VERSION 3.0.2)
project(airhust_complete_mission)

find_package(catkin REQUIRED COMPONENTS
roscpp
  gazebo_msgs
  geometry_msgs
  sensor_msgs
  pcl_conversions
  tf2_ros
  livox_ros_driver2
)
find_package(PCL REQUIRED)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS}${PCL_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})

catkin_install_python(PROGRAMS scripts/spawn_random.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch worlds models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

add_executable(cloud_register_mapper src/cloud_register_mapper.cpp)
target_link_libraries(cloud_register_mapper ${catkin_LIBRARIES} ${PCL_LIBRARIES})

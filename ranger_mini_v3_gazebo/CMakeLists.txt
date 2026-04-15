cmake_minimum_required(VERSION 3.8)
project(ranger_mini_v3_gazebo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# 运行时依赖 ros_gz_sim / ros_gz_bridge / gz_ros2_control，在 package.xml 中声明即可（通常无 CMake 链接需求）

install(
  DIRECTORY launch xacro config
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/cmd_vel_adapter.py
  scripts/pose_to_tf.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()

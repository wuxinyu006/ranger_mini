cmake_minimum_required(VERSION 3.8)
project(ranger_mini_v3_gazebo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

install(
  DIRECTORY meshes launch xacro config world maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/cmd_vel_adapter.py
  scripts/cmd_vel_adapter1.py
  scripts/pose_to_tf.py
  scripts/gazebo_pose_to_odom.py
  scripts/scan_to_cloud.py
  scripts/lidar_obstacle_detector.py
  scripts/lidar_auto_avoid.py
  scripts/laserscan_frame_fixer.py
  scripts/map_relay.py
  scripts/pointcloud_frame_fixer.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
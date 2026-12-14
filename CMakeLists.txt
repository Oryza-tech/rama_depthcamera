cmake_minimum_required(VERSION 3.8)
project(rama_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install folder aset (URDF/Xacro, Mesh STL, Config, Launch, Worlds)
install(
  DIRECTORY config launch meshes urdf worlds
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

# Install seluruh skrip Python agar bisa dipanggil oleh launch file & ros2 run
install(
  PROGRAMS
    scripts/baseline_lidar_follower.py
    scripts/generate_classroom_waypoints.py
    scripts/human_detector_node.py
    scripts/human_follower_node.py
    scripts/hybrid_vision_nav2_follower.py
    scripts/mapping_odom_bridge.py
    scripts/mcu_odometry_node.py
    scripts/room_nav_dashboard.py
    scripts/scan_body_filter.py
    scripts/sim_topic_relay.py
    scripts/vision_direct_follower.py
    scripts/vision_eval_logger.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
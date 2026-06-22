cmake_minimum_required(VERSION 3.8)
project(human_following_perception)

# ── Compiler flags ─────────────────────────────────────────────────────────────
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()
set(CMAKE_CXX_STANDARD 17)

# ── Find ROS2 dependencies ─────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)

# ── Find OpenCV ────────────────────────────────────────────────────────────────
find_package(OpenCV REQUIRED)

# ── Find nlohmann/json (header-only, bundled in include/) ─────────────────────
# We ship json.hpp so no external dependency needed.

# ── Common include dirs ────────────────────────────────────────────────────────
include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
)

# ── perception_node ────────────────────────────────────────────────────────────
add_executable(perception_node src/perception_node.cpp)
ament_target_dependencies(perception_node
  rclcpp std_msgs sensor_msgs cv_bridge image_transport)
target_link_libraries(perception_node ${OpenCV_LIBS})

# ── tracker_node ───────────────────────────────────────────────────────────────
add_executable(tracker_node src/tracker_node.cpp)
ament_target_dependencies(tracker_node
  rclcpp std_msgs geometry_msgs)

# ── publisher_node ─────────────────────────────────────────────────────────────
add_executable(publisher_node src/publisher_node.cpp)
ament_target_dependencies(publisher_node
  rclcpp std_msgs geometry_msgs visualization_msgs)

# ── Install targets ────────────────────────────────────────────────────────────
install(TARGETS
  perception_node
  tracker_node
  publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

# ── Tests ──────────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

cmake_minimum_required(VERSION 3.8)
project(jie_octomap)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(jie_map_msgs REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(octomap REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)

ament_python_install_package(${PROJECT_NAME})

add_executable(octomap_to_occupied_markers_node src/octomap_to_occupied_markers_node.cpp)
ament_target_dependencies(octomap_to_occupied_markers_node
  rclcpp
  octomap_msgs
  visualization_msgs
)
target_link_libraries(octomap_to_occupied_markers_node octomap)

add_executable(pcd_to_octomap_node src/pcd_to_octomap_node.cpp)
ament_target_dependencies(pcd_to_octomap_node
  rclcpp
  octomap_msgs
  std_msgs
)
target_link_libraries(pcd_to_octomap_node octomap)

install(TARGETS
  octomap_to_occupied_markers_node
  pcd_to_octomap_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/map_package_manager
  scripts/map_viewer_gui
  scripts/pcd_map_import_gui
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

ament_package()

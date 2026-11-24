cmake_minimum_required(VERSION 3.8)
project(aruco_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(aruco_interfaces REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)

# Camera image -> ArUco tag poses (box tags) + init-pose service from the table tags.
add_executable(aruco_node src/aruco_node.cpp)
ament_target_dependencies(aruco_node
  rclcpp
  geometry_msgs
  sensor_msgs
  tf2
  cv_bridge
  aruco_interfaces
)
target_link_libraries(aruco_node ${OpenCV_LIBS})

install(TARGETS aruco_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

cmake_minimum_required(VERSION 3.8)
project(robot_hw_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SafetyState.msg"
  "msg/PumpCommand.msg"
  "msg/PumpState.msg"
  "msg/PwmServoCommand.msg"
  "msg/ServoCommand.msg"
  "msg/ServoState.msg"
  "msg/SensorStatus.msg"
  "msg/SensorObstacle.msg"
  "msg/SensorObstacleArray.msg"
  "msg/SpotState.msg"
  "msg/SpotStateArray.msg"
  "msg/FreeBox.msg"
  "msg/FreeBoxArray.msg"
  "msg/SensorEvent.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

cmake_minimum_required(VERSION 3.8)
project(ros2run_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SystemStatus.msg"
  "msg/TaskStatus.msg"
  "msg/DetectedObject3D.msg"
  "msg/DetectedPallet.msg"
  "msg/SceneState.msg"
  "msg/GripperState.msg"
  "msg/TaskTarget.msg"
  "msg/RobotState.msg"
  "msg/SlotStock.msg"
  "msg/StockMovement.msg"
  "msg/InventoryState.msg"
  "msg/Waypoint.msg"
  "msg/PlanRequest.msg"
  "srv/SystemCommand.srv"
  "srv/StartTask.srv"
  "srv/TaskControl.srv"
  "srv/Detect.srv"
  "srv/MoveTo.srv"
  "srv/Gripper.srv"
  "srv/Stop.srv"
  "srv/Recover.srv"
  "srv/PlaceRequest.srv"
  "srv/SubmitPath.srv"
  "srv/ExecutePath.srv"
  "srv/CreateInbound.srv"
  "srv/CompleteInbound.srv"
  "srv/GetInventory.srv"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

cmake_minimum_required(VERSION 3.8)
project(lchub_ros)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rclpy REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Stream.msg"
  "srv/ReadHoldingRegisters.srv"
  "srv/WriteSingleRegister.srv"
  "srv/WriteMultipleRegisters.srv"
  DEPENDENCIES builtin_interfaces
)

ament_python_install_package(lchub_ros_py)

if(WIN32)
  install(PROGRAMS
    scripts/lchub_bridge.bat
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  install(PROGRAMS
    scripts/lchub_bridge
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

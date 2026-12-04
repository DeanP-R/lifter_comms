cmake_minimum_required(VERSION 3.8)
project(lifter_comms)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetAngle.srv"
)

install(PROGRAMS
  lifter_comms/lifter_serial_node.py
  lifter_comms/lead_screw_node.py
  lifter_comms/operator_lease.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
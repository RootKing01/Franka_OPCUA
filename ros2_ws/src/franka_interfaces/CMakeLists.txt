cmake_minimum_required(VERSION 3.8)
project(franka_interfaces)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
	"msg/BridgeCommand.msg"
	"msg/BridgeResult.msg"
	"msg/DecisionRequest.msg"
	"msg/DecisionResponse.msg"
	"msg/TaskEvent.msg"
	DEPENDENCIES geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()

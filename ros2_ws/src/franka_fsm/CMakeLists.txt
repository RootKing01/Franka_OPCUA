cmake_minimum_required(VERSION 3.8)
project(franka_fsm)

find_package(ament_cmake REQUIRED)
find_package(franka_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(franka_fsm_node
	src/main.cpp
	src/franka_fsm_node.cpp
	src/franka_fsm_node_menu.cpp
	src/franka_fsm_node_workflow.cpp)

target_include_directories(franka_fsm_node PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/include)

install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)

ament_target_dependencies(franka_fsm_node
	franka_interfaces
	geometry_msgs
	rclcpp
	ament_index_cpp)

target_link_libraries(franka_fsm_node yaml-cpp)

install(TARGETS franka_fsm_node
	DESTINATION lib/${PROJECT_NAME})

ament_package()

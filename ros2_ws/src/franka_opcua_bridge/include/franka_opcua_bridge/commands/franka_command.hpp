#ifndef FRANKA_OPCUA_BRIDGE__COMMANDS__FRANKA_COMMAND_HPP_
#define FRANKA_OPCUA_BRIDGE__COMMANDS__FRANKA_COMMAND_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "franka_opcua_bridge/complex_task_kind.hpp"

namespace franka_opcua_bridge
{


enum class FrankaCommandType
{

  OpenBrakes,
  CloseBrakes,
  Stop,
  ExecuteNamedTask,
  MoveToNamedPose,
  SaveCurrentPose,
  SaveExplicitPose,
  ActivateFci,
  DeactivateFci,
  ShowTasks,
  ShowAddressSpaceNodes,
  SwitchToExec,
  ExecuteComplexTask,
  ReleaseCheckpoint

};

struct FrankaRobotCommand
{

  std::uint64_t command_id;
  FrankaCommandType type;
  ComplexTaskKind complex_task_kind{ComplexTaskKind::Undefined};
  std::string task_name;
  std::string parameter;
  std::uint64_t target_task_request_id;
  std::string checkpoint_id;
  std::vector<std::string> task_poses;
  std::optional<geometry_msgs::msg::Pose> pose;
  std::chrono::steady_clock::time_point created_at;
  std::chrono::steady_clock::time_point received_at{};

};


}

#endif

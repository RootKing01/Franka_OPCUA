#ifndef FRANKA_FSM__FRANKA_FSM_NODE_HPP_
#define FRANKA_FSM__FRANKA_FSM_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "franka_interfaces/msg/bridge_command.hpp"
#include "franka_interfaces/msg/bridge_result.hpp"
#include "franka_interfaces/msg/decision_request.hpp"
#include "franka_interfaces/msg/decision_response.hpp"
#include "franka_interfaces/msg/task_event.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "franka_fsm/workflow.hpp"
#include "franka_fsm/workflow_definition.hpp"

#include <cstdint>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <queue>
#include <string>
#include <unordered_map>
#include <vector>


namespace franka_fsm
{


class FrankaFsmNode : public rclcpp::Node
{

public:
  FrankaFsmNode();
  void runInteractiveMenu();

  ~FrankaFsmNode() override = default;

private:

  std::condition_variable state_condition_;
  std::uint64_t next_request_id_{1};
  std::uint64_t next_workflow_id_{1};
  std::mutex state_mutex_;
  std::string console_input_buffer_;
  bool console_closed_{false};

  enum class CommandType
  {
    ShowTasks,
    ExecuteTask,
    Stop,
    OpenBrakes,
    CloseBrakes,
    ActivateFci,
    DeactivateFci,
    SwitchToExec,
    ShowAddressSpaceNodes,
    MoveToNamedPose,
    SaveCurrentPose,
    SaveExplicitPose,
    ExecuteComplexTask,
    Workflow,
    ReleaseCheckpoint
  };

  struct CommandRequest
  {
    CommandType command;
    std::string robot_id;
    std::string task_name;
    std::string parameter;
    WorkflowRequest workflow_request;
    std::vector<std::string> single_operation_pose;
    std::optional<geometry_msgs::msg::Pose> pose;
  };

  enum class FsmState
  {
    Idle,
    WaitingForResult,
    Picking,
    BlockReady,
    Moving,
    TaskRunning,
    Completed,
    Interrupted,
    Error
  };

  struct RobotChannel
  {
    rclcpp::Publisher<franka_interfaces::msg::BridgeCommand>::SharedPtr command_publisher_;
    rclcpp::Subscription<franka_interfaces::msg::BridgeResult>::SharedPtr result_subscription_;

    rclcpp::Publisher<franka_interfaces::msg::DecisionResponse>::SharedPtr decision_response_;
    rclcpp::Subscription<franka_interfaces::msg::DecisionRequest>::SharedPtr decision_request_;

    std::queue<franka_interfaces::msg::DecisionRequest> pending_decisions_;
    std::unordered_map<std::uint64_t, CommandType> pending_commands_;
    std::unordered_map<std::uint64_t, ParticipantState> terminal_workflow_results_;
    std::unordered_map<std::uint64_t, std::uint8_t> release_results_;
    std::unordered_map<std::uint64_t, std::optional<std::uint8_t>> stop_results_;

    std::vector<std::string> available_task_ids_;
    bool task_active_{false};
    FsmState state_{FsmState::Idle};
  };

  struct PendingCheckpoints{
    std::string robot_id;
    std::uint64_t request_id;
    std::string checkpoint_id;
  };

  enum class BridgeStatus
  {
    Unknown,
    Accepted,
    Completed,
    Rejected,
    Failed,
    Cancelled,
    NotNeeded,
    Timeout,
    NotReady,
    Disconnected
  };

  rclcpp::Subscription<franka_interfaces::msg::TaskEvent>::SharedPtr task_event_;
  std::queue<PendingCheckpoints> pending_checkpoints_;


  std::unordered_map<std::string, RobotChannel> channel_;
  WorkflowCatalog workflow_catalog_;

  std::optional<std::uint64_t> sendCommand(
    const std::string & robot_id,
    CommandType command,
    const std::string & task_name = "",
    const std::string & parameter = "",
    const std::vector<std::string> & operationPose = {},
    const std::optional<geometry_msgs::msg::Pose> & pose = std::nullopt,
    bool track_stop_result = false);

  std::string operationsPosePrint(const std::vector<std::string> & operationPose);
  void showMainMenu(bool task_active) const;
  void showAvailableCommands() const;
  void showCommandMenu(bool task_active) const;
  std::optional<CommandRequest> readCommandRequest(bool task_active);
  bool checkFullQueue(const std::string & robot_id);
  bool answerPendingDecision(
    const std::string & robot_id,
    const std::vector<std::string> & stop_targets = {});
  
  void waitForComplexTask(const std::string & robot_id, std::uint64_t request_id);
  void executeWorkflow(const WorkflowRequest & request);
  void createRobotChannel(const std::string &robot_id);
  void startStepWorkflow(Workflow & workflow);


  using AdvanceWorkflow = void (FrankaFsmNode::*)(Workflow &, const WorkflowDefinition &);

  void waitForWorkflow(Workflow & workflow, const WorkflowDefinition & definition, AdvanceWorkflow advance);
  void advanceStepWorkflow(Workflow & workflow, const WorkflowDefinition & definition);
  std::optional<std::uint64_t> sendReleaseCheckpoint(
    const std::string & robot_id,
    std::uint64_t target_task_request_id,
    const std::string & checkpoint_id
  );

  std::optional<std::string> readConsoleLine(bool blocking);



};

}  // namespace franka_fsm


#endif

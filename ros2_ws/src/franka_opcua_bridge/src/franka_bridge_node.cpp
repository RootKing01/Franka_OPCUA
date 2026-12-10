#include "franka_opcua_bridge/franka_bridge_node.hpp"

#include "franka_opcua_bridge/opcua_client.hpp"
#include "franka_opcua_bridge/franka_robot.hpp"
#include "franka_opcua_bridge/robot_config.hpp"
#include "franka_opcua_bridge/complex_task_kind.hpp"

#include <functional>
#include <memory>
#include <string>
#include <atomic>
#include <cstdint>
#include <inttypes.h>
#include <chrono>
#include <cmath>
#include <optional>
#include <sstream>
#include <vector>
#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

namespace franka_opcua_bridge
{

namespace
{

std::uint64_t durationMicroseconds(std::chrono::nanoseconds duration)
{
  const auto value = std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
  return value > 0 ? static_cast<std::uint64_t>(value) : 0;
}

std::uint8_t commandStatusValue(FrankaCommandStatus status)
{
  switch (status) {
    case FrankaCommandStatus::Accepted:
      return franka_interfaces::msg::BridgeResult::STATUS_ACCEPTED;
    case FrankaCommandStatus::Completed:
      return franka_interfaces::msg::BridgeResult::STATUS_COMPLETED;
    case FrankaCommandStatus::Rejected:
      return franka_interfaces::msg::BridgeResult::STATUS_REJECTED;
    case FrankaCommandStatus::Failed:
      return franka_interfaces::msg::BridgeResult::STATUS_FAILED;
    case FrankaCommandStatus::Cancelled:
      return franka_interfaces::msg::BridgeResult::STATUS_CANCELLED;
    case FrankaCommandStatus::NotNeeded:
      return franka_interfaces::msg::BridgeResult::STATUS_NOT_NEEDED;
    case FrankaCommandStatus::Timeout:
      return franka_interfaces::msg::BridgeResult::STATUS_TIMEOUT;
    case FrankaCommandStatus::NotReady:
      return franka_interfaces::msg::BridgeResult::STATUS_NOT_READY;
    case FrankaCommandStatus::Disconnected:
      return franka_interfaces::msg::BridgeResult::STATUS_DISCONNECTED;
  }
  return franka_interfaces::msg::BridgeResult::STATUS_UNKNOWN;
}

}  // namespace

FrankaBridgeNode::FrankaBridgeNode(const RobotConfig & config)
: Node("franka_" + config.robot_id + "_opcua_bridge"),
  robot_id_(config.robot_id),
  complex_tasks(config.complex_tasks)
  
{
  RCLCPP_INFO(
    this->get_logger(),
    "Franka OPC UA bridge avviato per robot '%s'",
    config.robot_id.c_str());

  // Creazione client OPC UA
  performance_monitor_ = std::make_shared<PerformanceMonitor>();
  last_performance_report_ = std::chrono::steady_clock::now();
  auto client = std::make_unique<OpcuaClient>(
    config.endpoint,
    config.username,
    config.password_env,
    performance_monitor_);

  // Creazione astrazione Franka
  auto robot = std::make_unique<FrankaRobot>(std::move(client));
  auto * pose_storage = static_cast<IPoseStorage *>(robot.get());
  auto * task_control = static_cast<ITaskControl *>(robot.get());

  //Creazione del worker
  worker_ = std::make_unique<OpcuaWorker>(
    std::move(robot), pose_storage, 5, task_control, performance_monitor_);

  //Avvio del worker
  if (!worker_->start()) {

    throw std::runtime_error("Avvio del worker fallito");
  }

  RCLCPP_INFO(this->get_logger(), "Controllo del robot ottenuto");

  // Topic dei comandi
  const std::string topic_name = "/franka_" + config.robot_id + "/command";

  command_subscription_ =
    this->create_subscription<franka_interfaces::msg::BridgeCommand>(
    topic_name,
    10,
    std::bind(
      &FrankaBridgeNode::commandCallback,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(
    this->get_logger(),
    "In ascolto sul topic '%s'",
    topic_name.c_str());

  // Topic dei risultati
  const std::string result_topic = "/franka_" + config.robot_id + "/command_result";

  result_publisher_ =
    this->create_publisher<franka_interfaces::msg::BridgeResult>(result_topic, 10);

  RCLCPP_INFO(
    this->get_logger(),
    "Risultati in scrittura sul topic '%s'",
    result_topic.c_str());

  // Topic invio decisioni
  const std::string decision_request_topic = "/franka_" + config.robot_id + "/decision_request";

  decision_request_ = this->create_publisher<franka_interfaces::msg::DecisionRequest>(decision_request_topic, 10);

   // Topic invio decisioni
  const std::string decision_response_topic = "/franka_" + config.robot_id + "/decision_response";

  decision_response_ =  this->create_subscription<franka_interfaces::msg::DecisionResponse>(
    decision_response_topic,
    10,
    std::bind(
      &FrankaBridgeNode::decisionResponseCallback,
      this,
      std::placeholders::_1));

  task_event_ = this->create_publisher<franka_interfaces::msg::TaskEvent>("/franka/task_event", 10);

  result_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),
    [this]() {publishPendingResults();
              publishPendingDecisions();
              publishPendingTaskEvents();});


}


void FrankaBridgeNode::publishPendingResults()
{
  while (auto result = worker_->tryGetResult()) {
    franka_interfaces::msg::BridgeResult message_result;
    message_result.request_id = result->command_id;
    message_result.status = commandStatusValue(result->status);
    message_result.message = result->message;
    message_result.task_ids = result->task_ids;
    message_result.queue_wait_us = durationMicroseconds(result->queue_wait_duration);
    message_result.execution_us = durationMicroseconds(result->execution_duration);
    message_result.processing_us = durationMicroseconds(result->processing_duration);
    message_result.response_us = durationMicroseconds(
      std::chrono::steady_clock::now() - result->received_at);
    result_publisher_->publish(message_result);
    RCLCPP_INFO(
      get_logger(),
      "Risultato pubblicato: request_id=%lu status=%u queue_us=%lu execution_us=%lu "
      "processing_us=%lu response_us=%lu task_count=%zu message='%s'",
      static_cast<unsigned long>(message_result.request_id),
      static_cast<unsigned int>(message_result.status),
      static_cast<unsigned long>(message_result.queue_wait_us),
      static_cast<unsigned long>(message_result.execution_us),
      static_cast<unsigned long>(message_result.processing_us),
      static_cast<unsigned long>(message_result.response_us),
      message_result.task_ids.size(),
      message_result.message.c_str());
  }

  const auto now = std::chrono::steady_clock::now();
  if (now - last_performance_report_ >= std::chrono::seconds(10)) {
    last_performance_report_ = now;
    for (const auto & entry : performance_monitor_->takeSnapshot()) {
      const auto average_ms = std::chrono::duration<double, std::milli>(
        entry.second.total_duration).count() / static_cast<double>(entry.second.count);
      const auto maximum_ms = std::chrono::duration<double, std::milli>(
        entry.second.max_duration).count();
      RCLCPP_INFO(
        get_logger(),
        "Performance: operation=%s count=%lu failures=%lu avg_ms=%.3f max_ms=%.3f",
        entry.first.c_str(),
        static_cast<unsigned long>(entry.second.count),
        static_cast<unsigned long>(entry.second.failures), average_ms, maximum_ms);
    }
  }
}

void FrankaBridgeNode::publishRejected(
  std::uint64_t request_id,
  const std::string & reason,
  std::chrono::steady_clock::time_point received_at)
{
  franka_interfaces::msg::BridgeResult result;
  result.request_id = request_id;
  result.status = franka_interfaces::msg::BridgeResult::STATUS_REJECTED;
  result.message = reason;
  result.processing_us = durationMicroseconds(std::chrono::steady_clock::now() - received_at);
  result.response_us = result.processing_us;
  result_publisher_->publish(result);
  RCLCPP_WARN(
    get_logger(), "Richiesta rifiutata: request_id=%lu message='%s'",
    static_cast<unsigned long>(request_id), reason.c_str());
}

void FrankaBridgeNode::publishPendingDecisions()
{

  while (auto request = worker_->tryGetDecisionRequest())
  {
    franka_interfaces::msg::DecisionRequest msg;

    msg.request_id = request->request_id;
    msg.decision_id = request->decision_id;
    msg.description = request->description;
    msg.option_codes = request->option_codes;
    msg.option_labels = request->option_labels;
    msg.parameter_names = request->parameter_names;
    msg.parameter_values = request->parameter_values;

    decision_request_->publish(msg);

  }
}

void FrankaBridgeNode::publishPendingTaskEvents(){

  while(auto event = worker_->tryGetTaskEvent()){
    franka_interfaces::msg::TaskEvent msg;

    msg.robot_id = robot_id_;
    msg.request_id = event->request_id;
    msg.event_type = franka_interfaces::msg::TaskEvent::EVENT_CHECKPOINT_REACHED;
    msg.checkpoint_id = event->checkpoint_id;

    task_event_->publish(msg);
  }
}

void FrankaBridgeNode::decisionResponseCallback(
  const franka_interfaces::msg::DecisionResponse::SharedPtr msg)
{
  FrankaDecisionResponse response;
  response.request_id = msg->request_id;
  response.decision_id = msg->decision_id;
  response.decision_code = msg->decision_code;

  if (!worker_->submitDecision(response)) {
    RCLCPP_WARN(
      get_logger(),
      "Impossibile accettare la decisione: request_id=%lu decision_id=%lu",
      static_cast<unsigned long>(msg->request_id),
      static_cast<unsigned long>(msg->decision_id));
  }
}

void FrankaBridgeNode::commandCallback(
  const franka_interfaces::msg::BridgeCommand::SharedPtr msg)
{
  const auto received_at = std::chrono::steady_clock::now();
  RCLCPP_DEBUG(
    get_logger(),
    "Comando ricevuto: request_id=%lu command=%u parameter='%s'",
    static_cast<unsigned long>(msg->request_id),
    static_cast<unsigned int>(msg->command),
    msg->parameter.c_str());

  FrankaCommandType command_type;
  bool priority = false;
  std::string parameter;
  std::vector<std::string> taskPoses;
  ComplexTaskKind complex_task_kind{ComplexTaskKind::Undefined};

  switch (msg->command) {
    case franka_interfaces::msg::BridgeCommand::COMMAND_OPEN_BRAKES:
      command_type = FrankaCommandType::OpenBrakes;
      break;
    case franka_interfaces::msg::BridgeCommand::COMMAND_CLOSE_BRAKES:
      command_type = FrankaCommandType::CloseBrakes;
      break;
    case franka_interfaces::msg::BridgeCommand::COMMAND_ACTIVATE_FCI:
      command_type = FrankaCommandType::ActivateFci;
      break;
    case franka_interfaces::msg::BridgeCommand::COMMAND_DEACTIVATE_FCI:
      command_type = FrankaCommandType::DeactivateFci;
      break;
    case franka_interfaces::msg::BridgeCommand::COMMAND_SWITCH_TO_EXEC:
      command_type = FrankaCommandType::SwitchToExec;
      break;
    case franka_interfaces::msg::BridgeCommand::COMMAND_SHOW_ADDRESS_SPACE_NODES:
      command_type = FrankaCommandType::ShowAddressSpaceNodes;
      break;
    case franka_interfaces::msg::BridgeCommand::COMMAND_SHOW_TASKS:
      command_type = FrankaCommandType::ShowTasks;
      break;
    case franka_interfaces::msg::BridgeCommand::COMMAND_EXECUTE_TASK:
      if (msg->parameter.empty()) {
        publishRejected(msg->request_id, "Task ID is required", received_at);
        return;
      }
      command_type = FrankaCommandType::ExecuteNamedTask;
      parameter = msg->parameter;
      break;

    case franka_interfaces::msg::BridgeCommand::COMMAND_EXECUTE_COMPLEX_TASK:{
      if (msg->parameter.empty()) {
        publishRejected(
          msg->request_id,
          "Task ID is required",
          received_at);
        return;
      }

      const auto task_kind = complex_tasks.find(msg->parameter);
      if(task_kind == complex_tasks.end()){
        publishRejected(
          msg->request_id,
          "Complex task not identified",
          received_at);
        return;
      }

      complex_task_kind = task_kind->second;

      command_type = FrankaCommandType::ExecuteComplexTask;
      parameter = msg->parameter;
      break;
    }
    case franka_interfaces::msg::BridgeCommand::COMMAND_STOP:
      command_type = FrankaCommandType::Stop;
      priority = true;
      break;
    case franka_interfaces::msg::BridgeCommand::COMMAND_MOVE_TO_NAMED_POSE:
      if (msg->task_name.empty()) {
        publishRejected(msg->request_id, "Task name is required", received_at);
        return;
      }

      if (msg->parameter.empty()) {
        publishRejected(msg->request_id, "Pose ID is required", received_at);
        return;
      }
      if (msg->single_operation_pose.empty()) {
        publishRejected(msg->request_id, "Task poses are required (at least one)", received_at);
        return;
      }
      command_type = FrankaCommandType::MoveToNamedPose;
      parameter = msg->parameter;
      taskPoses = msg->single_operation_pose;
      break;
    case franka_interfaces::msg::BridgeCommand::COMMAND_SAVE_CURRENT_POSE:
      if (msg->parameter.empty()) {
        publishRejected(
          msg->request_id, "Pose ID is required to save the current pose", received_at);
        return;
      }
      command_type = FrankaCommandType::SaveCurrentPose;
      parameter = msg->parameter;
      break;
    case franka_interfaces::msg::BridgeCommand::COMMAND_SAVE_EXPLICIT_POSE:
      if (msg->parameter.empty()) {
        publishRejected(
          msg->request_id, "Pose ID is required to save an explicit pose", received_at);
        return;
      }
      command_type = FrankaCommandType::SaveExplicitPose;
      parameter = msg->parameter;
      break;
    
    case franka_interfaces::msg::BridgeCommand::COMMAND_RELEASE_CHECKPOINT:
      if (msg->target_task_request_id == 0 || msg->checkpoint_id.empty()){
          publishRejected(
          msg->request_id, "ReleaseCheckpoint requires a target task request ID and a checkpoint ID", received_at);
        return;
      }
      command_type = FrankaCommandType::ReleaseCheckpoint;
      priority = true;
      break;
    default:
      publishRejected(msg->request_id, "Unknown command", received_at);
      return;
  }

  FrankaRobotCommand robot_command;
  robot_command.command_id = msg->request_id;
  robot_command.complex_task_kind = complex_task_kind;
  robot_command.type = command_type;
  robot_command.parameter = parameter;
  robot_command.task_name = msg->task_name;
  robot_command.target_task_request_id = msg->target_task_request_id;
  robot_command.checkpoint_id = msg->checkpoint_id;

  if (msg->command == franka_interfaces::msg::BridgeCommand::COMMAND_SAVE_EXPLICIT_POSE) {
    robot_command.pose = msg->pose;
  }

  if (msg->command == franka_interfaces::msg::BridgeCommand::COMMAND_MOVE_TO_NAMED_POSE) {
    robot_command.task_poses = taskPoses;
  }
  robot_command.created_at = std::chrono::steady_clock::now();
  robot_command.received_at = received_at;

  const auto request_id = msg->request_id;
  const bool enqueued = priority ?
    worker_->enqueuePriority(std::move(robot_command)) :
    worker_->enqueueCommand(std::move(robot_command));

  if (enqueued) {
    RCLCPP_INFO(
      get_logger(), "Comando accodato con request_id=%lu",
      static_cast<unsigned long>(request_id));
  } else {
    publishRejected(
      request_id, "Worker rejected the command (not ready, queue full, or stopping)", received_at);
  }
}

RobotConfig loadRobotConfig(
    std::string robot_id,
    std::string yaml_path)
  {
    const auto document = YAML::LoadFile(yaml_path);
    const auto robots = document["robots"];

    if(!robots.IsMap())
    {
      throw std::runtime_error("Il file deve contenere una mappa 'robots'.");
    }

    const auto profile = robots[robot_id];

    if(!profile.IsMap())
    {
      throw std::runtime_error("Profilo robot mancante o non valido: " + robot_id);
    }

    std::unordered_map<std::string, ComplexTaskKind> complex_tasks;

    for(const auto entry : profile["complex_tasks"]){

      const auto task_id = entry.first.as<std::string>();
      const auto kind_name = entry.second.as<std::string>();

      if (kind_name == "object_handling")
      {
        complex_tasks.emplace(task_id, ComplexTaskKind::ObjectHandling);
      
      } else if(kind_name == "single_object_handling"){
        complex_tasks.emplace(task_id, ComplexTaskKind::SingleObjectHandling);
      
      } else if (kind_name == "mounting_battery"){
        complex_tasks.emplace(task_id, ComplexTaskKind::BatteryMounting);
      
      } else if(kind_name == "exchange_piece") {
        complex_tasks.emplace(task_id, ComplexTaskKind::ExchangePiece);
      } else {
        throw std::runtime_error("Tipo di task complessa non riconosciuta: " + kind_name);

      }
    }

    return RobotConfig{
      robot_id,
      profile["endpoint"].as<std::string>(),
      profile["username"].as<std::string>(),
      profile["password_env"].as<std::string>(),
      std::move(complex_tasks)
    };

  }

FrankaBridgeNode::~FrankaBridgeNode()
{
  if (worker_) {
    result_timer_.reset();
    worker_->stop();
    publishPendingResults();
    publishPendingDecisions();
  }
}


}  // namespace franka_opcua_bridge


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {

    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    
    if (args.size() != 2) 
    {
      throw std::runtime_error("Uso: franka_bridge_node <robot_id>");
    }

    const std::string & robot_id = args[1];
    const auto yaml_path = ament_index_cpp::get_package_share_directory("franka_opcua_bridge") + "/config/robots.yaml";

    auto config = franka_opcua_bridge::loadRobotConfig(robot_id, yaml_path);
    auto node = std::make_shared<franka_opcua_bridge::FrankaBridgeNode>(std::move(config));

    rclcpp::spin(node);

  } catch (const std::exception & e) {

    RCLCPP_ERROR(rclcpp::get_logger("franka_opcua_bridge"), "Avvio fallito: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();

  return 0;
}

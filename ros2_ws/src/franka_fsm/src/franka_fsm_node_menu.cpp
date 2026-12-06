#include "franka_fsm/franka_fsm_node.hpp"
#include <algorithm>
#include <array>
#include <iostream>
#include <sstream>

namespace franka_fsm
{

void FrankaFsmNode::runInteractiveMenu()
{
  std::string choice;
  while (rclcpp::ok()) {
    bool task_active = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      task_active = std::any_of(
        channel_.begin(), channel_.end(),
        [](const auto & entry) { return entry.second.task_active_; });
    }

    showMainMenu(task_active);

    const auto choice_line = readConsoleLine(true);
    if (!choice_line) {
      break;
    }
    choice = *choice_line;

    if (choice == "1") {
      showAvailableCommands();
      continue;
    }

    if (choice == "3") {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const bool any_task_active = std::any_of(
        channel_.begin(), channel_.end(),
        [](const auto & entry) { return entry.second.task_active_; });
      if (any_task_active) {
        std::cout << "Task ancora attiva: invia STOP prima di terminare.\n";
        continue;
      }
      break;
    }

    if (choice != "2") {
      std::cout << "Scelta non valida.\n";
      continue;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      task_active = std::any_of(
        channel_.begin(), channel_.end(),
        [](const auto & entry) { return entry.second.task_active_; });
    }
    showCommandMenu(task_active);

    auto request = readCommandRequest(task_active);
    if (!request.has_value()) {
      if (console_closed_) {
        break;
      }
      continue;
    }

    switch (request->command) {
      case CommandType::Stop:
        sendCommand(
          request->robot_id, request->command, request->task_name, request->parameter,
          request->single_operation_pose, request->pose);
        continue;
      case CommandType::Workflow:
        executeWorkflow(request->workflow_request);
        continue;
      default:
        if (checkFullQueue(request->robot_id)) {
          std::cout << "Bridge's command queue is full. Wait a moment to send another command.\n ";
          continue;
        }

        const auto request_id = sendCommand(
          request->robot_id, request->command, request->task_name, request->parameter,
          request->single_operation_pose, request->pose);
        if (request->command == CommandType::ExecuteComplexTask && request_id) {
          waitForComplexTask(request->robot_id, *request_id);
        }
        continue;
    }


  }
}

bool FrankaFsmNode::checkFullQueue(const std::string & robot_id)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  const auto channel = channel_.find(robot_id);
  return channel == channel_.end() || channel->second.pending_commands_.size() >= 4;
}


void FrankaFsmNode::showMainMenu(bool task_active) const
{
  std::cout << "\n=== Franka FSM ===\n"
            << "1. Mostra comandi\n"
            << "2. Invia comando\n"
            << "3. Termina\n";


  if (task_active) {
    std::cout <<
      "Task attiva: invia STOP per troncare il task; l'uscita resta disabilitata.\n";
  }
  std::cout << "> " << std::flush;
}


void FrankaFsmNode::showAvailableCommands() const
{
  std::cout << "Comandi disponibili:\n"
            << " 1. Mostra task OPC UA\n"
            << " 2. Avvia task OPC UA per ID\n"
            << " 3. STOP\n"
            << " 4. Apri freni\n"
            << " 5. Chiudi freni\n"
            << " 6. Attiva FCI\n"
            << " 7. Disattiva FCI\n"
            << " 8. Passa a Execution mode\n"
            << " 9. Mostra address space\n"
            << "10. Muovi a posa nominata\n"
            << "11. Salva posa corrente\n"
            << "12. Salva posa esplicita\n"
            << "13. Avvia task complessa\n"
            << "14. Avvia workflow\n";
}


void FrankaFsmNode::showCommandMenu(bool task_active) const
{


  std::cout << " 1. Mostra task OPC UA\n"
            << " 2. Avvia task OPC UA\n"
            << " 3. STOP\n"
            << " 4. Apri freni\n"
            << " 5. Chiudi freni\n"
            << " 6. Attiva FCI\n"
            << " 7. Disattiva FCI\n"
            << " 8. Passa a Execution mode\n"
            << " 9. Mostra address space\n"
            << "10. Muovi a posa nominata\n"
            << "11. Salva posa corrente\n"
            << "12. Salva posa esplicita\n"
            << "13. Avvia task complessa\n"
            << "14. Avvia workflow\n"
            << " 0. Indietro\n> " << std::flush;
}


std::optional<FrankaFsmNode::CommandRequest> FrankaFsmNode::readCommandRequest(
  bool task_active)
{
  std::string choice;
  const auto choice_line = readConsoleLine(true);
  if (!choice_line) {
    return std::nullopt;
  }
  choice = *choice_line;

  if (choice == "0") {
    return std::nullopt;
  }

  CommandRequest request{};
  request.command = CommandType::ShowTasks;

  if (choice == "14") {
    
    request.command = CommandType::Workflow;
    
    std::cout << "Workflow disponibili:\n";
    for (const auto & entry : workflow_catalog_) {
      std::cout << "  - " << entry.first << '\n';
    }
    
    const auto workflow_line = readConsoleLine(true);
    if (!workflow_line) {
      return std::nullopt;
    }
    std::string workflow_input = *workflow_line;

    const auto work = workflow_catalog_.find(workflow_input);

    if (work == workflow_catalog_.end())
    {
      std::cout << "Workflow non disponibile\n";
      return std::nullopt;
    }

    const auto & definition = work->second;

    request.workflow_request.definition_id = workflow_input;

    for (const auto & [role, task_id] : definition.task_id_by_role){
      
      std::cout << "Ruolo:" << role << "(task: " << task_id << ")\n";

      while (true){

        std::string robot_id;

        std::cout << "Robot ID: " << std::flush;
        const auto robot_line = readConsoleLine(true);
        if (!robot_line) {
          return std::nullopt;
        }
        robot_id = *robot_line;

        if (channel_.find(robot_id) == channel_.end()) {
          std::cout << "Robot ID non configurato.\n";
          continue;
        }

        const auto duplicate = std::find_if(
          request.workflow_request.participants.begin(),
          request.workflow_request.participants.end(),
          [&robot_id](const auto & participant) {
            return participant.robot_id == robot_id;
          });
        if (duplicate != request.workflow_request.participants.end()) {
          std::cout << "Robot già presente nel workflow.\n";
          continue;
        }

        request.workflow_request.participants.push_back({robot_id, task_id, role});
        break;
      }
    }

    if (request.workflow_request.participants.empty()) {
      std::cout << "Workflow annullato: nessun partecipante inserito.\n";
      return std::nullopt;
    }
    return request;
  }

  std::cout << "Robot ID (";
  bool first_robot = true;
  for (const auto & [robot_id, channel] : channel_) {
    (void)channel;
    std::cout << (first_robot ? "" : ", ") << robot_id;
    first_robot = false;
  }
  std::cout << "): " << std::flush;
  {
    const auto robot_line = readConsoleLine(true);
    if (!robot_line) return std::nullopt;
    request.robot_id = *robot_line;
  }

  if (channel_.find(request.robot_id) == channel_.end()) {
    std::cout << "Robot ID non configurato.\n";
    return std::nullopt;
  }

  if (choice == "1") {
    request.command = CommandType::ShowTasks;
  } else if (choice == "2") {
    request.command = CommandType::ExecuteTask;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const auto channel = channel_.find(request.robot_id);
      if (channel != channel_.end() && !channel->second.available_task_ids_.empty()) {
        std::cout << "Task note:\n";
        for (const auto & task_id : channel->second.available_task_ids_) {
          std::cout << "  " << task_id << '\n';
        }
      }
    }
    std::cout << "ID task: " << std::flush;
    const auto parameter_line = readConsoleLine(true);
    if (!parameter_line) return std::nullopt;
    request.parameter = *parameter_line;
  } else if (choice == "3") {
    request.command = CommandType::Stop;
  } else if (choice == "4") {
    request.command = CommandType::OpenBrakes;
  } else if (choice == "5") {
    request.command = CommandType::CloseBrakes;
  } else if (choice == "6") {
    request.command = CommandType::ActivateFci;
  } else if (choice == "7") {
    request.command = CommandType::DeactivateFci;
  } else if (choice == "8") {
    request.command = CommandType::SwitchToExec;
  } else if (choice == "9") {
    request.command = CommandType::ShowAddressSpaceNodes;
  } else if (choice == "10") {
    request.command = CommandType::MoveToNamedPose;
    std::cout << "Inserisci ID task: " << std::flush;

    const auto task_line = readConsoleLine(true);
    if (!task_line) return std::nullopt;
    request.task_name = *task_line;

    std::cout << "Inserisci ID posa: " << std::flush;
    const auto pose_line = readConsoleLine(true);
    if (!pose_line) return std::nullopt;
    request.parameter = *pose_line;

    while (true) {
      std::cout << "Inserisci target_pose_variable o 0 per terminare: " << std::flush;
      const auto pose_id_line = readConsoleLine(true);
      if (!pose_id_line) return std::nullopt;
      const auto & pose_id = *pose_id_line;

      if (pose_id == "0") {
        break;
      }

      if (!pose_id.empty()) {
        request.single_operation_pose.push_back(pose_id);
      }
    }
  } else if (choice == "11") {
    std::cout << "ID posa: " << std::flush;
    request.command = CommandType::SaveCurrentPose;
    const auto pose_line = readConsoleLine(true);
    if (!pose_line) return std::nullopt;
    request.parameter = *pose_line;
  } else if (choice == "12") {
    request.command = CommandType::SaveExplicitPose;
    std::cout << "ID posa: " << std::flush;
    const auto pose_id_line = readConsoleLine(true);
    if (!pose_id_line) return std::nullopt;
    request.parameter = *pose_id_line;

    std::cout << "Inserisci x y z qx qy qz qw: " << std::flush;
    const auto pose_input_line = readConsoleLine(true);
    if (!pose_input_line) return std::nullopt;
    std::istringstream pose_stream(*pose_input_line);
    std::array<double, 7> values{};
    std::string extra_value;
    if (!(pose_stream >> values[0] >> values[1] >> values[2] >>
      values[3] >> values[4] >> values[5] >> values[6]) ||
      (pose_stream >> extra_value))
    {
      std::cout << "Formato posa non valido: servono 7 valori numerici.\n";
      return std::nullopt;
    }

    geometry_msgs::msg::Pose explicit_pose;
    explicit_pose.position.x = values[0];
    explicit_pose.position.y = values[1];
    explicit_pose.position.z = values[2];
    explicit_pose.orientation.x = values[3];
    explicit_pose.orientation.y = values[4];
    explicit_pose.orientation.z = values[5];
    explicit_pose.orientation.w = values[6];
    request.pose = explicit_pose;
  } else if (choice == "13") {
    request.command = CommandType::ExecuteComplexTask;
    std::cout << "ID task complessa: " << std::flush;
    const auto complex_task_line = readConsoleLine(true);
    if (!complex_task_line) return std::nullopt;
    request.parameter = *complex_task_line;
  } else {
    std::cout << "Comando non valido.\n";
    return std::nullopt;
  }

  return request;
}


}  // namespace franka_fsm

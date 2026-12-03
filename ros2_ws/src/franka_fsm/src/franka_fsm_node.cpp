#include "franka_fsm/franka_fsm_node.hpp"
#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "franka_fsm/workflow_definition.hpp"

#include <array>
#include <algorithm>
#include <iostream>
#include <poll.h>
#include <sstream>
#include <utility>
#include <unistd.h>

namespace franka_fsm
{


FrankaFsmNode::FrankaFsmNode()
: Node("franka_fsm")
{
  RCLCPP_INFO(get_logger(), "Nodo FSM avviato.");

  const auto yaml_path = ament_index_cpp::get_package_share_directory("franka_fsm") + "/config/workflows.yaml";

  workflow_catalog_ = loadWorkflowCatalog(yaml_path);
  
  const auto robot_ids = declare_parameter<std::vector<std::string>>("robot_ids", {"right", "left"});

  for (const auto & robot_id : robot_ids)
  {
    createRobotChannel(robot_id);
  }

  
}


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

    if (!std::getline(std::cin, choice)) {
      break;
    }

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
      if (std::cin.eof()) {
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
  if (!std::getline(std::cin, choice)) {
    return std::nullopt;
  }

  if (choice == "0") {
    return std::nullopt;
  }

  CommandRequest request{};
  request.command = CommandType::ShowTasks;

  if (choice == "14") {
    request.command = CommandType::Workflow;
    std::cout << "Inserisci robot e task complessa; digita s per terminare l'elenco.\n";
    while (true) {
      std::string robot_id;
      std::string task_id;

      std::cout << "Robot ID: " << std::flush;
      if (!std::getline(std::cin, robot_id)) {
        return std::nullopt;
      }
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

      std::cout << "Task complessa per " << robot_id << ": " << std::flush;
      if (!std::getline(std::cin, task_id)) {
        return std::nullopt;
      }
      if (task_id.empty()) {
        std::cout << "Il nome della task non può essere vuoto.\n";
        continue;
      }

      request.workflow_request.participants.push_back({robot_id, task_id});
      std::cout << "Aggiungere un altro robot? (y/s): " << std::flush;
      std::string next;
      if (!std::getline(std::cin, next)) {
        return std::nullopt;
      }
      if (next == "s" || next == "S") {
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
  if (!std::getline(std::cin, request.robot_id)) {
    return std::nullopt;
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
    if (!std::getline(std::cin, request.parameter)) {
      return std::nullopt;
    }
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

    if (!std::getline(std::cin, request.task_name)) {
      return std::nullopt;
    }

    std::cout << "Inserisci ID posa: " << std::flush;

    if (!std::getline(std::cin, request.parameter)) {
      return std::nullopt;
    }

    while (true) {
      std::cout << "Inserisci target_pose_variable o 0 per terminare: " << std::flush;
      std::string pose_id;
      if (!std::getline(std::cin, pose_id)) {
        return std::nullopt;
      }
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
    if (!std::getline(std::cin, request.parameter)) {
      return std::nullopt;
    }
  } else if (choice == "12") {
    request.command = CommandType::SaveExplicitPose;
    std::cout << "ID posa: " << std::flush;
    if (!std::getline(std::cin, request.parameter)) {
      return std::nullopt;
    }

    std::cout << "Inserisci x y z qx qy qz qw: " << std::flush;
    std::string pose_input;
    if (!std::getline(std::cin, pose_input)) {
      return std::nullopt;
    }
    std::istringstream pose_stream(pose_input);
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
  
  }else if (choice == "13") {
    request.command = CommandType::ExecuteComplexTask;
    std::cout << "ID task complessa: " << std::flush;
    if (!std::getline(std::cin, request.parameter)) {
      return std::nullopt;
    }
  } else {
    std::cout << "Comando non valido.\n";
    return std::nullopt;
  }

  return request;
}

bool FrankaFsmNode::answerPendingDecision(
  const std::string & robot_id,
  const std::vector<std::string> & stop_targets)
{
  auto channel_it = channel_.find(robot_id);
  if (channel_it == channel_.end()) {
    RCLCPP_ERROR(get_logger(), "Decision request received from unknown robot '%s'", robot_id.c_str());
    return false;
  }
  auto & channel = channel_it->second;

  franka_interfaces::msg::DecisionRequest request;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (channel.pending_decisions_.empty()) {
      std::cout << "Nessuna decisione in attesa.\n";
      return false;
    }
    request = channel.pending_decisions_.front();
  }

  std::cout << request.description << "\n";
  for (std::size_t index = 0; index < request.option_codes.size(); ++index) {
    std::cout << "  " << request.option_codes[index];
    if (index < request.option_labels.size()) {
      std::cout << ". " << request.option_labels[index];
    }
    std::cout << '\n';
  }

  if(request.parameter_names.size() != request.parameter_values.size())
  {
    std::cout << "ATTENZIONE: parametri della decisione incoerenti, non mostrati.\n";
  } else {
    
    const std::size_t count = std::min(request.parameter_names.size(), request.parameter_values.size());
    for(std::size_t i = 0; i < count; i++)
    {
      std::cout << request.parameter_names[i] << ":" << request.parameter_values[i] << "\n";
    }

  }

  std::string input;
  int32_t decision_code = 0;
  
  while (true) {
    std::cout << "Codice decisione: " << std::flush;
    if (!std::getline(std::cin, input)) {
      return false;
    }
    std::istringstream input_stream(input);
    std::string extra_value;
    if (input == "s" || input == "S") {
      std::vector<std::string> robots_to_stop;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!channel.pending_decisions_.empty() &&
          channel.pending_decisions_.front().request_id == request.request_id &&
          channel.pending_decisions_.front().decision_id == request.decision_id)
        {
          channel.pending_decisions_.pop();
        }
        const std::vector<std::string> local_target{robot_id};
        const auto & targets = stop_targets.empty() ? local_target : stop_targets;
        for (const auto & target_id : targets) {
          const auto target = channel_.find(target_id);
          if (target != channel_.end() && target->second.task_active_) {
            robots_to_stop.push_back(target_id);
          }
        }
      }
      for (const auto & target_id : robots_to_stop) {
        sendCommand(target_id, CommandType::Stop);
      }
      std::cout << (stop_targets.empty() ? "STOP inviato.\n" :
        "STOP inviato a tutti i partecipanti attivi.\n");
      return true;
    }
    if (input_stream >> decision_code && !(input_stream >> extra_value) &&
      std::find(request.option_codes.begin(), request.option_codes.end(), decision_code) !=
      request.option_codes.end())
    {
      break;
    }
    std::cout << "Codice non valido. Scegli uno dei codici mostrati.\n";
  }

  franka_interfaces::msg::DecisionResponse response;
  response.request_id = request.request_id;
  response.decision_id = request.decision_id;
  response.decision_code = decision_code;
  channel.decision_response_->publish(response);

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!channel.pending_decisions_.empty() &&
      channel.pending_decisions_.front().request_id == request.request_id &&
      channel.pending_decisions_.front().decision_id == request.decision_id)
    {
      channel.pending_decisions_.pop();
    }
  }
  std::cout << "Decisione inviata. Task in corso: 's' per STOP\n";
  return false;
}

void FrankaFsmNode::waitForComplexTask(
  const std::string & robot_id,
  std::uint64_t request_id)
{
  if (channel_.find(robot_id) == channel_.end()) {
    RCLCPP_ERROR(get_logger(), "Cannot wait on unknown robot '%s'", robot_id.c_str());
    return;
  }

  std::cout << "Task complessa in esecuzione. Inserisci 's' per inviare STOP.\n";
  bool stop_sent = false;

  while (rclcpp::ok()) {
    {
      std::unique_lock<std::mutex> lock(state_mutex_);
      state_condition_.wait_for(
        lock,
        std::chrono::milliseconds(100),
        [this, robot_id, request_id]() {
          const auto channel = channel_.find(robot_id);
          return channel == channel_.end() ||
                 channel->second.pending_commands_.find(request_id) ==
                   channel->second.pending_commands_.end() ||
                 !channel->second.pending_decisions_.empty();
        });

      const auto channel = channel_.find(robot_id);
      if (channel == channel_.end() ||
        channel->second.pending_commands_.find(request_id) ==
        channel->second.pending_commands_.end()) {
        if (channel != channel_.end()) {
          channel->second.terminal_workflow_results_.erase(request_id);
        }
        return;
      }

      if (!channel->second.pending_decisions_.empty()) {
        lock.unlock();
        stop_sent = answerPendingDecision(robot_id) || stop_sent;
        continue;
      }
    }

    if (stop_sent) {
      continue;
    }

    pollfd input_fd{STDIN_FILENO, POLLIN, 0};
    const int poll_result = ::poll(&input_fd, 1, 0);
    if (poll_result > 0 && (input_fd.revents & (POLLIN | POLLHUP))) {
      std::string input;
      if (!std::getline(std::cin, input) || input == "s" || input == "S") {
        sendCommand(robot_id, CommandType::Stop);
        stop_sent = true;
        std::cout << "STOP inviato; attendo la fine della task.\n";
      } else {
        std::cout << "Task ancora attiva. Inserisci 's' per inviare STOP.\n";
      }
    }
  }
}

void FrankaFsmNode::executeWorkflow(const WorkflowRequest & request)
{
  if (request.participants.empty()) {
    std::cout << "Workflow non avviato: nessun partecipante.\n";
    return;
  }

  Workflow workflow{};
  workflow.workflow_id = next_workflow_id_++;
  workflow.kind = request.participants.size() == 1 ?
    WorkflowKind::SingleRobot : WorkflowKind::CooperativeHandling;

  for (const auto & requested_participant : request.participants) {
    if (requested_participant.robot_id.empty() || requested_participant.task_id.empty()) {
      std::cout << "Workflow non avviato: robot e task sono obbligatori.\n";
      return;
    }
    if (channel_.find(requested_participant.robot_id) == channel_.end()) {
      std::cout << "Workflow non avviato: robot non configurato: "
                << requested_participant.robot_id << '\n';
      return;
    }
    const auto duplicate = std::find_if(
      workflow.participants.begin(), workflow.participants.end(),
      [&requested_participant](const auto & participant) {
        return participant.robot_id == requested_participant.robot_id;
      });
    if (duplicate != workflow.participants.end()) {
      std::cout << "Workflow non avviato: robot duplicato: "
                << requested_participant.robot_id << '\n';
      return;
    }
    workflow.participants.push_back({
      requested_participant.robot_id, requested_participant.task_id});
  }

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const bool any_task_active = std::any_of(
      channel_.begin(), channel_.end(),
      [](const auto & entry) { return entry.second.task_active_; });
    if (any_task_active) {
      std::cout << "Workflow non avviato: termina prima le task già attive.\n";
      return;
    }
    for (const auto & participant : workflow.participants) {
      const auto channel = channel_.find(participant.robot_id);
      if (channel == channel_.end() || channel->second.pending_commands_.size() >= 4) {
        std::cout << "Workflow non avviato: coda piena o robot non disponibile: "
                  << participant.robot_id << '\n';
        return;
      }
    }
  }

  std::cout << "Avvio workflow " << workflow.workflow_id << " con "
            << workflow.participants.size() << " partecipante/i.\n";
  for (auto & participant : workflow.participants) {
    const auto request_id = sendCommand(
      participant.robot_id, CommandType::ExecuteComplexTask, "", participant.task_id);
    if (!request_id) {
      participant.state = ParticipantState::Failed;
      for (auto & remaining : workflow.participants) {
        if (remaining.state == ParticipantState::Pending) {
          remaining.state = ParticipantState::Failed;
        }
      }
      waitForWorkflow(workflow);
      return;
    }
    participant.request_id = *request_id;
    participant.state = ParticipantState::Starting;
  }

  waitForWorkflow(workflow);
}

void FrankaFsmNode::waitForWorkflow(Workflow & workflow)
{
  const auto is_terminal = [](ParticipantState state) {
      return state == ParticipantState::Completed ||
             state == ParticipantState::Failed ||
             state == ParticipantState::Cancelled;
    };
  std::vector<std::string> stop_targets;
  for (const auto & participant : workflow.participants) {
    stop_targets.push_back(participant.robot_id);
  }

  bool stop_sent = false;
  while (rclcpp::ok()) {
    std::vector<std::pair<std::string, ParticipantState>> updates;
    std::vector<std::pair<std::string, std::string>> decisions;
    bool all_terminal = true;
    bool failure_detected = false;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      for (auto & participant : workflow.participants) {
        if (is_terminal(participant.state)) {
          continue;
        }

        const auto channel = channel_.find(participant.robot_id);
        if (channel == channel_.end()) {
          participant.state = ParticipantState::Failed;
          updates.emplace_back(participant.robot_id, participant.state);
          failure_detected = true;
          continue;
        }

        const auto result = channel->second.terminal_workflow_results_.find(
          participant.request_id);
        if (result != channel->second.terminal_workflow_results_.end()) {
          participant.state = result->second;
          channel->second.terminal_workflow_results_.erase(result);
          updates.emplace_back(participant.robot_id, participant.state);
        } else if (participant.request_id != 0 &&
          channel->second.pending_commands_.find(participant.request_id) ==
          channel->second.pending_commands_.end())
        {
          participant.state = ParticipantState::Failed;
          updates.emplace_back(participant.robot_id, participant.state);
        }

        if (participant.state == ParticipantState::Failed) {
          failure_detected = true;
        }
        if (!is_terminal(participant.state)) {
          all_terminal = false;
          if (!channel->second.pending_decisions_.empty() &&
            channel->second.pending_decisions_.front().request_id == participant.request_id)
          {
            decisions.emplace_back(
              participant.robot_id,
              channel->second.pending_decisions_.front().description);
          }
        }
      }
    }

    for (const auto & update : updates) {
      const char * state_name = update.second == ParticipantState::Completed ? "completato" :
        (update.second == ParticipantState::Cancelled ? "annullato" : "fallito");
      std::cout << "[workflow " << workflow.workflow_id << "] " << update.first
                << ": " << state_name << '\n';
    }

    if (all_terminal) {
      std::cout << "Workflow " << workflow.workflow_id << " terminato.\n";
      return;
    }

    if (failure_detected && !stop_sent) {
      std::cout << "Un partecipante è fallito: invio STOP agli altri attivi.\n";
      for (const auto & participant : workflow.participants) {
        if (!is_terminal(participant.state)) {
          sendCommand(participant.robot_id, CommandType::Stop);
        }
      }
      stop_sent = true;
      continue;
    }

    if (!decisions.empty()) {
      std::cout << "Decisioni in attesa:\n";
      for (std::size_t index = 0; index < decisions.size(); ++index) {
        std::cout << "  " << index + 1 << ". " << decisions[index].first
                  << " | " << decisions[index].second << '\n';
      }
      std::cout << "Seleziona la decisione da gestire oppure s per fermare il workflow: "
                << std::flush;
      std::string input;
      if (!std::getline(std::cin, input)) {
        return;
      }
      if (input == "s" || input == "S") {
        if (!stop_sent) {
          for (const auto & participant : workflow.participants) {
            if (!is_terminal(participant.state)) {
              sendCommand(participant.robot_id, CommandType::Stop);
            }
          }
          stop_sent = true;
        }
        continue;
      }

      std::istringstream input_stream(input);
      std::size_t selected = 0;
      std::string extra_value;
      if (input_stream >> selected && !(input_stream >> extra_value) &&
        selected > 0 && selected <= decisions.size())
      {
        answerPendingDecision(decisions[selected - 1].first, stop_targets);
      } else {
        std::cout << "Selezione non valida.\n";
      }
      continue;
    }

    pollfd input_fd{STDIN_FILENO, POLLIN, 0};
    const int poll_result = ::poll(&input_fd, 1, 0);
    if (poll_result > 0 && (input_fd.revents & (POLLIN | POLLHUP))) {
      std::string input;
      if (!std::getline(std::cin, input) || input == "s" || input == "S") {
        if (!stop_sent) {
          for (const auto & participant : workflow.participants) {
            if (!is_terminal(participant.state)) {
              sendCommand(participant.robot_id, CommandType::Stop);
            }
          }
          stop_sent = true;
          std::cout << "STOP inviato a tutti i partecipanti attivi; attendo gli esiti.\n";
        }
      } else {
        std::cout << "Workflow attivo. Inserisci s per fermare tutti i robot.\n";
      }
    }

    std::unique_lock<std::mutex> lock(state_mutex_);
    state_condition_.wait_for(lock, std::chrono::milliseconds(100));
  }
}

std::string FrankaFsmNode::operationsPosePrint(const std::vector<std::string> & operationPose)
{
  std::ostringstream operations;
  for (std::size_t i = 0; i < operationPose.size(); ++i) {
    if (i > 0) {
      operations << ", ";
    }
    operations << operationPose[i];
  }
  const std::string operations_text = operations.str();

  return operations_text;

}

std::optional<std::uint64_t> FrankaFsmNode::sendCommand(
  const std::string & robot_id,
  CommandType command,
  const std::string & taskName,
  const std::string & parameter,
  const std::vector<std::string> & operationPose,
  const std::optional<geometry_msgs::msg::Pose> & pose)
{

  const auto channel_it = channel_.find(robot_id);
  
  if(channel_it == channel_.end())
  {
    RCLCPP_WARN(get_logger(), "Id robot sconosciuto");
    return std::nullopt;
  }
  auto & channel = channel_it->second;


  const bool requires_parameter =
    command == CommandType::ExecuteTask ||
    command == CommandType::ExecuteComplexTask ||
    command == CommandType::MoveToNamedPose ||
    command == CommandType::SaveCurrentPose ||
    command == CommandType::SaveExplicitPose;
  if (requires_parameter && parameter.empty()) {
    RCLCPP_WARN(get_logger(), "Parametro richiesto per il comando mancante");
    return std::nullopt;
  }

  const bool requires_pose_operation = command == CommandType::MoveToNamedPose;
  if (requires_pose_operation && taskName.empty()) {
    RCLCPP_WARN(get_logger(), "Nessun task selezionato.");
    return std::nullopt;
  }
  if (requires_pose_operation && operationPose.empty()) {
    RCLCPP_WARN(get_logger(), "Nessuna posa per operazioni del task inserita.");
    return std::nullopt;
  }
  if (command == CommandType::SaveExplicitPose && !pose.has_value()) {
    RCLCPP_WARN(get_logger(), "Posa esplicita mancante");
    return std::nullopt;
  }

  franka_interfaces::msg::BridgeCommand message;
  message.request_id = next_request_id_++;
  message.parameter = parameter;
  if (pose.has_value()) {
    message.pose = pose.value();
  }

  switch (command) {
    case CommandType::ShowTasks:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_SHOW_TASKS;
      break;
    case CommandType::ExecuteTask:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_EXECUTE_TASK;
      break;
    case CommandType::ExecuteComplexTask:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_EXECUTE_COMPLEX_TASK;
      break;
    case CommandType::Stop:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_STOP;
      break;
    case CommandType::OpenBrakes:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_OPEN_BRAKES;
      break;
    case CommandType::CloseBrakes:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_CLOSE_BRAKES;
      break;
    case CommandType::ActivateFci:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_ACTIVATE_FCI;
      break;
    case CommandType::DeactivateFci:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_DEACTIVATE_FCI;
      break;
    case CommandType::SwitchToExec:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_SWITCH_TO_EXEC;
      break;
    case CommandType::ShowAddressSpaceNodes:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_SHOW_ADDRESS_SPACE_NODES;
      break;
    case CommandType::MoveToNamedPose:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_MOVE_TO_NAMED_POSE;
      message.task_name = taskName;
      message.single_operation_pose = operationPose;
      break;
    case CommandType::SaveCurrentPose:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_SAVE_CURRENT_POSE;
      break;
    case CommandType::SaveExplicitPose:
      message.command = franka_interfaces::msg::BridgeCommand::COMMAND_SAVE_EXPLICIT_POSE;
      break;
  }

  const auto request_id = message.request_id;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    channel.pending_commands_[request_id] = command;
    channel.state_ = FsmState::WaitingForResult;
    if (command == CommandType::ExecuteTask ||
      command == CommandType::ExecuteComplexTask ||
      command == CommandType::MoveToNamedPose)
    {
      channel.task_active_ = true;
    }
  }

  std::string operations_text = operationsPosePrint(operationPose);
  RCLCPP_DEBUG(
    get_logger(),
    "Invio comando=%u request_id=%lu task_id='%s', parameter='%s', operation_poses= '[%s]'",
    static_cast<unsigned int>(message.command),
    static_cast<unsigned long>(request_id),
    message.task_name.c_str(),
    message.parameter.c_str(),
    operations_text.c_str());
  channel.command_publisher_->publish(message);
  RCLCPP_INFO(
    get_logger(), "Comando pubblicato con request_id=%lu",
    static_cast<unsigned long>(request_id));
  return request_id;
}


void FrankaFsmNode::createRobotChannel(const std::string &robot_id)
{
    auto [it, inserted] = channel_.try_emplace(robot_id);
    auto & channel = it->second;

    channel.command_publisher_ = create_publisher<franka_interfaces::msg::BridgeCommand>(
                                "/franka_" + robot_id + "/command", 10);

    channel.result_subscription_ = create_subscription<franka_interfaces::msg::BridgeResult>(
    "/franka_" + robot_id + "/command_result",
    10,
    [this, robot_id](franka_interfaces::msg::BridgeResult::ConstSharedPtr msg) {
      auto &channel = channel_.at(robot_id);
      RCLCPP_INFO(
        get_logger(),
        "Risultato ricevuto: request_id=%lu status=%u task_count=%zu message='%s'",
        static_cast<unsigned long>(msg->request_id),
        static_cast<unsigned int>(msg->status),
        msg->task_ids.size(),
        msg->message.c_str());

      std::lock_guard<std::mutex> lock(state_mutex_);
      const auto pending = channel.pending_commands_.find(msg->request_id);
      if (pending == channel.pending_commands_.end()) {
        RCLCPP_DEBUG(
          get_logger(),
          "Risposta non associata a una richiesta FSM: request_id=%lu",
          static_cast<unsigned long>(msg->request_id));
        return;
      }

      if (msg->status == franka_interfaces::msg::BridgeResult::STATUS_ACCEPTED) {
        RCLCPP_DEBUG(
          get_logger(),
          "Richiesta request_id=%lu accettata; attendo esito terminale",
          static_cast<unsigned long>(msg->request_id));
        return;
      }

      const CommandType command = pending->second;
      channel.pending_commands_.erase(pending);
      if (command == CommandType::ExecuteComplexTask) {
        channel.terminal_workflow_results_[msg->request_id] =
          msg->status == franka_interfaces::msg::BridgeResult::STATUS_COMPLETED ?
          ParticipantState::Completed :
          (msg->status == franka_interfaces::msg::BridgeResult::STATUS_CANCELLED ?
          ParticipantState::Cancelled : ParticipantState::Failed);
        std::queue<franka_interfaces::msg::DecisionRequest> remaining_decisions;
        while (!channel.pending_decisions_.empty()) {
          auto request = std::move(channel.pending_decisions_.front());
          channel.pending_decisions_.pop();
          if (request.request_id != msg->request_id) {
            remaining_decisions.push(std::move(request));
          }
        }
        channel.pending_decisions_ = std::move(remaining_decisions);
      }

      switch (msg->status) {
        case franka_interfaces::msg::BridgeResult::STATUS_COMPLETED:
          if (command == CommandType::ShowTasks) {
            channel.available_task_ids_ = msg->task_ids;
            RCLCPP_INFO(
              get_logger(),
              "Lista task aggiornata: %zu task ricevute",
              channel.available_task_ids_.size());
            for (const auto & task_id : channel.available_task_ids_) {
              RCLCPP_INFO(get_logger(), "Task disponibile: %s", task_id.c_str());
            }
          }
          if (command == CommandType::ExecuteTask ||
            command == CommandType::ExecuteComplexTask)
          {
            channel.task_active_ = false;
            channel.state_ = FsmState::Completed;
            RCLCPP_INFO(
              get_logger(),
              "Task OPC UA completata");
          } else if (command == CommandType::MoveToNamedPose) {
            channel.task_active_ = false;
            channel.state_ = FsmState::Completed;
          } else if (command == CommandType::Stop) {
            channel.task_active_ = false;
            channel.state_ = FsmState::Interrupted;
            RCLCPP_INFO(get_logger(), "Task fermata; menu comandi riabilitato");
          } else {
            channel.state_ = FsmState::Idle;
          }
          break;
        case franka_interfaces::msg::BridgeResult::STATUS_CANCELLED:
          channel.task_active_ = false;
          channel.state_ = FsmState::Interrupted;
          break;
        case franka_interfaces::msg::BridgeResult::STATUS_NOT_NEEDED:
          channel.task_active_ = false;
          channel.state_ = FsmState::Idle;
          break;
        case franka_interfaces::msg::BridgeResult::STATUS_REJECTED:
        case franka_interfaces::msg::BridgeResult::STATUS_FAILED:
        case franka_interfaces::msg::BridgeResult::STATUS_TIMEOUT:
        case franka_interfaces::msg::BridgeResult::STATUS_NOT_READY:
        case franka_interfaces::msg::BridgeResult::STATUS_DISCONNECTED:
        case franka_interfaces::msg::BridgeResult::STATUS_UNKNOWN:
        default:
          if (command == CommandType::ExecuteTask ||
          command == CommandType::ExecuteComplexTask ||
          command == CommandType::MoveToNamedPose)
          {
            channel.task_active_ = false;
          }
          channel.state_ = FsmState::Error;
          break;
      }

      RCLCPP_INFO(
        get_logger(),
        "Stato FSM aggiornato: %u",
        static_cast<unsigned int>(channel.state_));
      state_condition_.notify_all();
    });

    channel.decision_response_ = create_publisher<franka_interfaces::msg::DecisionResponse>(
    "/franka_"+ robot_id + "/decision_response", 10);

    channel.decision_request_ = create_subscription<franka_interfaces::msg::DecisionRequest>(
    "/franka_" + robot_id + "/decision_request",
    10,
    [this, robot_id](franka_interfaces::msg::DecisionRequest::ConstSharedPtr msg) {

    auto &channel = channel_.at(robot_id);
    RCLCPP_INFO(
    get_logger(),
    "[FSM] DecisionRequest ricevuta: request_id=%lu decision_id=%lu",
    static_cast<unsigned long>(msg->request_id),
    static_cast<unsigned long>(msg->decision_id));

    {
    std::lock_guard<std::mutex> lock(state_mutex_);

    const auto command = channel.pending_commands_.find(msg->request_id);

    if (command == channel.pending_commands_.end()) {
      RCLCPP_WARN(
        get_logger(),
        "[FSM] DecisionRequest ignorata: request_id=%lu non presente tra i comandi pendenti",
        static_cast<unsigned long>(msg->request_id));
      return;
    }

    if (command->second != CommandType::ExecuteComplexTask) {
      RCLCPP_WARN(
        get_logger(),
        "[FSM] DecisionRequest ignorata: request_id=%lu non associato a ExecuteComplexTask",
        static_cast<unsigned long>(msg->request_id));
      return;
    }

    channel.pending_decisions_.push(*msg);

    RCLCPP_INFO(
      get_logger(),
      "[FSM] DecisionRequest accodata: request_id=%lu decision_id=%lu",
      static_cast<unsigned long>(msg->request_id),
      static_cast<unsigned long>(msg->decision_id));
    }

    state_condition_.notify_all();
  });

  }



WorkflowCatalog loadWorkflowCatalog(std::string yaml_path){

  const auto document = YAML::LoadFile(yaml_path);

  const auto workflows = document["workflows"];

  if(!workflows || !workflows.IsMap()){
    throw std::runtime_error("Errore durante l'inizializzazione dei workflows");   
  }

  WorkflowCatalog workflow_catalog;
  for(const auto entry : workflows){

    const auto workflow_id = entry.first.as<std::string>();
    const auto operation = entry.second;

    if (!operation.IsMap()){
      
      throw std::runtime_error("Caricamento mappa delle operazioni NON andata a buon fine.");
    }


    const auto behavior_node = operation["behavior"];
    const auto behavior = behavior_node
    ? parseCooperativeBehavior(behavior_node.as<std::string>())
    : CooperativeBehavior::Steps;

    const auto roles = operation["roles"];
    const auto steps = operation["steps"];

    WorkflowDefinition definition_workflow;

    definition_workflow.behavior = behavior;

    if (!roles || !roles.IsMap()){
      
      throw std::runtime_error("Caricamento ruoli NON andato a buon fine.");
    }

    for (const auto role_entry : roles){

      const auto role_name = role_entry.first.as<std::string>();
      const auto task_name = role_entry.second["task_id"].as<std::string>();
      definition_workflow.task_id_by_role.emplace(role_name, task_name);

    }

    if (!steps || !steps.IsSequence()){
      
      throw std::runtime_error("Caricamento steps NON andato a buon fine.");
    }

    for (const auto steps_entry : steps){

      const auto type = steps_entry["type"].as<std::string>();
      const auto checkpoints = steps_entry["checkpoints"];

      if (!checkpoints || !checkpoints.IsSequence())
      {
        throw std::runtime_error("Attesa una lista di checkpoint nel workflow: " + workflow_id);
      }

      std::vector<CheckpointRef> refs;
      for (const auto checkpoints_entry : checkpoints){

        const auto role = checkpoints_entry["role"].as<std::string>();
        
        const auto & task_id_by_role = definition_workflow.task_id_by_role;
        if (task_id_by_role.find(role) == task_id_by_role.end()) {
            throw std::runtime_error("Ruolo '" + role + "' non definito nel workflow '" + workflow_id + "'");
        }

        refs.push_back({role, checkpoints_entry["checkpoint"].as<std::string>()});
      
      }

      if (type == "wait_all"){
       
        definition_workflow.steps.emplace_back(WaitAll{std::move(refs)});
      
      } else if (type == "release"){

        definition_workflow.steps.emplace_back(Release{std::move(refs)});
      
      } else {

        throw std::runtime_error("Tipo di step sconosciuto: " + type);
      }

    }

    workflow_catalog.emplace(workflow_id, definition_workflow);
 }

 return workflow_catalog;

}


} //namespace franka_fsm

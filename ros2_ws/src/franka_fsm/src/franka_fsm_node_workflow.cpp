#include "franka_fsm/franka_fsm_node.hpp"
#include <algorithm>
#include <iostream>
#include <poll.h>
#include <sstream>
#include <utility>
#include <unistd.h>

namespace franka_fsm
{

void FrankaFsmNode::executeWorkflow(const WorkflowRequest & request)
{
  if (request.participants.empty()) {
    std::cout << "Workflow non avviato: nessun partecipante.\n";
    return;
  }

  Workflow workflow{};
  workflow.workflow_id = next_workflow_id_++;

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
      requested_participant.robot_id, requested_participant.task_id,
      requested_participant.role});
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

  const auto new_workflow = workflow_catalog_.find(request.definition_id);
  if(new_workflow == workflow_catalog_.end()){
    std::cout << "Workflow non disponibile: " << request.definition_id << '\n';
    return;
  }

  const auto & definition = new_workflow->second;
  switch(definition.behavior){
    case CooperativeBehavior::Steps:
      startStepWorkflow(workflow);
      waitForWorkflow(workflow, definition, &FrankaFsmNode::advanceStepWorkflow);
      break;
  }
}

void FrankaFsmNode::waitForWorkflow(Workflow & workflow, const WorkflowDefinition & definition, AdvanceWorkflow advance)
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

    std::queue<PendingCheckpoints> received_checkpoints_;

    bool all_terminal = true;
    bool failure_detected = false;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);

      received_checkpoints_.swap(pending_checkpoints_);
      for (auto & participant : workflow.participants) {
        
        if (is_terminal(participant.state)) {
          
          if(participant.state == ParticipantState::Failed){
            failure_detected = true;
          }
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

    while(!received_checkpoints_.empty()){

      const auto event = std::move(received_checkpoints_.front());
      received_checkpoints_.pop();

      const auto participant = std::find_if(
        workflow.participants.begin(), workflow.participants.end(),
        [&event](const auto & candidate){

          return candidate.request_id != 0 &&
                 candidate.robot_id == event.robot_id && 
                 candidate.request_id == event.request_id;
        });

      if(participant != workflow.participants.end()){
        participant->reached_checkpoints.insert(event.checkpoint_id);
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

    //Chiamo la funzione passata nel dispatch
    if(!stop_sent && !failure_detected){

      (this->*advance)(workflow, definition);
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
        stop_sent = answerPendingDecision(decisions[selected - 1].first, stop_targets) || stop_sent;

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


void FrankaFsmNode::startStepWorkflow(Workflow & workflow){
  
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
      return;
    }
    participant.request_id = *request_id;
    participant.state = ParticipantState::Starting;
  }

}


void FrankaFsmNode::advanceStepWorkflow(Workflow & workflow, const WorkflowDefinition & definition){

  if(workflow.current_step >= definition.steps.size()){
    return;
  }

  const auto & step = definition.steps[workflow.current_step];

  if(const auto * wait = std::get_if<WaitAll>(&step)){
  
   const bool ready = std::all_of(
      wait->checkpoints.begin(), wait->checkpoints.end(),
      [&workflow](const CheckpointRef & ref){
        const auto participant = std::find_if(
          workflow.participants.begin(), workflow.participants.end(),
          [&ref](const auto & candidate){
            return candidate.role == ref.role;
          });

        return participant != workflow.participants.end() && 
              participant->reached_checkpoints.count(ref.checkpoint) != 0;
      });

    if(!ready){
      return;
    }

    ++workflow.current_step;
    std::cout << "WaitAll completato.\n";

  } else if (const auto * release = std::get_if<Release>(&step)){

    for(const auto & ref : release->checkpoints){
      
      const auto & participant = std::find_if(
        workflow.participants.begin(), workflow.participants.end(),
        [&ref](const auto & candidate){
          return candidate.role == ref.role;
        });

      if(participant == workflow.participants.end()){
        std::cout << "Ruolo senza partecipante: " << ref.role << '\n';
        return;
      }

      std::cout << "Via libera previsto per " << participant->robot_id
            << ", task " << participant->request_id
            << ", checkpoint " << ref.checkpoint << '\n';
    }
  }

  
}


}  // namespace franka_fsm

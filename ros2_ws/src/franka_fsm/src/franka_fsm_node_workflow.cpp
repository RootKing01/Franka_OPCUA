#include "franka_fsm/franka_fsm_node.hpp"
#include <algorithm>
#include <iostream>
#include <poll.h>
#include <sstream>
#include <utility>
#include <unistd.h>

namespace franka_fsm
{
namespace
{
constexpr auto kWorkflowStepTimeout = std::chrono::seconds(120);
}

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
  const auto is_unsuccessful = [](ParticipantState state) {
      return state == ParticipantState::Failed || state == ParticipantState::Cancelled;
    };
  const auto is_terminal = [&is_unsuccessful](ParticipantState state) {
      return state == ParticipantState::Completed || is_unsuccessful(state);
    };
  const auto cleanup_workflow_requests = [this, &workflow]() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (const auto & request : workflow.release_requests) {
      const auto channel = channel_.find(request.robot_id);
      if (channel != channel_.end()) {
        channel->second.release_results_.erase(request.request_id);
        channel->second.pending_commands_.erase(request.request_id);
      }
    }
    workflow.release_requests.clear();
    for (const auto & request : workflow.stop_requests) {
      channel_.at(request.robot_id).stop_results_.erase(request.request_id);
    }
    workflow.stop_requests.clear();
  };

  struct WorkflowDecision {
    std::string robot_id;
    std::uint64_t request_id;
    std::uint64_t decision_id;
    std::string description;
    std::vector<std::int32_t> option_codes;
    std::vector<std::string> option_labels;
    std::vector<std::string> parameter_names;
    std::vector<std::string> parameter_values;
  };

  bool stop_sent = false;
  std::optional<std::chrono::steady_clock::time_point> stop_deadline;
  std::optional<std::chrono::steady_clock::time_point> completion_deadline;
  bool decision_prompt_shown = false;
  std::vector<WorkflowDecision> decision_prompt_snapshot;
  std::optional<WorkflowDecision> selected_decision;
  bool stop_send_failed = false;

  const auto stop_workflow = [&]() {
      selected_decision.reset();
      decision_prompt_snapshot.clear();
      decision_prompt_shown = false;
      for (const auto & participant : workflow.participants) {
        if (is_terminal(participant.state)) {
          continue;
        }
        const auto stop_id = sendCommand(
          participant.robot_id, CommandType::Stop, "", "", {}, std::nullopt, true);
        if (stop_id) {
          workflow.stop_requests.push_back({participant.robot_id, *stop_id});
        } else {
          stop_send_failed = true;
          std::cout << "Invio STOP fallito per " << participant.robot_id << ".\n";
        }
      }
      stop_sent = true;
      stop_deadline = std::chrono::steady_clock::now() + kWorkflowStepTimeout;
    };

  while (rclcpp::ok()) {
    std::vector<std::pair<std::string, ParticipantState>> updates;
    std::vector<WorkflowDecision> decisions;

    if (workflow.current_step < definition.steps.size() && workflow.step_deadline &&
      std::holds_alternative<WaitAll>(definition.steps[workflow.current_step]) &&
      std::chrono::steady_clock::now() >= *workflow.step_deadline &&
      !workflow.release_failed)
    {
      std::cout << "Timeout: checkpoint WaitAll non ricevuto entro 60 secondi.\n";
      workflow.release_failed = true;
    }

    std::queue<PendingCheckpoints> received_checkpoints_;

    bool all_terminal = true;
    bool failure_detected = false;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);

      received_checkpoints_.swap(pending_checkpoints_);
      for (auto & participant : workflow.participants) {
        
        if (is_terminal(participant.state)) {
          if (is_unsuccessful(participant.state)) {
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

        if (is_unsuccessful(participant.state)) {
          failure_detected = true;
        }
        if (!is_terminal(participant.state)) {
          all_terminal = false;
          if (!channel->second.pending_decisions_.empty() &&
            channel->second.pending_decisions_.front().request_id == participant.request_id)
          {
            const auto & request = channel->second.pending_decisions_.front();
            decisions.push_back({
              participant.robot_id,
              request.request_id,
              request.decision_id,
              request.description,
              request.option_codes,
              request.option_labels,
              request.parameter_names,
              request.parameter_values
            });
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

    std::optional<std::string> console_input;
    if (!stop_sent) {
      console_input = readConsoleLine(false);
      if (console_input && (*console_input == "s" || *console_input == "S")) {
        std::cout << "STOP manuale richiesto; attendo gli esiti.\n";
        stop_workflow();
        continue;
      }
    }

    // Chiamo la funzione passata nel dispatch
    if (!stop_sent && !failure_detected && !workflow.release_failed &&
      (!all_terminal || workflow.release_started))
    {
      (this->*advance)(workflow, definition);
    }

    failure_detected = failure_detected || workflow.release_failed;
    const bool all_steps_completed = workflow.current_step >= definition.steps.size();
    if (!stop_sent && !failure_detected && all_steps_completed && !all_terminal) {
      const auto now = std::chrono::steady_clock::now();
      if (!completion_deadline) {
        completion_deadline = now + kWorkflowStepTimeout;
      } else if (now >= *completion_deadline) {
        std::cout << "Timeout workflow: mancano esiti terminali delle task dopo 60 secondi.\n";
        failure_detected = true;
      }
    }

    if (failure_detected && !stop_sent) {
      std::cout << "Workflow interrotto: invio STOP ai partecipanti attivi.\n";
      stop_workflow();
      continue;
    }

    const bool stop_timed_out = stop_deadline &&
      std::chrono::steady_clock::now() >= *stop_deadline;
    if (stop_sent && (all_terminal || stop_timed_out)) {
      using Result = franka_interfaces::msg::BridgeResult;
      bool missing_result = false;
      bool unsuccessful_stop = stop_send_failed;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (const auto & request : workflow.stop_requests) {
          const auto status = channel_.at(request.robot_id).stop_results_.at(request.request_id);
          if (!status) {
            missing_result = true;
          } else if (*status != Result::STATUS_COMPLETED && *status != Result::STATUS_NOT_NEEDED) {
            unsuccessful_stop = true;
          }
        }
      }

      if (stop_timed_out || !missing_result) {
        if (missing_result) {
          std::cout << "Timeout STOP: manca almeno un esito di arresto dopo 60 secondi.\n";
        }
        if (unsuccessful_stop) {
          std::cout << "STOP non riuscito per almeno un partecipante.\n";
        }
        if (!all_terminal && !missing_result && !unsuccessful_stop) {
          std::cout << "STOP confermato; manca almeno un esito terminale della task dopo 60 secondi.\n";
        }
        std::cout << "Workflow " << workflow.workflow_id
                  << " terminato senza completare tutti gli step con successo.\n";
        cleanup_workflow_requests();
        return;
      }
    }

    if (all_terminal && !stop_sent) {
      const bool all_completed = std::all_of(
        workflow.participants.begin(), workflow.participants.end(),
        [](const auto & participant) {
          return participant.state == ParticipantState::Completed;
        });
      const bool release_can_finish = workflow.release_started && all_completed &&
        !workflow.release_failed && !failure_detected;

      if (all_completed && all_steps_completed) {
        std::cout << "Workflow " << workflow.workflow_id << " terminato.\n";
        cleanup_workflow_requests();
        return;
      }

      if (!release_can_finish) {
        std::cout << "Workflow " << workflow.workflow_id
                  << " terminato senza completare tutti gli step con successo.\n";
        cleanup_workflow_requests();
        return;
      }
    }


    if (!stop_sent && !decisions.empty() && !selected_decision) {
      if (!decision_prompt_shown) {
        decision_prompt_snapshot = decisions;
        std::cout << "Decisioni in attesa:\n";
        for (std::size_t index = 0; index < decision_prompt_snapshot.size(); ++index) {
          std::cout << "  " << index + 1 << ". " << decision_prompt_snapshot[index].robot_id
                    << " | " << decision_prompt_snapshot[index].description << '\n';
        }
        std::cout << "Seleziona la decisione da gestire oppure s per fermare il workflow: "
                  << std::flush;
        decision_prompt_shown = true;
      }
    } else if (decisions.empty() && !selected_decision) {
      decision_prompt_shown = false;
      decision_prompt_snapshot.clear();
    }

    if (!stop_sent && console_input) {
      if (selected_decision) {
        std::istringstream input_stream(*console_input);
        std::int32_t decision_code = 0;
        std::string extra_value;
        if (!(input_stream >> decision_code) || (input_stream >> extra_value) ||
          std::find(
            selected_decision->option_codes.begin(), selected_decision->option_codes.end(),
            decision_code) == selected_decision->option_codes.end())
        {
          std::cout << "Codice non valido. Scegli uno dei codici mostrati.\n";
        } else {
          bool decision_still_pending = false;
          const auto channel = channel_.find(selected_decision->robot_id);
          if (channel != channel_.end()) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            auto & pending = channel->second.pending_decisions_;
            if (!pending.empty() &&
              pending.front().request_id == selected_decision->request_id &&
              pending.front().decision_id == selected_decision->decision_id &&
              channel->second.pending_commands_.find(selected_decision->request_id) !=
              channel->second.pending_commands_.end())
            {
              franka_interfaces::msg::DecisionResponse response;
              response.request_id = selected_decision->request_id;
              response.decision_id = selected_decision->decision_id;
              response.decision_code = decision_code;
              channel->second.decision_response_->publish(response);
              pending.pop();
              decision_still_pending = true;
            }
          }

          if (decision_still_pending) {
            std::cout << "Decisione inviata.\n";
          } else {
            std::cout << "La decisione selezionata non è più in attesa; aggiorno la lista.\n";
          }
          selected_decision.reset();
          decision_prompt_shown = false;
          decision_prompt_snapshot.clear();
        }
      } else if (!decision_prompt_snapshot.empty()) {
        std::istringstream input_stream(*console_input);
        std::size_t selected = 0;
        std::string extra_value;
        if (input_stream >> selected && !(input_stream >> extra_value) &&
          selected > 0 && selected <= decision_prompt_snapshot.size())
        {
          selected_decision = decision_prompt_snapshot[selected - 1];
          std::cout << selected_decision->description << '\n';
          for (std::size_t index = 0; index < selected_decision->option_codes.size(); ++index) {
            std::cout << "  " << selected_decision->option_codes[index];
            if (index < selected_decision->option_labels.size()) {
              std::cout << ". " << selected_decision->option_labels[index];
            }
            std::cout << '\n';
          }
          for (std::size_t index = 0; index < selected_decision->parameter_names.size() &&
            index < selected_decision->parameter_values.size(); ++index)
          {
            std::cout << selected_decision->parameter_names[index] << ':'
                      << selected_decision->parameter_values[index] << '\n';
          }
          std::cout << "Codice decisione: " << std::flush;
        } else {
          std::cout << "Selezione non valida.\n";
        }
      } else {
        std::cout << "Workflow attivo. Inserisci s per fermare tutti i robot.\n";
      }
    }

    std::unique_lock<std::mutex> lock(state_mutex_);
    state_condition_.wait_for(lock, std::chrono::milliseconds(100));
  }

  cleanup_workflow_requests();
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
    if (!workflow.step_deadline) {
      workflow.step_deadline = std::chrono::steady_clock::now() + kWorkflowStepTimeout;
    }

    if (std::chrono::steady_clock::now() >= *workflow.step_deadline) {
      std::cout << "Timeout: checkpoint WaitAll non ricevuto entro 60 secondi.\n";
      workflow.release_failed = true;
      return;
    }
  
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
    workflow.step_deadline.reset();
    std::cout << "WaitAll completato.\n";

  } else if (const auto * release = std::get_if<Release>(&step)){

    std::vector<std::pair<const WorkflowParticipant *, std::string>> targets;
    if (!workflow.release_started){
      
      for(const auto & ref : release->checkpoints){
      
        const auto & participant = std::find_if(
          workflow.participants.begin(), workflow.participants.end(),
          [&ref](const auto & candidate){
            return candidate.role == ref.role;
          });

        if(participant == workflow.participants.end()){
          std::cout << "Ruolo senza partecipante: " << ref.role << '\n';
          workflow.release_failed = true;
          return;
        }

        const auto state = participant->state;
        const bool task_active = 
          state == ParticipantState::Starting ||
          state == ParticipantState::Running ||
          state == ParticipantState::Ready;
                
        if(participant->request_id == 0 || !task_active || participant->reached_checkpoints.count(ref.checkpoint) == 0){

            workflow.release_failed = true;
            return;
          }

        targets.emplace_back(&*participant, ref.checkpoint);
      }

      workflow.release_started = true;
      workflow.step_deadline = std::chrono::steady_clock::now() + kWorkflowStepTimeout;
      for(const auto & [participant, checkpoint_id] : targets){
        
        const auto release_id = sendReleaseCheckpoint(workflow, *participant, checkpoint_id);

        if (!release_id) {
          std::cout << "Invio Release annullato per " << participant->robot_id << ".\n";
          workflow.release_failed = true;
          return;
        }

        workflow.release_requests.push_back({participant->robot_id, *release_id });
      }
    }

    bool all_completed = true;
    bool release_failed = false;

    if(workflow.release_requests.empty()){

      workflow.release_failed = true;
      return;
    }

    { 

      std::lock_guard<std::mutex> lock(state_mutex_);

      for(const auto & request : workflow.release_requests){
        
        auto &channel = channel_.at(request.robot_id);

        auto result = channel.release_results_.find(request.request_id);

        if(result == channel.release_results_.end()){
          all_completed = false;
          continue;
        }

        auto status = result->second;

        if(status != franka_interfaces::msg::BridgeResult::STATUS_COMPLETED){
          release_failed = true;
          all_completed = false;
        }

      }

      if(all_completed){
        
        for(const auto & completed : workflow.release_requests){

          auto &channel = channel_.at(completed.robot_id);
          channel.release_results_.erase(completed.request_id);
        }
      }

    }

    if(release_failed == true){
      workflow.release_failed = true;
      return;
    }

    if (!all_completed && workflow.step_deadline &&
      std::chrono::steady_clock::now() >= *workflow.step_deadline)
    {
      std::cout << "Timeout: conferma Release non ricevuta entro 60 secondi.\n";
      workflow.release_failed = true;
      return;
    }

    if(all_completed){
      workflow.current_step++;
      workflow.release_started = false;
      workflow.step_deadline.reset();
      workflow.release_requests.clear();
    }

  }

    
  
}

std::optional<std::uint64_t> FrankaFsmNode::sendReleaseCheckpoint(
  const Workflow & workflow,
  const WorkflowParticipant & target,
  const std::string & checkpoint_id)
{
  if (target.request_id == 0 || checkpoint_id.empty()) {
    return std::nullopt;
  }

  // Serialize the last status check and publication with the result callback.
  std::lock_guard<std::mutex> lock(state_mutex_);
  for (const auto & participant : workflow.participants) {
    if (participant.state == ParticipantState::Completed) {
      continue;
    }

    const auto channel = channel_.find(participant.robot_id);
    if (channel == channel_.end() || participant.request_id == 0 ||
      participant.state == ParticipantState::Failed ||
      participant.state == ParticipantState::Cancelled)
    {
      return std::nullopt;
    }

    const auto result = channel->second.terminal_workflow_results_.find(participant.request_id);
    if (result != channel->second.terminal_workflow_results_.end()) {
      if (result->second != ParticipantState::Completed) {
        return std::nullopt;
      }
    } else if (channel->second.pending_commands_.count(participant.request_id) == 0) {
      return std::nullopt;
    }
  }

  const auto channel = channel_.find(target.robot_id);
  if (channel == channel_.end() ||
    channel->second.pending_commands_.count(target.request_id) == 0)
  {
    return std::nullopt;
  }

  franka_interfaces::msg::BridgeCommand msg;
  msg.command = franka_interfaces::msg::BridgeCommand::COMMAND_RELEASE_CHECKPOINT;
  msg.target_task_request_id = target.request_id;
  msg.checkpoint_id = checkpoint_id;
  msg.request_id = next_request_id_++;
  channel->second.pending_commands_.emplace(msg.request_id, CommandType::ReleaseCheckpoint);
  channel->second.command_publisher_->publish(msg);
  return msg.request_id;
}




}  // namespace franka_fsm

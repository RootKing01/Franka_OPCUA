#ifndef FRANKA_FSM__WORKFLOW_HPP_
#define FRANKA_FSM__WORKFLOW_HPP_

#include <cstdint>
#include <string>
#include <vector>
#include <unordered_set>

namespace franka_fsm
{
    struct WorkflowParticipantRequest {
      std::string robot_id;
      std::string task_id;
      std::string role;
    };

    struct WorkflowRequest {
      std::string definition_id;
      std::vector<WorkflowParticipantRequest> participants;
    };

    enum class ParticipantState {
      Pending,    // incluso nel workflow, comando non ancora inviato
      Starting,   // comando inviato, in attesa di conferma
      Ready,      // pronto al via sincronizzato
      Running,
      Completed,
      Failed,
      Cancelled
    };

    struct WorkflowParticipant {
      std::string robot_id;
      std::string task_id;
      std::string role;
      std::uint64_t request_id{0};
      std::unordered_set<std::string> reached_checkpoints;
      ParticipantState state{ParticipantState::Pending};
    };

    struct Workflow {
      std::uint64_t workflow_id{0};
      std::vector<WorkflowParticipant> participants;
      std::size_t current_step{0};
    };



}


#endif
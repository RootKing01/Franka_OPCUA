#ifndef FRANKA_FSM__WORKFLOW_HPP_
#define FRANKA_FSM__WORKFLOW_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace franka_fsm
{
    struct WorkflowParticipantRequest {
      std::string robot_id;
      std::string task_id;
    };

    struct WorkflowRequest {
      std::vector<WorkflowParticipantRequest> participants;
    };

    enum class WorkflowKind {
      SingleRobot,
      CooperativeHandling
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
      std::uint64_t request_id{0};
      ParticipantState state{ParticipantState::Pending};
    };

    struct Workflow {
      std::uint64_t workflow_id{0};
      WorkflowKind kind{WorkflowKind::SingleRobot};
      std::vector<WorkflowParticipant> participants;
    };



}


#endif
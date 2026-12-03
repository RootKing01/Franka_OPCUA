#ifndef FRANKA_FSM__WORKFLOW_DEFINITION_HPP_
#define FRANKA_FSM__WORKFLOW_DEFINITION_HPP_

#include <unordered_map>
#include <string>
#include <vector>
#include <variant>

namespace franka_fsm
{

    struct CheckpointRef{

        std::string role;
        std::string checkpoint;
    };

    struct WaitAll{
        std::vector<CheckpointRef> checkpoints;
    };

    struct Release{
        std::vector<CheckpointRef> checkpoints;
    };

    using WorkflowStep = std::variant<WaitAll, Release>;

    enum class CooperativeBehavior{
        Steps
    };

    struct WorkflowDefinition{

        CooperativeBehavior behavior;
        std::unordered_map<std::string, std::string> task_id_by_role;
        std::vector<WorkflowStep> steps;
    };

    using WorkflowCatalog = std::unordered_map<std::string, WorkflowDefinition>;



}



#endif

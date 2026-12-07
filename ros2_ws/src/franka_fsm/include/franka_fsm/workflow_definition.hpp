#ifndef FRANKA_FSM__WORKFLOW_DEFINITION_HPP_
#define FRANKA_FSM__WORKFLOW_DEFINITION_HPP_

#include <unordered_map>
#include <string>
#include <vector>
#include <variant>

namespace franka_fsm
{

    struct CheckpointRef{

        std::string role;  // Ruolo del partecipante a cui appartiene il checkpoint.
        std::string checkpoint;  // ID del checkpoint nel task del partecipante.
    };

    struct WaitAll{
        std::vector<CheckpointRef> checkpoints;  // Checkpoint da raggiungere tutti prima di proseguire.
    };

    struct Release{
        std::vector<CheckpointRef> checkpoints;  // Checkpoint da sbloccare per far riprendere i task.
    };

    using WorkflowStep = std::variant<WaitAll, Release>;

    enum class CooperativeBehavior{
        Steps  // Esegue i passi nell'ordine definito.
    };

    struct WorkflowDefinition{

        CooperativeBehavior behavior;  // Modalità di esecuzione del workflow cooperativo.
        std::unordered_map<std::string, std::string> task_id_by_role;  // Associa ogni ruolo all'ID del suo task.
        std::vector<WorkflowStep> steps;  // Sequenza ordinata di passi WaitAll e Release.
    };

    using WorkflowCatalog = std::unordered_map<std::string, WorkflowDefinition>;



}



#endif

#ifndef FRANKA_FSM__WORKFLOW_HPP_
#define FRANKA_FSM__WORKFLOW_HPP_

#include <cstdint>
#include <chrono>
#include <optional>
#include <string>
#include <vector>
#include <unordered_set>

namespace franka_fsm
{
    struct WorkflowParticipantRequest {
      std::string robot_id;  // ID del robot assegnato al ruolo.
      std::string task_id;  // ID del task da avviare sul robot.
      std::string role;  // Ruolo assegnato al robot nel workflow.
    };

    struct WorkflowRequest {
      std::string definition_id;  // ID della definizione da cercare nel catalogo.
      std::vector<WorkflowParticipantRequest> participants;  // Assegnazioni di robot, task e ruoli per l'avvio.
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
      std::string robot_id;  // ID del robot che esegue il task.
      std::string task_id;  // ID del task assegnato al robot.
      std::string role;  // Ruolo usato per associare il robot ai checkpoint.
      std::uint64_t request_id{0};  // ID del comando di avvio del task, 0 prima dell'invio.
      std::unordered_set<std::string> reached_checkpoints;  // ID dei checkpoint raggiunti dal partecipante.
      ParticipantState state{ParticipantState::Pending};  // Stato corrente del partecipante.
    };

    struct ReleaseRequest {
      std::string robot_id;  // ID del robot destinatario del comando di sblocco.
      std::uint64_t request_id;  // ID del comando per ritrovare l'esito dello sblocco.
    };

    struct StopRequest {
      std::string robot_id;  // ID del robot destinatario del comando di arresto.
      std::uint64_t request_id;  // ID del comando per ritrovare l'esito dell'arresto.
    };

    struct Workflow {
      std::uint64_t workflow_id{0};  // ID di questa esecuzione del workflow.
      std::vector<WorkflowParticipant> participants;  // Partecipanti e relativo stato durante l'esecuzione.
      std::size_t current_step{0};  // Indice del passo corrente nella definizione.
      std::vector<ReleaseRequest> release_requests;  // Comandi di sblocco inviati per il passo corrente.
      std::vector<StopRequest> stop_requests;  // Comandi di arresto inviati ai partecipanti.
      std::optional<std::chrono::steady_clock::time_point> step_deadline;  // Scadenza del passo attivo (WaitAll o Release).
      bool release_started{false};  // Indica che l'invio dei comandi Release è iniziato.
      bool release_failed{false};  // Segnala un errore in Release o un timeout in WaitAll.
    };



}


#endif
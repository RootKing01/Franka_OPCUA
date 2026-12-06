#ifndef FRANKA_OPCUA_BRIDGE__ACTIVE_TASK_
#define FRANKA_OPCUA_BRIDGE__ACTIVE_TASK_

#include <cstdint>
#include <string>
#include <chrono>
#include <optional>

#include "franka_opcua_bridge/interfaces/task_state.hpp"
#include "franka_opcua_bridge/commands/franka_command.hpp"
#include "franka_opcua_bridge/complex_task_kind.hpp"

namespace franka_opcua_bridge{

    enum class TaskPhase
    {
        Monitoring,
        WaitingDecision,
        ApplyingDecision
    };
    
    //La scrittura che il worker è pronto ad applicare per il checkpoint corrente
    struct PendingRelease {
        std::string checkpoint_id;
        std::string variable_key;
        std::int32_t value;
    };

    struct ActiveTask {
        
        FrankaRobotCommand command;
        ComplexTaskConfig config;
        TaskState state{TaskState::Starting};
        TaskPhase phase{TaskPhase::Monitoring};

        std::chrono::steady_clock::time_point started_at;
        bool execution_observed{false};
        bool decision_requested_for_checkpoint{false};
        std::uint64_t next_decision_id{1};
        std::chrono::steady_clock::duration decision_wait_duration{};
        std::optional<std::chrono::steady_clock::time_point> decision_wait_started;
        std::optional<std::chrono::steady_clock::time_point> status_unavailable_since;
        std::optional<std::chrono::steady_clock::time_point> next_stop_retry;
        std::optional<PendingRelease> pending_release;
        bool release_checkpoint_observed{false};
    };

}

#endif

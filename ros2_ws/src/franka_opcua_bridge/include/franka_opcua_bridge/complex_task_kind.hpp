#ifndef FRANKA_OPCUA_BRIDGE__COMPLEX_TASK_KIND_
#define FRANKA_OPCUA_BRIDGE__COMPLEX_TASK_KIND_

#include <cstdint>
#include <string>
#include <vector>

namespace franka_opcua_bridge{

    enum class ComplexTaskKind
    {
        Undefined,
        ObjectHandling,
        SingleObjectHandling,
        BatteryMounting,
        ExchangePiece
    };

    //Come riconoscere l'attesa e quale scrittura OPC UA la sblocca
    struct ReleaseCheckpointConfig {
        std::int32_t waiting_state;
        std::string checkpoint_id;
        std::int32_t value;
    };

    struct ComplexTaskConfig {

        std::string process_state_key;
        std::int32_t initial_process_state;
        std::int32_t waiting_decision_state;
        std::string decision_code_key;
        std::int32_t initial_decision_code;
        std::string object_weight_key;
        std::string release_variable_key;
        std::vector<ReleaseCheckpointConfig> release_checkpoints;
    };

}


#endif

#ifndef FRANKA_OPCUA_BRIDGE__COMPLEX_TASK_KIND_
#define FRANKA_OPCUA_BRIDGE__COMPLEX_TASK_KIND_

#include <cstdint>
#include <string>

namespace franka_opcua_bridge{

    enum class ComplexTaskKind
    {
        Undefined,
        ObjectHandling
    };

    struct ComplexTaskConfig {

        std::string process_state_key;
        std::int32_t initial_process_state;
        std::int32_t waiting_decision_state;
        std::string decision_code_key;
        std::int32_t initial_decision_code;
        std::string object_weight_key;
    };

}


#endif
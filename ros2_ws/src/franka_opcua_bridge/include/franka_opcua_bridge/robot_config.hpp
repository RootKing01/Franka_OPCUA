#ifndef FRANKA_OPCUA_BRIDGE__ROBOT_CONFIG_HPP_
#define FRANKA_OPCUA_BRIDGE__ROBOT_CONFIG_HPP_

#include "franka_opcua_bridge/complex_task_kind.hpp"

#include <string>
#include <unordered_map>

namespace franka_opcua_bridge
{
    struct RobotConfig{

        std::string robot_id;
        std::string endpoint;
        std::string username;
        std::string password_env;
        std::unordered_map<std::string, ComplexTaskKind> complex_tasks;
    };


}


#endif
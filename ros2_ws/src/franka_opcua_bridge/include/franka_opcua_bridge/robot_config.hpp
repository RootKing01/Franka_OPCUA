#ifndef FRANKA_OPCUA_BRIDGE__ROBOT_CONFIG_HPP_
#define FRANKA_OPCUA_BRIDGE__ROBOT_CONFIG_HPP_

#include <string>

namespace franka_opcua_bridge
{
    struct RobotConfig{

        std::string robot_id;
        std::string endpoint;
        std::string username;
        std::string password_env;
    };


}


#endif
#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <rclcpp/parameter.hpp>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone {
namespace mission {

    /**
     * @brief The parent node's use_sim_time, as an override for a node the
     * mission executor creates with use_global_arguments(false) (the behavior
     * tree node, the PX4 mode node).
     *
     * Such a node does not see the executor's launch parameters. Without the
     * override it ran on wall time in SIM, so every gripper, release and
     * landing timeout of the behavior trees and the modes ran on wall time
     * while the simulated vehicle ran on simulation time (a SIM slower than
     * real time failed the release gate). On the aircraft use_sim_time is
     * false and nothing changes.
     */
    inline rclcpp::Parameter InheritedUseSimTime(rclcpp::node_interfaces::NodeParametersInterface & parent) {
        bool use_sim_time = false;
        if (parent.has_parameter("use_sim_time")) {
            const auto value = parent.get_parameter("use_sim_time");
            use_sim_time = value.get_type() == rclcpp::ParameterType::PARAMETER_BOOL && value.as_bool();
        }
        return rclcpp::Parameter("use_sim_time", use_sim_time);
    }

} // namespace mission
} // namespace iii_drone

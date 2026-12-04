#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <behaviortree_cpp/action_node.h>

#include <iii_drone_mission/mission/fault_injector.hpp>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace behavior {

    /**
     * @brief Arms one software fault of a fault-injection mission (fault-*):
     * see iii_drone_mission/mission/fault_injector.hpp. Fails, and with it
     * the mode (the executor then selects PX4 Hold), when the selected
     * mission is not a fault-* mission or the fault is invalid or unbounded.
     * The catalog build refuses this node in every other mission.
     */
    class InjectFaultActionNode : public BT::SyncActionNode {
    public:
        InjectFaultActionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            std::shared_ptr<rclcpp::Node> node,
            iii_drone::mission::FaultInjector * injector = &iii_drone::mission::FaultInjector::Instance()
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;

    private:
        rclcpp::Logger logger() const;

        std::shared_ptr<rclcpp::Node> node_;
        iii_drone::mission::FaultInjector * injector_;
    };

} // namespace behavior
} // namespace iii_drone

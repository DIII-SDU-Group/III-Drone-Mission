#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <iii_drone_configuration/configuration.hpp>
#include <memory>
#include <string>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

/*****************************************************************************/
// III-Drone-Mission:

#include <iii_drone_mission/mission/runtime_intent_buffer.hpp>

/*****************************************************************************/
// BT.CPP:

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/blackboard.h>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace behavior {

    class ApplyPendingIntentUpdatesActionNode : public BT::SyncActionNode {
    public:
        ApplyPendingIntentUpdatesActionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            std::shared_ptr<iii_drone::mission::RuntimeIntentBuffer> runtime_intent_buffer,
            BT::Blackboard::Ptr global_blackboard,
            std::shared_ptr<rclcpp::Node> node
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;

    private:
        std::shared_ptr<iii_drone::mission::RuntimeIntentBuffer> runtime_intent_buffer_;
        BT::Blackboard::Ptr global_blackboard_;
        std::shared_ptr<rclcpp::Node> node_;
    };

    /**
     * What the flag asks for is under way: a request of the flag applied
     * in this tick, pending, or arriving later in this mode activation is
     * served by it (cleared, logged, and reported as served) instead of
     * starting it again.
     */
    class ServeRuntimeIntentActionNode : public BT::SyncActionNode {
    public:
        ServeRuntimeIntentActionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            std::shared_ptr<iii_drone::mission::RuntimeIntentBuffer> runtime_intent_buffer,
            BT::Blackboard::Ptr global_blackboard,
            std::shared_ptr<rclcpp::Node> node
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;

    private:
        std::shared_ptr<iii_drone::mission::RuntimeIntentBuffer> runtime_intent_buffer_;
        BT::Blackboard::Ptr global_blackboard_;
        std::shared_ptr<rclcpp::Node> node_;
    };

    class SetBlackboardBoolActionNode : public BT::SyncActionNode {
    public:
        SetBlackboardBoolActionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            BT::Blackboard::Ptr global_blackboard
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;

    private:
        BT::Blackboard::Ptr global_blackboard_;
    };

    class BlackboardBoolConditionNode : public BT::SyncActionNode {
    public:
        BlackboardBoolConditionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            BT::Blackboard::Ptr global_blackboard
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;

    private:
        BT::Blackboard::Ptr global_blackboard_;
    };

    /**
     * @brief SUCCESS when the bool configuration parameter `parameter` is
     * true, read at every tick (runtime-editable in the field).
     */
    class ConfigurationBoolConditionNode : public BT::SyncActionNode {
    public:
        ConfigurationBoolConditionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            iii_drone::configuration::Configuration::SharedPtr configuration
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;

        /** The parameters it may read (each one named, for the schema scan). */
        static constexpr const char * kPlMapperStartOnDepartureParameter = "/behavior/pl_mapper_start_on_departure";

    private:
        iii_drone::configuration::Configuration::SharedPtr configuration_;
    };

    class SetBlackboardStringActionNode : public BT::SyncActionNode {
    public:
        SetBlackboardStringActionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            BT::Blackboard::Ptr global_blackboard
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;

    private:
        BT::Blackboard::Ptr global_blackboard_;
    };

    class BlackboardStringEqualsConditionNode : public BT::SyncActionNode {
    public:
        BlackboardStringEqualsConditionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            BT::Blackboard::Ptr global_blackboard
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;

    private:
        BT::Blackboard::Ptr global_blackboard_;
    };

} // namespace behavior
} // namespace iii_drone

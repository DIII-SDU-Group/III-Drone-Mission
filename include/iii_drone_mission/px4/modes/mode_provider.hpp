#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <vector>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/control/maneuver/maneuver_reference_client.hpp>

/*****************************************************************************/
// III-Drone-Mission:

#include <iii_drone_mission/px4/modes/maneuver_mode.hpp>

#include <iii_drone_mission/behavior/trees/tree_provider.hpp>

#include <iii_drone_mission/mission/mission_specification.hpp>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace px4 {

    class ModeProviderIterator {
    public:
        typedef std::map<std::string, iii_drone::px4::ManeuverMode::SharedPtr>::iterator iterator;

        ModeProviderIterator(iterator it);

        iii_drone::px4::ManeuverMode::SharedPtr operator*() const;
        ModeProviderIterator& operator++();
        bool operator!=(const ModeProviderIterator& other) const;

    private:
        iterator it_;

    };

    class ModeProvider {
    public:
        ModeProvider(
            iii_drone::behavior::TreeProvider::SharedPtr tree_provider,
            iii_drone::mission::MissionSpecification::SharedPtr mission_specification,
            rclcpp_lifecycle::LifecycleNode * node,
            iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr maneuver_reference_client,
            iii_drone::configuration::Configuration::SharedPtr parameters,
            uint64_t lifecycle_activation_generation,
            rclcpp::Node::SharedPtr mode_node = nullptr
        );

        /**
         * The node the modes are registered on: the given one (the mission
         * executor keeps one px4_mode node for all its providers), or a new
         * px4_mode node when none is given.
         *
         * A node per provider leaked: rclcpp kept the old node's rcl handle
         * (and so its name) alive after the provider was gone, so every
         * mission selection added a /px4_mode node to the graph and rosout
         * warned "Publisher already registered for node name: 'px4_mode'".
         */
        static rclcpp::Node::SharedPtr ModeNode(rclcpp::Node::SharedPtr given);

        void Register();

        void Cleanup();
        void Stop();
        void ClearGlobalBlackboard(const std::string & reason);
        void BeginModeActivation(const std::string & mode_key);

        iii_drone::px4::ManeuverMode::SharedPtr GetMode(const std::string& name) const;

        ModeProviderIterator begin();
        ModeProviderIterator end();

        rclcpp::Node::SharedPtr mode_node() const;

        /**
         * @brief The mission executor node's clock (simulation time under
         * use_sim_time): the clock of the modes' gripper and PX4 sample ages.
         * The PX4 mode node itself stays on the clock px4_ros2 expects.
         */
        rclcpp::Clock::SharedPtr vehicle_clock() const;

        iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr maneuver_reference_client() const;
        std::vector<std::string> mode_keys() const;
        std::vector<std::string> registered_mode_keys() const;
        bool all_modes_registered() const;

        typedef std::shared_ptr<ModeProvider> SharedPtr;

    private:
        iii_drone::behavior::TreeProvider::SharedPtr tree_provider_;

        iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr maneuver_reference_client_;

        iii_drone::mission::MissionSpecification::SharedPtr mission_specification_;

        iii_drone::configuration::Configuration::SharedPtr configuration_;

        rclcpp_lifecycle::LifecycleNode * node_;
        rclcpp::Node::SharedPtr mode_node_;

        rclcpp::CallbackGroup::SharedPtr diagnostic_independent_callback_group_;
        rclcpp::TimerBase::SharedPtr diagnostic_default_probe_timer_;
        rclcpp::TimerBase::SharedPtr diagnostic_independent_probe_timer_;

        uint64_t lifecycle_activation_generation_;

        std::map<std::string, iii_drone::px4::ManeuverMode::SharedPtr> modes_;

        void initializeModes();
        void deinitializeModes();
        void initializeDiagnosticProbes();
        void deinitializeDiagnosticProbes();

    };

} // namespace behavior
} // namespace iii_drone

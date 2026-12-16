#pragma once

#include <iii_drone_interfaces/msg/string_stamped.hpp>
#include <iii_drone_interfaces/msg/system_health_status.hpp>

#include <cstdint>

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <memory>
#include <atomic>
#include <mutex>
#include <thread>
#include <string>
#include <vector>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <iii_drone_core/utils/executor_thread.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/srv/get_mission_catalog.hpp>
#include <iii_drone_interfaces/srv/select_mission_catalog_entry.hpp>
#include <iii_drone_interfaces/msg/mission_mode_status.hpp>
#include <iii_drone_interfaces/srv/get_powerline_overview.hpp>
#include <iii_drone_interfaces/srv/get_pylon_overview.hpp>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configurator.hpp>

/*****************************************************************************/
// III-Drone-Mission:

#include <iii_drone_mission/mission/mission_executor.hpp>
#include <iii_drone_mission/mission/capabilities.hpp>
#include <iii_drone_mission/mission/mission_selection.hpp>
#include <iii_drone_mission/arming/arming_hold_client.hpp>

#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <iii_drone_mission/px4/modes/maneuver_mode.hpp>
#include <iii_drone_mission/px4/mode_registration_watchdog.hpp>

/*****************************************************************************/
// BehaviorTree.CPP:

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace mission {

    class MissionExecutorNode : public rclcpp_lifecycle::LifecycleNode {
    public:
        explicit MissionExecutorNode(
            rclcpp::Executor & executor_handle,
            std::string node_name = "mission_executor",
            std::string node_namespace = "/mission/mission_executor",
            const rclcpp::NodeOptions & options = rclcpp::NodeOptions()
        );

        ~MissionExecutorNode();

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_configure(
            const rclcpp_lifecycle::State & state
        );

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_cleanup(
            const rclcpp_lifecycle::State & state
        );

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State & state
        );

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State & state
        );

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_shutdown(
            const rclcpp_lifecycle::State & state
        );

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_error(
            const rclcpp_lifecycle::State & state
        );

    private:
        iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>::SharedPtr configurator_;

        MissionExecutor::SharedPtr mission_executor_;

        rclcpp::Service<iii_drone_interfaces::srv::GetMissionCatalog>::SharedPtr get_mission_catalog_service_;
        rclcpp::Service<iii_drone_interfaces::srv::SelectMissionCatalogEntry>::SharedPtr select_mission_catalog_entry_service_;
        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::MissionModeStatus>::SharedPtr mission_status_publisher_;
        rclcpp::TimerBase::SharedPtr mission_status_timer_;

        // Re-registers the PX4 modes when PX4 no longer offers them. On the
        // default callback group: serialized with mission selection.
        rclcpp::TimerBase::SharedPtr mode_registration_timer_;
        iii_drone::px4::ModeRegistrationWatchdog mode_registration_watchdog_;
        uint64_t mode_registration_seen_start_count_ = 0;
        static constexpr const char * kModeReregistrationHoldName = "mission_executor/mode_reregistration";
        void checkModeRegistrations();
        rclcpp::Client<iii_drone_interfaces::srv::GetPowerlineOverview>::SharedPtr powerline_overview_client_;
        rclcpp::Client<iii_drone_interfaces::srv::GetPylonOverview>::SharedPtr pylon_overview_client_;
        iii_drone_interfaces::srv::GetPowerlineOverview::Response::SharedPtr powerline_overview_response_;
        iii_drone_interfaces::srv::GetPylonOverview::Response::SharedPtr pylon_overview_response_;
        std::atomic<bool> powerline_overview_request_pending_{false};
        std::atomic<bool> pylon_overview_request_pending_{false};
        mutable std::mutex inspection_overview_mutex_;
        std::string mission_status_degraded_reason_;
        // Watches the optional capability nodes (supervision's
        // capability_lifecycle_nodes); null when the profile has none.
        CapabilityMonitor::SharedPtr capability_monitor_;
        // Supervision's health: an entity it knows is down refuses its
        // capability at once (CapabilityMonitor::OnSupervisionHealth).
        rclcpp::Subscription<iii_drone_interfaces::msg::SystemHealthStatus>::SharedPtr supervision_health_sub_;
        // The camera's cable-direction availability (CameraDirectionState).
        rclcpp::Subscription<iii_drone_interfaces::msg::StringStamped>::SharedPtr camera_direction_status_sub_;
        MissionCatalog::SharedPtr mission_catalog_;
        std::string active_profile_;
        std::string default_catalog_id_;
        std::string active_catalog_id_;
        bool temporary_override_ = false;
        uint64_t lifecycle_activation_generation_ = 0;

        // The persisted mission selection (mission_selection.hpp): where it
        // came from, why it fell back or was not stored, and the last refusal.
        std::unique_ptr<MissionSelectionStore> selection_store_;
        std::string selection_source_ = "default";
        std::string selection_note_;
        bool selection_persisted_ = true;
        std::string last_selection_refusal_;
        rclcpp::Time last_selection_refusal_stamp_{0, 0, RCL_SYSTEM_TIME};
        void restoreStoredSelection();
        void rememberSelectionRefusal(const std::string & refusal);

        // Selection holds arming at III's arming authority while it is
        // applied, and is refused while PX4 reports the vehicle armed or in
        // the air (docs/arming-hold-audit, D3).
        // An operation hold per selection: mission_executor/mission_selection/<n>.
        static constexpr const char * kSelectionHoldName = "mission_executor/mission_selection";
        static constexpr std::chrono::milliseconds kSelectionHoldTimeout{60000};
        std::unique_ptr<iii_drone::arming::ArmingHoldClient> arming_hold_client_;
        rclcpp::CallbackGroup::SharedPtr selection_vehicle_cb_group_;
        rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr selection_vehicle_status_sub_;
        rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr selection_land_detected_sub_;
        mutable std::mutex selection_vehicle_mutex_;
        SelectionVehicleEvidence selection_vehicle_;
        rclcpp::Clock selection_steady_clock_{RCL_STEADY_TIME};

        void getMissionCatalogService(
            const std::shared_ptr<iii_drone_interfaces::srv::GetMissionCatalog::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::GetMissionCatalog::Response> response
        );
        void selectMissionCatalogEntryService(
            const std::shared_ptr<iii_drone_interfaces::srv::SelectMissionCatalogEntry::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::SelectMissionCatalogEntry::Response> response
        );

        tf2_ros::Buffer::SharedPtr tf_buffer_;
        std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

        rclcpp::Executor & executor_handle_;

        void cleanup();
        void publishMissionModeStatus();
        void refreshInspectionOverviewCaches();
        void populateInspectionStartEligibility(iii_drone_interfaces::msg::MissionModeStatus & msg);
        std::vector<std::string> requiredMissionModes() const;
        std::vector<std::string> registeredMissionModes() const;
        bool requiredMissionModesRegistered() const;

        rclcpp::CallbackGroup::SharedPtr odometry_sub_callback_group_;
        rclcpp::CallbackGroup::SharedPtr get_reference_cb_group_;

        // PX4 odometry (100 Hz) runs on its own single-threaded executor: on
        // the node's executor every message woke a pool thread over a wait
        // set of ~80 entities.
        std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> odometry_executor_;
        // Stop() ends and joins it even before it entered spin() (N94).
        std::unique_ptr<iii_drone::utils::ExecutorThread> odometry_thread_;
        void startOdometryIngress();
        void stopOdometryIngress();

    };

} // namespace mission
} // namespace iii_drone


/*****************************************************************************/
// Main
/*****************************************************************************/

int main(int argc, char **argv);

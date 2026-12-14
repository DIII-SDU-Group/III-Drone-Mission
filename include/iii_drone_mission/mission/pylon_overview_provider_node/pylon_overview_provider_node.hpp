#pragma once

#include <filesystem>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include <iii_drone_core/utils/executor_thread.hpp>
#include <optional>
#include <vector>

#include <iii_drone_core/utils/atomic.hpp>
#include <iii_drone_interfaces/msg/pylon_overview.hpp>
#include <iii_drone_interfaces/msg/pylon_overview_status.hpp>
#include <iii_drone_interfaces/msg/string_stamped.hpp>
#include <iii_drone_interfaces/srv/clear_pylon_overview.hpp>
#include <iii_drone_interfaces/srv/capture_current_pylon.hpp>
#include <iii_drone_interfaces/srv/get_pylon_overview.hpp>
#include <iii_drone_interfaces/srv/store_pylon_overview.hpp>
#include <iii_drone_mission/mission/overview_gnss_persistence.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>

namespace iii_drone {
namespace mission {
namespace pylon_overview_provider_node {

    class PylonOverviewProviderNode : public rclcpp_lifecycle::LifecycleNode {
    public:
        PylonOverviewProviderNode(
            std::string node_name = "pylon_overview_provider",
            std::string node_namespace = "/mission/pylon_overview_provider",
            const rclcpp::NodeOptions & options = rclcpp::NodeOptions()
        );

        ~PylonOverviewProviderNode() override;

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_configure(
            const rclcpp_lifecycle::State & state
        ) override;

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_cleanup(
            const rclcpp_lifecycle::State & state
        ) override;

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State & state
        ) override;

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State & state
        ) override;

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_shutdown(
            const rclcpp_lifecycle::State & state
        ) override;

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_error(
            const rclcpp_lifecycle::State & state
        ) override;

    private:
        // The stored endpoints (WGS84) and how they got here; projected into
        // the current PX4 origin's world frame on every read.
        mutable std::mutex mutex_;
        iii_drone::mission::overview_gnss::StoredPylonOverview stored_;
        std::string overview_source_ = "none";
        bool persistence_file_present_ = false;
        std::string load_note_;
        std::string profile_;
        std::filesystem::path persistence_path_;
        iii_drone::mission::overview_gnss::Px4FrameMonitor px4_frame_;
        // Whether this activation saw PX4's origin yet: the first is INFO,
        // a change after it a WARN.
        bool px4_origin_seen_{false};
        // Odometry and the stationary dwell. Guarded by odometry_mutex_.
        mutable std::mutex odometry_mutex_;
        std::optional<px4_msgs::msg::VehicleOdometry> latest_vehicle_odometry_;
        std::chrono::steady_clock::time_point last_odometry_received_{};
        std::chrono::steady_clock::time_point stationary_since_{};
        bool stationary_dwell_active_ = false;
        double capture_max_horizontal_speed_mps_ = 0.3;
        double capture_stationary_dwell_s_ = 1.0;
        double capture_pose_max_age_s_ = 0.5;

        rclcpp::Service<iii_drone_interfaces::srv::StorePylonOverview>::SharedPtr store_pylon_overview_srv_;
        rclcpp::Service<iii_drone_interfaces::srv::GetPylonOverview>::SharedPtr get_pylon_overview_srv_;
        rclcpp::Service<iii_drone_interfaces::srv::ClearPylonOverview>::SharedPtr clear_pylon_overview_srv_;
        rclcpp::Service<iii_drone_interfaces::srv::CaptureCurrentPylon>::SharedPtr capture_current_pylon_srv_;
        rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_sub_;
        rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr vehicle_gps_position_sub_;
        rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr vehicle_odometry_sub_;

        // PX4 local position and odometry (100 Hz each) run on their own
        // single-threaded executor instead of waking the node's executor for
        // every message; a captured endpoint is the odometry position (as
        // drone_frame_broadcaster's world->drone TF), stored through the
        // EKF origin of the same PX4 frame.
        rclcpp::CallbackGroup::SharedPtr sensor_callback_group_;
        std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> sensor_executor_;
        // Stop ends and joins it even before it entered spin() (N94).
        std::unique_ptr<iii_drone::utils::ExecutorThread> sensor_thread_;
        void stopSensorIngress();

        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::StringStamped>::SharedPtr status_pub_;
        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::PylonOverviewStatus>::SharedPtr overview_status_pub_;
        rclcpp::TimerBase::SharedPtr status_timer_;

        /** The stored endpoints in the current world frame, or why they are not available. */
        struct ProjectedOverview {
            iii_drone_interfaces::msg::PylonOverview overview;
            std::vector<iii_drone_interfaces::msg::OverviewCaptureMetadata> captures;
            std::optional<iii_drone::mission::overview_gnss::Origin> origin;
            std::size_t stored_count = 0;
            bool in_frame = false;
            bool valid = false;
            std::string source;
            std::string reason;
        };
        ProjectedOverview projectLocked() const;
        iii_drone_interfaces::msg::PylonOverviewStatus statusLocked() const;
        void loadPersistedOverview();

        /** Persist the candidate durably, then (only then) make it the stored overview. */
        bool commitLocked(
            const iii_drone::mission::overview_gnss::StoredPylonOverview & candidate,
            const std::string & source,
            std::string & error
        );

        void captureCurrentPylonCallback(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<iii_drone_interfaces::srv::CaptureCurrentPylon::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::CaptureCurrentPylon::Response> response
        );

        void storePylonOverviewCallback(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<iii_drone_interfaces::srv::StorePylonOverview::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::StorePylonOverview::Response> response
        );

        void getPylonOverviewCallback(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<iii_drone_interfaces::srv::GetPylonOverview::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::GetPylonOverview::Response> response
        );

        void clearPylonOverviewCallback(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<iii_drone_interfaces::srv::ClearPylonOverview::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::ClearPylonOverview::Response> response
        );
    };

} // namespace pylon_overview_provider_node
} // namespace mission
} // namespace iii_drone

int main(int argc, char ** argv);

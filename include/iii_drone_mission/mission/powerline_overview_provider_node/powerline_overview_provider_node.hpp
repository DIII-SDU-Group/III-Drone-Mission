#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/callback_group.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>

#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/srv/pl_mapper_command.hpp>

#include <iii_drone_interfaces/msg/local_frame_origin.hpp>
#include <iii_drone_interfaces/msg/powerline.hpp>
#include <iii_drone_interfaces/msg/powerline_overview_status.hpp>
#include <iii_drone_interfaces/msg/string_stamped.hpp>

#include <iii_drone_interfaces/srv/clear_powerline_overview.hpp>
#include <iii_drone_interfaces/srv/update_powerline_overview.hpp>
#include <iii_drone_interfaces/srv/get_powerline_overview.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/atomic.hpp>
#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/math.hpp>

#include <iii_drone_core/adapters/powerline_adapter.hpp>
#include <iii_drone_core/adapters/point_cloud_adapter.hpp>

#include <iii_drone_mission/mission/overview_gnss_persistence.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace mission {
namespace powerline_overview_provider_node {

    /**
     * The stored powerline overview of the runtime profile.
     *
     * It lives in WGS84 (memory and overviews/<profile>/powerline_overview.yaml)
     * and is projected into the world frame of the current PX4 EKF origin on
     * every read (Get, status, visualization). The node publishes that origin
     * on world_origin (transient local, on change and at 1 Hz) for the mission
     * nodes that check an overview's origin at use time.
     */
    class PowerlineOverviewProviderNode : public rclcpp_lifecycle::LifecycleNode {
    public:
        PowerlineOverviewProviderNode(
            std::string node_name = "powerline_overview_provider",
            std::string node_namespace = "/mission/powerline_overview_provider",
            const rclcpp::NodeOptions & options = rclcpp::NodeOptions()
        );

        ~PowerlineOverviewProviderNode();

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
        rclcpp::Client<iii_drone_interfaces::srv::PLMapperCommand>::SharedPtr pl_mapper_command_client_;

        rclcpp::CallbackGroup::SharedPtr cb_group_1_;
        // The capture waits for stable mapper samples for up to its timeout:
        // in its own group, Get, Clear and the status keep answering.
        rclcpp::CallbackGroup::SharedPtr capture_cb_group_;

        rclcpp::Subscription<iii_drone_interfaces::msg::Powerline>::SharedPtr powerline_sub_;
        rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr vehicle_local_position_sub_;
        rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr vehicle_gps_position_sub_;
        // The live powerline (40 Hz) and PX4 local position (100 Hz) only
        // store their latest value: they run on their own single-threaded
        // executor instead of waking the node's executor for every message.
        rclcpp::CallbackGroup::SharedPtr sensor_callback_group_;
        std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> sensor_executor_;
        std::thread sensor_thread_;
        void stopSensorIngress();

        utils::Atomic<iii_drone_interfaces::msg::Powerline> latest_powerline_;
        overview_gnss::Px4FrameMonitor px4_frame_;
        // Whether this activation saw PX4's origin yet: the first is INFO,
        // a change after it a WARN.
        bool px4_origin_seen_{false};

        std::string profile_;
        std::filesystem::path persistence_path_;

        // The stored overview (WGS84) and how it got here. Guarded by overview_mutex_.
        mutable std::mutex overview_mutex_;
        // The getter's last "no overview" reason (logged when it changes).
        std::mutex get_reason_mutex_;
        std::string last_get_reason_;
        std::optional<overview_gnss::StoredPowerlineOverview> stored_;
        std::string overview_source_ = "none";
        bool persistence_file_present_ = false;
        std::string load_note_;

        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::StringStamped>::SharedPtr stored_powerline_status_pub_;
        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::PowerlineOverviewStatus>::SharedPtr overview_status_pub_;
        rclcpp::Publisher<iii_drone_interfaces::msg::LocalFrameOrigin>::SharedPtr world_origin_pub_;
        rclcpp::TimerBase::SharedPtr stored_powerline_status_timer_;

        rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr stored_powerline_points_pub_;
        rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr stored_powerline_pose_pub_;
        rclcpp::TimerBase::SharedPtr stored_powerline_points_timer_;

        tf2_ros::Buffer::SharedPtr tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

        rclcpp::Service<iii_drone_interfaces::srv::UpdatePowerlineOverview>::SharedPtr update_powerline_overview_srv_;
        rclcpp::Service<iii_drone_interfaces::srv::GetPowerlineOverview>::SharedPtr get_powerline_overview_srv_;
        rclcpp::Service<iii_drone_interfaces::srv::ClearPowerlineOverview>::SharedPtr clear_powerline_overview_srv_;

        void updatePowerlineOverviewCallback(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<iii_drone_interfaces::srv::UpdatePowerlineOverview::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::UpdatePowerlineOverview::Response> response
        );

        void getPowerlineOverviewCallback(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<iii_drone_interfaces::srv::GetPowerlineOverview::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::GetPowerlineOverview::Response> response
        );

        void clearPowerlineOverviewCallback(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<iii_drone_interfaces::srv::ClearPowerlineOverview::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::ClearPowerlineOverview::Response> response
        );

        /** The stored overview in the current world frame, or the reason it is not available. */
        struct ProjectedOverview {
            bool stored = false;
            std::optional<iii_drone_interfaces::msg::Powerline> powerline;
            std::optional<overview_gnss::Origin> origin;
            overview_gnss::CaptureMetadata metadata;
            std::string source;
            std::string reason;
        };
        ProjectedOverview projectStoredOverview() const;

        /** Validate, persist durably, then (only then) replace the stored overview. */
        bool commitCapture(
            const iii_drone_interfaces::msg::Powerline & world_powerline,
            const overview_gnss::Origin & origin,
            const overview_gnss::GnssQuality & quality,
            const std::string & flight_id,
            overview_gnss::CaptureMetadata & metadata,
            std::string & error
        );

        void loadPersistedOverview();
        void publishWorldOrigin();

    };

} // namespace powerline_overview_provider_node
} // namespace mission
} // namespace iii_drone


/*****************************************************************************/
// Main
/*****************************************************************************/

int main(int argc, char ** argv);

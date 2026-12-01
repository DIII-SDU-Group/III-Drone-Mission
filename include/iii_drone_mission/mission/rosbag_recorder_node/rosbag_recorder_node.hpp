#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

/*****************************************************************************/
// PX4:

#include <px4_msgs/msg/vehicle_land_detected.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/msg/custom_operation_mode_status.hpp>
#include <iii_drone_interfaces/msg/mission_mode_status.hpp>
#include <iii_drone_interfaces/srv/get_rosbag_recording_status.hpp>

/*****************************************************************************/
// III-Drone-Mission:

#include <iii_drone_mission/mission/rosbag_recorder_node/flight_recorder_policy.hpp>
#include <iii_drone_mission/mission/rosbag_recorder_node/recording_layout.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace mission {
namespace rosbag_recorder_node {

    /**
     * The flight recorder: records every flight by itself while III runs,
     * one `ros2 bag record` subprocess per segment (manual flight, custom
     * operation or mission; see flight_recorder_policy.hpp). Nothing outside
     * starts or stops recordings; the recording_status service reports them.
     */
    class RosbagRecorderNode : public rclcpp_lifecycle::LifecycleNode {
    public:
        RosbagRecorderNode(
            std::string node_name = "rosbag_recorder",
            std::string node_namespace = "/mission/rosbag_recorder",
            const rclcpp::NodeOptions & options = rclcpp::NodeOptions()
        );

        ~RosbagRecorderNode();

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
        using SteadyClock = std::chrono::steady_clock;

        // One ros2 bag process and the segment.yaml that describes it.
        struct Recording {
            pid_t pid = -1;
            std::string id;
            std::filesystem::path output_dir;
            std::filesystem::path log_dir;
            SegmentRecord record;
            SteadyClock::time_point started{};
            bool segment_yaml_written = false;
            // Closing: when to escalate SIGINT -> SIGTERM -> SIGKILL.
            SteadyClock::time_point stop_deadline{};
            int stop_signals_sent = 0;
        };

        rclcpp::Service<iii_drone_interfaces::srv::GetRosbagRecordingStatus>::SharedPtr recording_status_srv_;
        rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_detected_sub_;
        rclcpp::Subscription<iii_drone_interfaces::msg::MissionModeStatus>::SharedPtr mission_status_sub_;
        rclcpp::Subscription<iii_drone_interfaces::msg::CustomOperationModeStatus>::SharedPtr custom_operation_status_sub_;
        rclcpp::TimerBase::SharedPtr evaluation_timer_;

        // The per-profile flight data tree; this profile's recordings go to
        // rosbags_root_ = <flight_data_root_>/<profile>/rosbags.
        std::filesystem::path flight_data_root_;
        std::filesystem::path rosbags_root_;
        std::filesystem::path log_root_;
        double default_stop_timeout_sec_ = 10.0;
        // Recordings beyond the newest retention_max_bytes are removed at
        // configure and after each closed recording (0 keeps everything).
        std::uint64_t retention_max_bytes_ = 10'000'000'000ULL;
        // Image types left out of every all-topics recording.
        std::vector<std::string> exclude_topic_types_;
        // MCAP storage preset (compression) and file split interval (0: one file).
        std::string storage_preset_profile_;
        int64_t max_bag_duration_s_ = 0;
        std::string profile_;
        // The runtime session (Supervision's III_SESSION_ID / III_SESSION_DIR):
        // segment.yaml names it and each new flight is listed in its flights.txt.
        RuntimeSession session_;
        // Set when the runtime profile is not resolved (recording to unknown/).
        std::string profile_error_;
        RecordingManifest manifest_;
        // Mission overlays (recording_topics) per catalog id.
        std::map<std::string, std::vector<std::string>> mission_overlays_;

        // Inputs, written by the subscriptions.
        std::mutex inputs_mutex_;
        LandedDebouncer landed_debouncer_;
        std::optional<bool> mission_active_;
        std::string mission_id_;
        SteadyClock::time_point mission_status_received_{};
        std::optional<bool> custom_operation_active_;
        SteadyClock::time_point custom_operation_status_received_{};

        // Recorder state, owned by the evaluation and the lifecycle callbacks.
        std::mutex state_mutex_;
        std::string current_segment_;
        std::string flight_id_;
        std::optional<Recording> active_;
        std::vector<Recording> closing_;
        SteadyClock::time_point activated_at_{};
        bool started_since_activation_ = false;
        unsigned consecutive_failures_ = 0;
        std::optional<SteadyClock::time_point> restart_at_;
        std::string last_error_;

        RecorderInputs currentInputs();
        void evaluate();
        bool startSegment(const std::string & segment, const std::string & start_reason);
        void closeRecording(Recording recording, const std::string & end_reason);
        void checkActiveRecording();
        void reapClosingRecordings(bool blocking);
        void stopAll(const std::string & end_reason);
        void writeSegmentYaml(Recording & recording);
        std::vector<std::string> missionOverlay(const std::string & catalog_id);
        void applyRetention(const char * when);
        void loadManifest();

        void recordingStatusCallback(
            const std::shared_ptr<rmw_request_id_t> request_header,
            const std::shared_ptr<iii_drone_interfaces::srv::GetRosbagRecordingStatus::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::GetRosbagRecordingStatus::Response> response
        );
    };

} // namespace rosbag_recorder_node
} // namespace mission
} // namespace iii_drone

/*****************************************************************************/
// Main
/*****************************************************************************/

int main(int argc, char ** argv);

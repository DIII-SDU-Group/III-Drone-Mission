/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/mission/rosbag_recorder_node/rosbag_recorder_node.hpp>
#include <iii_drone_mission/mission/rosbag_recorder_node/rosbag_qos_overrides.hpp>
#include <iii_drone_mission/mission/rosbag_recorder_node/rosbag_record_arguments.hpp>
#include <iii_drone_mission/mission/rosbag_recorder_node/rosbag_retention.hpp>
#include <iii_drone_mission/mission/mission_catalog.hpp>
#include <iii_drone_mission/mission/mission_specification.hpp>
#include <iii_drone_mission/mission/profile_restrictions.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <fcntl.h>
#include <fstream>
#include <sstream>
#include <sys/types.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <iii_drone_core/utils/multi_threaded_executor.hpp>

using namespace iii_drone::mission::rosbag_recorder_node;

namespace {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

// The inputs refresh at 1 Hz (PX4 land detector) and 2 Hz (mission executor,
// custom operation); older than this they count as unknown.
constexpr auto kStatusStaleAfter = std::chrono::seconds(3);
// A start within this time after activation is the recorder starting (in
// flight, or with a mission already running), not a takeoff.
constexpr auto kRecorderStartWindow = std::chrono::seconds(5);
// A recording that ran this long resets the restart back-off.
constexpr auto kHealthyRecordingDuration = std::chrono::seconds(60);
constexpr auto kEvaluationPeriod = std::chrono::milliseconds(200);

std::vector<std::string> splitCommaList(const std::string & value) {
    std::vector<std::string> items;
    std::stringstream stream(value);
    std::string item;
    while (std::getline(stream, item, ',')) {
        const auto first = item.find_first_not_of(" \t");
        if (first == std::string::npos) {
            continue;
        }
        const auto last = item.find_last_not_of(" \t");
        items.push_back(item.substr(first, last - first + 1));
    }
    return items;
}

void redirectToFile(const char * path, int fd) {
    const int out_fd = ::open(path, O_CREAT | O_WRONLY | O_APPEND, 0644);
    if (out_fd < 0) {
        return;
    }
    ::dup2(out_fd, fd);
    ::close(out_fd);
}

std::uint64_t directorySize(const std::filesystem::path & directory) {
    std::uint64_t size = 0;
    std::error_code error;
    for (auto it = std::filesystem::recursive_directory_iterator(directory, error);
         !error && it != std::filesystem::recursive_directory_iterator();
         it.increment(error)) {
        std::error_code entry_error;
        if (it->is_regular_file(entry_error)) {
            size += it->file_size(entry_error);
        }
    }
    return size;
}

std::string exitDescription(int status) {
    if (WIFEXITED(status)) {
        return "exited with status " + std::to_string(WEXITSTATUS(status));
    }
    if (WIFSIGNALED(status)) {
        return "was killed by signal " + std::to_string(WTERMSIG(status));
    }
    return "ended";
}

} // namespace

/*****************************************************************************/
// Implementation
/*****************************************************************************/

RosbagRecorderNode::RosbagRecorderNode(
    std::string node_name,
    std::string node_namespace,
    const rclcpp::NodeOptions & options
) : rclcpp_lifecycle::LifecycleNode(node_name, node_namespace, options) {
    // The per-profile flight data tree, like the ground computer's: recordings
    // go to <flight_data_root>/<runtime profile>/rosbags.
    declare_parameter<std::string>("flight_data_root", "/home/iii/ws/flight-data");
    // ros2 bag's own output: empty means the runtime session's folder (or /tmp
    // outside a session).
    declare_parameter<std::string>("log_root", "");
    declare_parameter<double>("default_stop_timeout_sec", 10.0);
    declare_parameter<int64_t>("retention_max_bytes", 10'000'000'000LL);
    // Every all-topics recording leaves image streams out (user decision
    // 2026-11-24: record every other topic for the soak analysis; images are
    // too large).
    declare_parameter<std::string>(
        "exclude_topic_types", "sensor_msgs/msg/Image,sensor_msgs/msg/CompressedImage");
    // Unused: the profile's recording manifest carries the topic regex now.
    // Still declared because the tracked parameter sets assign it.
    declare_parameter<std::string>(
        "exclude_regex", "(/compressed|/compressedDepth|/theora|/zstd)$");
    // MCAP chunk compression and hourly files: an all-topics soak recording
    // was 2.2 GB/h uncompressed (zstd shrank it about 5x), and closed hourly
    // files are complete even if the recorder dies.
    declare_parameter<std::string>("storage_preset_profile", "zstd_fast");
    declare_parameter<int64_t>("max_bag_duration_s", 3600);
    declare_parameter<std::string>(iii_drone::mission::kRuntimeProfileParameter, "");

    RCLCPP_INFO(get_logger(), "RosbagRecorderNode::RosbagRecorderNode()");
}

RosbagRecorderNode::~RosbagRecorderNode() {
    stopAll("recorder_stopped");
}

CallbackReturn RosbagRecorderNode::on_configure(const rclcpp_lifecycle::State & state) {
    RCLCPP_INFO(get_logger(), "RosbagRecorderNode::on_configure()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_configure(state);
    if (ret != CallbackReturn::SUCCESS) {
        return ret;
    }

    flight_data_root_ = get_parameter("flight_data_root").as_string();
    log_root_ = get_parameter("log_root").as_string();
    default_stop_timeout_sec_ = get_parameter("default_stop_timeout_sec").as_double();
    retention_max_bytes_ = static_cast<std::uint64_t>(
        std::max<int64_t>(0, get_parameter("retention_max_bytes").as_int()));
    exclude_topic_types_ = splitCommaList(get_parameter("exclude_topic_types").as_string());
    storage_preset_profile_ = get_parameter("storage_preset_profile").as_string();
    max_bag_duration_s_ = std::max<int64_t>(0, get_parameter("max_bag_duration_s").as_int());
    profile_ = iii_drone::mission::ResolveRuntimeProfile(
        get_parameter(iii_drone::mission::kRuntimeProfileParameter).as_string());
    // Never configured by hand: the profile directory is the runtime profile.
    rosbags_root_ = profileRosbagsDirectory(flight_data_root_, profile_);
    session_ = runtimeSessionFromEnvironment();
    if (!session_.id.empty()) {
        RCLCPP_INFO(get_logger(), "Runtime session: %s (%s)", session_.id.c_str(), session_.directory.c_str());
    }
    if (log_root_.empty()) {
        log_root_ = session_.directory.empty()
            ? std::filesystem::path("/tmp/iii_drone/rosbag_recorder/logs")
            : session_.directory / "rosbag_recorder" / "ros2_bag";
    }
    profile_error_.clear();
    if (profile_.empty()) {
        // Record regardless: a flight is never lost to a missing profile.
        profile_error_ = std::string("runtime profile unknown (") +
            iii_drone::mission::kRuntimeProfileParameter + " and " +
            iii_drone::mission::kRuntimeProfileEnvironment + " unset); recording to " +
            rosbags_root_.string();
        RCLCPP_ERROR(get_logger(), "Flight recording: %s", profile_error_.c_str());
    }
    RCLCPP_INFO(get_logger(), "Flight recordings: %s", rosbags_root_.c_str());
    loadManifest();
    mission_overlays_.clear();

    try {
        std::filesystem::create_directories(rosbags_root_);
        std::filesystem::create_directories(log_root_);
    } catch (const std::filesystem::filesystem_error & e) {
        RCLCPP_ERROR(
            get_logger(),
            "RosbagRecorderNode::on_configure(): Failed to create recorder directories: %s",
            e.what()
        );
        return CallbackReturn::FAILURE;
    }

    applyRetention("configure");

    // Subscribed from configure on, so activation already knows the vehicle.
    land_detected_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
        "/fmu/out/vehicle_land_detected",
        rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::VehicleLandDetected::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(inputs_mutex_);
            landed_debouncer_.update(msg->landed, SteadyClock::now());
        }
    );
    mission_status_sub_ = create_subscription<iii_drone_interfaces::msg::MissionModeStatus>(
        "/mission/status",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](const iii_drone_interfaces::msg::MissionModeStatus::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(inputs_mutex_);
            mission_active_ = msg->mission_active;
            mission_id_ = msg->active_catalog_id;
            mission_status_received_ = SteadyClock::now();
        }
    );
    custom_operation_status_sub_ = create_subscription<iii_drone_interfaces::msg::CustomOperationModeStatus>(
        "/mission/custom_operation/mode_status",
        rclcpp::QoS(1).best_effort().transient_local(),
        [this](const iii_drone_interfaces::msg::CustomOperationModeStatus::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(inputs_mutex_);
            custom_operation_active_ = msg->operation_active;
            custom_operation_status_received_ = SteadyClock::now();
        }
    );

    return CallbackReturn::SUCCESS;
}

CallbackReturn RosbagRecorderNode::on_cleanup(const rclcpp_lifecycle::State & state) {
    RCLCPP_INFO(get_logger(), "RosbagRecorderNode::on_cleanup()");

    stopAll("recorder_stopped");
    evaluation_timer_.reset();
    recording_status_srv_.reset();
    land_detected_sub_.reset();
    mission_status_sub_.reset();
    custom_operation_status_sub_.reset();

    return rclcpp_lifecycle::LifecycleNode::on_cleanup(state);
}

CallbackReturn RosbagRecorderNode::on_activate(const rclcpp_lifecycle::State & state) {
    RCLCPP_INFO(get_logger(), "RosbagRecorderNode::on_activate()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_activate(state);
    if (ret != CallbackReturn::SUCCESS) {
        return ret;
    }

    recording_status_srv_ = create_service<iii_drone_interfaces::srv::GetRosbagRecordingStatus>(
        "recording_status",
        std::bind(&RosbagRecorderNode::recordingStatusCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3)
    );

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        activated_at_ = SteadyClock::now();
        started_since_activation_ = false;
        consecutive_failures_ = 0;
        restart_at_.reset();
    }
    // At once: a recorder (re)started in flight records without waiting.
    evaluate();
    evaluation_timer_ = create_wall_timer(kEvaluationPeriod, [this]() { evaluate(); });

    return CallbackReturn::SUCCESS;
}

CallbackReturn RosbagRecorderNode::on_deactivate(const rclcpp_lifecycle::State & state) {
    RCLCPP_INFO(get_logger(), "RosbagRecorderNode::on_deactivate()");

    evaluation_timer_.reset();
    stopAll("recorder_stopped");
    recording_status_srv_.reset();

    return rclcpp_lifecycle::LifecycleNode::on_deactivate(state);
}

CallbackReturn RosbagRecorderNode::on_shutdown(const rclcpp_lifecycle::State & state) {
    RCLCPP_INFO(get_logger(), "RosbagRecorderNode::on_shutdown()");

    evaluation_timer_.reset();
    stopAll("recorder_stopped");

    return rclcpp_lifecycle::LifecycleNode::on_shutdown(state);
}

CallbackReturn RosbagRecorderNode::on_error(const rclcpp_lifecycle::State & state) {
    RCLCPP_FATAL(get_logger(), "RosbagRecorderNode::on_error(): Lifecycle transition failed.");

    evaluation_timer_.reset();
    stopAll("recorder_stopped");

    return rclcpp_lifecycle::LifecycleNode::on_error(state);
}

void RosbagRecorderNode::loadManifest() {
    std::filesystem::path path;
    try {
        path = std::filesystem::path(ament_index_cpp::get_package_share_directory("iii_drone_mission"))
            / "config" / "recording" / (profile_ + ".yaml");
        if (profile_.empty() || !std::filesystem::exists(path)) {
            throw std::runtime_error("no recording manifest for profile '" + profile_ + "'");
        }
        manifest_ = loadRecordingManifest(path);
        RCLCPP_INFO(get_logger(), "Recording manifest: %s", path.c_str());
    } catch (const std::exception & error) {
        // Record rather than not at all: every topic but images.
        manifest_ = RecordingManifest{};
        manifest_.all_topics = true;
        manifest_.include_hidden_topics = true;
        manifest_.exclude_regex = "(/compressed|/compressedDepth|/theora|/zstd)$";
        RCLCPP_ERROR(get_logger(), "%s; recording every topic but images", error.what());
    }
}

RecorderInputs RosbagRecorderNode::currentInputs() {
    std::lock_guard<std::mutex> lock(inputs_mutex_);
    const auto now = SteadyClock::now();
    RecorderInputs inputs;
    inputs.airborne = landed_debouncer_.airborne(now);
    if (mission_active_.has_value() && now - mission_status_received_ <= kStatusStaleAfter) {
        inputs.mission_active = mission_active_;
        inputs.mission_id = mission_id_;
    }
    if (custom_operation_active_.has_value() && now - custom_operation_status_received_ <= kStatusStaleAfter) {
        inputs.custom_operation_active = custom_operation_active_;
    }
    return inputs;
}

void RosbagRecorderNode::evaluate() {
    const auto inputs = currentInputs();
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto now = SteadyClock::now();

    checkActiveRecording();
    reapClosingRecordings(false);

    const auto wanted = wantedSegment(inputs, current_segment_);
    if (wanted != current_segment_) {
        const bool recorder_starting = !started_since_activation_ && now - activated_at_ < kRecorderStartWindow;
        const auto previous = current_segment_;
        // The previous segment's bag; none while a restart is pending.
        std::optional<Recording> previous_recording = std::move(active_);
        active_.reset();
        restart_at_.reset();
        consecutive_failures_ = 0;
        if (previous.empty()) {
            flight_id_.clear();
        }
        // Start first, then stop: the hand-over overlaps instead of leaving a gap.
        for (const auto & action : planTransition(previous, wanted, recorder_starting)) {
            if (action.kind == RecorderAction::Kind::Start) {
                startSegment(action.segment, action.reason);
            } else if (previous_recording) {
                closeRecording(std::move(*previous_recording), action.reason);
                previous_recording.reset();
            }
        }
        current_segment_ = wanted;
        if (wanted.empty()) {
            flight_id_.clear();
        }
        RCLCPP_INFO(
            get_logger(), "Flight recording: '%s' -> '%s'",
            previous.empty() ? "none" : previous.c_str(), wanted.empty() ? "none" : wanted.c_str());
    } else if (!current_segment_.empty() && !active_ && restart_at_ && now >= *restart_at_) {
        restart_at_.reset();
        startSegment(current_segment_, "recorder_restarted");
    }

    if (active_ && !active_->segment_yaml_written) {
        std::error_code error;
        if (std::filesystem::is_directory(active_->output_dir, error)) {
            writeSegmentYaml(*active_);
        }
    }
}

bool RosbagRecorderNode::startSegment(const std::string & segment, const std::string & start_reason) {
    const auto now = std::chrono::system_clock::now();
    Recording recording;
    recording.id = recordingId(segment, now, [this](const std::string & id) {
        std::error_code error;
        if (std::filesystem::exists(rosbags_root_ / id, error)) {
            return true;
        }
        if (active_ && active_->id == id) {
            return true;
        }
        return std::any_of(closing_.begin(), closing_.end(), [&id](const Recording & r) { return r.id == id; });
    });
    recording.output_dir = rosbags_root_ / recording.id;
    recording.log_dir = log_root_ / recording.id;
    recording.started = SteadyClock::now();
    if (flight_id_.empty()) {
        flight_id_ = utcLeafName(now);
        if (!appendSessionFlight(session_.directory, flight_id_)) {
            RCLCPP_WARN(
                get_logger(), "Could not list flight %s in %s",
                flight_id_.c_str(), (session_.directory / kSessionFlightsFile).c_str());
        }
    }
    started_since_activation_ = true;

    auto & record = recording.record;
    record.segment = segment;
    record.mission_id = isMissionSegment(segment) ? segment : "";
    record.flight_id = flight_id_;
    record.session_id = session_.id;
    record.started_at = utcIso8601(now);
    record.start_reason = start_reason;
    record.profile = profile_;
    record.selection = selectTopics(
        manifest_, isMissionSegment(segment) ? missionOverlay(segment) : std::vector<std::string>{},
        exclude_topic_types_);

    const auto fail = [this](const std::string & message) {
        last_error_ = message;
        ++consecutive_failures_;
        restart_at_ = SteadyClock::now() + restartBackoff(consecutive_failures_);
        RCLCPP_ERROR(get_logger(), "Flight recording: %s", message.c_str());
        return false;
    };

    try {
        // ros2 bag creates the leaf itself and refuses an existing one.
        std::filesystem::create_directories(recording.output_dir.parent_path());
        std::filesystem::create_directories(recording.log_dir);
    } catch (const std::filesystem::filesystem_error & e) {
        return fail(std::string("failed to create recording directories: ") + e.what());
    }

    const auto & selection = record.selection;
    std::vector<std::string> args = {"ros2", "bag", "record"};
    const auto topic_args = topicSelectionArguments(
        selection.all_topics, selection.topics, selection.exclude_topic_types, selection.exclude_regex);
    args.insert(args.end(), topic_args.begin(), topic_args.end());
    if (!storage_preset_profile_.empty() && storage_preset_profile_ != "none") {
        args.push_back("--storage-preset-profile");
        args.push_back(storage_preset_profile_);
    }
    if (max_bag_duration_s_ > 0) {
        args.push_back("--max-bag-duration");
        args.push_back(std::to_string(max_bag_duration_s_));
    }
    if (manifest_.include_hidden_topics) {
        args.push_back("--include-hidden-topics");
    }
    const auto qos_overrides = px4InputQosOverridesYaml(selection.topics, selection.all_topics);
    if (!qos_overrides.empty()) {
        const auto overrides_path = recording.log_dir / "qos_overrides.yaml";
        std::ofstream overrides(overrides_path);
        overrides << qos_overrides;
        if (overrides.good()) {
            args.push_back("--qos-profile-overrides-path");
            args.push_back(overrides_path.string());
        } else {
            RCLCPP_WARN(get_logger(),
                "Could not write rosbag QoS overrides to %s; PX4 input topics may miss publishers",
                overrides_path.c_str());
        }
    }
    args.push_back("-o");
    args.push_back(recording.output_dir.string());

    // Everything the child needs is prepared before fork: it only execs.
    std::vector<char *> argv;
    argv.reserve(args.size() + 1);
    for (auto & arg : args) {
        argv.push_back(arg.data());
    }
    argv.push_back(nullptr);
    const auto stdout_path = (recording.log_dir / "stdout.log").string();
    const auto stderr_path = (recording.log_dir / "stderr.log").string();

    const pid_t pid = ::fork();
    if (pid < 0) {
        return fail("fork failed for segment " + segment);
    }
    if (pid == 0) {
        // Own process group: stopping signals ros2 and its recorder child.
        ::setsid();
        redirectToFile(stdout_path.c_str(), STDOUT_FILENO);
        redirectToFile(stderr_path.c_str(), STDERR_FILENO);
        ::execvp(argv[0], argv.data());
        _exit(127);
    }
    recording.pid = pid;

    RCLCPP_INFO(
        get_logger(),
        "Recording segment '%s' (%s) to %s (pid=%d)",
        segment.c_str(), start_reason.c_str(), recording.output_dir.c_str(), pid);
    active_ = std::move(recording);
    return true;
}

void RosbagRecorderNode::closeRecording(Recording recording, const std::string & end_reason) {
    recording.record.ended_at = utcIso8601(std::chrono::system_clock::now());
    recording.record.end_reason = end_reason;
    if (recording.pid > 0) {
        ::kill(-recording.pid, SIGINT);
    }
    recording.stop_signals_sent = 1;
    recording.stop_deadline = SteadyClock::now() + std::chrono::milliseconds(
        static_cast<int64_t>(default_stop_timeout_sec_ * 1000.0));
    RCLCPP_INFO(get_logger(), "Closing segment '%s' (%s)", recording.id.c_str(), end_reason.c_str());
    closing_.push_back(std::move(recording));
}

void RosbagRecorderNode::checkActiveRecording() {
    if (!active_ || active_->pid <= 0) {
        return;
    }
    int status = 0;
    if (::waitpid(active_->pid, &status, WNOHANG) != active_->pid) {
        return;
    }
    auto recording = std::move(*active_);
    active_.reset();
    recording.pid = -1;
    recording.record.ended_at = utcIso8601(std::chrono::system_clock::now());
    recording.record.end_reason = "process_died";
    writeSegmentYaml(recording);

    const bool was_healthy = SteadyClock::now() - recording.started >= kHealthyRecordingDuration;
    consecutive_failures_ = was_healthy ? 1 : consecutive_failures_ + 1;
    const auto delay = restartBackoff(consecutive_failures_);
    restart_at_ = SteadyClock::now() + delay;
    last_error_ = "ros2 bag " + exitDescription(status) + " while recording " + recording.id +
        " (see " + (recording.log_dir / "stderr.log").string() + ")";
    RCLCPP_ERROR(
        get_logger(), "Flight recording: %s; restarting in %lld s",
        last_error_.c_str(), static_cast<long long>(delay.count()));
}

void RosbagRecorderNode::reapClosingRecordings(bool blocking) {
    bool closed_any = false;
    while (!closing_.empty()) {
        const auto now = SteadyClock::now();
        for (auto it = closing_.begin(); it != closing_.end();) {
            int status = 0;
            const bool exited = it->pid <= 0 || ::waitpid(it->pid, &status, WNOHANG) == it->pid;
            if (exited) {
                writeSegmentYaml(*it);
                RCLCPP_INFO(get_logger(), "Closed segment '%s'", it->id.c_str());
                it = closing_.erase(it);
                closed_any = true;
                continue;
            }
            if (now >= it->stop_deadline) {
                // SIGINT lets ros2 bag finalize the bag; escalate if it hangs.
                if (it->stop_signals_sent == 1) {
                    ::kill(-it->pid, SIGTERM);
                    it->stop_deadline = now + std::chrono::seconds(2);
                } else {
                    ::kill(-it->pid, SIGKILL);
                    ::waitpid(it->pid, &status, 0);
                    it->pid = -1;
                }
                ++it->stop_signals_sent;
            }
            ++it;
        }
        if (!blocking) {
            break;
        }
        if (!closing_.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    if (closed_any) {
        applyRetention("recording closed");
    }
}

void RosbagRecorderNode::stopAll(const std::string & end_reason) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    checkActiveRecording();
    if (active_) {
        auto recording = std::move(*active_);
        active_.reset();
        closeRecording(std::move(recording), end_reason);
    }
    reapClosingRecordings(true);
    current_segment_.clear();
    flight_id_.clear();
    restart_at_.reset();
}

void RosbagRecorderNode::writeSegmentYaml(Recording & recording) {
    std::error_code error;
    if (!std::filesystem::is_directory(recording.output_dir, error)) {
        // ros2 bag never created it: there is no recording to describe.
        return;
    }
    const auto path = recording.output_dir / "segment.yaml";
    const auto temporary = recording.output_dir / ".segment.yaml.tmp";
    {
        std::ofstream out(temporary);
        out << segmentYaml(recording.record);
        if (!out.good()) {
            RCLCPP_WARN(get_logger(), "Could not write %s", temporary.c_str());
            return;
        }
    }
    std::filesystem::rename(temporary, path, error);
    if (error) {
        RCLCPP_WARN(get_logger(), "Could not write %s: %s", path.c_str(), error.message().c_str());
        return;
    }
    recording.segment_yaml_written = true;
}

std::vector<std::string> RosbagRecorderNode::missionOverlay(const std::string & catalog_id) {
    if (const auto it = mission_overlays_.find(catalog_id); it != mission_overlays_.end()) {
        return it->second;
    }
    try {
        const auto catalog = iii_drone::mission::MissionCatalog::LoadInstalled();
        const iii_drone::mission::MissionSpecification specification(
            catalog, catalog->entry(catalog_id), nullptr);
        return mission_overlays_[catalog_id] = specification.recording_topics();
    } catch (const std::exception & error) {
        // Not cached: a mission installed later is found on its next run.
        RCLCPP_WARN(
            get_logger(), "No recording topics of mission '%s' (%s); recording the manifest topics",
            catalog_id.c_str(), error.what());
        return {};
    }
}

void RosbagRecorderNode::applyRetention(const char * when) {
    if (retention_max_bytes_ == 0) {
        return;
    }
    std::vector<std::filesystem::path> keep;
    if (active_) {
        keep.push_back(active_->output_dir);
    }
    for (const auto & recording : closing_) {
        keep.push_back(recording.output_dir);
    }
    // This profile's recordings only: other profiles' trees are never pruned.
    const auto result = pruneRecordings(rosbags_root_, retention_max_bytes_, keep);
    if (result.removed > 0) {
        RCLCPP_INFO(
            get_logger(),
            "RosbagRecorderNode: removed %zu recording(s) (%.2f GB) beyond the newest %.2f GB (%s); %.2f GB kept",
            result.removed,
            static_cast<double>(result.removed_bytes) / 1e9,
            static_cast<double>(retention_max_bytes_) / 1e9,
            when,
            static_cast<double>(result.kept_bytes) / 1e9);
    }
}

void RosbagRecorderNode::recordingStatusCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<iii_drone_interfaces::srv::GetRosbagRecordingStatus::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::GetRosbagRecordingStatus::Response> response
) {
    (void)request_header;
    (void)request;

    const auto inputs = currentInputs();
    response->airborne = inputs.airborne.value_or(false);
    response->mission_active = inputs.mission_active.value_or(false);
    response->mission_id = inputs.mission_active.value_or(false) ? inputs.mission_id : "";
    response->custom_operation_active = inputs.custom_operation_active.value_or(false);

    std::lock_guard<std::mutex> lock(state_mutex_);
    checkActiveRecording();
    response->recording = active_.has_value();
    response->segment = current_segment_;
    // The profile's rosbags directory; recording_id is relative to it.
    response->artifact_root = rosbags_root_.string();
    response->flight_id = flight_id_;
    if (active_) {
        const auto & record = active_->record;
        response->recording_id = active_->id;
        response->output_dir = active_->output_dir.string();
        response->pid = static_cast<std::uint32_t>(active_->pid);
        response->started_at = record.started_at;
        response->start_reason = record.start_reason;
        response->topics = record.selection.all_topics
            ? std::vector<std::string>{"all"}
            : record.selection.topics;
        response->size_bytes = directorySize(active_->output_dir);
    }
    std::error_code error;
    const auto space = std::filesystem::space(rosbags_root_, error);
    response->free_space_bytes = error ? 0 : space.available;
    const auto report = [&response](const std::string & message) {
        if (!message.empty()) {
            response->error += (response->error.empty() ? "" : "; ") + message;
        }
    };
    report(profile_error_);
    report(last_error_);
    if (error) {
        report("failed to query rosbag free space: " + error.message());
    }
    if (active_) {
        response->message = "recording segment " + current_segment_;
    } else if (!current_segment_.empty()) {
        response->message = "restarting the recording of segment " + current_segment_;
    } else {
        response->message = "no flight to record";
    }
}

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);

    iii_drone::utils::MultiThreadedExecutor executor;
    auto node = std::make_shared<RosbagRecorderNode>();

    executor.add_node(node->get_node_base_interface());

    try {
        executor.spin();
    } catch (const std::exception & e) {
        RCLCPP_FATAL(node->get_logger(), "RosbagRecorderNode main loop failed: %s", e.what());
        node.reset();
    }

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }

    return 0;
}

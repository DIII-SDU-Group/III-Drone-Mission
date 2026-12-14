/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/powerline_estimate_gate.hpp>
#include <iii_drone_mission/mission/powerline_overview_provider_node/powerline_overview_provider_node.hpp>
#include <iii_drone_mission/mission/profile_restrictions.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <sstream>
#include <limits>
#include <optional>
#include <iii_drone_core/utils/multi_threaded_executor.hpp>

using namespace iii_drone::mission::powerline_overview_provider_node;
using namespace iii_drone::adapters;
using namespace iii_drone::types;
using namespace iii_drone::math;
namespace overview_gnss = iii_drone::mission::overview_gnss;

namespace {
constexpr std::size_t kRequiredStablePowerlineOverviewSamples = 5;
constexpr double kMaxStableLinePositionDeltaM = 0.30;

bool isOverviewStableAgainstPrevious(
    const PowerlineAdapter & previous,
    const PowerlineAdapter & current,
    double & max_delta
) {
    max_delta = 0.0;
    std::vector<SingleLineAdapter> current_visible_lines = current.GetVisibleLineAdapters();

    for (const SingleLineAdapter & current_line : current_visible_lines) {
        if (!previous.HasLine(current_line.id())) {
            return false;
        }

        const SingleLineAdapter previous_line = previous.GetLine(current_line.id());
        const double delta = (current_line.position() - previous_line.position()).norm();
        max_delta = std::max(max_delta, delta);

        if (delta > kMaxStableLinePositionDeltaM) {
            return false;
        }
    }

    return true;
}

std::int64_t utcNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()
    ).count();
}
}

/*****************************************************************************/
// Implementation
/*****************************************************************************/

PowerlineOverviewProviderNode::PowerlineOverviewProviderNode(
    std::string node_name,
    std::string node_namespace,
    const rclcpp::NodeOptions & options
) : rclcpp_lifecycle::LifecycleNode(node_name, node_namespace, options)
{
    declare_parameter<std::string>(iii_drone::mission::kRuntimeProfileParameter, "");
    // Empty: overviews/<profile>/powerline_overview.yaml under CONFIG_BASE_DIR.
    declare_parameter<std::string>("gnss_persistence_path", "");

    auto set_logger_level = [this](int severity) {
        const rcutils_ret_t ret = rcutils_logging_set_logger_level(this->get_logger().get_name(), severity);
        if (ret != RCUTILS_RET_OK) {
            RCLCPP_WARN(this->get_logger(), "Failed to set logger level, rcutils_ret_t=%d", static_cast<int>(ret));
        }
    };

	const char * log_level_env = std::getenv("POWERLINE_OVERVIEW_PROVIDER_LOG_LEVEL");
	std::string log_level = log_level_env == nullptr ? "" : log_level_env;

	if (log_level != "") {

		// Convert to upper case:
		std::transform(
			log_level.begin(),
			log_level.end(),
			log_level.begin(),
			[](unsigned char c){ return std::toupper(c); }
		);

		if (log_level == "DEBUG") {
			set_logger_level(RCUTILS_LOG_SEVERITY_DEBUG);
		} else if (log_level == "INFO") {
			set_logger_level(RCUTILS_LOG_SEVERITY_INFO);
		} else if (log_level == "WARN") {
			set_logger_level(RCUTILS_LOG_SEVERITY_WARN);
		} else if (log_level == "ERROR") {
			set_logger_level(RCUTILS_LOG_SEVERITY_ERROR);
		} else if (log_level == "FATAL") {
			set_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
		}

	}

    capture_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    stored_powerline_points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "stored_powerline_points",
        10
    );

    stored_powerline_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        "stored_powerline_pose",
        10
    );

    stored_powerline_status_pub_ = create_publisher<iii_drone_interfaces::msg::StringStamped>(
        "stored_powerline_status",
        10
    );
    overview_status_pub_ = create_publisher<iii_drone_interfaces::msg::PowerlineOverviewStatus>(
        "overview_status",
        10
    );
    // Not a lifecycle publisher: the mission's origin check needs the current
    // origin whatever this node's state.
    world_origin_pub_ = rclcpp::create_publisher<iii_drone_interfaces::msg::LocalFrameOrigin>(
        *this,
        "world_origin",
        rclcpp::QoS(1).reliable().transient_local()
    );

    stored_powerline_status_timer_ = create_wall_timer(
        std::chrono::seconds(1),
        [this]() -> void {
            publishWorldOrigin();

            const ProjectedOverview projected = projectStoredOverview();

            iii_drone_interfaces::msg::StringStamped status_msg;
            status_msg.stamp = rclcpp::Clock().now();
            if (projected.powerline.has_value()) {
                status_msg.data = "Powerline stored";
            } else if (projected.stored) {
                status_msg.data = "Powerline overview not placeable (stored in GNSS): " + projected.reason;
            } else {
                status_msg.data = "No powerline stored";
            }
            if (stored_powerline_status_pub_->is_activated()) stored_powerline_status_pub_->publish(status_msg);

            iii_drone_interfaces::msg::PowerlineOverviewStatus overview_status;
            overview_status.stamp = status_msg.stamp;
            overview_status.profile = profile_;
            overview_status.valid = projected.powerline.has_value();
            overview_status.overview_in_frame = projected.powerline.has_value();
            overview_status.overview_gnss_only = projected.stored && !projected.powerline.has_value();
            overview_status.overview_source = projected.source;
            {
                std::lock_guard<std::mutex> lock(overview_mutex_);
                overview_status.persistence_file_present = persistence_file_present_;
            }
            overview_status.world_origin = overview_gnss::originToMsg(projected.origin);
            if (projected.stored) {
                overview_status.capture = overview_gnss::metadataToMsg(projected.metadata);
            }
            if (projected.powerline.has_value()) {
                overview_status.overview = *projected.powerline;
                overview_status.line_count = static_cast<uint32_t>(projected.powerline->lines.size());
            } else {
                overview_status.degraded_reason = projected.reason;
            }
            if (overview_status_pub_->is_activated()) overview_status_pub_->publish(overview_status);
        }
    );

}

void PowerlineOverviewProviderNode::stopSensorIngress()
{
    if (!sensor_executor_) {
        return;
    }
    sensor_thread_->Stop();
    sensor_thread_.reset();
    sensor_executor_->remove_callback_group(sensor_callback_group_);
    sensor_executor_.reset();
}

PowerlineOverviewProviderNode::~PowerlineOverviewProviderNode()
{
    stopSensorIngress();

}

void PowerlineOverviewProviderNode::publishWorldOrigin()
{
    std::string reason;
    const auto origin = px4_frame_.currentOrigin(std::chrono::steady_clock::now(), reason);
    world_origin_pub_->publish(overview_gnss::originToMsg(origin));
}

void PowerlineOverviewProviderNode::loadPersistedOverview()
{
    const auto loaded = overview_gnss::loadPowerlineOverview(persistence_path_, profile_);
    // A pre-v3 file at the old shared location is never read: it is moved to
    // overviews/retired/ (so this is said once). It matters only when the
    // profile has no usable overview of its own (field 2026-12-14: a WARN
    // with "capture again" at every start next to a valid overview).
    const auto legacy = overview_gnss::retireLegacyOverview(overview_gnss::kPowerlineOverviewFileName);
    std::string note;
    if (legacy.found && loaded.overview.has_value()) {
        RCLCPP_INFO(
            get_logger(),
            "PowerlineOverviewProviderNode: %s is ignored; the profile's overview captured %s is used",
            overview_gnss::describeLegacyOverview(legacy).c_str(),
            overview_gnss::formatUtc(loaded.overview->metadata.captured_at_unix_ns).c_str()
        );
    } else if (legacy.found) {
        note = "an overview in the pre-v3 format at " + legacy.legacy.string() + " is ignored ("
            + (legacy.retired.empty() ? legacy.error : "moved to " + legacy.retired.string())
            + "; it has no capture time, profile or GNSS quality): capture the overview again";
        RCLCPP_WARN(get_logger(), "PowerlineOverviewProviderNode: %s", note.c_str());
    }

    std::lock_guard<std::mutex> lock(overview_mutex_);
    stored_ = loaded.overview;
    persistence_file_present_ = loaded.file_present;
    if (loaded.overview.has_value()) {
        overview_source_ = loaded.from_backup ? "loaded_from_backup" : "loaded_from_disk";
        if (loaded.from_backup) {
            RCLCPP_WARN(
                get_logger(),
                "PowerlineOverviewProviderNode: %s; recovered the previous overview from its backup (captured %s)",
                loaded.error.c_str(),
                overview_gnss::formatUtc(loaded.overview->metadata.captured_at_unix_ns).c_str()
            );
        } else {
            RCLCPP_INFO(
                get_logger(),
                "PowerlineOverviewProviderNode: loaded the powerline overview captured %s from %s",
                overview_gnss::formatUtc(loaded.overview->metadata.captured_at_unix_ns).c_str(),
                persistence_path_.string().c_str()
            );
        }
        load_note_.clear();
    } else {
        overview_source_ = "none";
        load_note_ = loaded.error;
        if (!loaded.error.empty()) {
            RCLCPP_ERROR(
                get_logger(),
                "PowerlineOverviewProviderNode: the stored powerline overview is not usable: %s",
                loaded.error.c_str()
            );
        }
        if (!note.empty()) {
            load_note_ += (load_note_.empty() ? "" : "; ") + note;
        }
    }
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PowerlineOverviewProviderNode::on_configure(
    const rclcpp_lifecycle::State & state
)
{
    RCLCPP_INFO(get_logger(), "PowerlineOverviewProviderNode::on_configure()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_configure(state);

    if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS)
    {
        return ret;
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    profile_ = iii_drone::mission::ResolveRuntimeProfile(
        get_parameter(iii_drone::mission::kRuntimeProfileParameter).as_string()
    );
    const std::string configured_path = get_parameter("gnss_persistence_path").as_string();
    persistence_path_ = configured_path.empty()
        ? overview_gnss::overviewDirectory(profile_) / overview_gnss::kPowerlineOverviewFileName
        : std::filesystem::path(configured_path);
    RCLCPP_INFO(
        get_logger(),
        "PowerlineOverviewProviderNode: profile '%s', overview file %s",
        profile_.c_str(),
        persistence_path_.string().c_str()
    );
    loadPersistedOverview();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PowerlineOverviewProviderNode::on_cleanup(
    const rclcpp_lifecycle::State & state
)
{
    RCLCPP_INFO(get_logger(), "PowerlineOverviewProviderNode::on_cleanup()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_cleanup(state);

    if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS)
    {
        return ret;
    }

    // The listener's spin thread writes into the buffer: stop it first.
    tf_listener_.reset();
    tf_buffer_.reset();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PowerlineOverviewProviderNode::on_activate(
    const rclcpp_lifecycle::State & state
)
{
    RCLCPP_INFO(get_logger(), "PowerlineOverviewProviderNode::on_activate()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_activate(state);

    if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS)
    {
        return ret;
    }

    sensor_callback_group_ = create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive, false);
    auto sub_options = rclcpp::SubscriptionOptions();
    sub_options.callback_group = sensor_callback_group_;

    powerline_sub_ = create_subscription<iii_drone_interfaces::msg::Powerline>(
        "/perception/pl_mapper/powerline",
        10,
        [this](const iii_drone_interfaces::msg::Powerline::SharedPtr msg) -> void
        {
            latest_powerline_.Store(*msg);
        },
        sub_options
    );

    px4_origin_seen_ = false;
    vehicle_local_position_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        "/fmu/out/vehicle_local_position",
        rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) -> void
        {
            if (px4_frame_.onLocalPosition(*msg, std::chrono::steady_clock::now())) {
                std::string reason;
                const auto origin = px4_frame_.currentOrigin(std::chrono::steady_clock::now(), reason);
                const std::string described = origin.has_value() ? origin->describe() : reason;
                if (!px4_origin_seen_) {
                    px4_origin_seen_ = true;
                    RCLCPP_INFO(  // log: edge px4_origin_seen_
                        get_logger(), "PowerlineOverviewProviderNode: PX4 origin %s; the stored overview is projected into it on every read", described.c_str());
                } else {
                    RCLCPP_WARN(  // log: edge (the PX4 origin changed)
                        get_logger(), "PowerlineOverviewProviderNode: PX4 origin changed to %s; the stored overview is projected into it on every read", described.c_str());
                }
                world_origin_pub_->publish(overview_gnss::originToMsg(origin));
            }
        },
        sub_options
    );

    vehicle_gps_position_sub_ = create_subscription<px4_msgs::msg::SensorGps>(
        "/fmu/out/vehicle_gps_position",
        rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::SensorGps::SharedPtr msg) -> void
        {
            px4_frame_.onGps(*msg, std::chrono::steady_clock::now());
        },
        sub_options
    );
    sensor_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    sensor_executor_->add_callback_group(sensor_callback_group_, get_node_base_interface());
    sensor_thread_ = std::make_unique<iii_drone::utils::ExecutorThread>(
        get_logger(), "PowerlineOverviewProviderNode", "sensor ingress");
    sensor_thread_->Start(sensor_executor_);

    update_powerline_overview_srv_ = create_service<iii_drone_interfaces::srv::UpdatePowerlineOverview>(
        "update_powerline_overview",
        std::bind(&PowerlineOverviewProviderNode::updatePowerlineOverviewCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3),
        rclcpp::ServicesQoS(),
        capture_cb_group_
    );

    get_powerline_overview_srv_ = create_service<iii_drone_interfaces::srv::GetPowerlineOverview>(
        "get_powerline_overview",
        std::bind(&PowerlineOverviewProviderNode::getPowerlineOverviewCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3)
    );

    clear_powerline_overview_srv_ = create_service<iii_drone_interfaces::srv::ClearPowerlineOverview>(
        "clear_powerline_overview",
        std::bind(&PowerlineOverviewProviderNode::clearPowerlineOverviewCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3)
    );

    stored_powerline_points_timer_ = create_wall_timer(
        std::chrono::seconds(1),
        [this]() -> void {

            const ProjectedOverview projected = projectStoredOverview();
            if (!projected.powerline.has_value()) {
                return;
            }

            PowerlineAdapter stored_pl_adapter(*projected.powerline);

            PointCloudAdapter pc_adapter(
                rclcpp::Clock().now(),
                "world",
                stored_pl_adapter.GetPoints()
            );

            sensor_msgs::msg::PointCloud2 stored_pl_points_msg = pc_adapter.ToMsg();

            if (stored_powerline_points_pub_->is_activated()) stored_powerline_points_pub_->publish(stored_pl_points_msg);

            plane_t proj_plane = stored_pl_adapter.projection_plane();
            vector_t pl_dir = proj_plane.normal;

            // Find yaw angle between pl_dir (xy) and 0,0:
            double yaw = atan2(pl_dir.y(), pl_dir.x());

            euler_angles_t euler_angles(0.0, 0.0, yaw);
            quaternion_t quaternion = eulToQuat(euler_angles);
            pose_t pl_pose;
            pl_pose.orientation = quaternion;
            pl_pose.position = proj_plane.p;

            geometry_msgs::msg::PoseStamped pl_pose_msg;
            pl_pose_msg.header.stamp = rclcpp::Clock().now();
            pl_pose_msg.header.frame_id = "world";
            pl_pose_msg.pose = poseMsgFromPose(pl_pose);

            if (stored_powerline_pose_pub_->is_activated()) stored_powerline_pose_pub_->publish(pl_pose_msg);

        }
    );

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PowerlineOverviewProviderNode::on_deactivate(
    const rclcpp_lifecycle::State & state
)
{
    RCLCPP_INFO(get_logger(), "PowerlineOverviewProviderNode::on_deactivate()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_deactivate(state);

    if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS)
    {
        return ret;
    }

    stopSensorIngress();
    powerline_sub_.reset();
    vehicle_local_position_sub_.reset();
    vehicle_gps_position_sub_.reset();
    update_powerline_overview_srv_.reset();
    get_powerline_overview_srv_.reset();
    clear_powerline_overview_srv_.reset();
    stored_powerline_points_timer_->cancel();
    stored_powerline_points_timer_.reset();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PowerlineOverviewProviderNode::on_shutdown(
    const rclcpp_lifecycle::State & state
)
{
    RCLCPP_INFO(get_logger(), "PowerlineOverviewProviderNode::on_shutdown()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_shutdown(state);

    if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS)
    {
        return ret;
    }

    // Thread shutting down rclcpp in 1 second:
    auto shutdown_thread = std::thread([this]() -> void
    {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        rclcpp::shutdown();
    });

    shutdown_thread.detach();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PowerlineOverviewProviderNode::on_error(
    const rclcpp_lifecycle::State & state
)
{
    // ERROR, not FATAL: the process lives on (FATAL is for a process end).
    RCLCPP_ERROR(
        get_logger(),
        "PowerlineOverviewProviderNode: lifecycle error from state %s; see the preceding error",
        state.label().c_str());
    return rclcpp_lifecycle::LifecycleNode::on_error(state);
}

PowerlineOverviewProviderNode::ProjectedOverview PowerlineOverviewProviderNode::projectStoredOverview() const
{
    ProjectedOverview projected;
    std::optional<overview_gnss::StoredPowerlineOverview> stored;
    std::string load_note;
    {
        std::lock_guard<std::mutex> lock(overview_mutex_);
        stored = stored_;
        projected.source = overview_source_;
        load_note = load_note_;
    }
    if (!stored.has_value()) {
        projected.reason = "no powerline overview is stored for profile '" + profile_ + "'"
            + (load_note.empty() ? std::string() : ": " + load_note);
        return projected;
    }
    projected.stored = true;
    projected.metadata = stored->metadata;

    std::string reason;
    projected.origin = px4_frame_.currentOrigin(std::chrono::steady_clock::now(), reason);
    if (!projected.origin.has_value()) {
        projected.reason = "the stored powerline overview cannot be placed in the world frame: " + reason;
        return projected;
    }

    auto powerline = overview_gnss::storedToWorldPowerline(*stored, *projected.origin, rclcpp::Clock().now());
    const std::string rejection = overview_gnss::powerlineGeometryRejection(PowerlineAdapter(powerline));
    if (!rejection.empty()) {
        projected.reason = "the stored powerline overview is not plausible in the current world frame: " + rejection;
        return projected;
    }
    projected.powerline = std::move(powerline);
    return projected;
}

bool PowerlineOverviewProviderNode::commitCapture(
    const iii_drone_interfaces::msg::Powerline & world_powerline,
    const overview_gnss::Origin & origin,
    const overview_gnss::GnssQuality & quality,
    const std::string & flight_id,
    overview_gnss::CaptureMetadata & metadata,
    std::string & error
)
{
    metadata = overview_gnss::CaptureMetadata();
    metadata.profile = profile_;
    metadata.captured_at_unix_ns = utcNowNs();
    metadata.flight_id = flight_id;
    metadata.source = "live_mapper_store";
    metadata.capture_origin = origin;
    metadata.quality = quality;

    const auto stored = overview_gnss::powerlineToStored(world_powerline, origin, metadata);
    metadata = stored.metadata;
    const std::string content = overview_gnss::encodePowerlineOverview(stored);

    // The file holds what memory will hold: decode it back before replacing anything.
    std::string decode_error;
    if (!overview_gnss::decodePowerlineOverview(content, profile_, decode_error).has_value()) {
        error = "the captured overview does not encode to a valid file: " + decode_error;
        return false;
    }

    std::lock_guard<std::mutex> lock(overview_mutex_);
    if (!overview_gnss::writeFileDurably(persistence_path_, content, error)) {
        error = "the overview could not be saved, the stored overview is unchanged: " + error;
        return false;
    }
    stored_ = stored;
    overview_source_ = "live_mapper_store";
    persistence_file_present_ = true;
    load_note_.clear();
    return true;
}

// log: per-request (the capture service)
void PowerlineOverviewProviderNode::updatePowerlineOverviewCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<iii_drone_interfaces::srv::UpdatePowerlineOverview::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::UpdatePowerlineOverview::Response> response
)
{
    (void)request_header;
    RCLCPP_DEBUG(get_logger(), "PowerlineOverviewProviderNode::updatePowerlineOverviewCallback()");
    response->success = false;

    const auto reject = [this, &response](const std::string & reason) {
        response->message = reason;
        RCLCPP_WARN(
            get_logger(),
            "PowerlineOverviewProviderNode::updatePowerlineOverviewCallback() - Powerline overview not stored: %s",
            reason.c_str()
        );
    };

    // Refuse at once when the GNSS frame cannot hold an overview; the
    // same checks run again on the sample that is stored.
    const overview_gnss::CaptureGate gate = overview_gnss::captureGateForProfile(profile_);
    std::string reason;
    const auto start_origin = px4_frame_.currentOrigin(std::chrono::steady_clock::now(), reason);
    if (!start_origin.has_value()) {
        reject(reason);
        return;
    }
    const auto start_quality = px4_frame_.currentQuality(std::chrono::steady_clock::now(), reason);
    if (!start_quality.has_value()) {
        reject(reason);
        return;
    }
    if (const std::string rejection = overview_gnss::captureQualityRejection(*start_quality, gate); !rejection.empty()) {
        reject(rejection);
        return;
    }
    const auto start_frame = px4_frame_.frameIdentity();

    // Storing the overview only stores it: the PL mapper keeps its state
    // (user decision 2026-12-11). The capture takes the mapper's measured
    // lines; the operator, the MCP or a mission starts the mapper before.

    rclcpp::Time start_time = rclcpp::Clock().now();

    int timeout_s = request->timeout_s;

    rclcpp::Rate rate(5);
    std::optional<PowerlineAdapter> previous_stable_candidate;
    std::size_t stable_sample_count = 0;
    const int64_t request_start_cached_stamp_ns =
        rclcpp::Time(latest_powerline_.Load().stamp).nanoseconds();
    int64_t latest_evaluated_stamp_ns = -1;
    std::string last_wait_reason =
        "no fresh powerline sample received (is the PL mapper running? Storing the overview does not start it)";
    // Why the samples of this capture were not stored (reported at the timeout).
    std::size_t samples = 0;
    std::size_t too_few_lines = 0;
    std::size_t geometry_rejected = 0;
    std::size_t unstable = 0;
    std::size_t untransformable = 0;
    std::size_t held = 0;
    std::string last_geometry_reason;

    RCLCPP_INFO(get_logger(), "PowerlineOverviewProviderNode::updatePowerlineOverviewCallback() - Waiting for powerline data...");

    while((rclcpp::Clock().now() - start_time).seconds() < timeout_s && rclcpp::ok()) {

        iii_drone_interfaces::msg::Powerline latest_pl = latest_powerline_.Load();
        const int64_t latest_stamp_ns = rclcpp::Time(latest_pl.stamp).nanoseconds();

        if (latest_stamp_ns <= request_start_cached_stamp_ns) {
            last_wait_reason =
                "no fresh powerline sample received (is the PL mapper running? Storing the overview does not start it)";
            rate.sleep();
            continue;
        }

        if (latest_stamp_ns == latest_evaluated_stamp_ns) {
            last_wait_reason = "waiting for a new powerline sample";
            rate.sleep();
            continue;
        }
        latest_evaluated_stamp_ns = latest_stamp_ns;
        ++samples;

        // Only measured lines are an overview: a sample published while the
        // mapper was still paused, frozen or stopped holds old lines.
        if (iii_drone::behavior::IsHeldPowerlineEstimate(latest_pl.estimate)) {
            stable_sample_count = 0;
            previous_stable_candidate.reset();
            ++held;
            last_wait_reason = "the PL mapper's lines are " +
                iii_drone::behavior::PowerlineEstimateLabel(latest_pl.estimate) + ", not measured";
            rate.sleep();
            continue;
        }

        if (latest_pl.lines.size() >= overview_gnss::kMinimumPowerlineOverviewLines) {

            adapters::PowerlineAdapter powerline_adapter(latest_pl);

            if (!powerline_adapter.Transform("world", tf_buffer_)) {
                ++untransformable;
                RCLCPP_WARN_THROTTLE(
                    get_logger(),
                    *get_clock(),
                    2000,
                    "PowerlineOverviewProviderNode: could not transform the powerline sample to world "
                    "(%zu so far in this capture); waiting for a transformable sample",
                    untransformable
                );
                last_wait_reason = "latest powerline sample could not be transformed to world";
                rate.sleep();
                continue;
            }

            const std::string geometry_reject_reason = overview_gnss::powerlineGeometryRejection(powerline_adapter);
            if (!geometry_reject_reason.empty()) {
                stable_sample_count = 0;
                previous_stable_candidate.reset();
                ++geometry_rejected;
                last_geometry_reason = geometry_reject_reason;
                last_wait_reason = "overview geometry rejected: " + geometry_reject_reason;
                RCLCPP_DEBUG(
                    get_logger(),
                    "PowerlineOverviewProviderNode::updatePowerlineOverviewCallback() - Rejecting overview candidate: %s",
                    geometry_reject_reason.c_str()
                );
                rate.sleep();
                continue;
            }

            double max_line_delta = 0.0;
            if (!previous_stable_candidate.has_value()) {
                stable_sample_count = 1;
                previous_stable_candidate = powerline_adapter;
                last_wait_reason = "waiting for stable overview samples";
                rate.sleep();
                continue;
            }

            if (!isOverviewStableAgainstPrevious(previous_stable_candidate.value(), powerline_adapter, max_line_delta)) {
                stable_sample_count = 1;
                previous_stable_candidate = powerline_adapter;
                ++unstable;
                last_wait_reason = "overview candidate moved or changed ids";
                RCLCPP_DEBUG(
                    get_logger(),
                    "PowerlineOverviewProviderNode::updatePowerlineOverviewCallback() - Overview candidate moved or changed ids (max_delta=%.3f m), restarting stability window",
                    max_line_delta
                );
                rate.sleep();
                continue;
            }

            stable_sample_count++;
            previous_stable_candidate = powerline_adapter;

            if (stable_sample_count < kRequiredStablePowerlineOverviewSamples) {
                last_wait_reason = "waiting for stable overview samples";
                rate.sleep();
                continue;
            }

            // The stable samples are world coordinates of the frame the
            // capture started in: the PX4 origin and position resets must
            // not have changed since, and the GNSS must still pass the gate.
            const auto commit_origin = px4_frame_.currentOrigin(std::chrono::steady_clock::now(), reason);
            if (!commit_origin.has_value()) {
                reject(reason);
                return;
            }
            const auto commit_frame = px4_frame_.frameIdentity();
            if (!start_frame.has_value() || !commit_frame.has_value() || !start_frame->sameAs(*commit_frame)) {
                reject(
                    "the PX4 origin or local position was reset during the capture (now "
                    + commit_origin->describe() + "): capture again"
                );
                return;
            }
            const auto commit_quality = px4_frame_.currentQuality(std::chrono::steady_clock::now(), reason);
            if (!commit_quality.has_value()) {
                reject(reason);
                return;
            }
            if (const std::string rejection = overview_gnss::captureQualityRejection(*commit_quality, gate); !rejection.empty()) {
                reject(rejection);
                return;
            }

            overview_gnss::CaptureMetadata metadata;
            std::string error;
            if (!commitCapture(powerline_adapter.ToMsg(), *commit_origin, *commit_quality, request->flight_id, metadata, error)) {
                RCLCPP_ERROR(get_logger(), "PowerlineOverviewProviderNode: %s", error.c_str());
                response->message = error;
                return;
            }

            response->success = true;
            response->capture = overview_gnss::metadataToMsg(metadata);
            response->message = "powerline overview stored with "
                + std::to_string(powerline_adapter.GetVisibleLineAdapters().size()) + " visible line(s)";

            RCLCPP_INFO(
                get_logger(),
                "PowerlineOverviewProviderNode::updatePowerlineOverviewCallback() - Stored the powerline overview (%zu visible line(s), fix_type %u, eph %.3f m) in %s under origin %s",
                powerline_adapter.GetVisibleLineAdapters().size(),
                static_cast<unsigned>(commit_quality->fix_type),
                static_cast<double>(commit_quality->gnss_eph),
                persistence_path_.string().c_str(),
                commit_origin->describe().c_str()
            );

            return;

        }

        RCLCPP_DEBUG(
            get_logger(),
            "PowerlineOverviewProviderNode::updatePowerlineOverviewCallback() - Not enough powerline registered (%zu/%zu), waiting for more...",
            latest_pl.lines.size(),
            overview_gnss::kMinimumPowerlineOverviewLines
        );
        last_wait_reason = "not enough powerline lines registered";
        ++too_few_lines;

        rate.sleep();

    }

    std::ostringstream summary;
    summary << "no stable overview within " << timeout_s << " s: " << samples << " sample(s); geometry rejected "
            << geometry_rejected;
    if (!last_geometry_reason.empty()) {
        summary << " (last: " << last_geometry_reason << ")";
    }
    summary << ", unstable " << unstable << ", untransformable " << untransformable << ", too few lines "
            << too_few_lines << ", held (not measured) " << held << "; last: " << last_wait_reason;
    reject(summary.str());

}

void PowerlineOverviewProviderNode::getPowerlineOverviewCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<iii_drone_interfaces::srv::GetPowerlineOverview::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::GetPowerlineOverview::Response> response
)
{
    (void)request_header;
    (void)request;
    RCLCPP_DEBUG(get_logger(), "PowerlineOverviewProviderNode::getPowerlineOverviewCallback()");

    const ProjectedOverview projected = projectStoredOverview();
    response->overview_source = projected.source;
    response->world_origin = overview_gnss::originToMsg(projected.origin);
    if (projected.stored) {
        response->capture = overview_gnss::metadataToMsg(projected.metadata);
    }

    if (!projected.powerline.has_value()) {
        // Polled often; "nothing stored" is a normal state (field: 230 WARNs
        // a day): INFO when the reason changes, DEBUG otherwise.
        bool changed = false;
        {
            std::lock_guard<std::mutex> lock(get_reason_mutex_);
            changed = projected.reason != last_get_reason_;
            last_get_reason_ = projected.reason;
        }
        if (changed) {
            RCLCPP_INFO(  // log: edge last_get_reason_
                get_logger(), "PowerlineOverviewProviderNode: no overview to serve: %s", projected.reason.c_str());
        } else {
            RCLCPP_DEBUG(
                get_logger(), "PowerlineOverviewProviderNode: no overview to serve: %s", projected.reason.c_str());
        }
        response->success = false;
        response->overview_in_frame = false;
        response->overview_gnss_only = projected.stored;
        response->message = projected.reason;
        return;
    }

    {
        std::lock_guard<std::mutex> lock(get_reason_mutex_);
        last_get_reason_.clear();
    }
    response->stored_powerline = *projected.powerline;
    response->success = true;
    response->overview_in_frame = true;
    response->overview_gnss_only = false;
    response->message = "powerline overview captured " + overview_gnss::formatUtc(projected.metadata.captured_at_unix_ns)
        + ", projected into PX4 origin " + projected.origin->describe();
}

// log: per-request
void PowerlineOverviewProviderNode::clearPowerlineOverviewCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<iii_drone_interfaces::srv::ClearPowerlineOverview::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::ClearPowerlineOverview::Response> response
)
{
    (void)request_header;
    (void)request;

    std::lock_guard<std::mutex> lock(overview_mutex_);
    std::string error;
    if (!overview_gnss::removeFileDurably(persistence_path_, error)) {
        response->success = false;
        response->message = "the stored powerline overview could not be removed and is unchanged: " + error;
        RCLCPP_ERROR(get_logger(), "PowerlineOverviewProviderNode: %s", response->message.c_str());
        return;
    }
    stored_.reset();
    overview_source_ = "none";
    persistence_file_present_ = false;
    load_note_.clear();
    response->success = true;
    response->message = "powerline overview cleared";
    RCLCPP_INFO(
        get_logger(),
        "PowerlineOverviewProviderNode: cleared the powerline overview (%s)",
        persistence_path_.string().c_str()
    );
}

// The node-level tests compile this file without its main().
#ifndef III_OVERVIEW_PROVIDER_NO_MAIN
int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    iii_drone::utils::MultiThreadedExecutor executor;

    auto node = std::make_shared<PowerlineOverviewProviderNode>();

    executor.add_node(node->get_node_base_interface());

    try {
        executor.spin();
    } catch (const std::exception & e) {
        RCLCPP_FATAL(node->get_logger(), "PowerlineOverviewProviderNode main loop failed: %s", e.what());
        node.reset();
    }

    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }

    return 0;
}
#endif

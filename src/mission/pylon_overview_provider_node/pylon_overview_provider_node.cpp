#include <iii_drone_mission/mission/pylon_overview_provider_node/pylon_overview_provider_node.hpp>
#include <iii_drone_mission/mission/profile_restrictions.hpp>

#include <iii_drone_core/adapters/px4/vehicle_odometry_adapter.hpp>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iii_drone_core/utils/multi_threaded_executor.hpp>

using namespace iii_drone::mission::pylon_overview_provider_node;
namespace overview_gnss = iii_drone::mission::overview_gnss;

namespace {
constexpr std::size_t kRequiredPylonCount = 2;

bool finiteCoordinate(double value) {
    return std::isfinite(value) && std::abs(value) < overview_gnss::kMaximumPylonCoordinateMagnitudeM;
}

std::int64_t utcNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()
    ).count();
}
}

PylonOverviewProviderNode::PylonOverviewProviderNode(
    std::string node_name,
    std::string node_namespace,
    const rclcpp::NodeOptions & options
) : rclcpp_lifecycle::LifecycleNode(node_name, node_namespace, options)
{
    declare_parameter<std::string>(iii_drone::mission::kRuntimeProfileParameter, "");
    // Empty: overviews/<profile>/pylon_overview.yaml under CONFIG_BASE_DIR.
    declare_parameter<std::string>("gnss_persistence_path", "");
    declare_parameter<double>("capture_max_horizontal_speed_mps", 0.3);
    declare_parameter<double>("capture_stationary_dwell_s", 1.0);
    declare_parameter<double>("capture_pose_max_age_s", 0.5);

    status_pub_ = create_publisher<iii_drone_interfaces::msg::StringStamped>(
        "stored_pylon_status",
        10
    );
    overview_status_pub_ = create_publisher<iii_drone_interfaces::msg::PylonOverviewStatus>(
        "overview_status",
        10
    );

    status_timer_ = create_wall_timer(
        std::chrono::seconds(1),
        [this]() {
            iii_drone_interfaces::msg::StringStamped msg;
            msg.stamp = rclcpp::Clock().now();

            iii_drone_interfaces::msg::PylonOverviewStatus status;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                status = statusLocked();
            }
            if (status.valid) {
                msg.data = "Pylon overview stored";
            } else if (status.overview_gnss_only) {
                msg.data = "Pylon overview not placeable (stored in GNSS): " + status.degraded_reason;
            } else {
                msg.data = "No valid pylon overview stored";
            }

            if (status_pub_->is_activated()) status_pub_->publish(msg);
            if (overview_status_pub_->is_activated()) overview_status_pub_->publish(status);
        }
    );
}

PylonOverviewProviderNode::~PylonOverviewProviderNode()
{
    stopSensorIngress();
}

void PylonOverviewProviderNode::loadPersistedOverview()
{
    const auto loaded = overview_gnss::loadPylonOverview(persistence_path_, profile_);
    // A pre-v3 file at the old shared location is never read: it is moved to
    // overviews/retired/ (so this is said once); WARN only when the profile
    // has no usable pylon overview of its own.
    const auto legacy = overview_gnss::retireLegacyOverview(overview_gnss::kPylonOverviewFileName);
    const bool usable = loaded.overview.has_value() && !loaded.overview->pylons.empty();
    std::string legacy_note;
    if (legacy.found && usable) {
        RCLCPP_INFO(
            get_logger(),
            "PylonOverviewProviderNode: %s is ignored; the profile's pylon overview (%zu endpoint(s)) is used",
            overview_gnss::describeLegacyOverview(legacy).c_str(), loaded.overview->pylons.size()
        );
    } else if (legacy.found) {
        legacy_note = "an overview in the pre-v3 format at " + legacy.legacy.string() + " is ignored ("
            + (legacy.retired.empty() ? legacy.error : "moved to " + legacy.retired.string())
            + "; it has no capture time, profile or GNSS quality): capture both pylons again";
        RCLCPP_WARN(get_logger(), "PylonOverviewProviderNode: %s", legacy_note.c_str());
    }

    std::lock_guard<std::mutex> lock(mutex_);
    stored_ = loaded.overview.value_or(overview_gnss::StoredPylonOverview());
    persistence_file_present_ = loaded.file_present;
    load_note_.clear();
    if (loaded.overview.has_value()) {
        overview_source_ = loaded.from_backup ? "loaded_from_backup" : "loaded_from_disk";
        if (loaded.from_backup) {
            RCLCPP_WARN(
                get_logger(),
                "PylonOverviewProviderNode: %s; recovered the previous pylon overview from its backup",
                loaded.error.c_str()
            );
        } else {
            RCLCPP_INFO(
                get_logger(),
                "PylonOverviewProviderNode: loaded %zu pylon endpoint(s) from %s",
                stored_.pylons.size(),
                persistence_path_.string().c_str()
            );
        }
    } else {
        overview_source_ = "none";
        load_note_ = loaded.error;
        if (!loaded.error.empty()) {
            RCLCPP_ERROR(
                get_logger(),
                "PylonOverviewProviderNode: the stored pylon overview is not usable: %s",
                loaded.error.c_str()
            );
        }
    }
    if (!legacy_note.empty() && stored_.pylons.empty()) {
        load_note_ += (load_note_.empty() ? "" : "; ") + legacy_note;
    }
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PylonOverviewProviderNode::on_configure(
    const rclcpp_lifecycle::State & state
)
{
    RCLCPP_INFO(get_logger(), "PylonOverviewProviderNode::on_configure()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_configure(state);
    if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS) {
        return ret;
    }

    profile_ = iii_drone::mission::ResolveRuntimeProfile(
        get_parameter(iii_drone::mission::kRuntimeProfileParameter).as_string()
    );
    const std::string configured_path = get_parameter("gnss_persistence_path").as_string();
    persistence_path_ = configured_path.empty()
        ? overview_gnss::overviewDirectory(profile_) / overview_gnss::kPylonOverviewFileName
        : std::filesystem::path(configured_path);
    capture_max_horizontal_speed_mps_ = get_parameter("capture_max_horizontal_speed_mps").as_double();
    capture_stationary_dwell_s_ = get_parameter("capture_stationary_dwell_s").as_double();
    capture_pose_max_age_s_ = get_parameter("capture_pose_max_age_s").as_double();
    RCLCPP_INFO(
        get_logger(),
        "PylonOverviewProviderNode: profile '%s', overview file %s",
        profile_.c_str(),
        persistence_path_.string().c_str()
    );

    loadPersistedOverview();
    {
        std::lock_guard<std::mutex> lock(odometry_mutex_);
        stationary_dwell_active_ = false;
    }

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PylonOverviewProviderNode::on_cleanup(
    const rclcpp_lifecycle::State & state
)
{
    RCLCPP_INFO(get_logger(), "PylonOverviewProviderNode::on_cleanup()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_cleanup(state);
    if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS) {
        return ret;
    }

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PylonOverviewProviderNode::on_activate(
    const rclcpp_lifecycle::State & state
)
{
    RCLCPP_INFO(get_logger(), "PylonOverviewProviderNode::on_activate()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_activate(state);
    if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS) {
        return ret;
    }

    store_pylon_overview_srv_ = create_service<iii_drone_interfaces::srv::StorePylonOverview>(
        "store_pylon_overview",
        std::bind(
            &PylonOverviewProviderNode::storePylonOverviewCallback,
            this,
            std::placeholders::_1,
            std::placeholders::_2,
            std::placeholders::_3
        )
    );

    get_pylon_overview_srv_ = create_service<iii_drone_interfaces::srv::GetPylonOverview>(
        "get_pylon_overview",
        std::bind(
            &PylonOverviewProviderNode::getPylonOverviewCallback,
            this,
            std::placeholders::_1,
            std::placeholders::_2,
            std::placeholders::_3
        )
    );

    clear_pylon_overview_srv_ = create_service<iii_drone_interfaces::srv::ClearPylonOverview>(
        "clear_pylon_overview",
        std::bind(
            &PylonOverviewProviderNode::clearPylonOverviewCallback,
            this,
            std::placeholders::_1,
            std::placeholders::_2,
            std::placeholders::_3
        )
    );
    capture_current_pylon_srv_ = create_service<iii_drone_interfaces::srv::CaptureCurrentPylon>(
        "capture_current_pylon",
        std::bind(
            &PylonOverviewProviderNode::captureCurrentPylonCallback,
            this,
            std::placeholders::_1,
            std::placeholders::_2,
            std::placeholders::_3
        )
    );

    sensor_callback_group_ = create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions sensor_options;
    sensor_options.callback_group = sensor_callback_group_;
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
                        get_logger(), "PylonOverviewProviderNode: PX4 origin %s; stored endpoints are projected into it on every read", described.c_str());
                } else {
                    RCLCPP_WARN(  // log: edge (the PX4 origin changed)
                        get_logger(), "PylonOverviewProviderNode: PX4 origin changed to %s; stored endpoints are projected into it on every read", described.c_str());
                }
            }
        },
        sensor_options
    );
    vehicle_gps_position_sub_ = create_subscription<px4_msgs::msg::SensorGps>(
        "/fmu/out/vehicle_gps_position",
        rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::SensorGps::SharedPtr msg) -> void
        {
            px4_frame_.onGps(*msg, std::chrono::steady_clock::now());
        },
        sensor_options
    );
    vehicle_odometry_sub_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
        "/fmu/out/vehicle_odometry",
        rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::VehicleOdometry::SharedPtr msg) -> void
        {
            const auto now = std::chrono::steady_clock::now();
            const double horizontal_speed = std::hypot(msg->velocity[0], msg->velocity[1]);
            std::lock_guard<std::mutex> lock(odometry_mutex_);
            latest_vehicle_odometry_ = *msg;
            last_odometry_received_ = now;
            if (std::isfinite(horizontal_speed) && horizontal_speed <= capture_max_horizontal_speed_mps_) {
                if (!stationary_dwell_active_) {
                    stationary_since_ = now;
                    stationary_dwell_active_ = true;
                }
            } else {
                stationary_dwell_active_ = false;
            }
        },
        sensor_options
    );
    sensor_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    sensor_executor_->add_callback_group(sensor_callback_group_, get_node_base_interface());
    sensor_thread_ = std::make_unique<iii_drone::utils::ExecutorThread>(
        get_logger(), "PylonOverviewProviderNode", "sensor ingress");
    sensor_thread_->Start(sensor_executor_);

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

void PylonOverviewProviderNode::stopSensorIngress()
{
    if (!sensor_executor_) {
        return;
    }
    sensor_thread_->Stop();
    sensor_thread_.reset();
    sensor_executor_->remove_callback_group(sensor_callback_group_);
    sensor_executor_.reset();
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PylonOverviewProviderNode::on_deactivate(
    const rclcpp_lifecycle::State & state
)
{
    RCLCPP_INFO(get_logger(), "PylonOverviewProviderNode::on_deactivate()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_deactivate(state);
    if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS) {
        return ret;
    }

    store_pylon_overview_srv_.reset();
    get_pylon_overview_srv_.reset();
    clear_pylon_overview_srv_.reset();
    capture_current_pylon_srv_.reset();
    stopSensorIngress();
    vehicle_local_position_sub_.reset();
    vehicle_gps_position_sub_.reset();
    vehicle_odometry_sub_.reset();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PylonOverviewProviderNode::on_shutdown(
    const rclcpp_lifecycle::State & state
)
{
    RCLCPP_INFO(get_logger(), "PylonOverviewProviderNode::on_shutdown()");

    auto ret = rclcpp_lifecycle::LifecycleNode::on_shutdown(state);
    if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS) {
        return ret;
    }

    auto shutdown_thread = std::thread([]() {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        rclcpp::shutdown();
    });
    shutdown_thread.detach();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn PylonOverviewProviderNode::on_error(
    const rclcpp_lifecycle::State & state
)
{
    // ERROR, not FATAL: the process lives on (FATAL is for a process end).
    RCLCPP_ERROR(
        get_logger(),
        "PylonOverviewProviderNode: lifecycle error from state %s; see the preceding error",
        state.label().c_str());
    return rclcpp_lifecycle::LifecycleNode::on_error(state);
}

PylonOverviewProviderNode::ProjectedOverview PylonOverviewProviderNode::projectLocked() const
{
    ProjectedOverview projected;
    projected.source = overview_source_;
    projected.stored_count = stored_.pylons.size();
    projected.overview.stamp = rclcpp::Clock().now();
    projected.overview.frame_id = "world";
    for (const auto & item : stored_.pylons) {
        projected.captures.push_back(overview_gnss::metadataToMsg(item.second.metadata));
    }
    if (stored_.pylons.empty()) {
        projected.reason = "no pylon endpoints are stored for profile '" + profile_ + "'"
            + (load_note_.empty() ? std::string() : ": " + load_note_);
        return projected;
    }

    std::string reason;
    projected.origin = px4_frame_.currentOrigin(std::chrono::steady_clock::now(), reason);
    if (!projected.origin.has_value()) {
        projected.reason = "the stored pylon endpoints cannot be placed in the world frame: " + reason;
        return projected;
    }
    auto overview = overview_gnss::storedToWorldPylons(stored_, *projected.origin, projected.overview.stamp);
    const std::string rejection = overview_gnss::pylonGeometryRejection(overview);
    if (!rejection.empty()) {
        projected.reason = "the stored pylon endpoints are not plausible in the current world frame: " + rejection;
        return projected;
    }
    projected.overview = std::move(overview);
    projected.in_frame = true;
    projected.valid = stored_.pylons.size() == kRequiredPylonCount;
    if (!projected.valid) {
        projected.reason = "pylon overview requires exactly two captured endpoints";
    }
    return projected;
}

iii_drone_interfaces::msg::PylonOverviewStatus PylonOverviewProviderNode::statusLocked() const
{
    const ProjectedOverview projected = projectLocked();
    iii_drone_interfaces::msg::PylonOverviewStatus status;
    status.stamp = rclcpp::Clock().now();
    status.profile = profile_;
    status.valid = projected.valid;
    status.pylon_count = static_cast<uint32_t>(projected.stored_count);
    status.overview_in_frame = projected.in_frame;
    status.overview_gnss_only = projected.stored_count > 0 && !projected.in_frame;
    status.overview_source = projected.source;
    status.persistence_file_present = persistence_file_present_;
    status.overview = projected.overview;
    status.captures = projected.captures;
    for (const auto & item : stored_.pylons) {
        status.pylon_ids.push_back(item.first);
    }
    if (!status.valid) {
        status.degraded_reason = projected.reason;
    }
    return status;
}

bool PylonOverviewProviderNode::commitLocked(
    const overview_gnss::StoredPylonOverview & candidate,
    const std::string & source,
    std::string & error
)
{
    const std::string content = overview_gnss::encodePylonOverview(candidate);
    std::string decode_error;
    if (!overview_gnss::decodePylonOverview(content, profile_, decode_error).has_value()) {
        error = "the pylon overview would not be valid: " + decode_error;
        return false;
    }
    if (!overview_gnss::writeFileDurably(persistence_path_, content, error)) {
        error = "the pylon overview could not be saved, the stored endpoints are unchanged: " + error;
        return false;
    }
    stored_ = candidate;
    overview_source_ = source;
    persistence_file_present_ = true;
    load_note_.clear();
    return true;
}

// log: per-request
void PylonOverviewProviderNode::storePylonOverviewCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<iii_drone_interfaces::srv::StorePylonOverview::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::StorePylonOverview::Response> response
)
{
    (void)request_header;
    response->success = false;

    const auto reject = [this, &response](const std::string & message) {
        response->message = message;
        RCLCPP_WARN(get_logger(), "PylonOverviewProviderNode::storePylonOverviewCallback(): %s", message.c_str());
    };

    // Engineering and simulation staging only: on the aircraft an endpoint is
    // where the aircraft stood, measured with the capture's GNSS gate.
    if (profile_ == "real") {
        reject("typed pylon coordinates are refused on the real profile: fly to each pylon and capture it (capture_current_pylon)");
        return;
    }
    if (request->frame_id != "world") {
        reject("pylon overview storage currently requires frame_id=world");
        return;
    }
    if (request->id != 1 && request->id != 2) {
        reject("pylon slot must be 1 or 2");
        return;
    }
    if (!finiteCoordinate(request->x) || !finiteCoordinate(request->y)) {
        reject("pylon coordinates must be finite and within configured bounds");
        return;
    }

    std::string reason;
    const auto now = std::chrono::steady_clock::now();
    const auto origin = px4_frame_.currentOrigin(now, reason);
    if (!origin.has_value()) {
        reject("the pylon cannot be stored: " + reason);
        return;
    }
    overview_gnss::CaptureMetadata metadata;
    metadata.profile = profile_;
    metadata.captured_at_unix_ns = utcNowNs();
    metadata.source = "external_world_input";
    metadata.capture_origin = *origin;
    metadata.quality = px4_frame_.currentQuality(now, reason).value_or(overview_gnss::GnssQuality());
    metadata.item_count = 1;

    overview_gnss::StoredPylon pylon;
    pylon.id = request->id;
    pylon.position = overview_gnss::worldToGnss(Eigen::Vector3d(request->x, request->y, 0.0), *origin);
    pylon.metadata = metadata;

    std::lock_guard<std::mutex> lock(mutex_);
    overview_gnss::StoredPylonOverview candidate = stored_;
    candidate.pylons[request->id] = pylon;
    std::string error;
    if (!commitLocked(candidate, "external_world_input", error)) {
        reject(error);
        return;
    }

    response->stored_pylon_overview = projectLocked().overview;
    response->success = true;
    response->message = "pylon stored";

    RCLCPP_INFO(
        get_logger(),
        "PylonOverviewProviderNode::storePylonOverviewCallback(): Stored pylon id=%d x=%.3f y=%.3f under origin %s",
        request->id,
        request->x,
        request->y,
        origin->describe().c_str()
    );
}

// log: per-request
void PylonOverviewProviderNode::captureCurrentPylonCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<iii_drone_interfaces::srv::CaptureCurrentPylon::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::CaptureCurrentPylon::Response> response
)
{
    (void)request_header;
    response->success = false;
    const auto reject = [this, &response](const std::string & message) {
        response->message = message;
        RCLCPP_WARN(get_logger(), "PylonOverviewProviderNode::captureCurrentPylonCallback(): %s", message.c_str());
    };
    if (request->id != 1 && request->id != 2) {
        reject("pylon slot must be 1 or 2");
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    std::string reason;
    const auto origin = px4_frame_.currentOrigin(now, reason);
    if (!origin.has_value()) {
        reject(reason);
        return;
    }
    const auto quality = px4_frame_.currentQuality(now, reason);
    if (!quality.has_value()) {
        reject(reason);
        return;
    }
    const std::string quality_rejection = overview_gnss::captureQualityRejection(
        *quality,
        overview_gnss::captureGateForProfile(profile_)
    );
    if (!quality_rejection.empty()) {
        reject(quality_rejection);
        return;
    }

    px4_msgs::msg::VehicleOdometry odometry;
    {
        std::lock_guard<std::mutex> lock(odometry_mutex_);
        if (!latest_vehicle_odometry_.has_value() ||
            std::chrono::duration<double>(now - last_odometry_received_).count() > capture_pose_max_age_s_) {
            reject("aircraft pose/velocity is unavailable or stale");
            return;
        }
        if (!stationary_dwell_active_ ||
            std::chrono::duration<double>(now - stationary_since_).count() < capture_stationary_dwell_s_) {
            reject("horizontal speed must remain below the capture threshold for the full dwell time");
            return;
        }
        odometry = *latest_vehicle_odometry_;
    }
    // The odometry of the whole dwell must be in the frame of this origin:
    // no origin change or position reset since the dwell began.
    const auto frame_since = px4_frame_.frameStableSince();
    if (!frame_since.has_value() ||
        std::chrono::duration<double>(now - *frame_since).count() < capture_stationary_dwell_s_) {
        reject("the PX4 origin or local position was reset within the dwell time: hold still and capture again");
        return;
    }
    if (!finiteCoordinate(odometry.position[0]) || !finiteCoordinate(odometry.position[1]) ||
        !std::isfinite(odometry.position[2])) {
        reject("aircraft pose contains invalid coordinates");
        return;
    }
    const auto world = iii_drone::adapters::px4::VehicleOdometryAdapter(odometry).position();

    overview_gnss::CaptureMetadata metadata;
    metadata.profile = profile_;
    metadata.captured_at_unix_ns = utcNowNs();
    metadata.flight_id = request->flight_id;
    metadata.source = "operator_capture";
    metadata.capture_origin = *origin;
    metadata.quality = *quality;
    metadata.item_count = 1;

    overview_gnss::StoredPylon pylon;
    pylon.id = request->id;
    pylon.position = overview_gnss::worldToGnss(
        Eigen::Vector3d(world.x(), world.y(), world.z()),
        *origin
    );
    pylon.metadata = metadata;

    std::lock_guard<std::mutex> lock(mutex_);
    if (stored_.pylons.count(request->id) > 0 && !request->replace_existing) {
        reject("pylon slot is occupied; explicit replacement confirmation is required");
        return;
    }
    overview_gnss::StoredPylonOverview candidate = stored_;
    candidate.pylons[request->id] = pylon;
    std::string error;
    if (!commitLocked(candidate, "operator_capture", error)) {
        reject(error);
        return;
    }

    response->success = true;
    response->message = "current aircraft position captured as pylon endpoint";
    response->captured_at.sec = static_cast<int32_t>(metadata.captured_at_unix_ns / 1000000000LL);
    response->captured_at.nanosec = static_cast<uint32_t>(metadata.captured_at_unix_ns % 1000000000LL);
    response->captured_pylon.id = request->id;
    response->captured_pylon.x = world.x();
    response->captured_pylon.y = world.y();
    response->gnss_reference_valid = true;
    response->persistence_source = "operator_capture_gnss";
    response->stored_pylon_overview = projectLocked().overview;
    response->capture = overview_gnss::metadataToMsg(metadata);
    RCLCPP_INFO(
        get_logger(),
        "PylonOverviewProviderNode: captured pylon %d at world [%.3f, %.3f] (fix_type %u, eph %.3f m) under origin %s",
        request->id,
        world.x(),
        world.y(),
        static_cast<unsigned>(quality->fix_type),
        static_cast<double>(quality->gnss_eph),
        origin->describe().c_str()
    );
}

void PylonOverviewProviderNode::getPylonOverviewCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<iii_drone_interfaces::srv::GetPylonOverview::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::GetPylonOverview::Response> response
)
{
    (void)request_header;
    (void)request;

    std::lock_guard<std::mutex> lock(mutex_);
    const ProjectedOverview projected = projectLocked();
    response->valid = projected.valid;
    response->success = true;
    response->message = projected.valid ? "valid pylon overview available" : projected.reason;
    response->overview_in_frame = projected.in_frame;
    response->overview_gnss_only = projected.stored_count > 0 && !projected.in_frame;
    response->overview_source = projected.source;
    response->stored_pylon_overview = projected.overview;
    response->captures = projected.captures;
}

// log: per-request
void PylonOverviewProviderNode::clearPylonOverviewCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<iii_drone_interfaces::srv::ClearPylonOverview::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::ClearPylonOverview::Response> response
)
{
    (void)request_header;
    (void)request;

    std::lock_guard<std::mutex> lock(mutex_);
    std::string error;
    if (!overview_gnss::removeFileDurably(persistence_path_, error)) {
        response->success = false;
        response->message = "the stored pylon overview could not be removed and is unchanged: " + error;
        response->stored_pylon_overview = projectLocked().overview;
        RCLCPP_ERROR(get_logger(), "PylonOverviewProviderNode: %s", response->message.c_str());
        return;
    }
    stored_ = overview_gnss::StoredPylonOverview();
    overview_source_ = "none";
    persistence_file_present_ = false;
    load_note_.clear();

    response->success = true;
    response->message = "pylon overview cleared";
    response->stored_pylon_overview = projectLocked().overview;

    RCLCPP_INFO(get_logger(), "PylonOverviewProviderNode::clearPylonOverviewCallback(): Cleared pylon overview");
}

// The node-level tests compile this file without its main().
#ifndef III_OVERVIEW_PROVIDER_NO_MAIN
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<PylonOverviewProviderNode>();

    iii_drone::utils::MultiThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
#endif

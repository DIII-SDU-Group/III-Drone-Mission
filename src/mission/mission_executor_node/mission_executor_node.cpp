/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/gripper_safety.hpp>
#include <iii_drone_mission/mission/mission_executor_node/mission_executor_node.hpp>
#include <iii_drone_core/utils/transition_watch.hpp>
#include <iii_drone_mission/mission/camera_direction_state.hpp>
#include <iii_drone_mission/behavior/action_nodes/phase_waypoint_provider_action_node.hpp>
#include <iii_drone_core/diagnostics/hil_trace.hpp>
#include <iii_drone_mission/mission/mission_exit.hpp>
#include <iii_drone_mission/mission/profile_restrictions.hpp>
#include <iii_drone_mission/mission/overview_gnss_persistence.hpp>
#include <iii_drone_mission/mission/heap_release.hpp>

#include <iii_drone_core/adapters/powerline_adapter.hpp>

#include <chrono>
#include <exception>
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <optional>
#include <stdexcept>

#include <lifecycle_msgs/msg/state.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <iii_drone_mission/px4/modes/mission_switch_mode.hpp>
#include <iii_drone_core/utils/multi_threaded_executor.hpp>

using namespace iii_drone::configuration;
using namespace iii_drone::mission;

namespace {

using LifecycleConfigurator = Configurator<rclcpp_lifecycle::LifecycleNode>;
using ParameterType = rclcpp::ParameterType;
using ConfigurationEntry = iii_drone::configuration::configuration_entry_t;

// The runtime profile (iii_runtime_profile parameter, else III_SYSTEM_PROFILE)
// with the legacy fallbacks that pick a catalog default for unprofiled starts.
std::string ConfigurationProfile(const std::string & runtime_profile_parameter)
{
    if (const auto profile = ResolveRuntimeProfile(runtime_profile_parameter); !profile.empty()) {
        return profile;
    }
    if (const char * profile = std::getenv("III_DRONE_PROFILE"); profile != nullptr && *profile != '\0') {
        return profile;
    }
    if (const char * simulation = std::getenv("SIMULATION"); simulation != nullptr) {
        return std::string(simulation) == "true" ? "sim" : "real";
    }
    return "unknown";
}

bool WaitForVehicleStatusMessage(
    rclcpp_lifecycle::LifecycleNode & node,
    const std::string & topic_name,
    std::chrono::milliseconds timeout
) {
    auto subscription = node.create_subscription<px4_msgs::msg::VehicleStatus>(
        topic_name,
        rclcpp::QoS(1).best_effort(),
        [](px4_msgs::msg::VehicleStatus::UniquePtr) {}
    );

    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(subscription);

    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        const auto now = std::chrono::steady_clock::now();
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now);
        const auto wait_result = wait_set.wait(remaining);

        if (wait_result.kind() == rclcpp::WaitResultKind::Ready) {
            px4_msgs::msg::VehicleStatus message;
            rclcpp::MessageInfo message_info;

            if (subscription->take(message, message_info)) {
                wait_set.remove_subscription(subscription);
                return true;
            }
        }
    }

    wait_set.remove_subscription(subscription);
    return false;
}

std::string Trim(const std::string & value)
{
    auto begin = value.begin();
    while (begin != value.end() && std::isspace(static_cast<unsigned char>(*begin))) {
        ++begin;
    }
    auto end = value.end();
    while (end != begin && std::isspace(static_cast<unsigned char>(*(end - 1)))) {
        --end;
    }
    return std::string(begin, end);
}

void DeclareManagedParameters(LifecycleConfigurator & configurator)
{
    const auto bool_t = ParameterType::PARAMETER_BOOL;
    const auto int_t = ParameterType::PARAMETER_INTEGER;
    const auto double_t = ParameterType::PARAMETER_DOUBLE;
    const auto string_t = ParameterType::PARAMETER_STRING;

    configurator.DeclareParameter("/mission/use_nans_when_hovering", bool_t);
    configurator.DeclareParameter("/mission/max_failed_attempts_during_maneuver", int_t);
    configurator.DeclareParameter("/mission/wait_for_maneuver_start_timeout_ms", int_t);
    configurator.DeclareParameter("/control/dt", double_t);
    configurator.DeclareParameter("/mission/get_reference_timeout_ms", int_t);
    configurator.DeclareParameter("/mission/reference_loss_timeout_ms", int_t);
    configurator.DeclareParameter("/mission/reference_rebase_timeout_ms", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/minimum_target_altitude", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/maneuver_execution_period_ms", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/reference_stream_timeout_ms", int_t);
    configurator.DeclareParameter("/mission/reference_continuity_position_tolerance_m", double_t);
    configurator.DeclareParameter("/mission/reference_continuity_velocity_tolerance_m_s", double_t);
    configurator.DeclareParameter("/mission/reference_continuity_acceleration_tolerance_m_s2", double_t);
    configurator.DeclareParameter("/mission/reference_continuity_yaw_tolerance_rad", double_t);
    configurator.DeclareParameter("/mission/reference_continuity_yaw_rate_tolerance_rad_s", double_t);
    configurator.DeclareParameter("/mission/reference_continuity_yaw_acceleration_tolerance_rad_s2", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_max_jerk_m_s3", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3", double_t);
    configurator.DeclareParameter("/control/trajectory_interpolator/interpolation_max_jerk_m_s3", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_settle_time_s", double_t);
    configurator.DeclareParameter("/mission/manual_stick_input_threshold", double_t);
    configurator.DeclareParameter("/mission/mission_done_select_mode", string_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_latch_use_closed_window", bool_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_latch_confirm_min_frames", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_latch_confirm_min_duration_s", double_t);

    configurator.CreateConfiguration("maneuver_reference_client", {
        ConfigurationEntry("/mission/use_nans_when_hovering", bool_t),
        ConfigurationEntry("/mission/max_failed_attempts_during_maneuver", int_t),
        ConfigurationEntry("/mission/wait_for_maneuver_start_timeout_ms", int_t),
        ConfigurationEntry("/mission/get_reference_timeout_ms", int_t),
        ConfigurationEntry("/mission/reference_loss_timeout_ms", int_t),
        ConfigurationEntry("/mission/reference_rebase_timeout_ms", int_t),
        ConfigurationEntry("/control/maneuver_controller/minimum_target_altitude", double_t),
        ConfigurationEntry("/control/maneuver_controller/maneuver_execution_period_ms", int_t),
        ConfigurationEntry("/control/maneuver_controller/reference_stream_timeout_ms", int_t),
        ConfigurationEntry("/mission/reference_continuity_position_tolerance_m", double_t),
        ConfigurationEntry("/mission/reference_continuity_velocity_tolerance_m_s", double_t),
        ConfigurationEntry("/mission/reference_continuity_acceleration_tolerance_m_s2", double_t),
        ConfigurationEntry("/mission/reference_continuity_yaw_tolerance_rad", double_t),
        ConfigurationEntry("/mission/reference_continuity_yaw_rate_tolerance_rad_s", double_t),
        ConfigurationEntry("/mission/reference_continuity_yaw_acceleration_tolerance_rad_s2", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_jerk_m_s3", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_jerk_m_s3", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_settle_time_s", double_t),
    });
    configurator.CreateConfiguration("mode_provider", {
        ConfigurationEntry("/control/dt", double_t),
    });
    configurator.CreateConfiguration("mode_executor", {
        ConfigurationEntry("/mission/manual_stick_input_threshold", double_t),
        ConfigurationEntry("/mission/mission_done_select_mode", string_t),
        ConfigurationEntry("/control/maneuver_controller/cable_latch_use_closed_window", bool_t),
        ConfigurationEntry("/control/maneuver_controller/cable_latch_confirm_min_frames", int_t),
        ConfigurationEntry("/control/maneuver_controller/cable_latch_confirm_min_duration_s", double_t),
    });
}

}  // namespace

/*****************************************************************************/
// Implementation
/*****************************************************************************/

MissionExecutorNode::MissionExecutorNode(
    rclcpp::Executor & executor_handle,
    std::string node_name,
    std::string node_namespace,
    const rclcpp::NodeOptions & options
) : rclcpp_lifecycle::LifecycleNode(
    node_name, 
    node_namespace, 
    options
),  executor_handle_(executor_handle) {
    auto set_logger_level = [this](int severity) {
        const rcutils_ret_t ret = rcutils_logging_set_logger_level(this->get_logger().get_name(), severity);
        if (ret != RCUTILS_RET_OK) {
            RCLCPP_WARN(this->get_logger(), "Failed to set logger level, rcutils_ret_t=%d", static_cast<int>(ret));
        }
    };

	const char * log_level_env = std::getenv("MISSION_EXECUTOR_LOG_LEVEL");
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

    declare_parameter<std::string>(kRuntimeProfileParameter, "");
    declare_parameter<std::vector<std::string>>(kCapabilityLifecycleNodesParameter, std::vector<std::string>{});
    {
        // A malformed list is a supervision defect: fail loudly rather than
        // let a mission start without the peripherals it needs.
        auto providers = ParseCapabilityLifecycleNodes(
            get_parameter(kCapabilityLifecycleNodesParameter).as_string_array());
        if (!providers.empty()) {
            for (const auto & [capability, nodes] : providers) {
                std::string names;
                for (const auto & node : nodes) {
                    names += (names.empty() ? "" : ", ") + node;
                }
                RCLCPP_INFO(get_logger(), "Capability %s is provided by %s", capability.c_str(), names.c_str());
            }
            capability_monitor_ = CapabilityMonitor::Create(*this, std::move(providers));
            declare_parameter<std::vector<std::string>>(
                kCapabilitySupervisionEntitiesParameter, std::vector<std::string>{});
            auto entities = ParseCapabilitySupervisionEntities(
                get_parameter(kCapabilitySupervisionEntitiesParameter).as_string_array());
            if (!entities.empty()) {
                capability_monitor_->SetSupervisionEntities(std::move(entities));
                // The daemon's retained sample on late join, then every change
                // and 1 Hz: a recovery that gave up refuses at once, not when
                // the entity's lifecycle node is next polled.
                std::weak_ptr<CapabilityMonitor> weak_monitor = capability_monitor_;
                supervision_health_sub_ = create_subscription<iii_drone_interfaces::msg::SystemHealthStatus>(
                    "/supervision/system_health",
                    rclcpp::QoS(1).reliable().transient_local(),
                    [weak_monitor](const iii_drone_interfaces::msg::SystemHealthStatus & health) {
                        const auto monitor = weak_monitor.lock();
                        if (!monitor) {
                            return;
                        }
                        std::map<std::string, SupervisionEntityObservation> entities;
                        for (const auto & subsystem : health.subsystems) {
                            entities[subsystem.subsystem_id] = {subsystem.ready, subsystem.reason};
                        }
                        monitor->OnSupervisionHealth(std::move(entities));
                    });
            }
        } else {
            RCLCPP_INFO(get_logger(), "No capability nodes to watch; no mission is refused for capabilities");
        }
        CapabilityGate::Process().SetMonitor(capability_monitor_);
    }

    // Mission selection refuses while PX4 reports the vehicle armed or in the
    // air, and holds arming while it is applied (selectMissionCatalogEntryService).
    selection_vehicle_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    {
        rclcpp::SubscriptionOptions options;
        options.callback_group = selection_vehicle_cb_group_;
        selection_vehicle_status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
            "/fmu/out/vehicle_status_v1",
            rclcpp::QoS(1).best_effort(),
            [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr message) {
                std::lock_guard<std::mutex> lock(selection_vehicle_mutex_);
                selection_vehicle_.status = *message;
                selection_vehicle_.status_received = selection_steady_clock_.now();
            },
            options
        );
        selection_land_detected_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
            "/fmu/out/vehicle_land_detected",
            rclcpp::QoS(1).best_effort(),
            [this](px4_msgs::msg::VehicleLandDetected::ConstSharedPtr message) {
                std::lock_guard<std::mutex> lock(selection_vehicle_mutex_);
                selection_vehicle_.land = *message;
                selection_vehicle_.land_received = selection_steady_clock_.now();
            },
            options
        );
    }
    arming_hold_client_ = std::make_unique<iii_drone::arming::ArmingHoldClient>(
        "mission_selection_arming_hold",
        "/mission/mission_executor"
    );

    iii_drone::mission::CameraDirectionState::Process().Clear();
    camera_direction_status_sub_ = create_subscription<iii_drone_interfaces::msg::StringStamped>(
        "/perception/pl_dir_computer/camera_direction_status",
        10,
        [](const iii_drone_interfaces::msg::StringStamped::SharedPtr msg) {
            iii_drone::mission::CameraDirectionState::Process().Report(msg->data);
        }
    );

    get_mission_catalog_service_ = create_service<iii_drone_interfaces::srv::GetMissionCatalog>(
        "get_mission_catalog",
        std::bind(&MissionExecutorNode::getMissionCatalogService, this, std::placeholders::_1, std::placeholders::_2)
    );
    select_mission_catalog_entry_service_ = create_service<iii_drone_interfaces::srv::SelectMissionCatalogEntry>(
        "select_mission_catalog_entry",
        std::bind(&MissionExecutorNode::selectMissionCatalogEntryService, this, std::placeholders::_1, std::placeholders::_2)
    );
    mission_status_publisher_ = create_publisher<iii_drone_interfaces::msg::MissionModeStatus>(
        "/mission/status",
        rclcpp::QoS(1).reliable().transient_local()
    );
    mission_status_publisher_->on_activate();
    powerline_overview_client_ = create_client<iii_drone_interfaces::srv::GetPowerlineOverview>(
        "/mission/powerline_overview_provider/get_powerline_overview"
    );
    pylon_overview_client_ = create_client<iii_drone_interfaces::srv::GetPylonOverview>(
        "/mission/pylon_overview_provider/get_pylon_overview"
    );
    mission_status_timer_ = create_wall_timer(
        std::chrono::milliseconds(500),
        [this]() {
            publishMissionModeStatus();
        }
    );
    mode_registration_timer_ = create_wall_timer(
        std::chrono::seconds(1),
        [this]() {
            checkModeRegistrations();
        }
    );

    // Not added to the node's executor: startOdometryIngress() spins it.
    odometry_sub_callback_group_ = create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive, false);
    get_reference_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    RCLCPP_INFO(get_logger(), "MissionExecutorNode::MissionExecutorNode()");

}

void MissionExecutorNode::startOdometryIngress() {
    if (odometry_executor_) return;
    odometry_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    odometry_executor_->add_callback_group(
        odometry_sub_callback_group_, get_node_base_interface());
    odometry_thread_ = std::make_unique<iii_drone::utils::ExecutorThread>(
        get_logger(), "MissionExecutorNode", "odometry ingress");
    odometry_thread_->Start(odometry_executor_);
}

void MissionExecutorNode::stopOdometryIngress() {
    if (!odometry_executor_) return;
    odometry_thread_->Stop();
    odometry_thread_.reset();
    odometry_executor_->remove_callback_group(odometry_sub_callback_group_);
    odometry_executor_.reset();
}

MissionExecutorNode::~MissionExecutorNode() {
    RCLCPP_INFO(get_logger(), "MissionExecutorNode::~MissionExecutorNode()");
    CapabilityGate::Process().Clear();
    // The process-wide gripper board (Leave Cable reuses a latch since the landing).
    iii_drone::behavior::gripper_safety::SharedGripperBoard::Clear();
    // The latch criteria source reads this node's parameters.
    iii_drone::behavior::gripper_safety::SetProcessLatchCriteriaSource(nullptr);
    stopOdometryIngress();
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn MissionExecutorNode::on_configure(
    const rclcpp_lifecycle::State & state
) {
    auto configure = iii_drone::diagnostics::HilTrace::event("mission_executor_lifecycle_configure_entry");
    configure.number("node_address", reinterpret_cast<uintptr_t>(this));
    configure.number("lifecycle_activation_generation", lifecycle_activation_generation_);
    configure.commit();
    RCLCPP_INFO(get_logger(), "MissionExecutorNode::on_configure()");

    CallbackReturn ret = rclcpp_lifecycle::LifecycleNode::on_configure(state);

    if (ret != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            get_logger(), 
            "MissionExecutorNode::on_configure(): Failed to configure parent class"
        );
        return ret;
    }

    // Configurator
    RCLCPP_DEBUG(
        get_logger(), 
        "MissionExecutorNode::on_configure(): Initializing configurator object"
    );

    configurator_ = std::make_shared<Configurator<rclcpp_lifecycle::LifecycleNode>>(
        this,
        "mission_executor"
    );
    DeclareManagedParameters(*configurator_);
    configurator_->validate();

    {
        // What counts as a cable latch (runtime-editable): the same for every
        // tree node, the mode executor and custom operations of this process,
        // and the same rule as Core's GripperEvidence. Read whenever a board
        // history starts a CLOSED run.
        const auto parameters = configurator_->GetConfiguration("mode_executor");
        const std::weak_ptr<Configurator<rclcpp_lifecycle::LifecycleNode>> configurator = configurator_;
        iii_drone::behavior::gripper_safety::SetProcessLatchCriteriaSource([parameters, configurator]() {
            iii_drone::behavior::gripper_safety::LatchCriteria criteria;
            // The configurator keeps the parameters; cleanup clears this
            // source before it goes (the defaults meanwhile).
            const auto alive = configurator.lock();
            if (!alive) return criteria;
            criteria.use_window = parameters->GetParameter(
                "/control/maneuver_controller/cable_latch_use_closed_window").as_bool();
            criteria.min_frames = static_cast<int>(parameters->GetParameter(
                "/control/maneuver_controller/cable_latch_confirm_min_frames").as_int());
            criteria.min_span_s = parameters->GetParameter(
                "/control/maneuver_controller/cable_latch_confirm_min_duration_s").as_double();
            return criteria;
        });
        const auto criteria = iii_drone::behavior::gripper_safety::ProcessLatchCriteria();
        if (criteria.use_window) {
            RCLCPP_INFO(
                get_logger(),
                "MissionExecutorNode: a cable latch needs %d consecutive CLOSED frames over %.1f s.",
                criteria.min_frames, criteria.min_span_s);
        } else {
            RCLCPP_INFO(get_logger(), "MissionExecutorNode: the first fresh CLOSED frame is a cable latch.");
        }
    }
    active_profile_ = ConfigurationProfile(get_parameter(kRuntimeProfileParameter).as_string());

    try {
        mission_catalog_ = MissionCatalog::LoadInstalled();
        const auto & default_entry = mission_catalog_->defaultEntry(active_profile_);
        default_catalog_id_ = default_entry.id;
        restoreStoredSelection();
    } catch (const std::exception & exception) {
        mission_status_degraded_reason_ = exception.what();
        RCLCPP_ERROR(get_logger(), "Mission catalog initialization failed: %s", exception.what());
        publishMissionModeStatus();
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::FAILURE;
    }

    // TF Buffer
    if (tf_buffer_ == nullptr) {
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    }

    // Mission Executor
    auto configure_executor = [this]() {
        auto mission_specification = std::make_shared<MissionSpecification>(
            mission_catalog_,
            mission_catalog_->entryForProfile(active_catalog_id_, active_profile_),
            this
        );
        mission_executor_ = std::make_shared<MissionExecutor>(
            this, 
            tf_buffer_,
            mission_specification,
            odometry_sub_callback_group_,
            executor_handle_,
            active_profile_
        );

        mission_executor_->Configure(
            configurator_,
            get_reference_cb_group_
        );
    };
    try {
        try {
            configure_executor();
        } catch (const std::exception & exception) {
            if (selection_source_ != "restored") throw;
            // The stored selection is installed unchanged but does not
            // configure: the profile default runs, and the store is cleared.
            mission_executor_.reset();
            selection_source_ = "fallback";
            selection_note_ = "the stored mission selection " + active_catalog_id_ +
                " could not be configured (" + exception.what() + "); the profile default runs";
            active_catalog_id_ = default_catalog_id_;
            temporary_override_ = false;
            try {
                if (selection_store_) selection_store_->Clear();
            } catch (const std::exception & clear_failure) {
                selection_persisted_ = false;
                selection_note_ += std::string("; the stored selection could not be removed: ") + clear_failure.what();
            }
            RCLCPP_WARN(get_logger(), "Mission selection: %s", selection_note_.c_str());
            configure_executor();
        }
        startOdometryIngress();
    } catch (const std::exception & exception) {
        mission_executor_.reset();
        mission_status_degraded_reason_ = exception.what();
        RCLCPP_ERROR(get_logger(), "Mission executor configuration failed: %s", exception.what());
        publishMissionModeStatus();
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::FAILURE;
    }

    RCLCPP_INFO(get_logger(), "MissionExecutorNode::on_configure(): Configured");
    mission_status_degraded_reason_.clear();
    publishMissionModeStatus();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn MissionExecutorNode::on_cleanup(
    const rclcpp_lifecycle::State & state
) {
    RCLCPP_INFO(get_logger(), "MissionExecutorNode::on_cleanup()");

    CallbackReturn ret = rclcpp_lifecycle::LifecycleNode::on_cleanup(state);

    if (ret != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            get_logger(), 
            "MissionExecutorNode::on_cleanup(): Failed to cleanup parent class"
        );
        return ret;
    }

    cleanup();
    publishMissionModeStatus();

    RCLCPP_INFO(get_logger(), "MissionExecutorNode::on_cleanup(): Cleaned up");

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn MissionExecutorNode::on_activate(
    const rclcpp_lifecycle::State & state
) {
    const uint64_t activation_generation = ++lifecycle_activation_generation_;
    auto activate = iii_drone::diagnostics::HilTrace::event("mission_executor_lifecycle_activate_entry");
    activate.number("node_address", reinterpret_cast<uintptr_t>(this));
    activate.number("lifecycle_activation_generation", activation_generation);
    activate.commit();
    RCLCPP_INFO(get_logger(), "MissionExecutorNode::on_activate()");
    // PX4 mode registration takes a few seconds on a normal start: warn later.
    iii_drone::utils::TransitionWatch watch(
        get_logger(), "MissionExecutorNode::on_activate()", std::chrono::seconds(10));

    CallbackReturn ret = rclcpp_lifecycle::LifecycleNode::on_activate(state);

    if (ret != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            get_logger(), 
            "MissionExecutorNode::on_activate(): Failed to activate parent class"
        );
        return ret;
    }

    // Mission Executor
    RCLCPP_INFO(
        get_logger(), 
        "MissionExecutorNode::on_activate(): Starting mission executor"
    );

    watch.Step("waiting up to 5 s for a fresh PX4 vehicle status");
    if (!WaitForVehicleStatusMessage(*this, "/fmu/out/vehicle_status_v1", std::chrono::seconds(5))) {
        RCLCPP_ERROR(
            get_logger(),
            "MissionExecutorNode::on_activate(): Cannot start mission executor because "
            "/fmu/out/vehicle_status_v1 did not publish a fresh message. Start the PX4 ROS bridge "
            "and verify the FMU is publishing before activating mission execution."
        );
        mission_status_degraded_reason_ = "PX4 vehicle status topic /fmu/out/vehicle_status_v1 is stale or unavailable";
        publishMissionModeStatus();
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    watch.Step("starting the mission executor (PX4 mode registration)");
    try {
        mission_executor_->Start(configurator_, activation_generation);
    } catch (const std::exception & exc) {
        RCLCPP_ERROR(
            get_logger(),
            "MissionExecutorNode::on_activate(): Failed to start mission executor: %s",
            exc.what()
        );
        mission_status_degraded_reason_ = exc.what();
        cleanup();
        publishMissionModeStatus();
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
    } catch (...) {
        RCLCPP_ERROR(
            get_logger(),
            "MissionExecutorNode::on_activate(): Failed to start mission executor: unknown exception"
        );
        mission_status_degraded_reason_ = "unknown mission executor activation failure";
        cleanup();
        publishMissionModeStatus();
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(
        get_logger(), 
        "MissionExecutorNode::on_activate(): Activated"
    );
    mission_status_degraded_reason_.clear();
    publishMissionModeStatus();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn MissionExecutorNode::on_deactivate(
    const rclcpp_lifecycle::State & state
) {
    auto deactivate = iii_drone::diagnostics::HilTrace::event("mission_executor_lifecycle_deactivate_entry");
    deactivate.number("node_address", reinterpret_cast<uintptr_t>(this));
    deactivate.number("lifecycle_activation_generation", lifecycle_activation_generation_);
    deactivate.commit();
    RCLCPP_INFO(get_logger(), "MissionExecutorNode::on_deactivate()");
    iii_drone::utils::TransitionWatch watch(get_logger(), "MissionExecutorNode::on_deactivate()");

    CallbackReturn ret = rclcpp_lifecycle::LifecycleNode::on_deactivate(state);

    if (ret != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            get_logger(), 
            "MissionExecutorNode::on_deactivate(): Failed to deactivate parent class"
        );
        return ret;
    }

    // Mission Executor
    RCLCPP_DEBUG(
        get_logger(), 
        "MissionExecutorNode::on_deactivate(): Deactivating mission executor"
    );
    watch.Step("stopping the mission executor (the tree, the modes and the mode executor)");
    mission_executor_->Stop();
    publishMissionModeStatus();

    RCLCPP_INFO(
        get_logger(), 
        "MissionExecutorNode::on_deactivate(): Deactivated"
    );

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn MissionExecutorNode::on_shutdown(
    const rclcpp_lifecycle::State & state
) {
    RCLCPP_INFO(get_logger(), "MissionExecutorNode::on_shutdown()");

    CallbackReturn ret = rclcpp_lifecycle::LifecycleNode::on_shutdown(state);

    if (ret != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            get_logger(), 
            "MissionExecutorNode::on_shutdown(): Failed to shutdown parent class"
        );
        return ret;
    }

    cleanup();
    publishMissionModeStatus();

    // Create and start thread detached which sleeps for 1 second, then shuts down rclcpp
    std::thread shutdown_thread([this](){
        std::this_thread::sleep_for(std::chrono::seconds(1));
        rclcpp::shutdown();
    });
    shutdown_thread.detach();

    RCLCPP_INFO(get_logger(), "MissionExecutorNode::on_shutdown(): Shutdown completed");

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn MissionExecutorNode::on_error(
    const rclcpp_lifecycle::State & state
) {
    // ERROR, not FATAL: the process lives on (FATAL is for a process end).
    RCLCPP_ERROR(
        get_logger(),
        "MissionExecutorNode: lifecycle error from state %s; see the preceding error",
        state.label().c_str());
    cleanup();
    publishMissionModeStatus();

    return rclcpp_lifecycle::LifecycleNode::on_error(state);

}

void MissionExecutorNode::getMissionCatalogService(
    const std::shared_ptr<iii_drone_interfaces::srv::GetMissionCatalog::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::GetMissionCatalog::Response> response
)
{
    if (mission_catalog_ == nullptr) {
        response->success = false;
        response->message = "installed mission catalog is not initialized";
        RCLCPP_WARN(get_logger(), "MissionExecutorNode: mission catalog listing failed: %s", response->message.c_str());
        return;
    }
    try {
        response->catalog_json = mission_catalog_->catalogJson(
            active_profile_,
            request->include_incompatible
        );
        response->success = true;
        response->message = "installed mission catalog returned";
    } catch (const std::exception & exception) {
        response->success = false;
        response->message = exception.what();
        RCLCPP_WARN(get_logger(), "MissionExecutorNode: mission catalog listing failed: %s", response->message.c_str());
    }
    // Building the catalog document briefly takes a few MB on whichever
    // executor thread took this call; return it as after a selection, and
    // only where a selection could be made (the trim holds each arena's lock
    // for some ms: never under a running mission or an armed vehicle).
    SelectionVehicleEvidence vehicle;
    {
        std::lock_guard<std::mutex> lock(selection_vehicle_mutex_);
        vehicle = selection_vehicle_;
    }
    if (
        (mission_executor_ == nullptr || !mission_executor_->mission_active()) &&
        SelectionVehicleRefusal(vehicle, selection_steady_clock_.now(), active_profile_).empty()
    ) {
        RCLCPP_DEBUG(
            get_logger(),
            "MissionExecutorNode: after the mission catalog listing, %s",
            DescribeHeapRelease(ReleaseFreeHeap()).c_str()
        );
    }
}

void MissionExecutorNode::restoreStoredSelection()
{
    // Called from on_configure with the catalog loaded and the default known.
    selection_store_ = std::make_unique<MissionSelectionStore>(MissionSelectionStore::DefaultDirectory());
    selection_note_.clear();
    selection_persisted_ = true;
    if (selection_store_->directory().empty()) {
        selection_persisted_ = false;
        selection_note_ = "no mission state directory (III_MISSION_STATE_DIR or HOME): a selection is not kept across restarts";
        RCLCPP_WARN(get_logger(), "Mission selection: %s", selection_note_.c_str());
    }
    const auto stored = selection_store_->Load();
    const auto restore = ResolveStoredSelection(stored, *mission_catalog_, active_profile_);
    active_catalog_id_ = restore.catalog_id;
    selection_source_ = restore.source;
    temporary_override_ = active_catalog_id_ != default_catalog_id_;
    if (restore.source == "restored") {
        RCLCPP_INFO(
            get_logger(),
            "Mission selection: restored %s from %s",
            active_catalog_id_.c_str(), selection_store_->path().c_str()
        );
    } else if (restore.source == "fallback") {
        selection_note_ = restore.note;
        // The stale record is removed: the vehicle runs the profile default
        // from now on, and never flips back to an old selection later.
        try {
            selection_store_->Clear();
        } catch (const std::exception & exception) {
            selection_persisted_ = false;
            selection_note_ += std::string("; the stored selection could not be removed: ") + exception.what();
        }
        RCLCPP_WARN(get_logger(), "Mission selection: %s", selection_note_.c_str());
    } else {
        RCLCPP_INFO(get_logger(), "Mission selection: the profile default %s", active_catalog_id_.c_str());
    }
}

void MissionExecutorNode::rememberSelectionRefusal(const std::string & refusal)
{
    last_selection_refusal_ = refusal;
    last_selection_refusal_stamp_ = get_clock()->now();
}

void MissionExecutorNode::selectMissionCatalogEntryService(
    const std::shared_ptr<iii_drone_interfaces::srv::SelectMissionCatalogEntry::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::SelectMissionCatalogEntry::Response> response
)
{
    auto publish_active_identity = [this, &response]() {
        response->active_catalog_id = active_catalog_id_;
        response->active_catalog_hash = mission_catalog_ != nullptr ? mission_catalog_->catalogHash() : "";
        response->temporary_override = temporary_override_;
        if (mission_executor_ != nullptr && mission_executor_->mission_specification() != nullptr) {
            const auto specification = mission_executor_->mission_specification();
            response->active_entry_hash = specification->entry_hash();
            response->active_specification_asset_id = specification->specification_asset_id();
            response->active_behavior_tree_asset_ids = specification->behavior_tree_asset_ids();
        }
    };
    // Every refusal is reported in the response, logged, and kept in the
    // mission status (last_selection_refusal) for every operator to see.
    auto refuse = [this, &response, &publish_active_identity](const std::string & message) {
        response->success = false;
        response->message = message;
        rememberSelectionRefusal(message);
        publish_active_identity();
        publishMissionModeStatus();
        RCLCPP_WARN(get_logger(), "MissionExecutorNode: mission selection refused: %s", message.c_str());
    };

    if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        refuse("mission catalog selection rejected because the mission executor is not active");
        return;
    }

    if (mission_executor_ == nullptr || configurator_ == nullptr || mission_catalog_ == nullptr) {
        refuse("mission catalog selection rejected because the mission runtime is not initialized");
        return;
    }

    const std::string requested_id = request->use_default ? default_catalog_id_ : Trim(request->catalog_id);
    if (
        (!request->use_default && requested_id.empty()) ||
        (request->use_default && !Trim(request->catalog_id).empty()) ||
        requested_id.find_first_of("/\\~$") != std::string::npos
    ) {
        refuse("mission selection accepts exactly one catalog ID or use_default; filesystem paths are forbidden");
        return;
    }

    // Arming is held from here until the selection is applied and stored, so
    // RC or QGC cannot arm a half-changed mission; the vehicle check follows
    // the hold. A selection is made only on the ground, where the hold
    // matters, so it fails safe: without the authority's acceptance (within
    // the client's reply window) nothing is selected.
    std::optional<iii_drone::arming::ArmingHoldClient::Scoped> arming_hold;
    if (arming_hold_client_ != nullptr) {
        arming_hold.emplace(
            *arming_hold_client_,
            kSelectionHoldName,
            "mission selection being applied: " + requested_id,
            kSelectionHoldTimeout
        );
        const std::string hold_refusal =
            iii_drone::arming::ArmingHoldClient::RequiredHoldRefusal(arming_hold->placement());
        if (!hold_refusal.empty()) {
            refuse(
                "mission selection refused: arming cannot be held while it is applied (" + hold_refusal +
                "); nothing was changed. Boot III ('iii system boot') and select again"
            );
            return;
        }
    }

    SelectionVehicleEvidence vehicle;
    {
        std::lock_guard<std::mutex> lock(selection_vehicle_mutex_);
        vehicle = selection_vehicle_;
    }
    if (const auto refusal = SelectionVehicleRefusal(vehicle, selection_steady_clock_.now(), active_profile_);
        !refusal.empty()) {
        refuse("mission selection refused: " + refusal);
        return;
    }

    MissionSpecification::SharedPtr replacement;
    const MissionCatalogEntry * selected_entry = nullptr;
    try {
        selected_entry = &mission_catalog_->entryForProfile(requested_id, active_profile_);
        replacement = std::make_shared<MissionSpecification>(
            mission_catalog_,
            *selected_entry,
            this
        );
    } catch (const std::exception & exception) {
        refuse(exception.what());
        return;
    }

    // A mission whose capabilities (payload, perception, overview) are not
    // active cannot be selected; the flight-basics missions need none.
    const std::string capability_refusal =
        CapabilityGate::Process().RefusalFor(requested_id, replacement->required_capabilities());
    if (!capability_refusal.empty()) {
        refuse(capability_refusal);
        return;
    }

    std::string message;
    const bool success = mission_executor_->SelectMissionSpecification(
        replacement,
        configurator_,
        get_reference_cb_group_,
        message
    );
    replacement.reset();
    // The rebuild ran on whichever executor thread took this call; what it
    // freed would stay resident in that thread's arena (S022, N93).
    const std::string heap_release = DescribeHeapRelease(ReleaseFreeHeap());
    if (!success) {
        RCLCPP_INFO(get_logger(), "MissionExecutorNode: after the refused selection, %s", heap_release.c_str());
        refuse(message);
        return;
    }

    active_catalog_id_ = requested_id;
    temporary_override_ = requested_id != default_catalog_id_;
    mission_status_degraded_reason_.clear();
    last_selection_refusal_.clear();
    std::vector<std::string> warnings;
    if (selected_entry->experimental()) {
        warnings.push_back(selected_entry->experimental_warning);
        // The operator chose it; the warning is in the response: INFO here.
        RCLCPP_INFO(
            get_logger(),
            "EXPERIMENTAL mission catalog entry selected: %s: %s",
            selected_entry->id.c_str(),
            selected_entry->experimental_warning.c_str()
        );
    }

    // The selection is drone state: stored on the vehicle so it survives
    // every restart; --default removes it (the profile default from then on).
    selection_source_ = request->use_default ? "default" : "selected";
    selection_note_.clear();
    selection_persisted_ = true;
    try {
        if (selection_store_ == nullptr || selection_store_->directory().empty()) {
            throw std::runtime_error("no mission state directory (III_MISSION_STATE_DIR or HOME)");
        }
        if (request->use_default) {
            selection_store_->Clear();
        } else {
            selection_store_->Save(StoredMissionSelection{
                requested_id, selected_entry->entry_hash, active_profile_, UtcNowIso8601()
            });
        }
    } catch (const std::exception & exception) {
        selection_persisted_ = false;
        selection_note_ = std::string("the selection is applied but not stored (") + exception.what() +
            "): it does not survive a restart of the mission executor";
        warnings.push_back(selection_note_);
        RCLCPP_ERROR(get_logger(), "Mission selection: %s", selection_note_.c_str());
    }
    std::string warning;
    for (const auto & item : warnings) {
        warning += (warning.empty() ? "" : "; ") + item;
    }

    response->success = true;
    response->message = message + (request->use_default ? " (the profile default; the stored selection is cleared)" : "");
    response->warning = warning;
    publish_active_identity();
    publishMissionModeStatus();
    RCLCPP_INFO(
        get_logger(),
        "MissionExecutorNode: mission selected: %s; %s",
        response->message.c_str(),
        heap_release.c_str()
    );
}

void MissionExecutorNode::checkModeRegistrations() {

    using iii_drone::px4::ModeRegistrationWatchdog;

    if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE ||
        mission_executor_ == nullptr || configurator_ == nullptr || mission_executor_->stopped()) {
        return;
    }

    // A start by lifecycle or selection registered everything anew.
    const uint64_t start_count = mission_executor_->start_count();
    if (start_count != mode_registration_seen_start_count_) {
        mode_registration_seen_start_count_ = start_count;
        mode_registration_watchdog_.Reset();
    }

    if (mission_executor_->mission_active()) {
        return;
    }

    SelectionVehicleEvidence vehicle;
    {
        std::lock_guard<std::mutex> lock(selection_vehicle_mutex_);
        vehicle = selection_vehicle_;
    }
    const rclcpp::Time now = selection_steady_clock_.now();

    ModeRegistrationWatchdog::Observation observation;
    observation.now = ModeRegistrationWatchdog::Clock::now();
    observation.status_fresh = vehicle.status.has_value() &&
        (now - vehicle.status_received).seconds() <= kSelectionVehicleSampleMaxAgeS;
    if (observation.status_fresh) {
        observation.armed = vehicle.status->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
        observation.valid_nav_states_mask = vehicle.status->valid_nav_states_mask;
    }
    observation.registered_modes = mission_executor_->RegisteredPx4Modes();
    observation.owned_mode_refused = mission_executor_->OwnedModeRefused();

    const auto decision = mode_registration_watchdog_.Evaluate(observation);
    switch (decision.action) {
        case ModeRegistrationWatchdog::Action::None:
            return;
        case ModeRegistrationWatchdog::Action::Deferred:
            RCLCPP_WARN(
                get_logger(),
                "Mode re-registration: %s; armed, so the modes are registered anew once disarmed "
                "(the mission cannot start from III Mission until then).",
                decision.reason.c_str()
            );
            return;
        case ModeRegistrationWatchdog::Action::GaveUp:
            RCLCPP_ERROR(
                get_logger(),
                "Mode re-registration: %s; %d re-registrations did not restore them. "
                "Restart the stack ('iii system stop' / 'iii system start') before flying a mission.",
                decision.reason.c_str(),
                ModeRegistrationWatchdog::kMaxAttempts
            );
            return;
        case ModeRegistrationWatchdog::Action::ReRegister:
            break;
    }

    const int attempt = mode_registration_watchdog_.attempts();
    const std::string mission_id = mission_executor_->mission_specification()->catalog_id();

    // On the ground only, with arming held, as a mission selection.
    if (const auto refusal = SelectionVehicleRefusal(vehicle, now, active_profile_); !refusal.empty()) {
        RCLCPP_WARN(
            get_logger(),
            "Mode re-registration: %s; attempt %d/%d skipped: %s.",
            decision.reason.c_str(), attempt, ModeRegistrationWatchdog::kMaxAttempts, refusal.c_str()
        );
        return;
    }
    std::optional<iii_drone::arming::ArmingHoldClient::Scoped> arming_hold;
    if (arming_hold_client_ != nullptr) {
        arming_hold.emplace(
            *arming_hold_client_,
            kModeReregistrationHoldName,
            "PX4 modes being registered anew: " + mission_id,
            kSelectionHoldTimeout
        );
        const std::string hold_refusal =
            iii_drone::arming::ArmingHoldClient::RequiredHoldRefusal(arming_hold->placement());
        if (!hold_refusal.empty()) {
            RCLCPP_WARN(
                get_logger(),
                "Mode re-registration: %s; attempt %d/%d skipped: arming cannot be held (%s).",
                decision.reason.c_str(), attempt, ModeRegistrationWatchdog::kMaxAttempts, hold_refusal.c_str()
            );
            return;
        }
    }

    RCLCPP_WARN(
        get_logger(),
        "Mode re-registration: %s; registering the modes of %s anew (attempt %d/%d).",
        decision.reason.c_str(), mission_id.c_str(), attempt, ModeRegistrationWatchdog::kMaxAttempts
    );
    std::string message;
    const bool success = mission_executor_->ReRegisterModes(configurator_, message);
    mode_registration_seen_start_count_ = mission_executor_->start_count();
    if (!success) {
        RCLCPP_ERROR(
            get_logger(),
            "Mode re-registration of %s failed: %s. Restart the stack before flying a mission.",
            mission_id.c_str(), message.c_str()
        );
        return;
    }
    RCLCPP_INFO(
        get_logger(),
        "Mode re-registration: the modes of %s are registered anew (attempt %d/%d).",
        mission_id.c_str(), attempt, ModeRegistrationWatchdog::kMaxAttempts
    );

}

void MissionExecutorNode::cleanup() {

    RCLCPP_DEBUG(get_logger(), "MissionExecutorNode::cleanup()");

    // Mission Executor
    if (mission_executor_ != nullptr) {
        RCLCPP_INFO(get_logger(), "MissionExecutorNode::cleanup(): Cleaning up mission executor.");
        // Deactivation normally stopped it already.
        if (!mission_executor_->stopped()) mission_executor_->Stop();
        stopOdometryIngress();
        mission_executor_->Cleanup();
        mission_executor_.reset();
        mission_executor_ = nullptr;
    }

    // Configurator
    if (configurator_ != nullptr) {
        RCLCPP_INFO(get_logger(), "MissionExecutorNode::cleanup(): Cleaning up configurator.");
        iii_drone::behavior::gripper_safety::SetProcessLatchCriteriaSource(nullptr);
        configurator_.reset();
        configurator_ = nullptr;
    }

    RCLCPP_DEBUG(get_logger(), "MissionExecutorNode::cleanup(): Cleaned up.");

}

std::vector<std::string> MissionExecutorNode::requiredMissionModes() const {

    if (mission_executor_ == nullptr || mission_executor_->mission_specification() == nullptr) {
        return {};
    }
    return mission_executor_->mission_specification()->mode_keys();

}

std::vector<std::string> MissionExecutorNode::registeredMissionModes() const {

    if (mission_executor_ == nullptr || mission_executor_->mode_provider() == nullptr) {
        return {};
    }
    return mission_executor_->mode_provider()->registered_mode_keys();

}

bool MissionExecutorNode::requiredMissionModesRegistered() const {

    const auto required_modes = requiredMissionModes();
    const auto registered_modes = registeredMissionModes();
    if (required_modes.empty()) {
        return false;
    }
    for (const auto & mode : required_modes) {
        if (std::find(registered_modes.begin(), registered_modes.end(), mode) == registered_modes.end()) {
            return false;
        }
    }
    return true;

}

void MissionExecutorNode::publishMissionModeStatus() {

    if (!mission_status_publisher_) {
        return;
    }

    iii_drone_interfaces::msg::MissionModeStatus msg;
    msg.stamp = get_clock()->now();
    refreshInspectionOverviewCaches();
    populateInspectionStartEligibility(msg);
    msg.active_catalog_id = active_catalog_id_;
    msg.catalog_hash = mission_catalog_ != nullptr ? mission_catalog_->catalogHash() : "";
    msg.default_catalog_id = default_catalog_id_;
    msg.configuration_profile = active_profile_.empty()
        ? ConfigurationProfile(get_parameter(kRuntimeProfileParameter).as_string())
        : active_profile_;
    msg.temporary_override = temporary_override_;
    msg.selection_source = selection_source_;
    msg.selection_note = selection_note_;
    msg.selection_persisted = selection_persisted_;
    msg.selection_store = selection_store_ != nullptr ? selection_store_->path().string() : "";
    msg.last_selection_refusal = last_selection_refusal_;
    msg.last_selection_refusal_stamp = last_selection_refusal_stamp_;
    msg.catalog_ready = mission_catalog_ != nullptr;
    msg.catalog_error = mission_status_degraded_reason_;
    msg.required_modes = requiredMissionModes();
    msg.registered_modes = registeredMissionModes();
    msg.required_modes_registered = requiredMissionModesRegistered();

    if (mission_executor_ != nullptr && mission_executor_->mission_specification() != nullptr) {
        const auto specification = mission_executor_->mission_specification();
        msg.active_catalog_id = specification->catalog_id();
        msg.active_entry_hash = specification->entry_hash();
        msg.active_specification_asset_id = specification->specification_asset_id();
        msg.active_behavior_tree_asset_ids = specification->behavior_tree_asset_ids();
        msg.classification = specification->classification();
        msg.compatible_profiles = specification->compatible_profiles();
        msg.experimental = specification->classification() == "experimental";
        msg.experimental_warning = specification->experimental_warning();
        msg.owned_mode = specification->executor_owned_mode();
        msg.intents = mission_executor_->intentStatuses();
        const auto mode_provider = mission_executor_->mode_provider();
        if (mode_provider != nullptr) {
            for (const auto & mode : *mode_provider) {
                iii_drone_interfaces::msg::MissionModeRegistryEntry entry;
                entry.stamp = msg.stamp;
                entry.mode_key = mode->mode_key();
                entry.display_name = mode->mode_name();
                entry.mode_id = mode->mode_id();
                entry.mode_id_valid = mode->is_registered();
                entry.registered = mode->is_registered();
                entry.active = mode->active();
                entry.tree_running = mode->tree_running();
                entry.tree_finished = mode->tree_finished();
                entry.tree_success = mode->tree_success();
                entry.tree_success_valid = entry.tree_finished;
                entry.degraded_reason = mode->degraded_reason();
                entry.degraded = !entry.degraded_reason.empty();
                msg.modes.push_back(entry);
            }
        }
    }

    if (capability_monitor_ != nullptr) {
        capability_monitor_->Poll();
    }
    if (mission_executor_ != nullptr && mission_executor_->mission_specification() != nullptr) {
        const auto specification = mission_executor_->mission_specification();
        CapabilityGate::Process().SetActiveMission(
            specification->catalog_id(), specification->required_capabilities());
        msg.required_capabilities = specification->required_capabilities();
        const auto missing = CapabilityGate::Process().Missing(specification->required_capabilities());
        for (const auto & capability : missing) {
            msg.missing_capabilities.push_back(capability.capability);
        }
        msg.capability_reason = CapabilityRefusalReason(specification->catalog_id(), missing);
    } else {
        CapabilityGate::Process().SetActiveMission("", {});
    }

    msg.mission_active = mission_executor_ != nullptr && mission_executor_->mission_active();
    if (const auto exit = iii_drone::mission::MissionControl::Process().LastExit()) {
        // Mission Exit is normal operation for an operator; it is reported,
        // not degraded. A failsafe exit is reported with the same fields.
        msg.exit_reason = iii_drone::mission::missionExitReasonLabel(exit->reason);
        msg.exit_px4_nav_state = exit->px4_nav_state;
        const auto since_epoch = std::chrono::duration_cast<std::chrono::nanoseconds>(
            exit->stamp.time_since_epoch()).count();
        msg.exit_stamp = rclcpp::Time(static_cast<int64_t>(since_epoch), RCL_SYSTEM_TIME);
    }
    if (const auto cancelled = iii_drone::px4::MissionStartCancellations::Process().Last()) {
        // PX4 left III Mission during its hold: no mission started (flight
        // timeline mission_start_cancelled, GUI).
        msg.start_cancelled_mission_id = cancelled->mission_id;
        msg.start_cancelled_elapsed_s = static_cast<float>(cancelled->elapsed_s);
        msg.start_cancelled_px4_nav_state = cancelled->px4_nav_state;
        const auto since_epoch = std::chrono::duration_cast<std::chrono::nanoseconds>(
            cancelled->stamp.time_since_epoch()).count();
        msg.start_cancelled_stamp = rclcpp::Time(static_cast<int64_t>(since_epoch), RCL_SYSTEM_TIME);
    }
    msg.degraded_reason = mission_status_degraded_reason_;
    msg.degraded = !mission_status_degraded_reason_.empty() ||
        (msg.mission_active && !msg.required_modes_registered);
    if (!mission_status_degraded_reason_.empty()) {
        msg.degraded_reasons.push_back(mission_status_degraded_reason_);
    }
    if (msg.mission_active && !msg.required_modes_registered) {
        msg.degraded_reasons.push_back("not all mission modes are registered with PX4");
    }
    // A mission holding because the camera cannot give the cable direction
    // (low light, no cable in view) says so instead of silently waiting.
    if (msg.mission_active) {
        if (const auto hold = iii_drone::mission::CameraDirectionState::Process().CurrentHold()) {
            msg.degraded = true;
            msg.degraded_reasons.push_back(*hold);
            if (msg.degraded_reason.empty()) {
                msg.degraded_reason = *hold;
            }
        }
    }
    msg.ready = mission_executor_ != nullptr && !msg.degraded;

    if (msg.degraded) {
        msg.mission_state = iii_drone_interfaces::msg::MissionModeStatus::MISSION_STATE_DEGRADED;
        msg.mission_state_label = "degraded";
    } else if (msg.mission_active) {
        msg.mission_state = iii_drone_interfaces::msg::MissionModeStatus::MISSION_STATE_ACTIVE;
        msg.mission_state_label = "active";
    } else if (mission_executor_ != nullptr) {
        msg.mission_state = iii_drone_interfaces::msg::MissionModeStatus::MISSION_STATE_READY;
        msg.mission_state_label = "ready";
    } else {
        msg.mission_state = iii_drone_interfaces::msg::MissionModeStatus::MISSION_STATE_IDLE;
        msg.mission_state_label = "idle";
    }

    // A lifecycle publisher drops messages while inactive; don't ask it to.
    if (mission_status_publisher_->is_activated()) mission_status_publisher_->publish(msg);

}

void MissionExecutorNode::refreshInspectionOverviewCaches() {
    if (
        powerline_overview_client_ &&
        powerline_overview_client_->service_is_ready() &&
        !powerline_overview_request_pending_.exchange(true)
    ) {
        auto request = std::make_shared<iii_drone_interfaces::srv::GetPowerlineOverview::Request>();
        powerline_overview_client_->async_send_request(
            request,
            [this](rclcpp::Client<iii_drone_interfaces::srv::GetPowerlineOverview>::SharedFuture future) {
                try {
                    std::lock_guard<std::mutex> lock(inspection_overview_mutex_);
                    powerline_overview_response_ = future.get();
                } catch (const std::exception & exc) {
                    RCLCPP_WARN(get_logger(), "Failed to refresh powerline overview: %s", exc.what());
                }
                powerline_overview_request_pending_ = false;
            }
        );
    }
    if (
        pylon_overview_client_ &&
        pylon_overview_client_->service_is_ready() &&
        !pylon_overview_request_pending_.exchange(true)
    ) {
        auto request = std::make_shared<iii_drone_interfaces::srv::GetPylonOverview::Request>();
        pylon_overview_client_->async_send_request(
            request,
            [this](rclcpp::Client<iii_drone_interfaces::srv::GetPylonOverview>::SharedFuture future) {
                try {
                    std::lock_guard<std::mutex> lock(inspection_overview_mutex_);
                    pylon_overview_response_ = future.get();
                } catch (const std::exception & exc) {
                    RCLCPP_WARN(get_logger(), "Failed to refresh pylon overview: %s", exc.what());
                }
                pylon_overview_request_pending_ = false;
            }
        );
    }
}

void MissionExecutorNode::populateInspectionStartEligibility(
    iii_drone_interfaces::msg::MissionModeStatus & msg
) {
    auto & output = msg.inspection_start_eligibility;
    output.stamp = msg.stamp;
    if (mission_executor_ == nullptr) {
        output.failure_reasons.push_back("mission executor is unavailable");
        return;
    }
    const auto position = mission_executor_->currentPosition();
    if (!position) {
        output.failure_reasons.push_back("vehicle odometry has not been received");
        return;
    }

    iii_drone_interfaces::srv::GetPowerlineOverview::Response::SharedPtr powerline;
    iii_drone_interfaces::srv::GetPylonOverview::Response::SharedPtr pylons;
    {
        std::lock_guard<std::mutex> lock(inspection_overview_mutex_);
        powerline = powerline_overview_response_;
        pylons = pylon_overview_response_;
    }
    if (!powerline || !powerline->success) {
        output.failure_reasons.push_back(
            powerline && !powerline->message.empty()
                ? "stored powerline overview is unavailable: " + powerline->message
                : "stored powerline overview is unavailable"
        );
        return;
    }
    if (!pylons || !pylons->success || !pylons->valid || pylons->stored_pylon_overview.pylons.size() != 2) {
        output.failure_reasons.push_back(
            pylons && !pylons->message.empty() && !pylons->valid
                ? "exactly two valid stored pylons are required: " + pylons->message
                : "exactly two valid stored pylons are required"
        );
        return;
    }
    // Both overviews are world coordinates of the PX4 origin they were read
    // under; right after an origin change the two cached reads can differ.
    if (const std::string mismatch = iii_drone::mission::overview_gnss::originMismatchReason(
            "the stored pylon overview",
            pylons->stored_pylon_overview.world_origin,
            powerline->world_origin
        ); !mismatch.empty()) {
        output.failure_reasons.push_back(mismatch);
        return;
    }
    const auto configuration = mission_executor_->phaseWaypointConfiguration();
    if (!configuration) {
        output.failure_reasons.push_back("inspection geometry configuration is unavailable");
        return;
    }

    try {
        iii_drone::adapters::PowerlineAdapter powerline_adapter(powerline->stored_powerline);
        iii_drone::types::point_t pylon_a;
        pylon_a << pylons->stored_pylon_overview.pylons.at(0).x,
            pylons->stored_pylon_overview.pylons.at(0).y, 0.0;
        iii_drone::types::point_t pylon_b;
        pylon_b << pylons->stored_pylon_overview.pylons.at(1).x,
            pylons->stored_pylon_overview.pylons.at(1).y, 0.0;
        const auto eligibility = iii_drone::behavior::EvaluateCorridorInspectionStart(
            powerline_adapter.GetPoints(),
            powerline_adapter.projection_plane().normal,
            pylon_a,
            pylon_b,
            *position,
            configuration->GetParameter("/inspection_demo/inspection_clearance_m").as_double(),
            configuration->GetParameter("/inspection_demo/pylon_end_clearance_m").as_double(),
            configuration->GetParameter("/inspection_demo/pylon_structure_extent_m").as_double(),
            configuration->GetParameter("/inspection_demo/pylon_span_margin_m").as_double(),
            configuration->GetParameter(
                "/inspection_demo/max_pylon_powerline_direction_mismatch_rad"
            ).as_double()
        );
        output.evaluable = eligibility.evaluable;
        output.eligible = eligibility.eligible;
        output.side = eligibility.side;
        output.measured_lateral_clearance_m = eligibility.measured_lateral_clearance_m;
        output.required_lateral_clearance_m = eligibility.required_lateral_clearance_m;
        output.between_pylons = eligibility.between_pylons;
        output.distance_from_start_boundary_m = eligibility.distance_from_start_boundary_m;
        output.distance_to_end_boundary_m = eligibility.distance_to_end_boundary_m;
        output.pylon_span_margin_m = eligibility.pylon_span_margin_m;
        output.ingress_point_valid = eligibility.ingress_point_valid;
        output.ingress_point.x = eligibility.ingress_point[0];
        output.ingress_point.y = eligibility.ingress_point[1];
        output.ingress_point.z = eligibility.ingress_point[2];
        output.failure_reasons = eligibility.failure_reasons;
    } catch (const std::exception & exc) {
        output.failure_reasons.push_back(
            std::string("inspection eligibility evaluation failed: ") + exc.what()
        );
    }
}

int main(int argc, char **argv) {

    setvbuf(stdout, NULL, _IONBF, BUFSIZ);
    rclcpp::init(argc, argv);

    iii_drone::utils::MultiThreadedExecutor executor;

    auto node = std::make_shared<MissionExecutorNode>(
        executor
    );

    executor.add_node(node->get_node_base_interface());

   try {
        
        executor.spin();
        node.reset();

    } catch(const std::exception& e) {
        RCLCPP_FATAL(node->get_logger(), "MissionExecutorNode main loop failed: %s", e.what());
        node.reset();

    }
    
	if (rclcpp::ok()) {
		node.reset();
		rclcpp::shutdown();
	}

    return 0;

}

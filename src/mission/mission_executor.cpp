/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/mission/mission_executor.hpp>
#include <iii_drone_mission/utils/sim_time.hpp>
#include <iii_drone_mission/mission/profile_restrictions.hpp>
#include <iii_drone_mission/px4/unregistration_pacing.hpp>
#include <iii_drone_core/diagnostics/hil_trace.hpp>

#include <algorithm>
#include <chrono>
#include <thread>

using namespace iii_drone::utils;
using namespace iii_drone::mission;
using namespace iii_drone::control::maneuver;
using namespace iii_drone::adapters::px4;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

MissionExecutor::MissionExecutor(
    rclcpp_lifecycle::LifecycleNode * node,
    tf2_ros::Buffer::SharedPtr tf_buffer,
    MissionSpecification::SharedPtr mission_specification,
    rclcpp::CallbackGroup::SharedPtr odometry_sub_callback_group,
    rclcpp::Executor & executor,
    std::string runtime_profile
) : node_(node),
    tf_buffer_(tf_buffer),
    odometry_sub_callback_group_(odometry_sub_callback_group),
    executor_(executor),
    runtime_profile_(std::move(runtime_profile))
{

    RCLCPP_INFO(node->get_logger(), "MissionExecutor::MissionExecutor(): Initializing.");

    if (mission_specification == nullptr) {
        throw std::runtime_error("MissionExecutor requires a catalog-backed mission specification");
    }
    mission_specification_ = std::move(mission_specification);
    runtime_intent_buffer_ = std::make_shared<RuntimeIntentBuffer>();

    // Subscription
    vehicle_odometry_adapter_history_ = std::make_shared<History<VehicleOdometryAdapter>>(2);

    // odometry_sub_callback_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

	rclcpp::QoS px4_sub_qos(rclcpp::KeepLast(1));
	px4_sub_qos.transient_local();
	px4_sub_qos.best_effort();

    auto sub_opts = rclcpp::SubscriptionOptions();
    sub_opts.callback_group = odometry_sub_callback_group_;

    odometry_sub_ = node->create_subscription<px4_msgs::msg::VehicleOdometry>(
        "/fmu/out/vehicle_odometry",
        px4_sub_qos,
        // Captures only the shared history: this callback runs on its own
        // group and may still be delivering while the executor is destroyed.
        [history = vehicle_odometry_adapter_history_](const px4_msgs::msg::VehicleOdometry::SharedPtr msg) {
            history->Store(VehicleOdometryAdapter(*msg));
        },
        sub_opts
    );

    // Tree provider. Its node ignores global arguments (the executor's remaps
    // would rename it), so it gets the executor's managed parameter overrides
    // (the profile parameter file's values) explicitly.
    std::vector<rclcpp::Parameter> managed_parameter_overrides;
    for (const auto & [name, value] :
         node->get_node_parameters_interface()->get_parameter_overrides()) {
        if (!name.empty() && name.front() == '/') {
            managed_parameter_overrides.emplace_back(name, value);
        }
    }
    // And the executor's use_sim_time: its timeouts judge the (simulated) vehicle.
    managed_parameter_overrides.push_back(
        iii_drone::mission::InheritedUseSimTime(*node->get_node_parameters_interface()));
    tree_provider_ = std::make_shared<iii_drone::behavior::TreeProvider>(
        tf_buffer_,
        mission_specification_,
        runtime_intent_buffer_,
        managed_parameter_overrides
    );

    executor_.add_node(tree_provider_);

    RCLCPP_INFO(node->get_logger(), "MissionExecutor::MissionExecutor(): Initialized.");

}

MissionExecutor::~MissionExecutor() {

    RCLCPP_INFO(node_->get_logger(), "MissionExecutor::~MissionExecutor(): Removing tree provider node from executor.");

    if (is_started_) Stop();

    if (is_configured_) Cleanup();

    executor_.remove_node(tree_provider_);

    RCLCPP_INFO(node_->get_logger(), "MissionExecutor::~MissionExecutor(): Destroying MissionExecutor.");

}

std::optional<iii_drone::types::point_t> MissionExecutor::currentPosition() const {
    try {
        return vehicle_odometry_adapter_history_->operator()().ToState().position();
    } catch (const std::runtime_error &) {
        return std::nullopt;
    }
}

iii_drone::configuration::Configuration::SharedPtr
MissionExecutor::phaseWaypointConfiguration() const {
    return tree_provider_ ? tree_provider_->phaseWaypointConfiguration() : nullptr;
}

void MissionExecutor::Configure(
    iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>::SharedPtr configurator,
    rclcpp::CallbackGroup::SharedPtr get_reference_cb_group
) {

    if (is_configured_) {
        RCLCPP_WARN(node_->get_logger(), "MissionExecutor::Configure(): Already configured.");
        return;
    }

    RCLCPP_DEBUG(node_->get_logger(), "MissionExecutor::Configure()");

    // Defense in depth behind the catalog build: never load a tree that uses
    // a behavior node the runtime profile does not allow.
    RequireMissionAllowedInProfile(*mission_specification_, runtime_profile_);

    // Maneuver reference client
    maneuver_reference_client_ = std::make_shared<ManeuverReferenceClient>(
        node_,
        vehicle_odometry_adapter_history_,
        configurator->GetConfiguration("maneuver_reference_client"),
        get_reference_cb_group
    );

    tree_provider_->Configure(
        maneuver_reference_client_
    );

    registerIntentServices();

    is_configured_ = true;

}

void MissionExecutor::Cleanup() {

    if (!is_configured_) {
        RCLCPP_WARN(node_->get_logger(), "MissionExecutor::Cleanup(): Not configured.");
        return;
    }

    tree_provider_->Cleanup();
    unregisterIntentServices();
    runtime_intent_buffer_->Clear();

    maneuver_reference_client_.reset();
    maneuver_reference_client_ = nullptr;

    is_configured_ = false;

}

void MissionExecutor::Start(
    iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>::SharedPtr configurator,
    uint64_t lifecycle_activation_generation
) {

    lifecycle_activation_generation_ = lifecycle_activation_generation;

    auto start = iii_drone::diagnostics::HilTrace::event("mission_executor_start");
    start.number("executor_address", reinterpret_cast<uintptr_t>(this));
    start.number("lifecycle_activation_generation", lifecycle_activation_generation);
    start.boolean("already_started", is_started_);
    start.commit();

    if (is_started_) {
        RCLCPP_WARN(node_->get_logger(), "MissionExecutor::Start(): Already started.");
        return;
    }

    RCLCPP_DEBUG(node_->get_logger(), "MissionExecutor::Start(): Initializing mode provider.");

    // Modes provider, on the one px4_mode node this executor keeps for all
    // its providers (a mission selection replaces the provider, not the node).
    px4_mode_node_ = iii_drone::px4::ModeProvider::ModeNode(px4_mode_node_);
    mode_provider_ = std::make_shared<iii_drone::px4::ModeProvider>(
        tree_provider_,
        mission_specification_,
        node_,
        maneuver_reference_client_,
        configurator->GetConfiguration("mode_provider"),
        lifecycle_activation_generation,
        px4_mode_node_
    );

    RCLCPP_DEBUG(node_->get_logger(), "MissionExecutor::Start(): Initializing mode executor.");

    generic_mode_executor_ = std::make_shared<iii_drone::px4::GenericModeExecutor>(
        *mode_provider_->GetMode(mission_specification_->executor_owned_mode()),
        "mode_executor",
        mission_specification_,
        mode_provider_,
        configurator->GetConfiguration("mode_executor")
    );

    RCLCPP_DEBUG(node_->get_logger(), "MissionExecutor::Start(): Registering mode executor.");

    if (!generic_mode_executor_->doRegister()) {
        RCLCPP_ERROR(node_->get_logger(), "MissionExecutor::Start(): PX4 did not register the mode executor: "
            "is PX4 running and its uXRCE-DDS link up? The mission cannot start");
        throw std::runtime_error("MissionExecutor::Start(): PX4 did not register the mode executor (is the PX4 link up?)");
    }

    RCLCPP_DEBUG(node_->get_logger(), "MissionExecutor::Start(): Registering modes.");

    mode_provider_->Register();

    registerMissionSwitchMode();

    // Arming is not gated here: III's arming authority (a boot service)
    // owns the one PX4 arming check, so a mission restart never drops it.

    executor_.add_node(mode_provider_->mode_node());

    is_started_ = true;
    ++start_count_;

    auto started = iii_drone::diagnostics::HilTrace::event("mission_executor_started");
    started.number("executor_address", reinterpret_cast<uintptr_t>(this));
    started.number("mode_provider_address", reinterpret_cast<uintptr_t>(mode_provider_.get()));
    started.number("lifecycle_activation_generation", lifecycle_activation_generation);
    started.number("mode_count", static_cast<uint64_t>(mode_provider_->mode_keys().size()));
    started.commit();

}

namespace {

// rclcpp's remove_node() stops new callbacks of a node but does not wait for
// ones already running on other executor threads. The PX4 modes and the mode
// executor capture raw `this` in their callbacks, so they may only be
// destroyed once every callback group of their node is idle. All of the
// node's executor-spun groups are MutuallyExclusive, whose
// can_be_taken_from() is false exactly while one of their callbacks runs.
void waitForNodeCallbacksIdle(const rclcpp::Node::SharedPtr & node) {
    using namespace std::chrono_literals;
    const auto start = std::chrono::steady_clock::now();
    auto next_warning = start + 1s;
    int consecutive_idle = 0;
    // A callback taken just before the removal may start after one idle
    // sample; require a few consecutive idle observations.
    while (consecutive_idle < 3) {
        bool idle = true;
        node->for_each_callback_group([&idle](const rclcpp::CallbackGroup::SharedPtr & group) {
            if (group->type() == rclcpp::CallbackGroupType::MutuallyExclusive &&
                !group->can_be_taken_from().load()) {
                idle = false;
            }
        });
        consecutive_idle = idle ? consecutive_idle + 1 : 0;
        const auto now = std::chrono::steady_clock::now();
        if (!idle && now >= next_warning) {
            RCLCPP_WARN(
                node->get_logger(),
                "MissionExecutor::Stop(): waiting %.1f s for running px4_mode callbacks before destroying the modes",
                std::chrono::duration<double>(now - start).count()
            );
            next_warning = now + 1s;
        }
        std::this_thread::sleep_for(5ms);
    }
}

} // namespace

void MissionExecutor::registerMissionSwitchMode() {

    std::weak_ptr<iii_drone::px4::ModeProvider> provider = mode_provider_;
    const std::string owned_key = mission_specification_->executor_owned_mode();

    mission_switch_mode_ = std::make_shared<iii_drone::px4::MissionSwitchMode>(
        *mode_provider_->mode_node(),
        [provider, owned_key]() {
            auto locked = provider.lock();
            if (!locked) {
                return px4_ros2::ModeBase::kModeIDInvalid;
            }
            auto mode = locked->GetMode(owned_key);
            return mode ? mode->id() : px4_ros2::ModeBase::kModeIDInvalid;
        },
        mission_specification_->catalog_id()
    );

    // The mode executor's registration checked the FMU and the messages.
    mission_switch_mode_->SkipRegistrationChecks();

    // The switch is a convenience next to the GUI's start: without it the
    // mission still runs, so a refused registration (e.g. another replacer of
    // PX4's Mission mode) is reported, not fatal.
    if (!mission_switch_mode_->doRegister()) {
        RCLCPP_ERROR(
            node_->get_logger(),
            "MissionExecutor::Start(): The RC switch's Mission position could not be bound to this mission "
            "(registering '%s' failed); start the mission from the GUI.",
            iii_drone::px4::MissionSwitchMode::kName
        );
        mission_switch_mode_.reset();
        return;
    }
    mission_switch_mode_->GuardControlMode();

    RCLCPP_INFO(
        node_->get_logger(),
        "MissionExecutor::Start(): PX4's Mission mode (the RC switch) starts this mission's owned mode '%s'.",
        owned_key.c_str()
    );

}

std::vector<iii_drone::px4::ModeRegistrationWatchdog::RegisteredMode> MissionExecutor::RegisteredPx4Modes() const {

    std::lock_guard<std::mutex> lock(lifecycle_mutex_);

    std::vector<iii_drone::px4::ModeRegistrationWatchdog::RegisteredMode> modes;
    if (!is_started_ || mode_provider_ == nullptr) {
        return modes;
    }
    for (const auto & key : mode_provider_->registered_mode_keys()) {
        const auto mode = mode_provider_->GetMode(key);
        if (mode != nullptr && mode->id() != px4_ros2::ModeBase::kModeIDInvalid) {
            modes.push_back({key, static_cast<uint8_t>(mode->id())});
        }
    }
    if (mission_switch_mode_ != nullptr && mission_switch_mode_->id() != px4_ros2::ModeBase::kModeIDInvalid) {
        modes.push_back({iii_drone::px4::MissionSwitchMode::kName, static_cast<uint8_t>(mission_switch_mode_->id())});
    }
    return modes;

}

bool MissionExecutor::OwnedModeRefused() const {

    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    return mission_switch_mode_ != nullptr && mission_switch_mode_->OwnedModeRefused();

}

uint64_t MissionExecutor::start_count() const {

    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    return start_count_;

}

bool MissionExecutor::ReRegisterModes(
    iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>::SharedPtr configurator,
    std::string & message
) {

    std::lock_guard<std::mutex> lock(lifecycle_mutex_);

    if (!is_started_) {
        message = "the mission executor is not started";
        return false;
    }
    if (mission_active()) {
        message = "a mission is active";
        return false;
    }

    // As a mission selection does: unregister everything, register anew.
    try {
        Stop();
        Start(configurator, lifecycle_activation_generation_);
    } catch (const std::exception & exception) {
        message = exception.what();
        return false;
    } catch (...) {
        message = "unknown failure";
        return false;
    }
    message = "modes registered anew";
    return true;

}

void MissionExecutor::Stop() {

    auto stop = iii_drone::diagnostics::HilTrace::event("mission_executor_stop");
    stop.number("executor_address", reinterpret_cast<uintptr_t>(this));
    stop.boolean("started", is_started_);
    stop.number("mode_provider_address", reinterpret_cast<uintptr_t>(mode_provider_.get()));
    stop.commit();

    if (!is_started_ && generic_mode_executor_ == nullptr && mode_provider_ == nullptr) {
        RCLCPP_WARN(node_->get_logger(), "MissionExecutor::Stop(): Already stopped.");
        return;
    }

    rclcpp::Node::SharedPtr mode_node = nullptr;
    if (mode_provider_ != nullptr) {
        mode_node = mode_provider_->mode_node();
    }

    // Quiesce the mode node before destroying anything its callbacks use.
    if (mode_node != nullptr) {
        executor_.remove_node(
            mode_node,
            true
        );
        waitForNodeCallbacksIdle(mode_node);
    }

    // Each unregistration reaches PX4 on its own (PaceUnregistration).
    // Unregister it first: PX4 accepts one replacement of its Mission mode,
    // and the next selected mission registers its own.
    if (mission_switch_mode_ != nullptr) {
        mission_switch_mode_.reset();
        iii_drone::px4::PaceUnregistration();
    }

    if (generic_mode_executor_ != nullptr) {
        generic_mode_executor_.reset();
        iii_drone::px4::PaceUnregistration();
    }
    generic_mode_executor_ = nullptr;

    if (mode_provider_ != nullptr) {
        mode_provider_->Stop();
        mode_provider_->Cleanup();
    }

    mode_provider_.reset();
    mode_provider_ = nullptr;

    is_started_ = false;

    auto stopped = iii_drone::diagnostics::HilTrace::event("mission_executor_stopped");
    stopped.number("executor_address", reinterpret_cast<uintptr_t>(this));
    stopped.commit();

}

bool MissionExecutor::SelectMissionSpecification(
    MissionSpecification::SharedPtr replacement,
    iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>::SharedPtr configurator,
    rclcpp::CallbackGroup::SharedPtr get_reference_cb_group,
    std::string & message
) {

    std::lock_guard<std::mutex> lock(lifecycle_mutex_);

    if (mission_active()) {
        message = "mission catalog selection rejected because a mission is active";
        return false;
    }

    if (replacement == nullptr) {
        message = "mission catalog selection rejected because the replacement is null";
        return false;
    }
    try {
        replacement->GetMissionSpecificationEntry(replacement->executor_owned_mode());
        RequireMissionAllowedInProfile(*replacement, runtime_profile_);
    } catch (const std::exception & exception) {
        message = "mission catalog selection rejected while validating " +
            replacement->catalog_id() + ": " + exception.what();
        return false;
    }

    const bool was_configured = is_configured_;
    const bool was_started = is_started_;
    const auto previous_specification = mission_specification_;

    if (tree_provider_ != nullptr && was_configured) {
        tree_provider_->ClearGlobalBlackboard("mission catalog selection");
    }
    if (runtime_intent_buffer_ != nullptr) {
        runtime_intent_buffer_->Clear();
    }

    if (was_started) {
        Stop();
    }
    if (was_configured) {
        Cleanup();
    }

    if (rebuildWithMissionSpecification(
        replacement,
        was_configured,
        was_started,
        configurator,
        get_reference_cb_group,
        message
    )) {
        message = "mission catalog selection applied: " + replacement->catalog_id();
        return true;
    }

    const std::string replacement_failure = message;
    std::string rollback_message;
    if (!rebuildWithMissionSpecification(
        previous_specification,
        was_configured,
        was_started,
        configurator,
        get_reference_cb_group,
        rollback_message
    )) {
        message = "mission catalog selection failed and rollback failed. Replacement failure: " +
            replacement_failure + "; rollback failure: " + rollback_message;
        return false;
    }

    message = "mission catalog selection failed and previous entry was restored. Replacement failure: " +
        replacement_failure;
    return false;

}

bool MissionExecutor::rebuildWithMissionSpecification(
    MissionSpecification::SharedPtr mission_specification,
    bool configure_after_rebuild,
    bool start_after_rebuild,
    iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>::SharedPtr configurator,
    rclcpp::CallbackGroup::SharedPtr get_reference_cb_group,
    std::string & message
) {

    if (mission_specification == nullptr) {
        message = "cannot rebuild mission executor with null mission specification";
        return false;
    }

    try {
        if (is_started_) {
            Stop();
        }
        if (is_configured_) {
            Cleanup();
        }

        mission_specification_ = mission_specification;
        tree_provider_->SetMissionSpecification(mission_specification_);
        if (runtime_intent_buffer_ != nullptr) {
            runtime_intent_buffer_->Clear();
        }

        if (configure_after_rebuild) {
            Configure(configurator, get_reference_cb_group);
        }
        if (start_after_rebuild) {
            Start(configurator, lifecycle_activation_generation_);
        }
    } catch (const std::exception & exception) {
        message = exception.what();
        return false;
    } catch (...) {
        message = "unknown mission executor rebuild failure";
        return false;
    }

    message = "mission executor rebuilt with catalog entry " + mission_specification_->catalog_id();
    return true;

}

void MissionExecutor::registerIntentServices() {

    unregisterIntentServices();

    {
        std::lock_guard<std::mutex> lock(intent_status_mutex_);
        intent_statuses_.clear();
        for (const auto & intent_service : mission_specification_->intent_services()) {
            iii_drone_interfaces::msg::MissionIntentStatus status;
            status.service_name = intent_service.service_name;
            status.flag_name = intent_service.flag_name;
            status.intent_key = intent_service.flag_name == "inspection_demo.manual_recharge_requested"
                ? "trigger_recharge_now"
                : intent_service.flag_name == "charging.stay_on_cable"
                    ? "stay_on_cable"
                    : intent_service.flag_name == "charging.interrupt_requested"
                        ? "interrupt_recharging_now"
                        : intent_service.flag_name;
            status.lifecycle = "cleared";
            intent_statuses_[intent_service.service_name] = status;
        }
    }

    for (const auto & intent_service : mission_specification_->intent_services()) {
        RCLCPP_INFO(
            node_->get_logger(),
            "MissionExecutor::registerIntentServices(): Registering runtime intent service %s for flag %s",
            intent_service.service_name.c_str(),
            intent_service.flag_name.c_str()
        );

        intent_services_[intent_service.service_name] = node_->create_service<std_srvs::srv::SetBool>(
            intent_service.service_name,
            [this, intent_service](
                const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                std::shared_ptr<std_srvs::srv::SetBool::Response> response
            ) {
                const int64_t now_nanoseconds = node_->get_clock()->now().nanoseconds();
                builtin_interfaces::msg::Time stamp;
                stamp.sec = static_cast<int32_t>(now_nanoseconds / 1000000000LL);
                stamp.nanosec = static_cast<uint32_t>(now_nanoseconds % 1000000000LL);
                const std::string active_mode_key = activeModeKey();
                // 0: the mode it was validated against ended meanwhile.
                const uint64_t sequence_id = intentServiceValidForMode(intent_service, active_mode_key)
                    ? runtime_intent_buffer_->Enqueue(
                        intent_service.flag_name,
                        request->data,
                        stamp,
                        intent_service.valid_modes.empty() ? "" : active_mode_key)
                    : 0;
                if (sequence_id == 0) {
                    response->success = false;
                    response->message = "runtime intent service is not valid for active mode '" + activeModeKey() + "'";
                    {
                        std::lock_guard<std::mutex> lock(intent_status_mutex_);
                        auto & status = intent_statuses_[intent_service.service_name];
                        status.stamp = stamp;
                        status.lifecycle = "rejected";
                        status.detail = response->message;
                    }
                    RCLCPP_WARN(
                        node_->get_logger(),
                        "MissionExecutor::runtimeIntentServiceCallback(): Rejected %s: %s",
                        intent_service.service_name.c_str(),
                        response->message.c_str()
                    );
                    return;
                }

                response->success = true;
                response->message = "runtime intent enqueued seq=" + std::to_string(sequence_id);
                std::string served_detail;
                const bool served = runtime_intent_buffer_->Served(sequence_id, served_detail);
                if (served) {
                    response->message = "runtime intent seq=" + std::to_string(sequence_id) + " " + served_detail;
                }
                {
                    std::lock_guard<std::mutex> lock(intent_status_mutex_);
                    auto & status = intent_statuses_[intent_service.service_name];
                    status.stamp = stamp;
                    status.value = request->data;
                    status.sequence_id = sequence_id;
                    status.lifecycle = request->data ? "acknowledged_onboard" : "cleared";
                    status.detail = response->message;
                }
                if (served) {
                    RCLCPP_INFO(
                        node_->get_logger(),
                        "MissionExecutor::runtimeIntentServiceCallback(): Runtime intent seq=%llu flag=%s via %s: %s",
                        static_cast<unsigned long long>(sequence_id),
                        intent_service.flag_name.c_str(),
                        intent_service.service_name.c_str(),
                        served_detail.c_str()
                    );
                    return;
                }
                RCLCPP_INFO(
                    node_->get_logger(),
                    "MissionExecutor::runtimeIntentServiceCallback(): Enqueued runtime intent seq=%llu flag=%s value=%s via %s",
                    static_cast<unsigned long long>(sequence_id),
                    intent_service.flag_name.c_str(),
                    request->data ? "true" : "false",
                    intent_service.service_name.c_str()
                );
            }
        );
    }
}

void MissionExecutor::unregisterIntentServices() {

    intent_services_.clear();

}

std::vector<iii_drone_interfaces::msg::MissionIntentStatus> MissionExecutor::intentStatuses() const {
    std::lock_guard<std::mutex> lock(intent_status_mutex_);
    std::vector<iii_drone_interfaces::msg::MissionIntentStatus> statuses;
    statuses.reserve(intent_statuses_.size());
    for (const auto & item : intent_statuses_) {
        statuses.push_back(item.second);
        auto & status = statuses.back();
        std::string ended_mode_key;
        std::string served_detail;
        if (status.lifecycle == "acknowledged_onboard" &&
            runtime_intent_buffer_->Served(status.sequence_id, served_detail)) {
            // Served by what was already under way: the request had its
            // effect, so it follows that effect (recharging, then completed).
            status.detail = "runtime intent " + served_detail;
        } else if (status.lifecycle == "acknowledged_onboard" &&
            runtime_intent_buffer_->Expired(status.sequence_id, ended_mode_key)) {
            status.lifecycle = "rejected";
            status.detail = "runtime intent expired: " + ended_mode_key +
                " ended before it was applied";
        }
    }
    return statuses;
}

bool MissionExecutor::intentServiceValidForMode(
    const mission_intent_service_t & intent_service,
    const std::string & active_mode_key
) const {

    if (intent_service.valid_modes.empty()) {
        return true;
    }

    return std::find(
        intent_service.valid_modes.begin(),
        intent_service.valid_modes.end(),
        active_mode_key
    ) != intent_service.valid_modes.end();

}

std::string MissionExecutor::activeModeKey() const {

    if (generic_mode_executor_ == nullptr || !generic_mode_executor_->active()) {
        return "";
    }
    return generic_mode_executor_->current_mode_key();

}

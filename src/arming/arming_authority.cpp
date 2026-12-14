/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/arming/arming_authority.hpp>

#include <cmath>
#include <cstdlib>
#include <exception>
#include <sstream>
#include <utility>

#include <px4_msgs/msg/arming_check_request.hpp>
#include <px4_ros2/utils/message_version.hpp>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone {
namespace arming {

namespace {

double seconds(ArmingAuthority::Clock::duration duration) {
    return std::chrono::duration<double>(duration).count();
}

std::string describeHolds(const std::vector<ArmingHoldEntry> & holds) {
    std::ostringstream text;
    for (std::size_t i = 0; i < holds.size(); ++i) {
        text << (i == 0 ? "" : "; ") << holds[i].owner << ": " << holds[i].reason;
    }
    return text.str();
}

} // namespace

ArmingAuthority::ArmingAuthority(rclcpp::Node::SharedPtr node)
    : ArmingAuthority(std::move(node), Options{}) {}

ArmingAuthority::Options ArmingAuthority::OptionsFromEnvironment(const rclcpp::Logger & logger) {
    Options options;
    auto seconds_from = [&logger](const char * name, double fallback, double low, double high) {
        const char * text = std::getenv(name);
        if (text == nullptr || *text == '\0') {
            return fallback;
        }
        char * end = nullptr;
        const double value = std::strtod(text, &end);
        if (end == text || *end != '\0' || !std::isfinite(value) || value < low || value > high) {
            RCLCPP_ERROR(logger, "Arming authority: %s='%s' is not a number of seconds in [%.1f, %.1f]; using %.1f.",
                         name, text, low, high, fallback);
            return fallback;
        }
        return value;
    };
    options.max_ttl_s = seconds_from("III_ARMING_AUTHORITY_MAX_TTL_S", options.max_ttl_s, 1.0, 300.0);
    options.px4_lost_after = std::chrono::milliseconds(static_cast<int64_t>(
        1000.0 * seconds_from("III_ARMING_AUTHORITY_PX4_LOST_AFTER_S",
                              seconds(options.px4_lost_after), 4.0, 60.0)));
    if (const char * name = std::getenv("III_ARMING_AUTHORITY_REGISTRATION_NAME"); name != nullptr && *name != '\0') {
        if (std::string(name).size() < 25) {
            options.registration_name = name;
        } else {
            RCLCPP_ERROR(logger, "Arming authority: III_ARMING_AUTHORITY_REGISTRATION_NAME='%s' has 25 characters or "
                         "more; using '%s'.", name, options.registration_name.c_str());
        }
    }
    if (const char * prefix = std::getenv("III_ARMING_AUTHORITY_PX4_TOPIC_PREFIX"); prefix != nullptr) {
        options.px4_topic_namespace_prefix = prefix;
    }
    return options;
}

ArmingAuthority::ArmingAuthority(rclcpp::Node::SharedPtr node, Options options)
    : node_(std::move(node)),
      options_(std::move(options)),
      registry_(options_.max_ttl_s) {

    const auto status_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    status_pub_ = node_->create_publisher<iii_drone_interfaces::msg::ArmingAuthorityStatus>(
        kStatusTopic,
        status_qos
    );

    hold_service_ = node_->create_service<iii_drone_interfaces::srv::SetArmingHold>(
        kHoldService,
        [this](
            const std::shared_ptr<iii_drone_interfaces::srv::SetArmingHold::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::SetArmingHold::Response> response
        ) {
            onHold(request, response);
        }
    );

    expiry_timer_ = node_->create_wall_timer(options_.expiry_period, [this]() { onExpiry(); });
    status_timer_ = node_->create_wall_timer(options_.status_period, [this]() { publishStatus(); });

    if (!options_.register_with_px4) {
        setPx4State(false, "PX4 registration disabled");
    }
    publishStatus();

}

ArmingAuthority::~ArmingAuthority() {
    Stop();
}

void ArmingAuthority::Start() {
    if (!options_.register_with_px4 || running_.exchange(true)) {
        return;
    }
    RCLCPP_INFO(
        node_->get_logger(),
        "Arming authority: serving holds on %s, status on %s; registering PX4 arming check '%s' once PX4 is "
        "on the DDS agent. PX4 denies arming while any hold is active.",
        kHoldService,
        kStatusTopic,
        options_.registration_name.c_str()
    );
    px4_thread_ = std::thread([this]() { px4Loop(); });
}

void ArmingAuthority::Stop() {
    if (!running_.exchange(false)) {
        return;
    }
    wake_.notify_all();
    if (px4_thread_.joinable()) {
        px4_thread_.join();
    }
}

// -- holds ---------------------------------------------------------------------------------

void ArmingAuthority::onHold(
    const std::shared_ptr<iii_drone_interfaces::srv::SetArmingHold::Request> request,
    std::shared_ptr<iii_drone_interfaces::srv::SetArmingHold::Response> response
) {
    using Request = iii_drone_interfaces::srv::SetArmingHold::Request;
    const auto now = Clock::now();

    if (request->op == Request::OP_HOLD) {
        const ArmingHoldResult result = registry_.Hold(request->owner, request->reason, request->ttl_s, now);
        response->accepted = result.accepted;
        response->message = result.message;
        response->ttl_s = result.ttl_s;
        if (!result.accepted) {
            RCLCPP_WARN(
                node_->get_logger(),
                "Arming authority: refused the hold of '%s' (%s): %s",
                request->owner.c_str(),
                request->reason.c_str(),
                result.message.c_str()
            );
        } else if (result.changed) {
            RCLCPP_INFO(
                node_->get_logger(),
                "Arming authority: hold of '%s': %s (ttl %.1f s)%s",
                request->owner.c_str(),
                request->reason.c_str(),
                result.ttl_s,
                px4Registered() ? "" : "; not registered with PX4 yet, so PX4 does not deny arming for it now"
            );
        }
    } else if (request->op == Request::OP_RELEASE) {
        const bool released = registry_.Release(request->owner, now);
        response->accepted = true;
        response->message = released ? "released" : "no active hold of this owner";
        if (released) {
            RCLCPP_INFO(node_->get_logger(), "Arming authority: '%s' released its hold.", request->owner.c_str());
        }
    } else {
        response->accepted = false;
        response->message = "unknown op " + std::to_string(request->op) + " (OP_HOLD 0, OP_RELEASE 1)";
        RCLCPP_WARN(
            node_->get_logger(), "Arming authority: refused a request of '%s' with unknown op %u",
            request->owner.c_str(), static_cast<unsigned>(request->op));
    }
    response->px4_registered = px4Registered();
    publishStatus();
}

void ArmingAuthority::onExpiry() {
    const auto gone = registry_.Expire(Clock::now());
    for (const auto & entry : gone) {
        RCLCPP_WARN(
            node_->get_logger(),
            "Arming authority: the hold of '%s' (%s) expired: not refreshed within its ttl of %.1f s. It no "
            "longer holds arming (its owner stopped or lost the authority).",
            entry.owner.c_str(),
            entry.reason.c_str(),
            entry.ttl_s
        );
    }
    if (!gone.empty()) {
        publishStatus();
    }
}

// -- PX4's arming check ----------------------------------------------------------------------

void ArmingAuthority::AnswerArmingCheck(px4_ros2::HealthAndArmingCheckReporter & reporter) {
    const auto now = Clock::now();
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        last_px4_request_ = now;
        ++px4_requests_;
    }

    const auto holds = registry_.ReportToPx4(now);
    for (std::size_t i = 0; i < holds.size(); ++i) {
        if (i + 1 == kMaxPx4Events && holds.size() > kMaxPx4Events) {
            /* EVENT
             * @description
             * More of III's arming holds are active than one reply can list; `iii system status` lists them all.
             */
            reporter.armingCheckFailureExt(
                px4_ros2::events::ID("iii_arming_hold_more"),
                px4_ros2::events::Log::Error,
                "Arming denied: more III arming holds"
            );
            break;
        }
        // One event per hold, its id derived from the owner (ArmingHoldEventId).
        reporter.armingCheckFailureExt(
            ArmingHoldEventId(holds[i].owner),
            px4_ros2::events::Log::Error,
            "Arming denied by III"
        );
    }
    logDenial(holds);
    publishStatus();
}

void ArmingAuthority::logDenial(const std::vector<ArmingHoldEntry> & holds) {
    std::set<std::string> owners;
    for (const auto & entry : holds) {
        owners.insert(entry.owner);
    }
    if (owners == denied_owners_) {
        return;
    }
    if (owners.empty()) {
        RCLCPP_INFO(node_->get_logger(), "Arming authority: PX4 may arm again (no hold is active).");
    } else {
        RCLCPP_INFO(
            node_->get_logger(),
            "Arming authority: PX4 denies arming: %s",
            describeHolds(holds).c_str()
        );
    }
    denied_owners_ = std::move(owners);
}

// -- status ----------------------------------------------------------------------------------

iii_drone_interfaces::msg::ArmingAuthorityStatus ArmingAuthority::Status() const {
    const auto now = Clock::now();
    iii_drone_interfaces::msg::ArmingAuthorityStatus status;
    status.stamp = node_->get_clock()->now();
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        status.px4_registered = px4_registered_;
        status.px4_detail = px4_detail_;
        status.last_px4_request_age_s = last_px4_request_.has_value() ? seconds(now - *last_px4_request_) : -1.0;
        status.px4_requests = px4_requests_;
    }
    status.max_ttl_s = registry_.max_ttl_s();
    bool reported = false;
    for (const auto & entry : registry_.Active(now)) {
        iii_drone_interfaces::msg::ArmingHold hold;
        hold.owner = entry.owner;
        hold.reason = entry.reason;
        hold.age_s = seconds(now - entry.placed_at);
        hold.ttl_s = entry.ttl_s;
        hold.expires_in_s = seconds(entry.expires_at - now);
        hold.reported_to_px4 = entry.reported_to_px4;
        reported = reported || entry.reported_to_px4;
        status.holds.push_back(hold);
    }
    status.arming_denied = status.px4_registered && reported;
    return status;
}

void ArmingAuthority::publishStatus() {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!rclcpp::ok(node_->get_node_base_interface()->get_context())) {
        return;
    }
    status_pub_->publish(Status());
}

// -- the PX4 registration --------------------------------------------------------------------

void ArmingAuthority::setPx4State(bool registered, const std::string & detail) {
    bool changed = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        changed = px4_registered_ != registered || px4_detail_ != detail;
        px4_registered_ = registered;
        px4_detail_ = detail;
    }
    if (changed && running_) {
        publishStatus();
    }
}

bool ArmingAuthority::px4Registered() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return px4_registered_;
}

bool ArmingAuthority::px4Visible() const {
    const std::string topic = "/" + options_.px4_topic_namespace_prefix + "fmu/out/arming_check_request" +
        px4_ros2::getMessageNameVersion<px4_msgs::msg::ArmingCheckRequest>();
    return node_->count_publishers(topic) > 0;
}

void ArmingAuthority::waitFor(std::chrono::milliseconds period) {
    std::unique_lock<std::mutex> lock(wake_mutex_);
    wake_.wait_for(lock, period, [this]() { return !running_.load(); });
}

bool ArmingAuthority::registerWithPx4() {
    auto px4_node = std::make_shared<rclcpp::Node>(
        "arming_authority_px4",
        rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false)
    );
    auto checks = std::make_unique<px4_ros2::HealthAndArmingChecks>(
        *px4_node,
        [this](px4_ros2::HealthAndArmingCheckReporter & reporter) { AnswerArmingCheck(reporter); },
        options_.px4_topic_namespace_prefix
    );

    std::string failure;
    bool registered = false;
    try {
        registered = checks->doRegister(options_.registration_name);
        if (!registered) {
            failure = "PX4 refused or did not answer the registration (PX4 allows 8 external registrations)";
        }
    } catch (const std::exception & e) {
        failure = std::string("registering failed: ") + e.what();
    } catch (...) {
        failure = "registering failed with an unknown exception";
    }

    if (!registered) {
        checks.reset();
        px4_node.reset();
        const auto now = Clock::now();
        if (!registration_failing_since_.has_value()) {
            registration_failing_since_ = now;
        }
        const double failing_s = seconds(now - *registration_failing_since_);
        if (failing_s < seconds(options_.registration_grace)) {
            // A PX4 that is just starting does not answer yet: expected.
            if (failure != last_registration_failure_) {
                RCLCPP_INFO(
                    node_->get_logger(),
                    "Arming authority: PX4 arming check '%s' is not registered yet: %s; trying again every %.0f s "
                    "(an ERROR if it still fails after %.0f s).",
                    options_.registration_name.c_str(),
                    failure.c_str(),
                    seconds(options_.registration_retry),
                    seconds(options_.registration_grace)
                );
                last_registration_failure_ = failure;
            }
        } else if (!registration_failure_escalated_ || failure != last_registration_failure_) {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Arming authority: PX4 arming check '%s' is not registered after %.0f s: %s; trying again every "
                "%.0f s. Until it is, PX4 does not deny arming for III's holds.",
                options_.registration_name.c_str(),
                failing_s,
                failure.c_str(),
                seconds(options_.registration_retry)
            );
            registration_failure_escalated_ = true;
            last_registration_failure_ = failure;
        }
        setPx4State(false, "not registered: " + failure + "; retrying");
        return false;
    }
    const double failed_for_s = registration_failing_since_.has_value()
        ? seconds(Clock::now() - *registration_failing_since_)
        : 0.0;
    const std::string after_retries = failed_for_s > 0.0
        ? " after " + std::to_string(static_cast<int>(failed_for_s)) + " s of retries"
        : "";
    registration_failing_since_.reset();
    registration_failure_escalated_ = false;

    px4_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    px4_executor_->add_node(px4_node);
    px4_node_ = std::move(px4_node);
    px4_checks_ = std::move(checks);
    px4_registered_at_ = Clock::now();
    last_registration_failure_.clear();
    const auto holds = registry_.Active(Clock::now());
    RCLCPP_INFO(
        node_->get_logger(),
        "Arming authority: registered PX4 arming check '%s'%s; PX4 denies arming while a hold is active "
        "(%zu active now%s%s).",
        options_.registration_name.c_str(),
        after_retries.c_str(),
        holds.size(),
        holds.empty() ? "" : ": ",
        describeHolds(holds).c_str()
    );
    setPx4State(true, "registered with PX4");
    return true;
}

void ArmingAuthority::dropPx4Registration(const std::string & why) {
    if (px4_checks_ == nullptr) {
        return;
    }
    if (px4_executor_ != nullptr && px4_node_ != nullptr) {
        px4_executor_->remove_node(px4_node_);
    }
    px4_executor_.reset();
    // Its destruction withdraws the registration from PX4 (when PX4 hears it).
    try {
        px4_checks_.reset();
    } catch (const std::exception & e) {
        RCLCPP_WARN(node_->get_logger(), "Arming authority: withdrawing the PX4 registration failed: %s", e.what());
    }
    px4_node_.reset();
    registry_.ClearReported();
    denied_owners_.clear();
    const auto holds = registry_.Active(Clock::now());
    if (!running_) {
        // A deliberate stop (every III shutdown): expected, not a warning.
        RCLCPP_INFO(
            node_->get_logger(),
            "Arming authority: PX4 arming check '%s' withdrawn: %s (%zu hold(s) active%s%s).",
            options_.registration_name.c_str(),
            why.c_str(),
            holds.size(),
            holds.empty() ? "" : ": ",
            describeHolds(holds).c_str()
        );
        setPx4State(false, "registration withdrawn: " + why);
        return;
    }
    RCLCPP_WARN(
        node_->get_logger(),
        "Arming authority: PX4 arming check '%s' dropped: %s. Holds kept (%zu%s%s); registering again once PX4 "
        "is back.",
        options_.registration_name.c_str(),
        why.c_str(),
        holds.size(),
        holds.empty() ? "" : ": ",
        describeHolds(holds).c_str()
    );
    setPx4State(false, "registration dropped: " + why + "; waiting for PX4");
}

void ArmingAuthority::px4Loop() {
    bool reported_absent = false;
    while (running_) {
        if (px4_checks_ == nullptr) {
            if (!px4Visible()) {
                if (!reported_absent) {
                    RCLCPP_INFO(
                        node_->get_logger(),
                        "Arming authority: waiting for PX4 on the DDS agent (nothing publishes its arming check "
                        "requests); holds are kept and reported once PX4 is there."
                    );
                    reported_absent = true;
                }
                setPx4State(false, "waiting for PX4 on the DDS agent (is PX4 up and micro_ros_agent running?)");
                waitFor(options_.px4_absent_poll);
                continue;
            }
            reported_absent = false;
            setPx4State(false, "registering with PX4");
            if (!registerWithPx4()) {
                waitFor(options_.registration_retry);
            }
            continue;
        }

        px4_executor_->spin_once(std::chrono::milliseconds(100));

        Clock::time_point last;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last = last_px4_request_.has_value() && *last_px4_request_ > px4_registered_at_
                ? *last_px4_request_
                : px4_registered_at_;
        }
        const auto silent = Clock::now() - last;
        if (silent > options_.px4_lost_after) {
            std::ostringstream why;
            why << "PX4 has not asked for " << static_cast<int>(seconds(silent))
                << " s (PX4 rebooted, or the DDS agent restarted)";
            dropPx4Registration(why.str());
        }
    }
    dropPx4Registration("the arming authority stops");
}

} // namespace arming
} // namespace iii_drone

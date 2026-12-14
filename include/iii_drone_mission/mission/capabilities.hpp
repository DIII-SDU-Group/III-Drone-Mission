#pragma once

#include <rclcpp/rclcpp.hpp>

#include <lifecycle_msgs/srv/get_state.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace iii_drone::mission
{

/*
 * Mission capabilities: what a mission needs beyond flight control.
 *
 * Supervision runs the entities that provide them (payload: the
 * charger/gripper; perception: the cable camera, the radar and the powerline
 * perception chain; overview: the powerline and pylon overview providers) as
 * optional entities: a missing peripheral degrades its capability instead of
 * blocking the mission executor. Each mission specification declares the
 * capabilities it needs (`required_capabilities`); the executor refuses to
 * select or start a mission while one of them is not active.
 */

inline constexpr char kCapabilityPayload[] = "payload";
inline constexpr char kCapabilityPerception[] = "perception";
inline constexpr char kCapabilityOverview[] = "overview";

/// Executor ROS parameter set by supervision: "capability=/namespace/node"
/// for every optional lifecycle node of the profile.
inline constexpr char kCapabilityLifecycleNodesParameter[] = "capability_lifecycle_nodes";

/// Executor ROS parameter set by supervision: "capability=entity" for every
/// optional entity of the profile, the subsystem_id under which
/// /supervision/system_health reports it.
inline constexpr char kCapabilitySupervisionEntitiesParameter[] = "capability_supervision_entities";

bool IsKnownCapability(const std::string & capability);

/**
 * "capability=/namespace/node" entries, grouped by capability. Throws
 * std::invalid_argument on a malformed entry or an unknown capability.
 */
std::map<std::string, std::vector<std::string>> ParseCapabilityLifecycleNodes(
    const std::vector<std::string> & entries
);

/// The last thing known about one capability node.
struct LifecycleNodeObservation
{
    bool answered = false;
    std::uint8_t state_id = 0;
    std::string label;
    std::chrono::steady_clock::time_point answered_at{};
    /// Why there is no usable answer (no lifecycle service, no reply).
    std::string problem;
};

/// "capability=entity" entries, grouped by capability. Throws
/// std::invalid_argument on a malformed entry or an unknown capability.
std::map<std::string, std::vector<std::string>> ParseCapabilitySupervisionEntities(
    const std::vector<std::string> & entries
);

/// What supervision's last health sample said about one entity.
struct SupervisionEntityObservation
{
    bool ready = true;
    std::string reason;
};

/// Supervision's last health sample (/supervision/system_health): the entities
/// by subsystem_id, and when it arrived.
struct SupervisionHealthSample
{
    bool received = false;
    std::chrono::steady_clock::time_point received_at{};
    std::map<std::string, SupervisionEntityObservation> entities;
};

struct MissingCapability
{
    std::string capability;
    /// Which provider nodes are not active, and why.
    std::string detail;
};

/**
 * The capabilities of `required` that are not active at `now`: a capability is
 * active while every node providing it answered ACTIVE within `max_age`. A
 * capability that no node of the profile provides (payload in HIL, where the
 * workstation simulates it) counts as active. Each detail names the node, what
 * its last get_state answer said and how old that answer is, or why there is
 * no usable answer (not running, no answer, none within `max_age`).
 */
std::vector<MissingCapability> MissingCapabilities(
    const std::vector<std::string> & required,
    const std::map<std::string, std::vector<std::string>> & providers,
    const std::map<std::string, LifecycleNodeObservation> & observations,
    std::chrono::steady_clock::time_point now,
    std::chrono::steady_clock::duration max_age
);

/**
 * The capabilities of `required` with an entity supervision reports not ready
 * (recovering, failed, its process not alive) in a sample no older than
 * `max_age`: supervision knows at once, while the entity's lifecycle node may
 * still answer ACTIVE for seconds (a wrapper whose process died, a recovery
 * that just gave up). Each detail is "supervision: <entity>: <reason>". An
 * entity the sample does not list, or a stale or missing sample, decides
 * nothing (the lifecycle answers decide).
 */
std::vector<MissingCapability> SupervisionDownCapabilities(
    const std::vector<std::string> & required,
    const std::map<std::string, std::vector<std::string>> & entities,
    const SupervisionHealthSample & sample,
    std::chrono::steady_clock::time_point now,
    std::chrono::steady_clock::duration max_age
);

/// `first` with the details of `second` added per capability.
std::vector<MissingCapability> MergeMissingCapabilities(
    std::vector<MissingCapability> first,
    const std::vector<MissingCapability> & second
);

/// "" when nothing is missing, else "mission <id> needs <capability>, which
/// is not active (<detail>); ...".
std::string CapabilityRefusalReason(
    const std::string & mission_id,
    const std::vector<MissingCapability> & missing
);

/**
 * Watches the lifecycle state of the capability nodes with non-blocking
 * get_state requests. Poll() from a periodic callback; it requests each node
 * at most every kPollPeriod, keeps at most one request per node in flight and
 * never waits. The state is always a get_state answer, never a cached
 * transition event, so a node that changes state on its own (a wrapper whose
 * process died) is seen within one poll period.
 */
class CapabilityMonitor : public std::enable_shared_from_this<CapabilityMonitor>
{
public:
    using SharedPtr = std::shared_ptr<CapabilityMonitor>;

    static constexpr std::chrono::seconds kPollPeriod{2};
    static constexpr std::chrono::seconds kAnswerTimeout{5};
    static constexpr std::chrono::seconds kMaxAnswerAge{6};
    /// Before a node ever answered, this many consecutive unanswered get_state
    /// requests (each retried at once) before a WARN: one lost reply at stack
    /// start under boot load is not a fault (field 2026-12-14 11:08, mmwave).
    static constexpr int kMissesBeforeWarn{3};

    template<typename NodeT>
    static SharedPtr Create(
        NodeT & node,
        std::map<std::string, std::vector<std::string>> providers
    )
    {
        return std::make_shared<CapabilityMonitor>(
            node.get_node_base_interface(),
            node.get_node_graph_interface(),
            node.get_node_services_interface(),
            node.get_logger(),
            std::move(providers)
        );
    }

    CapabilityMonitor(
        rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
        rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
        rclcpp::node_interfaces::NodeServicesInterface::SharedPtr services,
        rclcpp::Logger logger,
        std::map<std::string, std::vector<std::string>> providers
    );

    void Poll();

    /// The lifecycle answers and supervision's health, merged.
    std::vector<MissingCapability> Missing(const std::vector<std::string> & required) const;
    /// Which supervision entities provide each capability
    /// (kCapabilitySupervisionEntitiesParameter).
    void SetSupervisionEntities(std::map<std::string, std::vector<std::string>> entities);
    /// A /supervision/system_health sample (entities by subsystem_id).
    void OnSupervisionHealth(std::map<std::string, SupervisionEntityObservation> entities);
    /// A health sample older than this decides nothing (published at 1 Hz and
    /// at every change).
    static constexpr std::chrono::seconds kMaxHealthAge{5};

    const std::map<std::string, std::vector<std::string>> & providers() const { return providers_; }

    /// How long a get_state request may stay unanswered (kAnswerTimeout;
    /// tests shorten it).
    void SetAnswerTimeout(std::chrono::steady_clock::duration timeout);

private:
    struct Watched
    {
        rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr client;
        bool pending = false;
        std::int64_t pending_id = 0;
        std::chrono::steady_clock::time_point requested_at{};
        // The capabilities this node provides, for log lines.
        std::string capabilities;
        // Its lifecycle service was ready once: losing it is worth a WARN;
        // before that, discovery may simply not have found it yet.
        bool seen = false;
        // "has not started" was reported (once, after kStartGrace).
        bool unseen_reported = false;
        // It answered get_state at least once: a later miss is worth a WARN.
        bool answered_once = false;
        // Unanswered get_state requests since its last answer.
        int consecutive_misses = 0;
    };

    // Before a node was ever seen, "not running" is DEBUG for this long.
    static constexpr std::chrono::seconds kStartGrace{15};

    void onAnswer(const std::string & node, const lifecycle_msgs::msg::State & state);
    void onAnswerFailed(const std::string & node, const std::string & what);
    std::string capabilitiesOf(const std::string & node) const;

    rclcpp::Logger logger_;
    rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
    std::optional<std::chrono::steady_clock::time_point> first_poll_;
    std::map<std::string, std::vector<std::string>> providers_;
    mutable std::mutex mutex_;
    std::map<std::string, Watched> watched_;
    std::chrono::steady_clock::duration answer_timeout_{kAnswerTimeout};
    std::map<std::string, LifecycleNodeObservation> observations_;
    std::map<std::string, std::vector<std::string>> supervision_entities_;
    SupervisionHealthSample health_;
};

/**
 * The process-wide gate the PX4 modes consult before they start the selected
 * mission: the RC switch's Mission position, a GUI start and a QGC mode
 * selection all end in a mode activation. The mission executor node installs
 * the monitor and keeps the selected mission's requirements current.
 */
class CapabilityGate
{
public:
    static CapabilityGate & Process();

    void SetMonitor(CapabilityMonitor::SharedPtr monitor);
    void SetActiveMission(const std::string & mission_id, const std::vector<std::string> & required);
    void Clear();

    /// "" when the selected mission may start.
    std::string ActiveMissionRefusal() const;

    /// "" when the given mission may be selected or started.
    std::string RefusalFor(const std::string & mission_id, const std::vector<std::string> & required) const;

    std::vector<MissingCapability> Missing(const std::vector<std::string> & required) const;

private:
    mutable std::mutex mutex_;
    CapabilityMonitor::SharedPtr monitor_;
    std::string mission_id_;
    std::vector<std::string> required_;
};

}  // namespace iii_drone::mission

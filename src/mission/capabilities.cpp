#include <iii_drone_mission/mission/capabilities.hpp>

#include <lifecycle_msgs/msg/state.hpp>

#include <algorithm>
#include <cstdio>
#include <set>
#include <stdexcept>
#include <utility>

namespace iii_drone::mission
{

bool IsKnownCapability(const std::string & capability)
{
    return capability == kCapabilityPayload ||
        capability == kCapabilityPerception ||
        capability == kCapabilityOverview;
}

std::map<std::string, std::vector<std::string>> ParseCapabilityLifecycleNodes(
    const std::vector<std::string> & entries
)
{
    std::map<std::string, std::vector<std::string>> providers;
    for (const auto & entry : entries) {
        const auto separator = entry.find('=');
        if (separator == std::string::npos || separator == 0 || separator + 1 >= entry.size()) {
            throw std::invalid_argument(
                std::string(kCapabilityLifecycleNodesParameter) + " entry is not capability=/node: " + entry
            );
        }
        const auto capability = entry.substr(0, separator);
        const auto node = entry.substr(separator + 1);
        if (!IsKnownCapability(capability)) {
            throw std::invalid_argument("unknown capability in " + std::string(kCapabilityLifecycleNodesParameter) + ": " + capability);
        }
        if (node.front() != '/') {
            throw std::invalid_argument("capability node must be a fully qualified name: " + node);
        }
        auto & nodes = providers[capability];
        if (std::find(nodes.begin(), nodes.end(), node) == nodes.end()) {
            nodes.push_back(node);
        }
    }
    return providers;
}

std::map<std::string, std::vector<std::string>> ParseCapabilitySupervisionEntities(
    const std::vector<std::string> & entries
)
{
    std::map<std::string, std::vector<std::string>> entities;
    for (const auto & entry : entries) {
        const auto separator = entry.find('=');
        if (separator == std::string::npos || separator == 0 || separator + 1 >= entry.size()) {
            throw std::invalid_argument(
                std::string(kCapabilitySupervisionEntitiesParameter) + " entry is not capability=entity: " + entry
            );
        }
        const auto capability = entry.substr(0, separator);
        const auto entity = entry.substr(separator + 1);
        if (!IsKnownCapability(capability)) {
            throw std::invalid_argument(
                "unknown capability in " + std::string(kCapabilitySupervisionEntitiesParameter) + ": " + capability);
        }
        auto & listed = entities[capability];
        if (std::find(listed.begin(), listed.end(), entity) == listed.end()) {
            listed.push_back(entity);
        }
    }
    return entities;
}

std::vector<MissingCapability> SupervisionDownCapabilities(
    const std::vector<std::string> & required,
    const std::map<std::string, std::vector<std::string>> & entities,
    const SupervisionHealthSample & sample,
    std::chrono::steady_clock::time_point now,
    std::chrono::steady_clock::duration max_age
)
{
    std::vector<MissingCapability> missing;
    if (!sample.received || now - sample.received_at > max_age) {
        return missing;
    }
    for (const auto & capability : std::set<std::string>(required.begin(), required.end())) {
        const auto provided = entities.find(capability);
        if (provided == entities.end()) {
            continue;
        }
        std::string detail;
        for (const auto & entity : provided->second) {
            const auto observed = sample.entities.find(entity);
            if (observed == sample.entities.end() || observed->second.ready) {
                continue;
            }
            detail += (detail.empty() ? "supervision: " : ", ") + entity + ": " +
                (observed->second.reason.empty() ? std::string("not ready") : observed->second.reason);
        }
        if (!detail.empty()) {
            missing.push_back({capability, detail});
        }
    }
    return missing;
}

std::vector<MissingCapability> MergeMissingCapabilities(
    std::vector<MissingCapability> first,
    const std::vector<MissingCapability> & second
)
{
    for (const auto & item : second) {
        const auto same = std::find_if(first.begin(), first.end(), [&item](const MissingCapability & existing) {
            return existing.capability == item.capability;
        });
        if (same == first.end()) {
            first.push_back(item);
        } else {
            same->detail += "; " + item.detail;
        }
    }
    std::sort(first.begin(), first.end(), [](const MissingCapability & a, const MissingCapability & b) {
        return a.capability < b.capability;
    });
    return first;
}

namespace
{

std::string FormatSeconds(std::chrono::steady_clock::duration age)
{
    const double seconds = std::max(0.0, std::chrono::duration<double>(age).count());
    char text[32];
    std::snprintf(text, sizeof(text), "%.1f s", seconds);
    return text;
}

}  // namespace

std::vector<MissingCapability> MissingCapabilities(
    const std::vector<std::string> & required,
    const std::map<std::string, std::vector<std::string>> & providers,
    const std::map<std::string, LifecycleNodeObservation> & observations,
    std::chrono::steady_clock::time_point now,
    std::chrono::steady_clock::duration max_age
)
{
    std::vector<MissingCapability> missing;
    for (const auto & capability : std::set<std::string>(required.begin(), required.end())) {
        const auto provided = providers.find(capability);
        if (provided == providers.end()) {
            continue;
        }
        std::string detail;
        for (const auto & node : provided->second) {
            std::string problem;
            const auto observed = observations.find(node);
            if (observed == observations.end()) {
                problem = "not checked yet";
            } else if (!observed->second.problem.empty()) {
                problem = observed->second.problem;
            } else if (!observed->second.answered) {
                problem = "not checked yet";
            } else if (now - observed->second.answered_at > max_age) {
                problem = "no get_state answer for " + FormatSeconds(now - observed->second.answered_at);
            } else if (observed->second.state_id != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
                // Where the state came from and how old it is: the operator
                // compares it with `iii system status` (2026-12-08).
                problem = (observed->second.label.empty() ? std::string("not active") : observed->second.label) +
                    " (get_state answer " + FormatSeconds(now - observed->second.answered_at) + " ago)";
            }
            if (!problem.empty()) {
                const auto name_start = node.find_last_of('/');
                detail += (detail.empty() ? "" : ", ") + node.substr(name_start + 1) + ": " + problem;
            }
        }
        if (!detail.empty()) {
            missing.push_back({capability, detail});
        }
    }
    return missing;
}

std::string CapabilityRefusalReason(
    const std::string & mission_id,
    const std::vector<MissingCapability> & missing
)
{
    if (missing.empty()) {
        return "";
    }
    std::string reason = "mission " + mission_id + " needs ";
    for (std::size_t index = 0; index < missing.size(); ++index) {
        if (index > 0) {
            reason += "; and ";
        }
        reason += missing[index].capability + ", which is not active (" + missing[index].detail + ")";
    }
    return reason + "; see `iii system status`";
}

CapabilityMonitor::CapabilityMonitor(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph,
    rclcpp::node_interfaces::NodeServicesInterface::SharedPtr services,
    rclcpp::Logger logger,
    std::map<std::string, std::vector<std::string>> providers
) : logger_(std::move(logger)), providers_(std::move(providers))
{
    for (const auto & [capability, nodes] : providers_) {
        (void)capability;
        for (const auto & node : nodes) {
            if (watched_.count(node) != 0) {
                continue;
            }
            Watched watched;
            watched.client = rclcpp::create_client<lifecycle_msgs::srv::GetState>(
                base, graph, services, node + "/get_state", rclcpp::ServicesQoS(), nullptr
            );
            watched_.emplace(node, std::move(watched));
        }
    }
    for (auto & [node, watched] : watched_) {
        watched.capabilities = capabilitiesOf(node);
    }
}

std::string CapabilityMonitor::capabilitiesOf(const std::string & node) const
{
    std::string names;
    for (const auto & [capability, nodes] : providers_) {
        if (std::find(nodes.begin(), nodes.end(), node) != nodes.end()) {
            names += (names.empty() ? "" : ",") + capability;
        }
    }
    return names.empty() ? "?" : names;
}

void CapabilityMonitor::Poll()
{
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (!first_poll_) {
        first_poll_ = now;
    }
    for (auto & [node, watched] : watched_) {
        auto & observation = observations_[node];
        if (watched.pending) {
            if (now - watched.requested_at < answer_timeout_) {
                continue;
            }
            watched.client->remove_pending_request(watched.pending_id);
            watched.pending = false;
            ++watched.consecutive_misses;
            // The request is retried at once below. A node that never answered
            // yet may lose a reply while the stack starts (discovery, boot
            // load): WARN only after kMissesBeforeWarn consecutive misses. A
            // node that answered before and stops answering: WARN at once.
            const double timeout_s = std::chrono::duration<double>(answer_timeout_).count();
            if (watched.consecutive_misses == (watched.answered_once ? 1 : kMissesBeforeWarn)) {
                RCLCPP_WARN(  // log: edge consecutive_misses
                    logger_, "capability %s: %s did not answer get_state within %.1f s (%d consecutive %s)",
                    watched.capabilities.c_str(), node.c_str(), timeout_s, watched.consecutive_misses,
                    watched.consecutive_misses == 1 ? "miss" : "misses");
            } else {
                RCLCPP_DEBUG(
                    logger_, "capability %s: %s did not answer get_state within %.1f s (miss %d), retrying",
                    watched.capabilities.c_str(), node.c_str(), timeout_s, watched.consecutive_misses);
            }
            observation.answered = false;
            observation.problem = "no answer to get_state";
        }
        if (!watched.client->service_is_ready()) {
            if (!watched.seen) {
                // Discovery may not have found it yet (field: 5-7 such lines
                // at every start): DEBUG, then once INFO after the grace.
                if (!watched.unseen_reported && now - *first_poll_ >= kStartGrace) {
                    watched.unseen_reported = true;
                    RCLCPP_INFO(  // log: edge unseen_reported
                        logger_, "capability %s: %s has not started (no lifecycle service after %lld s)",
                        watched.capabilities.c_str(), node.c_str(),
                        static_cast<long long>(kStartGrace.count()));
                } else if (observation.problem.empty()) {
                    RCLCPP_DEBUG(logger_, "capability %s: %s has no lifecycle service yet",
                        watched.capabilities.c_str(), node.c_str());
                }
            } else if (observation.problem != "not running") {
                RCLCPP_WARN(  // log: edge problem
                    logger_, "capability %s: %s is not running (no lifecycle service)",
                    watched.capabilities.c_str(), node.c_str());
            }
            observation.answered = false;
            observation.problem = "not running";
            continue;
        }
        if (!watched.seen) {
            watched.seen = true;
            if (watched.unseen_reported) {
                RCLCPP_INFO(  // log: edge seen
                    logger_, "capability %s: %s started", watched.capabilities.c_str(), node.c_str());
            }
        }
        if (observation.answered && now - observation.answered_at < kPollPeriod) {
            continue;
        }
        auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
        std::weak_ptr<CapabilityMonitor> weak = weak_from_this();
        const std::string name = node;
        auto future = watched.client->async_send_request(
            request,
            [weak, name](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture answer) {
                const auto self = weak.lock();
                if (!self) {
                    return;
                }
                try {
                    self->onAnswer(name, answer.get()->current_state);
                } catch (const std::exception & error) {
                    self->onAnswerFailed(name, error.what());
                }
            }
        );
        watched.pending = true;
        watched.pending_id = future.request_id;
        watched.requested_at = now;
    }
}

void CapabilityMonitor::SetAnswerTimeout(std::chrono::steady_clock::duration timeout)
{
    std::lock_guard<std::mutex> lock(mutex_);
    answer_timeout_ = timeout;
}

void CapabilityMonitor::onAnswer(const std::string & node, const lifecycle_msgs::msg::State & state)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto & observation = observations_[node];
    const bool was_active =
        observation.answered && observation.state_id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
    observation.answered = true;
    observation.state_id = state.id;
    observation.label = state.label;
    observation.answered_at = std::chrono::steady_clock::now();
    observation.problem.clear();
    const auto watched = watched_.find(node);
    if (watched != watched_.end()) {
        watched->second.pending = false;
        watched->second.answered_once = true;
        watched->second.consecutive_misses = 0;
    }
    const bool active = state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
    const std::string capabilities = watched != watched_.end() ? watched->second.capabilities : "?";
    // A normal operator stop takes every capability node out of ACTIVE: INFO.
    // A mission that needs a missing capability is refused with a WARN.
    if (was_active && !active) {
        RCLCPP_INFO(  // log: edge was_active
            logger_, "capability %s: %s left ACTIVE (now %s)",
            capabilities.c_str(), node.c_str(), state.label.c_str());
    } else if (active && !was_active) {
        RCLCPP_INFO(  // log: edge was_active
            logger_, "capability %s: %s is ACTIVE", capabilities.c_str(), node.c_str());
    }
}

void CapabilityMonitor::onAnswerFailed(const std::string & node, const std::string & what)
{
    RCLCPP_WARN_THROTTLE(
        logger_, steady_clock_, 10000,
        "capability monitor: get_state answer of %s failed: %s", node.c_str(), what.c_str());
}

std::vector<MissingCapability> CapabilityMonitor::Missing(const std::vector<std::string> & required) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    // A get_state answer lags supervision by up to a poll period plus the
    // wrapper's own process monitor: a selection 1 s after a recovery gave up
    // was accepted (SIM 2026-12-10). Supervision's health decides at once.
    return MergeMissingCapabilities(
        MissingCapabilities(required, providers_, observations_, now, kMaxAnswerAge),
        SupervisionDownCapabilities(required, supervision_entities_, health_, now, kMaxHealthAge));
}

void CapabilityMonitor::SetSupervisionEntities(std::map<std::string, std::vector<std::string>> entities)
{
    std::lock_guard<std::mutex> lock(mutex_);
    supervision_entities_ = std::move(entities);
}

void CapabilityMonitor::OnSupervisionHealth(std::map<std::string, SupervisionEntityObservation> entities)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & [capability, listed] : supervision_entities_) {
        for (const auto & entity : listed) {
            const auto now_entry = entities.find(entity);
            const auto before_entry = health_.entities.find(entity);
            const bool down_now = now_entry != entities.end() && !now_entry->second.ready;
            const bool down_before = health_.received && before_entry != health_.entities.end() &&
                !before_entry->second.ready;
            if (down_now && !down_before) {
                RCLCPP_INFO(  // log: edge down_before
                    logger_, "capability %s: supervision reports %s down: %s",
                    capability.c_str(), entity.c_str(), now_entry->second.reason.c_str());
            } else if (!down_now && down_before) {
                RCLCPP_INFO(  // log: edge down_before
                    logger_, "capability %s: supervision reports %s ready again", capability.c_str(), entity.c_str());
            }
        }
    }
    health_.received = true;
    health_.received_at = std::chrono::steady_clock::now();
    health_.entities = std::move(entities);
}

CapabilityGate & CapabilityGate::Process()
{
    static CapabilityGate gate;
    return gate;
}

void CapabilityGate::SetMonitor(CapabilityMonitor::SharedPtr monitor)
{
    std::lock_guard<std::mutex> lock(mutex_);
    monitor_ = std::move(monitor);
}

void CapabilityGate::SetActiveMission(const std::string & mission_id, const std::vector<std::string> & required)
{
    std::lock_guard<std::mutex> lock(mutex_);
    mission_id_ = mission_id;
    required_ = required;
}

void CapabilityGate::Clear()
{
    std::lock_guard<std::mutex> lock(mutex_);
    monitor_.reset();
    mission_id_.clear();
    required_.clear();
}

std::vector<MissingCapability> CapabilityGate::Missing(const std::vector<std::string> & required) const
{
    CapabilityMonitor::SharedPtr monitor;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        monitor = monitor_;
    }
    // Without a monitor (no capability entity in this profile, or a node
    // started outside supervision) nothing is gated.
    return monitor == nullptr ? std::vector<MissingCapability>{} : monitor->Missing(required);
}

std::string CapabilityGate::RefusalFor(const std::string & mission_id, const std::vector<std::string> & required) const
{
    return CapabilityRefusalReason(mission_id, Missing(required));
}

std::string CapabilityGate::ActiveMissionRefusal() const
{
    std::string mission_id;
    std::vector<std::string> required;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        mission_id = mission_id_;
        required = required_;
    }
    return RefusalFor(mission_id, required);
}

}  // namespace iii_drone::mission

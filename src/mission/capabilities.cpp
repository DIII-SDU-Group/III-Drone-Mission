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
}

void CapabilityMonitor::Poll()
{
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto & [node, watched] : watched_) {
        auto & observation = observations_[node];
        if (watched.pending) {
            if (now - watched.requested_at < kAnswerTimeout) {
                continue;
            }
            watched.client->remove_pending_request(watched.pending_id);
            watched.pending = false;
            observation.answered = false;
            observation.problem = "no answer to get_state";
        }
        if (!watched.client->service_is_ready()) {
            if (observation.problem.empty() || observation.answered) {
                RCLCPP_WARN(logger_, "Capability node %s has no lifecycle service (not running)", node.c_str());
            }
            observation.answered = false;
            observation.problem = "not running";
            continue;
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
                } catch (const std::exception &) {
                }
            }
        );
        watched.pending = true;
        watched.pending_id = future.request_id;
        watched.requested_at = now;
    }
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
    }
    const bool active = state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
    if (was_active && !active) {
        RCLCPP_WARN(logger_, "Capability node %s left ACTIVE (now %s)", node.c_str(), state.label.c_str());
    }
}

std::vector<MissingCapability> CapabilityMonitor::Missing(const std::vector<std::string> & required) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return MissingCapabilities(required, providers_, observations_, std::chrono::steady_clock::now(), kMaxAnswerAge);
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

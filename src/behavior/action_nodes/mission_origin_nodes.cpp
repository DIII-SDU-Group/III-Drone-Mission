#include <iii_drone_mission/behavior/action_nodes/mission_origin_nodes.hpp>

#include <iii_drone_core/adapters/combined_drone_awareness_adapter.hpp>

#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <deque>

namespace {
// The tree ticks at its own rate: a log on a path that repeats while the tree
// retries is throttled on this steady clock (docs/logging-conventions.md).
rclcpp::Clock & LogThrottleClock() {
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}
}  // namespace


using iii_drone::types::point_t;

namespace iii_drone {
namespace behavior {

namespace {

constexpr float kPi = 3.14159265358979323846F;

}  // namespace

float WrapYaw(float yaw)
{
    float wrapped = std::fmod(yaw + kPi, 2.0F * kPi);
    if (wrapped <= 0.0F) {
        wrapped += 2.0F * kPi;
    }
    return wrapped - kPi;
}

point_t OffsetFromOrigin(const point_t & origin, float origin_yaw, const point_t & offset)
{
    const float cos_yaw = std::cos(origin_yaw);
    const float sin_yaw = std::sin(origin_yaw);
    point_t target;
    target[0] = origin[0] + cos_yaw * offset[0] - sin_yaw * offset[1];
    target[1] = origin[1] + sin_yaw * offset[0] + cos_yaw * offset[1];
    target[2] = origin[2] + offset[2];
    return target;
}

StoreMissionOriginConditionNode::StoreMissionOriginConditionNode(
    const std::string & name,
    const BT::NodeConfig & conf,
    const BT::RosNodeParams & params
) : BT::RosTopicSubNode<iii_drone_interfaces::msg::CombinedDroneAwareness>(name, conf, params) {}

BT::PortsList StoreMissionOriginConditionNode::providedPorts()
{
    return providedBasicPorts({
        BT::OutputPort<point_t>(
            "origin",
            "World-frame point on the ground under the vehicle: its x and y, and the ground altitude "
            "estimate (the take-off point's height)"
        ),
        BT::OutputPort<float>("origin_yaw", "The vehicle's heading (radians, world frame)"),
    });
}

BT::NodeStatus StoreMissionOriginConditionNode::onTick(
    const std::shared_ptr<iii_drone_interfaces::msg::CombinedDroneAwareness> & last_msg
)
{
    if (!last_msg) {
        // Expected on the first tick of a fresh subscription; the tree retries.
        return BT::NodeStatus::FAILURE;
    }
    const iii_drone::adapters::CombinedDroneAwarenessAdapter awareness(*last_msg);
    const auto state = awareness.state();
    const point_t position = state.position();
    const float yaw = static_cast<float>(state.yaw());
    const float ground = awareness.ground_altitude_estimate();
    if (!std::isfinite(position[0]) || !std::isfinite(position[1]) || !std::isfinite(yaw) || !std::isfinite(ground)) {
        RCLCPP_WARN_THROTTLE(logger(), LogThrottleClock(), 2000, "StoreMissionOrigin: the vehicle state is not finite yet");
        return BT::NodeStatus::FAILURE;
    }
    point_t origin;
    origin[0] = position[0];
    origin[1] = position[1];
    origin[2] = ground;
    setOutput("origin", origin);
    setOutput("origin_yaw", WrapYaw(yaw));
    RCLCPP_INFO(  // log: once-per-goal
        logger(),
        "StoreMissionOrigin: origin (%.2f, %.2f, %.2f) m, heading %.3f rad; the vehicle is %.2f m above it",
        origin[0], origin[1], origin[2], WrapYaw(yaw), position[2] - ground
    );
    return BT::NodeStatus::SUCCESS;
}

OffsetFromOriginActionNode::OffsetFromOriginActionNode(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode(name, config) {}

BT::PortsList OffsetFromOriginActionNode::providedPorts()
{
    return {
        BT::InputPort<point_t>("origin", "Mission origin (StoreMissionOrigin)"),
        BT::InputPort<float>("origin_yaw", "Mission origin heading (StoreMissionOrigin)"),
        BT::InputPort<point_t>("offset", "forward,left,up in metres in the origin's heading frame"),
        BT::InputPort<float>("yaw_offset", 0.0F, "Target yaw relative to the origin heading (radians)"),
        BT::OutputPort<point_t>("position", "World-frame target position"),
        BT::OutputPort<float>("yaw", "World-frame target yaw, wrapped to (-pi, pi]"),
    };
}

// log: once-per-goal
BT::NodeStatus OffsetFromOriginActionNode::tick()
{
    const auto origin = getInput<point_t>("origin");
    const auto origin_yaw = getInput<float>("origin_yaw");
    const auto offset = getInput<point_t>("offset");
    const auto yaw_offset = getInput<float>("yaw_offset");
    if (!origin || !origin_yaw || !offset || !yaw_offset) {
        // No origin: the mission's first mode did not run in this executor
        // run (the global blackboard is cleared when the executor stops).
        RCLCPP_ERROR(
            rclcpp::get_logger("mission_origin"),
            "%s: OffsetFromOrigin needs origin, origin_yaw and offset; no mission origin is stored "
            "(start the mission from its first mode)",
            name().c_str()
        );
        return BT::NodeStatus::FAILURE;
    }
    setOutput("position", OffsetFromOrigin(*origin, *origin_yaw, *offset));
    setOutput("yaw", WrapYaw(*origin_yaw + *yaw_offset));
    return BT::NodeStatus::SUCCESS;
}

OffsetPathFromOriginActionNode::OffsetPathFromOriginActionNode(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode(name, config) {}

BT::PortsList OffsetPathFromOriginActionNode::providedPorts()
{
    return {
        BT::InputPort<point_t>("origin", "Mission origin (StoreMissionOrigin)"),
        BT::InputPort<float>("origin_yaw", "Mission origin heading (StoreMissionOrigin)"),
        BT::InputPort<BT::SharedQueue<point_t>>(
            "offsets", "Waypoints as forward,left,up in metres in the origin's heading frame"
        ),
        BT::OutputPort<BT::SharedQueue<point_t>>("waypoints", "World-frame waypoints"),
    };
}

// log: once-per-goal
BT::NodeStatus OffsetPathFromOriginActionNode::tick()
{
    const auto origin = getInput<point_t>("origin");
    const auto origin_yaw = getInput<float>("origin_yaw");
    const auto offsets = getInput<BT::SharedQueue<point_t>>("offsets");
    if (!origin || !origin_yaw || !offsets || !*offsets || (*offsets)->empty()) {
        RCLCPP_ERROR(
            rclcpp::get_logger("mission_origin"),
            "%s: OffsetPathFromOrigin needs origin, origin_yaw and a non-empty offsets list; no mission "
            "origin is stored (start the mission from its first mode)",
            name().c_str()
        );
        return BT::NodeStatus::FAILURE;
    }
    auto waypoints = std::make_shared<std::deque<point_t>>();
    for (const auto & offset : **offsets) {
        waypoints->push_back(OffsetFromOrigin(*origin, *origin_yaw, offset));
    }
    setOutput("waypoints", waypoints);
    return BT::NodeStatus::SUCCESS;
}

void RegisterMissionOriginOffsetNodes(BT::BehaviorTreeFactory & factory)
{
    factory.registerNodeType<OffsetFromOriginActionNode>("OffsetFromOrigin");
    factory.registerNodeType<OffsetPathFromOriginActionNode>("OffsetPathFromOrigin");
}

} // namespace behavior
} // namespace iii_drone

#pragma once

/*
 * Mission-origin behavior nodes: targets relative to where a mission starts.
 *
 * Outdoors the III world frame's origin is the EKF origin, not a place the
 * operator chooses, so the field flight-basics missions fly offsets from an
 * origin captured when they start:
 *
 * - StoreMissionOrigin: the origin is the point on the ground under the
 *   vehicle (its x and y, and the maneuver controller's ground altitude
 *   estimate, i.e. the take-off point's height) and the vehicle's heading.
 * - OffsetFromOrigin / OffsetPathFromOrigin: a world-frame target (and yaw)
 *   from an offset "forward,left,up" in metres in the origin's heading frame:
 *   forward along the start heading, left of it, and up from the ground.
 */

#include <iii_drone_core/utils/types.hpp>

#include <iii_drone_interfaces/msg/combined_drone_awareness.hpp>

#include <iii_drone_mission/behavior/port_types.hpp>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_ros2/bt_topic_sub_node.hpp>

#include <memory>
#include <string>

namespace iii_drone {
namespace behavior {

/// Yaw wrapped to (-pi, pi].
float WrapYaw(float yaw);

/// origin + R_z(origin_yaw) * offset, with offset = (forward, left, up).
iii_drone::types::point_t OffsetFromOrigin(
    const iii_drone::types::point_t & origin,
    float origin_yaw,
    const iii_drone::types::point_t & offset
);

class StoreMissionOriginConditionNode
    : public BT::RosTopicSubNode<iii_drone_interfaces::msg::CombinedDroneAwareness> {
public:
    StoreMissionOriginConditionNode(
        const std::string & name,
        const BT::NodeConfig & conf,
        const BT::RosNodeParams & params
    );

    static BT::PortsList providedPorts();

    BT::NodeStatus onTick(
        const std::shared_ptr<iii_drone_interfaces::msg::CombinedDroneAwareness> & last_msg
    ) override;
};

class OffsetFromOriginActionNode : public BT::SyncActionNode {
public:
    OffsetFromOriginActionNode(const std::string & name, const BT::NodeConfig & config);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;
};

class OffsetPathFromOriginActionNode : public BT::SyncActionNode {
public:
    OffsetPathFromOriginActionNode(const std::string & name, const BT::NodeConfig & config);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;
};

/// Registers the two pure offset nodes (no ROS needed).
void RegisterMissionOriginOffsetNodes(BT::BehaviorTreeFactory & factory);

} // namespace behavior
} // namespace iii_drone

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/condition_nodes/target_provider_condition_node.hpp>

using namespace iii_drone::behavior;
using namespace iii_drone::configuration;
using namespace iii_drone::types;
using namespace iii_drone::math;
using namespace BT;

namespace {
// The tree ticks at its own rate: a log on a path that repeats while the tree
// retries is throttled on this steady clock (docs/logging-conventions.md).
rclcpp::Clock & LogThrottleClock() {
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}
}  // namespace



/*****************************************************************************/
// Implementation
/*****************************************************************************/

TargetProvider::TargetProvider(
    const std::string & name,
    const NodeConfig & config,
    rclcpp::Node * node,
    tf2_ros::Buffer::SharedPtr tf_buffer,
    iii_drone::configuration::Configuration::SharedPtr configuration
) : ConditionNode(
    name,
    config
),  node_(node),
    tf_buffer_(tf_buffer),
    configuration_(configuration) { }

PortsList TargetProvider::providedPorts() {

    return {
        InputPort<target_provider_mode_t>("mode", "Mode of the target provider"),
        InputPort<int>("target_id", "Id of the target"),
        OutputPort<iii_drone_interfaces::msg::Target>("target", "Provided target")
    };

}

// log: once-per-goal (one target per maneuver)
NodeStatus TargetProvider::tick() {

    target_provider_mode_t mode;
    getInput("mode", mode);

    switch(mode) {
        case TARGET_PROVIDER_MODE_FLY_TO_CABLE:
            RCLCPP_DEBUG(node_->get_logger(), "TargetProvider::tick(): Providing fly to object target");
            break;
        case TARGET_PROVIDER_MODE_HOVER_BY_CABLE:
            RCLCPP_DEBUG(node_->get_logger(), "TargetProvider::tick(): Providing hover by object target");
            break;
        default:
            RCLCPP_ERROR(node_->get_logger(), "TargetProvider::tick(): Invalid mode %d", mode);
            return NodeStatus::FAILURE;
    }

    int target_id;
    getInput("target_id", target_id);

    if (target_id < 0) {
        RCLCPP_ERROR(node_->get_logger(), "TargetProvider::tick(): Invalid target ID %d", target_id);
        return NodeStatus::FAILURE;
    }

    iii_drone_interfaces::msg::Target target;

    switch (mode) {
    case TARGET_PROVIDER_MODE_FLY_TO_CABLE:
        if (!getFlyToCableTarget(
            target_id,
            target
        )) {
            RCLCPP_ERROR(node_->get_logger(), "TargetProvider::tick(): Failed to get fly to cable target");
            return NodeStatus::FAILURE;
        }
        break;

    case TARGET_PROVIDER_MODE_HOVER_BY_CABLE:
        if (!getHoverByCableTarget(
            target_id,
            target
        )) {
            RCLCPP_ERROR(node_->get_logger(), "TargetProvider::tick(): Failed to get hover by object target");
            return NodeStatus::FAILURE;
        }
        break;

    }

    setOutput("target", target);

    RCLCPP_DEBUG(
        node_->get_logger(),
        "TargetProvider::tick(): Provided target mode=%d id=%d type=%d reference_frame=%s translation=[%.3f, %.3f, %.3f] rotation=[%.3f, %.3f, %.3f, %.3f]",
        mode,
        target.target_id,
        target.target_type,
        target.reference_frame_id.c_str(),
        target.target_transform.translation.x,
        target.target_transform.translation.y,
        target.target_transform.translation.z,
        target.target_transform.rotation.x,
        target.target_transform.rotation.y,
        target.target_transform.rotation.z,
        target.target_transform.rotation.w
    );

    return NodeStatus::SUCCESS;

}

bool TargetProvider::getFlyToCableTarget(
    int target_id,
    iii_drone_interfaces::msg::Target & target
) {

    target.target_id = target_id;
    target.target_type = iii_drone_interfaces::msg::Target::TARGET_TYPE_CABLE;
    target.reference_frame_id = configuration_->GetParameter("/tf/drone_frame_id").as_string();

    quaternion_t gripper_q_cable(1, 0, 0, 0);
    geometry_msgs::msg::QuaternionStamped gripper_q_cable_msg;
    gripper_q_cable_msg.header.frame_id = configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string();
    gripper_q_cable_msg.quaternion = quaternionMsgFromQuaternion(gripper_q_cable);

    geometry_msgs::msg::QuaternionStamped drone_q_cable_msg;

    try {

        drone_q_cable_msg = tf_buffer_->transform(
            gripper_q_cable_msg,
            configuration_->GetParameter("/tf/drone_frame_id").as_string()
        );

    } catch (tf2::TransformException & e) {

        RCLCPP_ERROR_THROTTLE(
            node_->get_logger(), LogThrottleClock(), 2000,
            "TargetProvider::getFlyToCableTarget(): Failed to transform gripper quaternion to drone frame: %s",
            e.what()
        );

        return false;

    }

    const quaternion_t full_drone_q_cable =
        quaternionFromQuaternionMsg(drone_q_cable_msg.quaternion);

    // The gripper frame is rolled relative to the airframe. Carrying that roll
    // into the homogeneous drone-to-cable target rotates the requested
    // vertical stand-off into a horizontal offset when ComputeTargetTransform
    // inverts the transform. Fly-to-object controls position and yaw only, so
    // retain the gripper-derived cable-axis yaw while keeping the target frame
    // level with the aircraft.
    euler_angles_t drone_eul_cable = quatToEul(full_drone_q_cable);
    drone_eul_cable[0] = 0.0;
    drone_eul_cable[1] = 0.0;
    const quaternion_t drone_q_cable = eulToQuat(drone_eul_cable);

    vector_t drone_v_cable(0, 0, configuration_->GetParameter("/behavior/target_cable_distance").as_double());

    target.target_transform = transformMsgFromTransform(
        drone_v_cable,
        drone_q_cable
    );

    RCLCPP_DEBUG(
        node_->get_logger(),
        "TargetProvider::getFlyToCableTarget(): target_id=%d reference_frame=%s target_cable_distance=%.3f full_drone_q_cable=[%.3f, %.3f, %.3f, %.3f] planar_drone_q_cable=[%.3f, %.3f, %.3f, %.3f]",
        target_id,
        target.reference_frame_id.c_str(),
        configuration_->GetParameter("/behavior/target_cable_distance").as_double(),
        full_drone_q_cable.x(),
        full_drone_q_cable.y(),
        full_drone_q_cable.z(),
        full_drone_q_cable.w(),
        drone_q_cable.x(),
        drone_q_cable.y(),
        drone_q_cable.z(),
        drone_q_cable.w()
    );

    return true;

}

bool TargetProvider::getHoverByCableTarget(
    int target_id,
    iii_drone_interfaces::msg::Target & target
) {

    return getFlyToCableTarget(
        target_id,
        target
    );

}

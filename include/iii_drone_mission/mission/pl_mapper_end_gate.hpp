#pragma once

#include <optional>
#include <string>

#include <iii_drone_interfaces/msg/custom_operation_mode_status.hpp>
#include <iii_drone_interfaces/msg/maneuver.hpp>
#include <iii_drone_interfaces/msg/maneuver_queue.hpp>

namespace iii_drone {
namespace mission {

/**
 * @brief Whether a maneuver uses the PL mapper's held line: the object and
 * cable maneuvers (fly-to-object, hover-by-object, cable landing, cable
 * takeoff, hover on cable). CableTakeoff takes its target from the paused or
 * frozen line.
 */
inline bool ManeuverUsesTheLine(int8_t maneuver_type) {
    using Msg = iii_drone_interfaces::msg::Maneuver;
    return maneuver_type == Msg::MANEUVER_TYPE_FLY_TO_OBJECT ||
        maneuver_type == Msg::MANEUVER_TYPE_CABLE_LANDING ||
        maneuver_type == Msg::MANEUVER_TYPE_CABLE_TAKEOFF ||
        maneuver_type == Msg::MANEUVER_TYPE_HOVER_BY_OBJECT ||
        maneuver_type == Msg::MANEUVER_TYPE_HOVER_ON_CABLE;
}

/**
 * @brief Whether the maneuver controller runs or has queued a maneuver that
 * uses the line.
 */
inline bool LineManeuverInProgress(const iii_drone_interfaces::msg::ManeuverQueue & queue) {
    const auto & current = queue.current_maneuver;
    if (!current.terminated && ManeuverUsesTheLine(current.maneuver_type)) {
        return true;
    }
    for (const auto & scheduled : queue.scheduled_maneuvers) {
        if (ManeuverUsesTheLine(scheduled.maneuver_type)) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Whether the Custom Operation owns control: its mode is active (ready
 * or running an operation) or an operation is active.
 */
inline bool CustomOperationOwnsControl(const iii_drone_interfaces::msg::CustomOperationModeStatus & status) {
    return status.operation_active || status.control_owner == "custom_operation" ||
        status.operation_state == iii_drone_interfaces::msg::CustomOperationModeStatus::OPERATION_STATE_ACTIVE ||
        status.operation_state == iii_drone_interfaces::msg::CustomOperationModeStatus::OPERATION_STATE_READY ||
        status.operation_state == iii_drone_interfaces::msg::CustomOperationModeStatus::OPERATION_STATE_CANCELING;
}

/**
 * @brief Why the mission executor must leave the PL mapper alone now, or no
 * value when its mission-end settlement may run (the mission executor is
 * inactive, no Custom Operation owns control and no maneuver that uses the
 * line is in progress). While something else owns control the mapper's
 * lifecycle is that owner's: a cable takeoff from a Custom Operation needs the
 * held line until it finishes. A status that is missing or stale (no_value)
 * counts as unknown: the mapper is left alone.
 */
inline std::optional<std::string> PlMapperEndGateRefusal(
    bool executor_active,
    const std::optional<iii_drone_interfaces::msg::CustomOperationModeStatus> & custom_operation,
    const std::optional<iii_drone_interfaces::msg::ManeuverQueue> & maneuvers
) {
    if (executor_active) {
        return std::string("a mission is active");
    }
    if (!custom_operation) {
        return std::string("the Custom Operation status is unknown");
    }
    if (CustomOperationOwnsControl(*custom_operation)) {
        return std::string("the Custom Operation owns control");
    }
    if (!maneuvers) {
        return std::string("the maneuver controller status is unknown");
    }
    if (LineManeuverInProgress(*maneuvers)) {
        return std::string("a maneuver that uses the line is in progress");
    }
    return std::nullopt;
}

}  // namespace mission
}  // namespace iii_drone

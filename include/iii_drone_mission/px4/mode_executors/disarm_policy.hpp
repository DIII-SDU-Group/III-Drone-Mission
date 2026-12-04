#pragma once

#include <cstdio>
#include <optional>
#include <string>

#include <iii_drone_core/adapters/combined_drone_awareness_adapter.hpp>

namespace iii_drone::px4 {

/**
 * What the mode executor knows when a behavior tree asks it to disarm.
 *
 * R2/R5 (2026-12-04 cable landings): the vehicle is disarmed only through a
 * normal PX4 landing. The executor never forces a disarm (that bypasses
 * PX4's in-air refusal); it sends a disarm PX4 itself accepts only when its
 * land detector reports landed or maybe landed, and only while the gripper
 * is latched on the conductor (a fresh CLOSED frame, from Core's awareness)
 * or the vehicle is on the ground. Missing or stale evidence refuses.
 */
struct DisarmEvidence {
    bool executor_active = false;
    bool armed = false;
    bool force_requested = false;
    /** Core's awareness, if received recently enough to be trusted. */
    std::optional<iii_drone::adapters::drone_location_t> drone_location;
    bool gripper_latched = false;
    /** PX4's land detector, if a fresh sample was received. */
    std::optional<bool> px4_landed_or_maybe_landed;
};

/**
 * Maximum age of Core's awareness for a disarm decision: three of its 500 ms
 * publication periods (combined_drone_awareness_pub_period_ms). Its
 * gripper_latched already requires a board frame at most 2.5 s old, and the
 * trees verify that frame themselves immediately before the disarm.
 */
constexpr double kDisarmAwarenessMaxAgeS = 1.5;
/** Maximum age of PX4's land detector for a disarm decision (republished at least at 1 Hz). */
constexpr double kDisarmLandSampleMaxAgeS = 2.5;

/** Why the disarm is refused; empty when it may be sent (non-forced). */
inline std::string DisarmRefusal(const DisarmEvidence & evidence) {
    using iii_drone::adapters::DRONE_LOCATION_ON_GROUND;
    using iii_drone::adapters::DRONE_LOCATION_UNKNOWN;
    using iii_drone::adapters::DRONE_LOCATION_IN_FLIGHT;
    if (!evidence.executor_active) {
        return "mode executor is not active";
    }
    if (evidence.force_requested) {
        return "a forced disarm is never sent (it bypasses PX4's in-air refusal); disarm only through PX4's "
            "land detector";
    }
    if (!evidence.armed) {
        return "drone is not armed";
    }
    if (!evidence.drone_location) {
        return "no recent combined drone awareness from Core";
    }
    if (*evidence.drone_location == DRONE_LOCATION_UNKNOWN) {
        return "drone location is unknown";
    }
    if (*evidence.drone_location != DRONE_LOCATION_ON_GROUND && !evidence.gripper_latched) {
        return *evidence.drone_location == DRONE_LOCATION_IN_FLIGHT
            ? "drone is in flight and the gripper is not latched (no fresh CLOSED from the board)"
            : "the gripper is not latched (no fresh CLOSED from the board): never disarm on the cable with "
              "the gripper open";
    }
    if (!evidence.px4_landed_or_maybe_landed) {
        return "no fresh PX4 land-detector sample";
    }
    if (!*evidence.px4_landed_or_maybe_landed) {
        return "PX4's land detector does not report landed or maybe landed";
    }
    return {};
}

}  // namespace iii_drone::px4

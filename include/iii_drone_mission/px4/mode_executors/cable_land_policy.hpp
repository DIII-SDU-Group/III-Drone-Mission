#pragma once

#include <optional>
#include <string>

#include <iii_drone_core/adapters/combined_drone_awareness_adapter.hpp>

namespace iii_drone::px4 {

/**
 * PX4 Land "on the cable" (flight review 2026-12-08, S1): on 2026-12-08 the
 * mode executor commanded PX4 Land after a single CLOSED frame and PX4 took
 * the aircraft down to the ground. A Land is a landing on the cable whenever
 * anything says the aircraft is at the cable: a cable mission mode, Core's
 * awareness (on the cable or a confirmed latch) or a fresh CLOSED frame. Such
 * a Land is sent only with a confirmed and held latch from the board and
 * Core's agreement, and while it runs any latch loss aborts it into Hold.
 */
struct CableLandEvidence {
    /** The current mission mode is a cable mode (reach, charge, leave). */
    bool cable_mode = false;
    /** Core's awareness, if received recently enough to be trusted. */
    std::optional<iii_drone::adapters::drone_location_t> core_location;
    std::optional<bool> core_latched;
    /** The executor's own view of the board (gripper_safety::GripperBoardHistory). */
    bool board_closed_frame = false;
    bool board_latch_held = false;
    std::string board_description;
};

/** A mission entry whose behavior tree reaches, charges on or leaves the cable. */
inline bool IsCableModeEntry(const std::string & key, const std::string & tree_file) {
    for (const char * name : {"reach_cable", "cable_charging", "leave_cable"}) {
        if (key == name || tree_file.find(name) != std::string::npos) return true;
    }
    return false;
}

inline bool IsLandOnCable(const CableLandEvidence & evidence) {
    return evidence.cable_mode || evidence.board_closed_frame ||
        (evidence.core_latched && *evidence.core_latched) ||
        (evidence.core_location && *evidence.core_location == iii_drone::adapters::DRONE_LOCATION_ON_CABLE);
}

/** Why a Land on the cable may not be sent; empty when it may (or when it is no Land on the cable). */
inline std::string CableLandRefusal(const CableLandEvidence & evidence) {
    if (!IsLandOnCable(evidence)) return {};
    if (!evidence.board_latch_held) {
        return "a landing on the cable needs a confirmed and held latch from the board (" +
            evidence.board_description + ")";
    }
    if (!evidence.core_latched) {
        return "a landing on the cable needs Core's recent awareness of a confirmed latch (none received)";
    }
    if (!*evidence.core_latched) {
        return "a landing on the cable needs Core's agreement, and Core does not report a confirmed latch";
    }
    return {};
}

/**
 * Why a running Land on the cable must be aborted (into Hold); empty while
 * the latch holds. Only a positive loss aborts: the board's latch is not
 * held (an OPEN frame or a silent board), or Core's recent awareness says
 * the latch is no longer confirmed.
 */
inline std::string CableLandAbortReason(const CableLandEvidence & evidence) {
    if (!evidence.board_latch_held) {
        return "the board's latch was lost (" + evidence.board_description + ")";
    }
    if (evidence.core_latched && !*evidence.core_latched) {
        return "Core reports the latch no longer confirmed";
    }
    return {};
}

}  // namespace iii_drone::px4

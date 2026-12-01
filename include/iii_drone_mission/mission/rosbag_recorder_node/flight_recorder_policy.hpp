#pragma once

#include <algorithm>
#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace iii_drone::mission::rosbag_recorder_node {

// Recording is automatic (user decision 2026-12-01): every flight is recorded
// while III runs, split into segments by what controls the vehicle. Nothing
// outside the recorder starts or stops a recording.

inline constexpr char kManualSegment[] = "manual";
inline constexpr char kCustomOperationSegment[] = "custom-operation";
// A mission segment is named after the mission's catalog id; this stands in
// when an active mission reports no id.
inline constexpr char kUnnamedMissionSegment[] = "mission";

inline bool isMissionSegment(const std::string & segment) {
    return !segment.empty() && segment != kManualSegment && segment != kCustomOperationSegment;
}

/// What the recorder knows about the vehicle; nullopt is unknown or stale.
struct RecorderInputs {
    std::optional<bool> airborne;
    std::optional<bool> mission_active;
    std::string mission_id;
    std::optional<bool> custom_operation_active;
};

/**
 * The segment that should be recording ("" for none). A mission segment wins
 * even on the ground, then a custom operation, then a manual flight. Arming
 * alone records nothing. Missing data never ends a segment: an unknown input
 * that justified the current segment keeps it, while unknown inputs never
 * hold back a segment that known ones call for (a flight with a stalled
 * mission executor is still recorded as manual).
 */
inline std::string wantedSegment(const RecorderInputs & inputs, const std::string & current) {
    if (inputs.mission_active.value_or(false)) {
        return inputs.mission_id.empty() ? kUnnamedMissionSegment : inputs.mission_id;
    }
    if (!inputs.mission_active.has_value() && isMissionSegment(current)) {
        return current;
    }
    if (inputs.custom_operation_active.value_or(false)) {
        return kCustomOperationSegment;
    }
    if (!inputs.custom_operation_active.has_value() && current == kCustomOperationSegment) {
        return current;
    }
    if (!inputs.airborne.has_value()) {
        return current;
    }
    return *inputs.airborne ? kManualSegment : "";
}

/// Why a segment began (segment.yaml start_reason).
inline std::string startReason(const std::string & previous, const std::string & next, bool recorder_starting) {
    if (recorder_starting) {
        return "recorder_started";
    }
    if (isMissionSegment(next)) {
        return "mission_started";
    }
    if (next == kCustomOperationSegment) {
        return "custom_operation_started";
    }
    if (isMissionSegment(previous)) {
        return "mission_ended";
    }
    if (previous == kCustomOperationSegment) {
        return "custom_operation_ended";
    }
    return "takeoff";
}

/// Why a segment ended (segment.yaml end_reason) when the wanted segment changes.
inline std::string endReason(const std::string & previous, const std::string & next) {
    if (isMissionSegment(next)) {
        return "mission_started";
    }
    if (isMissionSegment(previous)) {
        return "mission_ended";
    }
    if (next == kCustomOperationSegment) {
        return "custom_operation_started";
    }
    if (previous == kCustomOperationSegment) {
        return "custom_operation_ended";
    }
    return "landed";
}

struct RecorderAction {
    enum class Kind { Start, Stop };
    Kind kind;
    std::string segment;  // Start: the new segment; Stop: the segment that ends.
    std::string reason;   // Start: start_reason; Stop: end_reason.
};

/**
 * The recorder actions that move from the current to the wanted segment. A
 * hand-over starts the new bag before stopping the old one: the two overlap
 * for about a second, but no gap is left unrecorded.
 */
inline std::vector<RecorderAction> planTransition(
    const std::string & current,
    const std::string & wanted,
    bool recorder_starting
) {
    std::vector<RecorderAction> actions;
    if (wanted == current) {
        return actions;
    }
    if (!wanted.empty()) {
        actions.push_back({RecorderAction::Kind::Start, wanted, startReason(current, wanted, recorder_starting)});
    }
    if (!current.empty()) {
        actions.push_back({RecorderAction::Kind::Stop, current, endReason(current, wanted)});
    }
    return actions;
}

/**
 * PX4's land detector, debounced: airborne counts at once, landed only after
 * hold of continuous landed reports (a touch-and-go or a bounce stays one
 * flight). Unknown until the first report and when reports stop for stale.
 */
class LandedDebouncer {
public:
    using Clock = std::chrono::steady_clock;

    explicit LandedDebouncer(
        Clock::duration hold = std::chrono::seconds(2),
        Clock::duration stale = std::chrono::seconds(3)
    ) : hold_(hold), stale_(stale) {}

    void update(bool landed, Clock::time_point now) {
        last_report_ = now;
        if (!known_) {
            known_ = true;
            airborne_ = !landed;
            landed_since_.reset();
            return;
        }
        if (!landed) {
            airborne_ = true;
            landed_since_.reset();
        } else if (airborne_ && !landed_since_) {
            landed_since_ = now;
        }
    }

    std::optional<bool> airborne(Clock::time_point now) const {
        if (!known_ || now - last_report_ > stale_) {
            return std::nullopt;
        }
        if (airborne_ && landed_since_ && now - *landed_since_ >= hold_) {
            return false;
        }
        return airborne_;
    }

private:
    Clock::duration hold_;
    Clock::duration stale_;
    bool known_ = false;
    bool airborne_ = false;
    Clock::time_point last_report_{};
    std::optional<Clock::time_point> landed_since_;
};

/// Restart delay after the n-th consecutive unexpected exit (1-based): 1, 2, 4 ... 10 s.
inline std::chrono::seconds restartBackoff(unsigned failures) {
    const unsigned exponent = std::min(failures == 0 ? 0U : failures - 1, 4U);
    return std::chrono::seconds(std::min(1U << exponent, 10U));
}

}  // namespace iii_drone::mission::rosbag_recorder_node

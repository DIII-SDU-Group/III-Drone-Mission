#pragma once

/*****************************************************************************/
// Fault injection for the fallback exercises (missions fault-*).
//
// A fault-injection mission arms software faults in its first mode
// (InjectFault); the production nodes whose inputs a fallback reads consult
// the injector and, while a fault is armed for the active mode, behave as if
// that input had failed (a low or missing battery voltage, a missing charger
// status, a line that is not detected, a cable yaw that does not settle, an
// aborted cable landing, a gripper that does not report CLOSED, a rejected
// cable take-off, a missing vehicle state, an operator intent, a gripper close
// command that is not sent, a failed release push, a thrust drop after the
// gripper opened, a release decision or a release confirmation after a failed
// cable landing that never comes).
//
// Opt-in and bounded:
// - only a mission whose catalog ID starts with "fault-" may arm a fault
//   (SetPermittedMission; the catalog build also refuses InjectFault in any
//   other mission);
// - a fault applies only in the mode it names, starts delay_s after a node of
//   that mode first consults it, ends at most duration_s (<= 900 s) after it
//   was armed, after `count` effects, or when its consumer spends it;
// - ClearAll() runs whenever the executor's run ends (completion, failure,
//   Hold or any other Mission Exit, executor deactivation, cleanup), and a
//   new permitted mission clears everything.
// Nothing is armed by default: every consult then returns at once (one
// atomic load), so production missions behave exactly as before.
//
// The injector never touches PX4, attitude control, arming or a safety
// check; it only replaces mission-layer inputs of the fallbacks.
/*****************************************************************************/

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace iii_drone {
namespace mission {

    enum class FaultKind {
        BatteryVoltageLow,
        BatteryVoltageMissing,
        ChargerStatusMissing,
        PowerlineNotDetected,
        CableYawUnsettled,
        CableLandingAborted,
        GripperNotClosed,
        CableTakeoffRejected,
        CurrentStateUnavailable,
        OperatorIntent,
        // Cable landing and release safety exercises (2026-12-04):
        // the gripper close command is reported sent but never sent;
        GripperCloseNotSent,
        // the release gate before the gripper opens reports the push failed;
        CablePushFailed,
        // the post-release guard sees PX4's thrust drop before CableTakeoff
        // is accepted.
        ReleaseThrustDrop,
        // Cable landing rework (2026-12-11): after a failed cable landing the
        // release decision sees neither an OPEN from the board nor PX4's
        // own-thrust hover, so its deadline elapses (no OPEN, Hold here);
        ReleaseHoverUnconfirmed,
        // the board's release confirmation after an OPEN is not seen, so the
        // wait for it times out (the aircraft does not leave the conductor).
        ReleaseOpenUnconfirmed,
    };

    /// The InjectFault port name of a kind (e.g. "battery_voltage_low").
    std::string FaultKindName(FaultKind kind);
    /// The kind of an InjectFault port name; nullopt when unknown.
    std::optional<FaultKind> FaultKindFromName(const std::string & name);
    /// Every kind's port name, for diagnostics and the node's port description.
    std::vector<std::string> FaultKindNames();

    struct FaultSpec {
        FaultKind kind = FaultKind::BatteryVoltageLow;
        /// The mission mode key the fault applies in.
        std::string mode;
        /// Delay after a node of `mode` first consults the fault.
        double delay_s = 0.0;
        /// Hard bound after arming, 0 < duration_s <= kMaxDurationS.
        double duration_s = 0.0;
        /// Effects before the fault is spent; 0 means until its window ends.
        int count = 0;
        /// BatteryVoltageLow: the voltage reported to the battery check.
        double value = 0.0;
        /// OperatorIntent: the intent flag set to true (e.g.
        /// charging.interrupt_requested).
        std::string intent_flag;
    };

    struct FaultEffect {
        FaultKind kind = FaultKind::BatteryVoltageLow;
        double value = 0.0;
        std::string intent_flag;
        /// Effects of this fault so far, this one included.
        int effect_number = 0;
    };

    class FaultInjector {
    public:
        using Clock = std::chrono::steady_clock;
        using ClockFunction = std::function<Clock::time_point()>;

        static constexpr double kMaxDurationS = 900.0;
        static constexpr const char * kMissionPrefix = "fault-";

        /// The mission executor's process-wide injector.
        static FaultInjector & Instance();

        explicit FaultInjector(ClockFunction clock = &Clock::now);

        /// The selected mission. Arming is permitted only for a "fault-"
        /// mission; any change clears every armed fault.
        void SetPermittedMission(const std::string & catalog_id);
        bool Permitted() const;
        std::string PermittedMission() const;

        /// Arms one fault; false with `error` when not permitted or invalid.
        bool Arm(const FaultSpec & spec, std::string & error);

        /// The mode whose tree now runs (the executor's mode activation).
        void SetActiveMode(const std::string & mode_key);

        /// The effect of an armed fault of `kind` for the active mode, if one
        /// applies now; counts as one effect.
        std::optional<FaultEffect> Take(FaultKind kind);

        /// The consumer reached the fallback the fault was armed for: the
        /// fault of `kind` for the active mode ends.
        void Spend(FaultKind kind);

        /// Operator intents of the active mode that are due now (each once).
        std::vector<FaultEffect> TakeDueIntents();

        /// Clears every fault; returns how many were armed.
        std::size_t ClearAll();

        /// Faults still armed (expired ones are dropped first).
        std::size_t ArmedCount();
        bool AnyArmed() const { return any_armed_.load(std::memory_order_acquire); }

    private:
        struct Armed {
            FaultSpec spec;
            Clock::time_point armed_at;
            Clock::time_point deadline;
            std::optional<Clock::time_point> first_consult;
            int effects = 0;
        };

        std::optional<FaultEffect> takeLocked(FaultKind kind, Clock::time_point now);
        void dropExpiredLocked(Clock::time_point now);
        void updateAnyArmedLocked();

        ClockFunction clock_;
        mutable std::mutex mutex_;
        std::atomic<bool> any_armed_{false};
        std::string permitted_mission_;
        std::string active_mode_;
        std::vector<Armed> armed_;
    };

} // namespace mission
} // namespace iii_drone

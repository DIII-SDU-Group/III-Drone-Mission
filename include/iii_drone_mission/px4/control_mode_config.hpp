#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include <px4_msgs/msg/vehicle_control_mode.hpp>

namespace iii_drone::px4 {

/**
 * The control-mode flags an external mode configures in PX4: px4_ros2 sends
 * them on /fmu/in/config_control_setpoints (SetpointBase::Configuration::
 * fillControlMode) and PX4 reports the ones it applies on
 * /fmu/out/vehicle_control_mode while it runs the mode.
 */
struct ControlModeFlags {
    bool offboard = false;
    bool position = false;
    bool velocity = false;
    bool altitude = false;
    bool climb_rate = false;
    bool acceleration = false;
    bool attitude = false;
    bool rates = false;
    bool allocation = false;

    static ControlModeFlags From(const px4_msgs::msg::VehicleControlMode & message) {
        ControlModeFlags flags;
        flags.offboard = message.flag_control_offboard_enabled;
        flags.position = message.flag_control_position_enabled;
        flags.velocity = message.flag_control_velocity_enabled;
        flags.altitude = message.flag_control_altitude_enabled;
        flags.climb_rate = message.flag_control_climb_rate_enabled;
        flags.acceleration = message.flag_control_acceleration_enabled;
        flags.attitude = message.flag_control_attitude_enabled;
        flags.rates = message.flag_control_rates_enabled;
        flags.allocation = message.flag_control_allocation_enabled;
        return flags;
    }

    bool operator==(const ControlModeFlags & other) const {
        return offboard == other.offboard && position == other.position &&
            velocity == other.velocity && altitude == other.altitude &&
            climb_rate == other.climb_rate && acceleration == other.acceleration &&
            attitude == other.attitude && rates == other.rates &&
            allocation == other.allocation;
    }

    bool operator!=(const ControlModeFlags & other) const { return !(*this == other); }

    /**
     * The flags that differ, as "offboard 0 (registered 1), ...".
     */
    std::string DescribeDifference(const ControlModeFlags & registered) const {
        std::string text;
        const auto add = [&text](const char * name, bool applied, bool expected) {
            if (applied == expected) return;
            if (!text.empty()) text += ", ";
            text += name;
            text += applied ? " 1" : " 0";
            text += expected ? " (registered 1)" : " (registered 0)";
        };
        add("offboard", offboard, registered.offboard);
        add("position", position, registered.position);
        add("velocity", velocity, registered.velocity);
        add("altitude", altitude, registered.altitude);
        add("climb_rate", climb_rate, registered.climb_rate);
        add("acceleration", acceleration, registered.acceleration);
        add("attitude", attitude, registered.attitude);
        add("rates", rates, registered.rates);
        add("allocation", allocation, registered.allocation);
        return text;
    }
};

/**
 * Decides when PX4 runs an external mode without the control mode the mode
 * registered, and when to send that control mode again.
 *
 * px4_ros2 sends a mode's control mode to PX4 once, right after the mode
 * registers, as a single config_control_setpoints message. PX4 receives that
 * topic best-effort over uXRCE-DDS and never asks for it again. If the
 * message is lost, PX4 runs the mode with its default flags for the whole
 * registration: no offboard flag. In flight that goes unnoticed, but PX4's
 * multicopter position controller takes a mode's upward trajectory setpoint
 * as a take-off request only with the offboard flag, so a mode that arms on
 * the ground or on the cable never gets thrust: PX4 stays in its take-off
 * state machine's ready-for-takeoff state at zero thrust (soak-5 S014,
 * 2026-12-13: Leave Cable's push on the cable). (PX4's own stick override
 * would also need it with COM_RC_OVERRIDE's offboard bit, which no III
 * baseline sets; III's stick takeover does not use it.)
 *
 * A vehicle_control_mode sample shows the flags PX4 applies for the
 * nav_state it runs at that moment. PX4's commander always publishes
 * vehicle_control_mode and then vehicle_status in the same cycle, with
 * timestamps at most kSameCycleUs apart, so a sample is judged only with the
 * vehicle_status of its own cycle: the control mode arrives first, and at a
 * switch to another mode it already shows that mode's flags (2026-12-13 SIM:
 * Land's flags judged against Reach Cable before the status said Land). The
 * cycle that switches to the mode is not judged either: PX4 may publish the
 * previous mode's flags in it before the mode's own (2026-12-13 W7 n89-a:
 * Hold's flags, then Custom Operation's, both stamped with the switch), so
 * the first cycle judged is the next one (at most 0.5 s later: PX4
 * republishes both at 2 Hz). While PX4 runs the mode with other flags, the
 * check asks for the control mode to be sent again, at most every
 * kResendPeriod; the next sample with the registered flags ends the episode.
 * Not thread-safe; the caller serializes.
 */
class ControlModeConfigCheck {
public:
    using Clock = std::chrono::steady_clock;

    /** A vehicle_status and a vehicle_control_mode this close (us) are of one commander cycle. */
    static constexpr uint64_t kSameCycleUs = 2000;

    /** The control mode is sent again at most this often while PX4 runs other flags. */
    static constexpr std::chrono::milliseconds kResendPeriod{500};

    enum class Action {
        /** Nothing to do. */
        kNone,
        /** PX4 runs the mode with other flags: send the control mode again. */
        kResend,
        /** PX4 applies the registered flags again after a mismatch. */
        kRestored,
    };

    /** The mode registered with this nav_state and these flags; starts a new check. */
    void Expect(uint8_t mode_id, const ControlModeFlags & flags) {
        mode_id_ = mode_id;
        expected_ = flags;
        resetEpisode();
    }

    /** The mode unregistered: nothing is checked until it registers again. */
    void Clear() {
        mode_id_.reset();
        resetEpisode();
    }

    /** PX4's vehicle_status: the nav_state it runs, with the message's timestamp (us). */
    Action OnStatus(uint8_t nav_state, uint64_t timestamp_us, Clock::time_point now) {
        if (!nav_state_ || *nav_state_ != nav_state) {
            nav_state_since_us_ = timestamp_us;
        }
        nav_state_ = nav_state;
        nav_state_at_us_ = timestamp_us;
        return evaluate(now);
    }

    /** PX4's vehicle_control_mode: the flags it applies, with the message's timestamp (us). */
    Action OnControlMode(const ControlModeFlags & flags, uint64_t timestamp_us, Clock::time_point now) {
        applied_ = flags;
        applied_at_us_ = timestamp_us;
        return evaluate(now);
    }

    /** PX4 runs the mode now with flags other than the registered ones. */
    bool mismatch() const { return mismatch_since_.has_value(); }

    /** Control-mode messages sent again in the current (or last) episode. */
    int resends() const { return resends_; }

    /** Seconds since the current (or last) episode began; 0 without one. */
    double episode_seconds(Clock::time_point now) const {
        return episode_started_
            ? std::chrono::duration<double>(now - *episode_started_).count() : 0.0;
    }

    std::optional<uint8_t> mode_id() const { return mode_id_; }
    const ControlModeFlags & expected() const { return expected_; }
    const std::optional<ControlModeFlags> & applied() const { return applied_; }

private:
    Action evaluate(Clock::time_point now) {
        if (!mode_id_ || !nav_state_ || *nav_state_ != *mode_id_) {
            // PX4 left the mode (or it unregistered): the episode ends here;
            // the next activation starts a new one.
            mismatch_since_.reset();
            last_resend_.reset();
            return Action::kNone;
        }
        // Judge a sample only with the status of its own commander cycle,
        // and not in the cycle that switched to the mode.
        if (!applied_ || !sameCycle(applied_at_us_, nav_state_at_us_) ||
            sameCycle(applied_at_us_, nav_state_since_us_)) {
            return Action::kNone;
        }
        if (*applied_ == expected_) {
            if (mismatch_since_) {
                mismatch_since_.reset();
                last_resend_.reset();
                return Action::kRestored;
            }
            return Action::kNone;
        }
        if (!mismatch_since_) {
            mismatch_since_ = now;
            episode_started_ = now;
            resends_ = 0;
        }
        if (last_resend_ && now - *last_resend_ < kResendPeriod) {
            return Action::kNone;
        }
        last_resend_ = now;
        ++resends_;
        return Action::kResend;
    }

    static bool sameCycle(uint64_t a_us, uint64_t b_us) {
        return (a_us > b_us ? a_us - b_us : b_us - a_us) <= kSameCycleUs;
    }

    void resetEpisode() {
        mismatch_since_.reset();
        last_resend_.reset();
        episode_started_.reset();
        resends_ = 0;
    }

    std::optional<uint8_t> mode_id_;
    ControlModeFlags expected_{};
    std::optional<uint8_t> nav_state_;
    uint64_t nav_state_since_us_ = 0;
    uint64_t nav_state_at_us_ = 0;
    std::optional<ControlModeFlags> applied_;
    uint64_t applied_at_us_ = 0;
    std::optional<Clock::time_point> mismatch_since_;
    std::optional<Clock::time_point> last_resend_;
    std::optional<Clock::time_point> episode_started_;
    int resends_ = 0;
};

}  // namespace iii_drone::px4

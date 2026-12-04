#pragma once

/*****************************************************************************/
// Gripper safety evidence for the cable landing and release trees
// (2026-12-04, first real cable landings with the magnetic gripper).
//
// R1  the close (arm) command is sent and verified before every CableLanding;
// R2  no disarm until the gripper for sure reports CLOSED, and only through a
//     normal PX4 landing (PX4 Land, PX4's land detector);
// R3  the gripper never opens before the aircraft is in flight with upward
//     thrust;
// R4  after the gripper opens the aircraft descends slowly (CableTakeoff);
// R5  never disarmed with the gripper open.
//
// Everything here is judged by receive time: the board reports its gripper
// status at 1 Hz without a stamp, PX4 publishes its land detector at least at
// 1 Hz and its position controller output every control cycle. Missing or
// stale evidence is unknown and never permits a disarm or an open.
/*****************************************************************************/

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <iii_drone_interfaces/msg/combined_drone_awareness.hpp>
#include <iii_drone_interfaces/msg/gripper_command_state.hpp>
#include <iii_drone_interfaces/msg/gripper_status.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position_setpoint.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <iii_drone_mission/behavior/latest_message_subscription.hpp>

namespace iii_drone {
namespace behavior {
namespace gripper_safety {

    /** Two and a half board periods (the board reports at 1 Hz). */
    constexpr double kBoardStatusMaxAgeS = 2.5;
    /** The board's status period. */
    constexpr double kBoardPeriodS = 1.0;
    /** The charger/gripper node republishes its commanded state at least every 1 s. */
    constexpr double kCommandedMaxAgeS = 2.5;
    /** PX4 republishes its land detector at least at 1 Hz. */
    constexpr double kLandSampleMaxAgeS = 2.5;
    /** PX4 publishes its position controller output every control cycle. */
    constexpr double kThrustSampleMaxAgeS = 1.0;
    /** PX4 republishes vehicle_status at least at 1 Hz. */
    constexpr double kVehicleStatusMaxAgeS = 2.5;

    /**
     * PX4's failure detector may still disarm the vehicle on a critical
     * failure for COM_LKDOWN_TKO after takeoff, and its spool-up takes
     * COM_SPOOLUP_TIME. PX4 does not publish parameters over uXRCE-DDS, so
     * these are its defaults, which the real and opti_track baselines
     * (deployment/px4/parameters) do not override; 1 s margin on top.
     */
    constexpr double kPx4LockdownAfterTakeoffS = 3.0;  // COM_LKDOWN_TKO
    constexpr double kPx4SpoolupS = 1.0;               // COM_SPOOLUP_TIME
    constexpr double kReleaseMarginS = 1.0;
    constexpr double kMinTimeSinceTakeoffS = kPx4LockdownAfterTakeoffS + kPx4SpoolupS + kReleaseMarginS;

    /**
     * Fraction of the hover thrust PX4 must command before (and until the
     * take-off after) the gripper opens. The release push commands 1.3x the
     * measured hover thrust; a vehicle at 0.8x cannot be PX4 idling or
     * spooling up.
     */
    constexpr double kReleaseHoverThrustFraction = 0.8;
    /** Absolute floor, whatever hover thrust is assumed. */
    constexpr double kMinReleaseThrust = 0.15;

    constexpr double kGravity = 9.80665;

    /**
     * @brief The board's gripper frames as received: the last one, and how
     * long it has reported OPEN without a CLOSED frame in between.
     */
    class GripperBoardHistory {
    public:
        void OnFrame(bool closed, const rclcpp::Time & received_at) {
            if (closed) {
                open_since_.reset();
                open_frames_ = 0;
            } else {
                // A new open window after a CLOSED frame, or after a gap in
                // which a CLOSED frame may have been missed.
                const bool gap = last_received_at_ &&
                    (received_at - *last_received_at_).seconds() > kBoardStatusMaxAgeS;
                if (!open_since_ || !last_received_at_ || last_closed_ || gap) {
                    open_since_ = received_at;
                    open_frames_ = 0;
                }
                ++open_frames_;
            }
            last_closed_ = closed;
            last_received_at_ = received_at;
        }

        bool HasFrame() const { return last_received_at_.has_value(); }

        double AgeS(const rclcpp::Time & now) const {
            return last_received_at_ ? (now - *last_received_at_).seconds() : -1.0;
        }

        bool Fresh(const rclcpp::Time & now) const {
            return last_received_at_ && (now - *last_received_at_).seconds() <= kBoardStatusMaxAgeS;
        }

        /** A fresh frame reports CLOSED: latched on the conductor. */
        bool Latched(const rclcpp::Time & now) const { return Fresh(now) && last_closed_; }

        /**
         * @brief The board has reported OPEN, without a CLOSED frame in
         * between, in at least two frames spanning at least min_open_s, and
         * the last one is fresh: a gripper that just latched is never seen
         * as open.
         */
        bool OpenFor(const rclcpp::Time & now, double min_open_s) const {
            return Fresh(now) && !last_closed_ && open_since_ && open_frames_ >= 2 &&
                (now - *open_since_).seconds() >= min_open_s;
        }

        std::string Describe(const rclcpp::Time & now) const {
            if (!last_received_at_) return "no gripper status frame from the board";
            char text[160];
            std::snprintf(
                text, sizeof(text), "board reports %s (frame %.1f s old, %d consecutive OPEN frames over %.1f s)",
                last_closed_ ? "CLOSED" : "OPEN", AgeS(now), last_closed_ ? 0 : open_frames_,
                (!last_closed_ && open_since_) ? (now - *open_since_).seconds() : 0.0);
            return text;
        }

    private:
        bool last_closed_ = false;
        std::optional<rclcpp::Time> last_received_at_;
        std::optional<rclcpp::Time> open_since_;
        int open_frames_ = 0;
    };

    /**
     * @brief Keeps GripperBoardHistory for a behavior-tree node. Like
     * LatestMessageSubscription, the callback co-owns the state, so a late
     * delivery during tree teardown lands in live memory.
     */
    class GripperBoardStatusSubscription {
    public:
        GripperBoardStatusSubscription(rclcpp::Node & node, const std::string & topic)
        : state_(std::make_shared<State>()) {
            auto state = state_;
            auto clock = node.get_clock();
            subscription_ = node.create_subscription<iii_drone_interfaces::msg::GripperStatus>(
                topic,
                rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
                [state, clock](iii_drone_interfaces::msg::GripperStatus::ConstSharedPtr message) {
                    const rclcpp::Time received_at = clock->now();
                    std::lock_guard<std::mutex> lock(state->mutex);
                    state->history.OnFrame(
                        message->gripper_status == iii_drone_interfaces::msg::GripperStatus::GRIPPER_STATUS_CLOSED,
                        received_at);
                });
        }

        GripperBoardHistory history() const {
            std::lock_guard<std::mutex> lock(state_->mutex);
            return state_->history;
        }

    private:
        struct State {
            std::mutex mutex;
            GripperBoardHistory history;
        };
        std::shared_ptr<State> state_;
        rclcpp::Subscription<iii_drone_interfaces::msg::GripperStatus>::SharedPtr subscription_;
    };

    using GripperCommandState = iii_drone_interfaces::msg::GripperCommandState;

    inline const char * CommandName(std::uint8_t command) {
        switch (command) {
            case GripperCommandState::COMMAND_OPEN: return "OPEN";
            case GripperCommandState::COMMAND_CLOSE: return "CLOSE";
            default: return "UNKNOWN";
        }
    }

    /**
     * @brief Why the charger/gripper node is not verified to command
     * `expected`; empty when a fresh sample (not the only, possibly durable,
     * sample) says so.
     */
    inline std::string CommandedRefusal(
        bool has_sample,
        const GripperCommandState & sample,
        const rclcpp::Time & received_at,
        std::uint64_t samples,
        const rclcpp::Time & now,
        std::uint8_t expected
    ) {
        char text[320];
        if (!has_sample) {
            return "no gripper commanded state received (/payload/charger_gripper/gripper_commanded)";
        }
        const double age = (now - received_at).seconds();
        if (samples < 2 || age > kCommandedMaxAgeS) {
            std::snprintf(text, sizeof(text),
                "gripper commanded state is stale (%.1f s old, %llu samples)", age,
                static_cast<unsigned long long>(samples));
            return text;
        }
        if (sample.command != expected) {
            std::snprintf(text, sizeof(text),
                "the charger/gripper node commands %s, not %s%s%s",
                CommandName(sample.command), CommandName(expected),
                sample.last_refusal_reason.empty() ? "" : "; last refusal: ",
                sample.last_refusal_reason.c_str());
            return text;
        }
        return {};
    }

    /**
     * @brief Why a cable landing may not start (R1): empty when the
     * charger/gripper node is verified to command CLOSE (the gripper is
     * armed) and the board's status is fresh, so a latch can be seen. The
     * custom-operation cable_landing uses it; Core applies the same rule.
     */
    inline std::string CableLandingRefusal(
        bool has_commanded,
        const GripperCommandState & commanded,
        const rclcpp::Time & commanded_received_at,
        std::uint64_t commanded_samples,
        const GripperBoardHistory & board,
        const rclcpp::Time & now
    ) {
        const std::string refusal = CommandedRefusal(
            has_commanded, commanded, commanded_received_at, commanded_samples, now,
            GripperCommandState::COMMAND_CLOSE);
        if (!refusal.empty()) {
            return refusal + ": close (arm) the gripper first";
        }
        if (!board.Fresh(now)) {
            return "no fresh gripper status from the board (" + board.Describe(now) + "): a latch could not be seen";
        }
        return {};
    }

    template <typename MessageT>
    struct Timed {
        MessageT message;
        rclcpp::Time receive_time;
    };

    /**
     * @brief PX4's view of the flight, as received, and the hover thrust Core
     * measured in free flight (NaN when not measured).
     */
    struct Px4FlightEvidence {
        std::optional<Timed<px4_msgs::msg::VehicleLandDetected>> land;
        std::optional<Timed<px4_msgs::msg::VehicleLocalPositionSetpoint>> setpoint;
        std::optional<Timed<px4_msgs::msg::VehicleStatus>> status;
        double measured_hover_thrust = std::nan("");
    };

    inline double ThrustUp(const px4_msgs::msg::VehicleLocalPositionSetpoint & setpoint) {
        return std::isfinite(setpoint.thrust[2]) ? -static_cast<double>(setpoint.thrust[2]) : std::nan("");
    }

    /**
     * @brief The hover thrust the release thresholds scale: Core's measured
     * hover thrust, or else the one PX4 assumes (an acceleration setpoint a
     * is realized as hover thrust * (1 + a/g)); NaN when neither is known.
     */
    inline double ReferenceHoverThrust(const Px4FlightEvidence & evidence) {
        if (std::isfinite(evidence.measured_hover_thrust) && evidence.measured_hover_thrust > 0.0) {
            return evidence.measured_hover_thrust;
        }
        if (!evidence.setpoint) return std::nan("");
        const auto & setpoint = evidence.setpoint->message;
        const double thrust_up = ThrustUp(setpoint);
        const double acceleration_up = std::isfinite(setpoint.acceleration[2])
            ? -static_cast<double>(setpoint.acceleration[2]) : 0.0;
        const double hover = thrust_up / (1.0 + acceleration_up / kGravity);
        return std::isfinite(hover) && hover > 0.0 ? hover : std::nan("");
    }

    inline double MinReleaseThrust(const Px4FlightEvidence & evidence, double hover_fraction) {
        const double hover = ReferenceHoverThrust(evidence);
        return std::isfinite(hover)
            ? std::max(kMinReleaseThrust, hover_fraction * hover) : std::nan("");
    }

    /**
     * @brief Why PX4 does not report the aircraft in flight with upward
     * thrust of at least hover_fraction x the hover thrust; empty when it
     * does. Unknown (missing or stale samples) is never in flight.
     */
    inline std::string InFlightWithThrustRefusal(
        const Px4FlightEvidence & evidence,
        const rclcpp::Time & now,
        double hover_fraction
    ) {
        char text[320];
        if (!evidence.land) return "no PX4 land-detector sample";
        const double land_age = (now - evidence.land->receive_time).seconds();
        if (land_age > kLandSampleMaxAgeS) {
            std::snprintf(text, sizeof(text), "PX4 land-detector sample %.1f s old", land_age);
            return text;
        }
        const auto & land = evidence.land->message;
        if (land.landed || land.maybe_landed || land.ground_contact || land.freefall) {
            std::snprintf(text, sizeof(text),
                "PX4 reports landed=%d maybe_landed=%d ground_contact=%d freefall=%d",
                land.landed, land.maybe_landed, land.ground_contact, land.freefall);
            return text;
        }
        if (!evidence.setpoint) return "no PX4 position controller output (thrust)";
        const double thrust_age = (now - evidence.setpoint->receive_time).seconds();
        if (thrust_age > kThrustSampleMaxAgeS) {
            std::snprintf(text, sizeof(text), "PX4 thrust sample %.1f s old", thrust_age);
            return text;
        }
        const double minimum = MinReleaseThrust(evidence, hover_fraction);
        if (!std::isfinite(minimum)) return "no hover thrust known (neither measured nor assumed by PX4)";
        const double thrust = ThrustUp(evidence.setpoint->message);
        if (!(thrust >= minimum)) {
            std::snprintf(text, sizeof(text),
                "PX4 commands thrust %.3f, below %.3f (%.2f x hover thrust %.3f)",
                thrust, minimum, hover_fraction, ReferenceHoverThrust(evidence));
            return text;
        }
        return {};
    }

    /**
     * @brief Seconds since PX4 armed and took off (the later of the two), at
     * now; NaN when disarmed, not taken off or unknown.
     */
    inline double TimeSinceTakeoffS(const Px4FlightEvidence & evidence, const rclcpp::Time & now) {
        if (!evidence.status) return std::nan("");
        const auto & status = evidence.status->message;
        if (status.arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED ||
            status.armed_time == 0 || status.takeoff_time == 0) {
            return std::nan("");
        }
        const std::uint64_t since = std::max(status.armed_time, status.takeoff_time);
        if (status.timestamp < since) return std::nan("");
        return static_cast<double>(status.timestamp - since) * 1e-6 +
            (now - evidence.status->receive_time).seconds();
    }

    /**
     * @brief Why the gripper may not open on the cable now (R3); empty when
     * PX4 reports the vehicle armed, airborne (not landed, maybe landed or
     * in ground contact), commanding at least hover_fraction x the hover
     * thrust, and past its post-takeoff lockdown and spool-up.
     */
    inline std::string ReleaseGateRefusal(
        const Px4FlightEvidence & evidence,
        const rclcpp::Time & now,
        double hover_fraction = kReleaseHoverThrustFraction,
        double min_time_since_takeoff_s = kMinTimeSinceTakeoffS
    ) {
        char text[320];
        if (!evidence.status) return "no PX4 vehicle status";
        const double status_age = (now - evidence.status->receive_time).seconds();
        if (status_age > kVehicleStatusMaxAgeS) {
            std::snprintf(text, sizeof(text), "PX4 vehicle status %.1f s old", status_age);
            return text;
        }
        if (evidence.status->message.arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED) {
            return "PX4 reports the vehicle disarmed";
        }
        const std::string flight = InFlightWithThrustRefusal(evidence, now, hover_fraction);
        if (!flight.empty()) return flight;
        const double since_takeoff = TimeSinceTakeoffS(evidence, now);
        if (!std::isfinite(since_takeoff)) return "PX4 reports no takeoff since arming";
        if (since_takeoff < min_time_since_takeoff_s) {
            std::snprintf(text, sizeof(text),
                "%.1f s since PX4 armed and took off, within its lockdown and spool-up "
                "(%.1f s = COM_LKDOWN_TKO %.1f + COM_SPOOLUP_TIME %.1f + %.1f)",
                since_takeoff, min_time_since_takeoff_s, kPx4LockdownAfterTakeoffS, kPx4SpoolupS,
                kReleaseMarginS);
            return text;
        }
        return {};
    }

    /**
     * @brief Why the released vehicle is no longer safely in flight before
     * CableTakeoff is accepted; empty while it is. Disarmed, landed, maybe
     * landed, thrust below the release fraction or unknown evidence all
     * count.
     */
    inline std::string ReleaseGuardViolation(
        const Px4FlightEvidence & evidence,
        const rclcpp::Time & now,
        double hover_fraction = kReleaseHoverThrustFraction
    ) {
        char text[160];
        if (!evidence.status) return "no PX4 vehicle status";
        const double status_age = (now - evidence.status->receive_time).seconds();
        if (status_age > kVehicleStatusMaxAgeS) {
            std::snprintf(text, sizeof(text), "PX4 vehicle status %.1f s old", status_age);
            return text;
        }
        if (evidence.status->message.arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED) {
            return "PX4 reports the vehicle disarmed";
        }
        return InFlightWithThrustRefusal(evidence, now, hover_fraction);
    }

    /**
     * @brief The subscriptions behind Px4FlightEvidence, for a
     * behavior-tree node.
     */
    class Px4FlightEvidenceSubscriptions {
    public:
        explicit Px4FlightEvidenceSubscriptions(rclcpp::Node & node)
        : land_(node, "/fmu/out/vehicle_land_detected",
                rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local()),
          setpoint_(node, "/fmu/out/vehicle_local_position_setpoint",
                rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local()),
          status_(node, "/fmu/out/vehicle_status_v1",
                rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local()),
          awareness_(node, "/control/maneuver_controller/combined_drone_awareness", rclcpp::QoS(1)) {}

        Px4FlightEvidence snapshot() const {
            Px4FlightEvidence evidence;
            if (const auto land = land_.latest()) {
                evidence.land = Timed<px4_msgs::msg::VehicleLandDetected>{land->message, land->receive_time};
            }
            if (const auto setpoint = setpoint_.latest()) {
                evidence.setpoint = Timed<px4_msgs::msg::VehicleLocalPositionSetpoint>{
                    setpoint->message, setpoint->receive_time};
            }
            if (const auto status = status_.latest()) {
                evidence.status = Timed<px4_msgs::msg::VehicleStatus>{status->message, status->receive_time};
            }
            if (const auto awareness = awareness_.latest()) {
                evidence.measured_hover_thrust = awareness->message.measured_hover_thrust;
            }
            return evidence;
        }

    private:
        LatestMessageSubscription<px4_msgs::msg::VehicleLandDetected> land_;
        LatestMessageSubscription<px4_msgs::msg::VehicleLocalPositionSetpoint> setpoint_;
        LatestMessageSubscription<px4_msgs::msg::VehicleStatus> status_;
        LatestMessageSubscription<iii_drone_interfaces::msg::CombinedDroneAwareness> awareness_;
    };

} // namespace gripper_safety
} // namespace behavior
} // namespace iii_drone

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
// A latch is the board's CLOSED as LatchCriteria confirms it: the first fresh
// CLOSED frame, or with cable_latch_use_closed_window a window of them (cable
// landing rework 2026-12-11; Core's GripperEvidence is the same rule).
//
// Everything here is judged by receive time: the board reports its gripper
// status at 1 Hz without a stamp, PX4 publishes its land detector at least at
// 1 Hz and its position controller output every control cycle. Missing or
// stale evidence is unknown and never permits a disarm or an open.
/*****************************************************************************/

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>

#include <iii_drone_interfaces/msg/combined_drone_awareness.hpp>
#include <magnetic_charger_gripper_interfaces/msg/gripper_command_state.hpp>
#include <magnetic_charger_gripper_interfaces/msg/gripper_status.hpp>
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
     * @brief What counts as a latch (cable landing rework 2026-12-11; the
     * same rule as Core's GripperEvidence): the board's CLOSED flag only, no
     * charger evidence. use_window false: the first fresh CLOSED frame.
     * use_window true: at least min_frames consecutive fresh CLOSED frames,
     * no OPEN frame between them and no gap over kBoardStatusMaxAgeS, whose
     * first and last frames lie at least min_span_s apart (floors: two frames
     * over 1.5 s). Either way any OPEN frame or a stale status afterwards is
     * a latch loss.
     */
    struct LatchCriteria {
        static constexpr int kFloorFrames = 2;
        static constexpr double kFloorSpanS = 1.5;

        bool use_window = false;
        int min_frames = 4;
        double min_span_s = 2.5;

        LatchCriteria Sanitized() const {
            LatchCriteria criteria = *this;
            if (criteria.min_frames < kFloorFrames) criteria.min_frames = kFloorFrames;
            if (!(criteria.min_span_s >= kFloorSpanS)) criteria.min_span_s = kFloorSpanS;
            return criteria;
        }

        /** Frames a run needs (1 without the window). */
        int RequiredFrames() const { return use_window ? min_frames : 1; }
        /** First-to-last span a run needs (0 without the window). */
        double RequiredSpanS() const { return use_window ? min_span_s : 0.0; }
    };

    namespace detail {
        inline std::mutex & LatchCriteriaMutex() {
            static std::mutex mutex;
            return mutex;
        }
        inline LatchCriteria & ProcessLatchCriteriaStorage() {
            static LatchCriteria criteria;
            return criteria;
        }
        inline std::function<LatchCriteria()> & ProcessLatchCriteriaSourceStorage() {
            static std::function<LatchCriteria()> source;
            return source;
        }
    }  // namespace detail

    /** Fixed process latch criteria (tests; replaced by a source). */
    inline void SetProcessLatchCriteria(const LatchCriteria & criteria) {
        std::lock_guard<std::mutex> lock(detail::LatchCriteriaMutex());
        detail::ProcessLatchCriteriaStorage() = criteria.Sanitized();
        detail::ProcessLatchCriteriaSourceStorage() = nullptr;
    }

    /**
     * @brief Where the Mission process's latch criteria come from: the
     * executor reads the runtime-editable parameters through it whenever a
     * process history starts a CLOSED run.
     */
    inline void SetProcessLatchCriteriaSource(std::function<LatchCriteria()> source) {
        std::lock_guard<std::mutex> lock(detail::LatchCriteriaMutex());
        detail::ProcessLatchCriteriaSourceStorage() = std::move(source);
    }

    inline LatchCriteria ProcessLatchCriteria() {
        std::function<LatchCriteria()> source;
        {
            std::lock_guard<std::mutex> lock(detail::LatchCriteriaMutex());
            source = detail::ProcessLatchCriteriaSourceStorage();
            if (!source) return detail::ProcessLatchCriteriaStorage();
        }
        return source().Sanitized();
    }

    /**
     * @brief The board's gripper frames as received: the last one, the
     * current run of CLOSED (or OPEN) frames, and whether a confirmed latch
     * has been lost since this history began. A default-constructed history
     * judges each CLOSED run by the process criteria current when the run
     * begins (runtime-editable); an explicit one keeps its criteria.
     */
    class GripperBoardHistory {
    public:
        GripperBoardHistory() : criteria_(ProcessLatchCriteria()), process_criteria_(true) {}
        explicit GripperBoardHistory(const LatchCriteria & criteria) : criteria_(criteria.Sanitized()) {}

        void OnFrame(bool closed, const rclcpp::Time & received_at) {
            // Latch loss is judged at each frame against the state before it.
            const bool was_latched = last_received_at_ && LatchedAt(received_at, false);
            const bool gap = !last_received_at_ || received_at < *last_received_at_ ||
                (received_at - *last_received_at_).seconds() > kBoardStatusMaxAgeS;
            // A confirmed run ends in an OPEN frame or a silent board: a loss.
            if (was_latched && (gap || !closed)) ++losses_;
            if (gap && confirmed_since_start_ && last_closed_) {
                // The board went silent during a run: a confirmed latch is lost.
                lost_after_confirmation_ = lost_after_confirmation_ || ever_confirmed_;
            }
            if (closed) {
                if (gap || !last_closed_ || !closed_since_) {
                    closed_since_ = received_at;
                    closed_frames_ = 0;
                    // A new run is judged by the criteria current now.
                    if (process_criteria_) criteria_ = ProcessLatchCriteria();
                }
                ++closed_frames_;
                open_since_.reset();
                open_frames_ = 0;
            } else {
                if (was_latched || ever_confirmed_) lost_after_confirmation_ = true;
                if (!open_since_ || !last_received_at_ || last_closed_ || gap) {
                    open_since_ = received_at;
                    open_frames_ = 0;
                }
                ++open_frames_;
                closed_since_.reset();
                closed_frames_ = 0;
            }
            last_closed_ = closed;
            last_received_at_ = received_at;
            recent_[frames_ % recent_.size()] = Frame{closed, received_at};
            ++frames_;
            if (!closed || closed_frames_ == 1) run_confirmed_ = false;
            // A run is confirmed once, at a frame.
            if (closed && !run_confirmed_ && RunMeetsCriteria()) run_confirmed_ = true;
            if (run_confirmed_) {
                ever_confirmed_ = true;
                confirmed_since_start_ = true;
            }
        }

        bool HasFrame() const { return last_received_at_.has_value(); }

        /** Frames received since this history began. */
        std::uint64_t frames() const { return frames_; }
        /**
         * Confirmed latches lost (an OPEN frame or a silent board ended a
         * confirmed run) since this history began: a reader that remembers
         * the count when it starts knows whether any was lost since.
         */
        std::uint64_t Losses() const { return losses_; }

        double AgeS(const rclcpp::Time & now) const {
            return last_received_at_ ? (now - *last_received_at_).seconds() : -1.0;
        }

        bool Fresh(const rclcpp::Time & now) const {
            return last_received_at_ && (now - *last_received_at_).seconds() <= kBoardStatusMaxAgeS;
        }

        /** The last frame is fresh and CLOSED (a latch only by LatchCriteria). */
        bool ClosedFrameFresh(const rclcpp::Time & now) const { return Fresh(now) && last_closed_; }

        /**
         * The last frame is fresh and OPEN. The board never reports a false
         * OPEN (it can report a false CLOSED): the gripper holds nothing.
         */
        bool OpenFrameFresh(const rclcpp::Time & now) const { return Fresh(now) && !last_closed_; }

        /** When the last frame was received (none: no frame yet). */
        std::optional<rclcpp::Time> LastReceivedAt() const { return last_received_at_; }

        /** A frame was received after since. */
        bool FrameSince(const rclcpp::Time & since) const {
            return last_received_at_ && *last_received_at_ > since;
        }

        /**
         * @brief The last frame is fresh, OPEN and was received after since.
         * A frame from before since says nothing about the gripper after it:
         * the board reports at 1 Hz, so the gripper may have latched in the
         * up to one second after its last frame (soak-4b S018: the last
         * OPEN frame was 0.8 s old and the gripper had latched 0.4 s before
         * the failed attempt ended).
         */
        bool OpenFrameSince(const rclcpp::Time & since, const rclcpp::Time & now) const {
            return OpenFrameFresh(now) && FrameSince(since);
        }

        /**
         * @brief ReleaseConfirmed counting only the frames received after
         * since (the OPEN command): at least kReleaseMinFrames consecutive
         * OPEN frames after since, the first and the last at least
         * kReleaseMinSpanS apart, the last one fresh. OPEN frames from before
         * the command never confirm a release.
         */
        bool ReleaseConfirmedSince(const rclcpp::Time & since, const rclcpp::Time & now) const {
            if (!Fresh(now) || last_closed_ || !FrameSince(since)) return false;
            int count = 0;
            std::optional<rclcpp::Time> first;
            const std::uint64_t available = std::min<std::uint64_t>(frames_, recent_.size());
            for (std::uint64_t back = 0; back < available; ++back) {
                const Frame & frame = recent_[(frames_ - 1 - back) % recent_.size()];
                if (frame.closed || !(frame.received_at > since)) break;
                ++count;
                first = frame.received_at;
            }
            return count >= kReleaseMinFrames && first &&
                (*last_received_at_ - *first).seconds() >= kReleaseMinSpanS;
        }

        int ClosedFrames() const { return closed_frames_; }

        double ClosedSpanS() const {
            return closed_since_ && last_received_at_ && closed_frames_ > 0
                ? (*last_received_at_ - *closed_since_).seconds() : 0.0;
        }

        /**
         * @brief Latched: the board's CLOSED is confirmed (LatchCriteria) and
         * its last frame is fresh. An OPEN frame or a stale status is never a
         * latch.
         */
        bool Latched(const rclcpp::Time & now) const { return LatchedAt(now, true); }

        /**
         * @brief A latch was confirmed and then lost (an OPEN frame, or the
         * board went silent) since this history began. Once set it stays:
         * the on-cable phase never lands after a latch loss.
         */
        bool LostAfterConfirmation(const rclcpp::Time & now) const {
            return lost_after_confirmation_ || (ever_confirmed_ && !Fresh(now));
        }

        /** Latched now and no latch loss since this history began. */
        bool LatchHeld(const rclcpp::Time & now) const {
            return Latched(now) && !LostAfterConfirmation(now);
        }

        /**
         * @brief The board's OPEN is confirmed as Core confirms it before a
         * cable take-off (GripperEvidence::ReleaseConfirmed): at least
         * kReleaseMinFrames consecutive OPEN frames spanning at least
         * kReleaseMinSpanS between the first and the last, and the last one
         * is fresh.
         */
        bool ReleaseConfirmed(const rclcpp::Time & now) const {
            return Fresh(now) && !last_closed_ && open_since_ && last_received_at_ &&
                open_frames_ >= kReleaseMinFrames &&
                (*last_received_at_ - *open_since_).seconds() >= kReleaseMinSpanS;
        }

        static constexpr int kReleaseMinFrames = 1;  // Core GripperEvidence::kReleaseMinFrames
        static constexpr double kReleaseMinSpanS = 0.0;  // Core GripperEvidence::kReleaseMinSpan

        const LatchCriteria & criteria() const { return criteria_; }

        std::string Describe(const rclcpp::Time & now) const {
            if (!last_received_at_) return "no gripper status frame from the board";
            char text[512];
            if (last_closed_) {
                char rule[96];
                if (criteria_.use_window) {
                    std::snprintf(rule, sizeof(rule), "a latch needs %d over %.1f s",
                        criteria_.min_frames, criteria_.min_span_s);
                } else {
                    std::snprintf(rule, sizeof(rule), "the first CLOSED frame is a latch");
                }
                std::snprintf(
                    text, sizeof(text),
                    "board reports CLOSED in %d consecutive frame(s) over %.1f s (%s), frame %.1f s old%s",
                    closed_frames_, ClosedSpanS(), rule, AgeS(now),
                    LostAfterConfirmation(now) ? "; a confirmed latch was lost" : "");
            } else {
                std::snprintf(
                    text, sizeof(text), "board reports OPEN (frame %.1f s old, %d consecutive OPEN frames over %.1f s)%s",
                    AgeS(now), open_frames_, open_since_ ? (now - *open_since_).seconds() : 0.0,
                    LostAfterConfirmation(now) ? "; a confirmed latch was lost" : "");
            }
            return text;
        }

    private:
        bool LatchedAt(const rclcpp::Time & now, bool require_fresh) const {
            if (require_fresh && !Fresh(now)) return false;
            return last_received_at_ && last_closed_ && run_confirmed_;
        }

        bool RunMeetsCriteria() const {
            return last_received_at_ && last_closed_ && closed_frames_ >= criteria_.RequiredFrames() &&
                ClosedSpanS() >= criteria_.RequiredSpanS();
        }

        struct Frame {
            bool closed = false;
            rclcpp::Time received_at;
        };

        LatchCriteria criteria_;
        bool process_criteria_ = false;
        // The last frames received, oldest overwritten (ReleaseConfirmedSince).
        std::array<Frame, 8> recent_{};
        bool last_closed_ = false;
        std::optional<rclcpp::Time> last_received_at_;
        std::optional<rclcpp::Time> closed_since_;
        int closed_frames_ = 0;
        std::optional<rclcpp::Time> open_since_;
        int open_frames_ = 0;
        std::uint64_t frames_ = 0;
        std::uint64_t losses_ = 0;
        bool run_confirmed_ = false;
        bool ever_confirmed_ = false;
        bool confirmed_since_start_ = false;
        bool lost_after_confirmation_ = false;
    };

    /**
     * @brief Keeps GripperBoardHistory for a behavior-tree node (and the mode
     * executor). Like LatestMessageSubscription, the callbacks co-own the
     * state, so a late delivery during tree teardown lands in live memory.
     */
    class GripperBoardStatusSubscription {
    public:
        // Frames are stamped with clock (default: the node's clock); judge
        // the history with the same clock.
        GripperBoardStatusSubscription(
            rclcpp::Node & node, const std::string & topic, rclcpp::Clock::SharedPtr receive_clock = nullptr)
        : state_(std::make_shared<State>()) {
            auto state = state_;
            auto clock = receive_clock ? receive_clock : node.get_clock();
            const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
            subscription_ = node.create_subscription<magnetic_charger_gripper_interfaces::msg::GripperStatus>(
                topic, qos,
                [state, clock](magnetic_charger_gripper_interfaces::msg::GripperStatus::ConstSharedPtr message) {
                    const rclcpp::Time received_at = clock->now();
                    std::lock_guard<std::mutex> lock(state->mutex);
                    state->history.OnFrame(
                        message->gripper_status == magnetic_charger_gripper_interfaces::msg::GripperStatus::GRIPPER_STATUS_CLOSED,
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
        rclcpp::Subscription<magnetic_charger_gripper_interfaces::msg::GripperStatus>::SharedPtr subscription_;
    };

    /**
     * @brief One board subscription per topic for the process, from the first
     * VerifyGripperClosed check that asks for it (the cable landing) on:
     * Leave Cable reuses a latch confirmed since the landing instead of
     * counting the frames again from its own start (about 3 s on the cable,
     * 2026-12-10). Kept while its node lives; Clear() at the executor's
     * shutdown.
     */
    class SharedGripperBoard {
    public:
        static std::shared_ptr<GripperBoardStatusSubscription> For(
            const rclcpp::Node::SharedPtr & node, const std::string & topic
        ) {
            std::lock_guard<std::mutex> lock(Mutex());
            auto & entry = Entries()[topic];
            if (!entry.board || entry.node.expired() || entry.node.lock() != node) {
                entry.node = node;
                entry.board = std::make_shared<GripperBoardStatusSubscription>(*node, topic);
            }
            return entry.board;
        }
        static void Clear() {
            std::lock_guard<std::mutex> lock(Mutex());
            Entries().clear();
        }
    private:
        struct Entry {
            std::weak_ptr<rclcpp::Node> node;
            std::shared_ptr<GripperBoardStatusSubscription> board;
        };
        static std::mutex & Mutex() {
            static std::mutex mutex;
            return mutex;
        }
        static std::map<std::string, Entry> & Entries() {
            static std::map<std::string, Entry> entries;
            return entries;
        }
    };
    using GripperCommandState = magnetic_charger_gripper_interfaces::msg::GripperCommandState;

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
        double hover_fraction,
        bool require_airborne = true
    ) {
        char text[320];
        if (!evidence.land) return "no PX4 land-detector sample";
        const double land_age = (now - evidence.land->receive_time).seconds();
        if (land_age > kLandSampleMaxAgeS) {
            std::snprintf(text, sizeof(text), "PX4 land-detector sample %.1f s old", land_age);
            return text;
        }
        const auto & land = evidence.land->message;
        // Without require_airborne only PX4's landed (its auto-disarm
        // condition) and freefall refuse: held against the conductor PX4
        // reports maybe_landed / ground_contact for seconds after takeoff.
        if (land.landed || land.freefall ||
            (require_airborne && (land.maybe_landed || land.ground_contact))) {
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
        double min_time_since_takeoff_s = kMinTimeSinceTakeoffS,
        bool require_airborne = true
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
        const std::string flight = InFlightWithThrustRefusal(evidence, now, hover_fraction, require_airborne);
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
        double hover_fraction = kReleaseHoverThrustFraction,
        bool require_airborne = true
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
        return InFlightWithThrustRefusal(evidence, now, hover_fraction, require_airborne);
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

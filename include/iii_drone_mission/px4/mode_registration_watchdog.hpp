#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace iii_drone::px4 {

/**
 * Notices PX4 external modes of the mission executor that PX4 no longer
 * offers, and decides when the executor re-registers them.
 *
 * PX4 flags an external mode whose arming-check replies stop ("No response
 * from <id>, flagging unresponsive") and, while disarmed, removes it: the mode
 * leaves vehicle_status.valid_nav_states_mask while III still holds it as
 * registered, so III Mission's request for the owned mode is refused and QGC
 * reports no mission (field 2026-12-16). Only a new registration brings the
 * mode back.
 *
 * Triggers: a registered mode missing from valid_nav_states_mask for
 * kMissingFor, or III Mission's owned-mode requests refused by PX4. It
 * re-registers only while disarmed (unregistering an active III Mission in
 * the air would drop PX4 to Hold); armed, it defers until the disarm. At most
 * kMaxAttempts re-registrations, kBackoff apart; the budget returns after
 * kHealthyResetAfter with every mode offered.
 */
class ModeRegistrationWatchdog {
public:
    using Clock = std::chrono::steady_clock;

    static constexpr std::chrono::milliseconds kMissingFor{2000};
    static constexpr int kMaxAttempts = 2;
    static constexpr std::chrono::milliseconds kBackoff{5000};
    static constexpr std::chrono::milliseconds kHealthyResetAfter{60000};

    struct RegisteredMode {
        std::string name;
        uint8_t nav_state;
    };

    struct Observation {
        Clock::time_point now;
        // A vehicle_status younger than the selection's sample age limit.
        bool status_fresh{false};
        bool armed{false};
        uint32_t valid_nav_states_mask{0};
        std::vector<RegisteredMode> registered_modes;
        // III Mission sent all its owned-mode requests and PX4 did not switch.
        bool owned_mode_refused{false};
    };

    enum class Action {
        None,
        ReRegister,  // re-register now (reason)
        Deferred,    // needed, but armed: once per episode (reason)
        GaveUp,      // needed, attempts exhausted: once per episode (reason)
    };

    struct Decision {
        Action action{Action::None};
        std::string reason;
    };

    /// A start by lifecycle or mission selection: a fresh budget.
    void Reset() {
        attempts_ = 0;
        missing_since_.reset();
        healthy_since_.reset();
        last_attempt_.reset();
        reported_deferred_ = false;
        reported_gave_up_ = false;
    }

    int attempts() const { return attempts_; }

    /// Names of the registered modes missing from the mask, comma-separated.
    static std::string MissingModes(const Observation & observation) {
        std::string missing;
        for (const auto & mode : observation.registered_modes) {
            if (mode.nav_state >= 32 || (observation.valid_nav_states_mask & (1u << mode.nav_state)) == 0u) {
                missing += (missing.empty() ? "" : ", ") + mode.name + " (nav_state " +
                    std::to_string(static_cast<unsigned>(mode.nav_state)) + ")";
            }
        }
        return missing;
    }

    Decision Evaluate(const Observation & observation) {
        if (!observation.status_fresh || observation.registered_modes.empty()) {
            return {};
        }
        const std::string missing = MissingModes(observation);
        if (missing.empty() && !observation.owned_mode_refused) {
            missing_since_.reset();
            reported_deferred_ = false;
            reported_gave_up_ = false;
            if (!healthy_since_) {
                healthy_since_ = observation.now;
            } else if (attempts_ > 0 && observation.now - *healthy_since_ >= kHealthyResetAfter) {
                attempts_ = 0;
            }
            return {};
        }
        healthy_since_.reset();

        std::string reason;
        if (!missing.empty()) {
            if (!missing_since_) {
                missing_since_ = observation.now;
            }
            if (observation.now - *missing_since_ < kMissingFor) {
                if (!observation.owned_mode_refused) {
                    return {};
                }
            } else {
                reason = "PX4 no longer offers " + missing + " (removed as unresponsive)";
            }
        }
        if (observation.owned_mode_refused) {
            reason += std::string(reason.empty() ? "" : "; ") +
                "PX4 refused III Mission's requests for the owned mode";
        }

        if (observation.armed) {
            if (reported_deferred_) {
                return {};
            }
            reported_deferred_ = true;
            return {Action::Deferred, reason};
        }
        if (attempts_ >= kMaxAttempts) {
            if (reported_gave_up_) {
                return {};
            }
            reported_gave_up_ = true;
            return {Action::GaveUp, reason};
        }
        if (last_attempt_ && observation.now - *last_attempt_ < kBackoff) {
            return {};
        }
        ++attempts_;
        last_attempt_ = observation.now;
        missing_since_.reset();
        reported_deferred_ = false;
        return {Action::ReRegister, reason};
    }

private:
    int attempts_{0};
    std::optional<Clock::time_point> missing_since_;
    std::optional<Clock::time_point> healthy_since_;
    std::optional<Clock::time_point> last_attempt_;
    bool reported_deferred_{false};
    bool reported_gave_up_{false};
};

}  // namespace iii_drone::px4

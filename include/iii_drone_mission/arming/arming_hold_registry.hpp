#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

/*****************************************************************************/
// Classes:
/*****************************************************************************/

namespace iii_drone {
namespace arming {

    /**
     * @brief One hold as the registry keeps it.
     */
    struct ArmingHoldEntry {
        std::string owner;
        std::string reason;
        std::chrono::steady_clock::time_point placed_at;
        std::chrono::steady_clock::time_point expires_at;
        double ttl_s = 0.0;
        // PX4 was answered "deny" for this hold at least once since it was placed.
        bool reported_to_px4 = false;
    };

    /**
     * @brief The outcome of a hold request.
     */
    struct ArmingHoldResult {
        bool accepted = false;
        std::string message;
        double ttl_s = 0.0;
        // A new owner, or a changed reason (worth logging).
        bool changed = false;
    };

    /**
     * @brief The arming authority's holds, keyed by owner (docs/runtime-launch-and-node-graph.md).
     *
     * A hold lives for its ttl (at most kMaxTtlSeconds): its owner keeps it by
     * holding again before the ttl ends; a hold not refreshed in time expires,
     * so a dead owner never blocks arming for longer than its ttl. Thread safe;
     * the time is always passed in (tests drive it).
     */
    class ArmingHoldRegistry final {

    public:
        using Clock = std::chrono::steady_clock;

        // The default bound of a hold's ttl (III_ARMING_AUTHORITY_MAX_TTL_S).
        static constexpr double kMaxTtlSeconds = 30.0;
        static constexpr std::size_t kMaxOwnerLength = 64;
        static constexpr std::size_t kMaxReasonLength = 160;
        static constexpr std::size_t kMaxHolds = 32;

        /**
         * @param max_ttl_s The longest ttl granted (> 0; kMaxTtlSeconds by default).
         */
        explicit ArmingHoldRegistry(double max_ttl_s = kMaxTtlSeconds);

        double max_ttl_s() const { return max_ttl_s_; }

        /**
         * @brief Places or refreshes the owner's hold for ttl_s (cut to max_ttl_s()).
         *
         * A refresh keeps the hold's age and whether PX4 was told about it.
         * Refused: an empty or too long owner or reason, a ttl that is not a
         * positive number, or a new owner beyond kMaxHolds.
         */
        ArmingHoldResult Hold(
            const std::string & owner,
            const std::string & reason,
            double ttl_s,
            Clock::time_point now
        );

        /**
         * @brief Releases the owner's hold; false when it held none (or it had expired).
         */
        bool Release(const std::string & owner, Clock::time_point now);

        /**
         * @brief The holds active at now, oldest first (expired ones are left out).
         */
        std::vector<ArmingHoldEntry> Active(Clock::time_point now) const;

        /**
         * @brief The holds active at now, oldest first, each marked as reported to PX4.
         *
         * Called while answering PX4's arming check request: the reply denies
         * arming for exactly these.
         */
        std::vector<ArmingHoldEntry> ReportToPx4(Clock::time_point now);

        /**
         * @brief Forgets that PX4 was told about the holds (PX4's registration was lost).
         */
        void ClearReported();

        /**
         * @brief Removes and returns the holds that expired by now.
         */
        std::vector<ArmingHoldEntry> Expire(Clock::time_point now);

        /**
         * @brief Whether any hold is active at now.
         */
        bool AnyActive(Clock::time_point now) const;

    private:
        static bool expired(const ArmingHoldEntry & entry, Clock::time_point now);

        double max_ttl_s_;
        mutable std::mutex mutex_;
        std::map<std::string, ArmingHoldEntry> holds_;

    };

    /**
     * @brief The PX4 event id of an owner's hold: "iii_arming_hold_<owner>"
     * (every character other than a-z, 0-9 and _ as _), hashed like
     * px4_ros2::events::ID into the autopilot component's id space.
     */
    uint32_t ArmingHoldEventId(const std::string & owner);

} // namespace arming
} // namespace iii_drone

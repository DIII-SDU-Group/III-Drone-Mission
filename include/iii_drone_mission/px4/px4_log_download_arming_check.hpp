#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/u_int32.hpp>

#include <px4_ros2/components/health_and_arming_checks.hpp>

/*****************************************************************************/
// Classes:
/*****************************************************************************/

namespace iii_drone {
namespace px4 {

    /**
     * @brief The system daemon's PX4 log download lock, as last announced.
     *
     * The daemon announces a token: 0 when no download runs, N > 0 while a
     * download holds lock token N. An announcement not refreshed for more
     * than kStaleAfter is stale and counts as 0, so a dead daemon cannot
     * block arming forever. Thread safe.
     */
    class Px4LogDownloadLock final {

    public:
        using Clock = std::chrono::steady_clock;

        static constexpr std::chrono::milliseconds kStaleAfter{3000};

        /**
         * @brief Records an announcement of the daemon.
         */
        void Update(uint32_t token, Clock::time_point received_at);

        /**
         * @brief The token of the download holding the lock now, or 0 when no
         * download holds it (none announced, announced 0, or stale).
         */
        uint32_t ActiveToken(Clock::time_point now) const;

        /**
         * @brief The last announced token, stale or not (0 before any).
         */
        uint32_t LatestToken() const;

    private:
        mutable std::mutex mutex_;
        uint32_t token_ = 0;
        std::optional<Clock::time_point> received_at_;

    };

    /**
     * @brief A generic PX4 arming check that refuses arming while the system
     * daemon downloads a PX4 log.
     *
     * MAVSDK cannot cancel a PX4 log download cleanly, so PX4 must not arm
     * while one runs. The daemon announces the download on kLockTopic; this
     * check, registered with PX4 as a standalone external arming check (not
     * a mode, so it blocks arming in every mode), fails while the lock is
     * held. Each reply to PX4 is acknowledged on kAcknowledgementTopic with
     * the refused token (0 when it did not refuse), which proves to the
     * daemon that the check is registered and PX4 received the refusal.
     * Destroying it unregisters the check.
     */
    class Px4LogDownloadArmingCheck final {

    public:
        static constexpr const char * kLockTopic = "/supervision/flight_data/px4_log_download";
        static constexpr const char * kAcknowledgementTopic = "/mission/px4_log_download_arming_check";
        static constexpr const char * kRegistrationName = "iii_px4_log_download";

        explicit Px4LogDownloadArmingCheck(rclcpp::Node & node);

        Px4LogDownloadArmingCheck(const Px4LogDownloadArmingCheck &) = delete;
        Px4LogDownloadArmingCheck & operator=(const Px4LogDownloadArmingCheck &) = delete;

        /**
         * @brief Registers the check with PX4 (blocking).
         *
         * @return false (logged) when the registration failed; never throws.
         */
        bool Register();

    private:
        void onArmingCheck(px4_ros2::HealthAndArmingCheckReporter & reporter);

        rclcpp::Node & node_;

        Px4LogDownloadLock lock_;

        // Touched only by the arming-check callback.
        uint32_t last_refused_token_ = 0;

        rclcpp::CallbackGroup::SharedPtr lock_callback_group_;
        rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr lock_sub_;
        rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr acknowledgement_pub_;

        // Last: destroyed first, as its callback uses the members above.
        std::unique_ptr<px4_ros2::HealthAndArmingChecks> checks_;

    };

} // namespace px4
} // namespace iii_drone

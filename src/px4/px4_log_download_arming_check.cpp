/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/px4/px4_log_download_arming_check.hpp>

#include <exception>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone {
namespace px4 {

void Px4LogDownloadLock::Update(uint32_t token, Clock::time_point received_at) {
    std::lock_guard<std::mutex> lock(mutex_);
    token_ = token;
    received_at_ = received_at;
}

uint32_t Px4LogDownloadLock::ActiveToken(Clock::time_point now) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!received_at_.has_value() || token_ == 0) {
        return 0;
    }
    if (now - *received_at_ > kStaleAfter) {
        return 0;
    }
    return token_;
}

uint32_t Px4LogDownloadLock::LatestToken() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return token_;
}

Px4LogDownloadArmingCheck::Px4LogDownloadArmingCheck(rclcpp::Node & node)
    : node_(node) {

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();

    // Its own group: a long mode callback must not delay the lock refreshes
    // into staleness.
    lock_callback_group_ = node_.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = lock_callback_group_;

    lock_sub_ = node_.create_subscription<std_msgs::msg::UInt32>(
        kLockTopic,
        qos,
        [this](const std_msgs::msg::UInt32::ConstSharedPtr msg) {
            lock_.Update(msg->data, Px4LogDownloadLock::Clock::now());
        },
        options
    );

    acknowledgement_pub_ = node_.create_publisher<std_msgs::msg::UInt32>(kAcknowledgementTopic, qos);

    checks_ = std::make_unique<px4_ros2::HealthAndArmingChecks>(
        node_,
        [this](px4_ros2::HealthAndArmingCheckReporter & reporter) {
            onArmingCheck(reporter);
        }
    );

}

bool Px4LogDownloadArmingCheck::Register() {

    try {
        if (checks_->doRegister(kRegistrationName)) {
            RCLCPP_INFO(
                node_.get_logger(),
                "Px4LogDownloadArmingCheck: registered PX4 arming check '%s'; PX4 refuses arming while "
                "the system daemon downloads a PX4 log.",
                kRegistrationName
            );
            return true;
        }
        RCLCPP_ERROR(
            node_.get_logger(),
            "Px4LogDownloadArmingCheck: PX4 refused or did not answer the registration of arming check '%s'.",
            kRegistrationName
        );
    } catch (const std::exception & e) {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Px4LogDownloadArmingCheck: registering arming check '%s' failed: %s",
            kRegistrationName,
            e.what()
        );
    } catch (...) {
        RCLCPP_ERROR(
            node_.get_logger(),
            "Px4LogDownloadArmingCheck: registering arming check '%s' failed with an unknown exception.",
            kRegistrationName
        );
    }
    return false;

}

void Px4LogDownloadArmingCheck::onArmingCheck(px4_ros2::HealthAndArmingCheckReporter & reporter) {

    const uint32_t token = lock_.ActiveToken(Px4LogDownloadLock::Clock::now());

    if (token != 0) {
        reporter.armingCheckFailureExt(
            px4_ros2::events::ID("iii_px4_log_download_in_progress"),
            px4_ros2::events::Log::Error,
            "PX4 log download in progress"
        );
    }

    std_msgs::msg::UInt32 acknowledgement;
    acknowledgement.data = token;
    acknowledgement_pub_->publish(acknowledgement);

    if (token != last_refused_token_) {
        if (token != 0) {
            RCLCPP_INFO(
                node_.get_logger(),
                "Px4LogDownloadArmingCheck: refusing arming, PX4 log download in progress (lock token %u).",
                token
            );
        } else if (lock_.LatestToken() != 0) {
            RCLCPP_WARN(
                node_.get_logger(),
                "Px4LogDownloadArmingCheck: PX4 log download lock token %u was not refreshed for %.1f s; "
                "treating it as released and allowing arming.",
                lock_.LatestToken(),
                std::chrono::duration<double>(Px4LogDownloadLock::kStaleAfter).count()
            );
        } else {
            RCLCPP_INFO(
                node_.get_logger(),
                "Px4LogDownloadArmingCheck: PX4 log download finished (lock token %u released); allowing arming.",
                last_refused_token_
            );
        }
        last_refused_token_ = token;
    }

}

} // namespace px4
} // namespace iii_drone

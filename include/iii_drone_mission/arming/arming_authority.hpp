#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include <px4_ros2/components/health_and_arming_checks.hpp>

#include <iii_drone_interfaces/msg/arming_authority_status.hpp>
#include <iii_drone_interfaces/srv/set_arming_hold.hpp>

#include <iii_drone_mission/arming/arming_hold_registry.hpp>

/*****************************************************************************/
// Classes:
/*****************************************************************************/

namespace iii_drone {
namespace arming {

    /**
     * @brief III's one arming authority (docs/runtime-launch-and-node-graph.md, "Arming authority").
     *
     * It registers one generic PX4 external arming check (no mode: it gates
     * arming in every mode) and denies arming while any hold is active.
     * Owners (the system daemon, the Runtime API) place holds through
     * kHoldService and refresh them before their ttl ends; kStatusTopic
     * (reliable, transient local) lists the active holds and the PX4
     * registration.
     *
     * The registration runs on its own thread with its own node, never on
     * the executor that serves the holds: registering blocks while PX4 is
     * absent. When PX4 stops asking (a PX4 reboot, a DDS agent restart) for
     * px4_lost_after, the registration is dropped and made again once PX4 is
     * back; the holds are kept meanwhile. A registration PX4 does not take
     * (PX4 still starting, all its external slots taken) is retried every
     * registration_retry; it is logged at INFO for registration_grace (a
     * PX4 that is just starting does not answer yet) and as an ERROR once
     * it still fails after that. A hold only gates arming: PX4
     * applies a generic check's failure to its arming bits, never to a mode
     * that runs, so nothing here can disarm or change the mode of a flying
     * aircraft.
     */
    class ArmingAuthority final {

    public:
        using Clock = ArmingHoldRegistry::Clock;

        static constexpr const char * kHoldService = "/arming_authority/hold";
        static constexpr const char * kStatusTopic = "/arming_authority/status";
        static constexpr const char * kRegistrationName = "iii_arming_authority";
        // px4_msgs/ArmingCheckReply carries at most five events.
        static constexpr std::size_t kMaxPx4Events = 5;

        /**
         * Its settings. Never III managed parameters (it is a boot-level
         * entity, outside the configuration server's managed nodes): the
         * executable reads them from the environment (FromEnvironment).
         */
        struct Options {
            // III_ARMING_AUTHORITY_REGISTRATION_NAME (< 25 characters).
            std::string registration_name = kRegistrationName;
            // III_ARMING_AUTHORITY_MAX_TTL_S: the longest ttl granted.
            double max_ttl_s = ArmingHoldRegistry::kMaxTtlSeconds;
            // False: no PX4 registration (tests that call AnswerArmingCheck directly).
            bool register_with_px4 = true;
            // III_ARMING_AUTHORITY_PX4_TOPIC_PREFIX: as px4_ros2's
            // topic_namespace_prefix ("" for /fmu/...).
            std::string px4_topic_namespace_prefix;
            // III_ARMING_AUTHORITY_PX4_LOST_AFTER_S. PX4 asks every 3 s and
            // drops a silent generic check after about 12 s.
            std::chrono::milliseconds px4_lost_after{10000};
            std::chrono::milliseconds registration_retry{5000};
            // How long a registration may keep failing before it is an ERROR:
            // PX4 SITL needs about 10 s after its DDS topics appear to answer.
            std::chrono::milliseconds registration_grace{30000};
            std::chrono::milliseconds px4_absent_poll{1000};
            std::chrono::milliseconds status_period{1000};
            std::chrono::milliseconds expiry_period{250};
        };

        /**
         * @brief The options from the environment (unset or invalid: the default, logged).
         */
        static Options OptionsFromEnvironment(const rclcpp::Logger & logger);

        explicit ArmingAuthority(rclcpp::Node::SharedPtr node);
        ArmingAuthority(rclcpp::Node::SharedPtr node, Options options);
        ~ArmingAuthority();

        ArmingAuthority(const ArmingAuthority &) = delete;
        ArmingAuthority & operator=(const ArmingAuthority &) = delete;

        /**
         * @brief Starts the PX4 registration thread (with register_with_px4).
         */
        void Start();

        /**
         * @brief Stops the registration thread; a registration is withdrawn from PX4.
         *
         * Call while the ROS context is still valid.
         */
        void Stop();

        /**
         * @brief The answer to PX4's arming check request: one failure event per active hold.
         */
        void AnswerArmingCheck(px4_ros2::HealthAndArmingCheckReporter & reporter);

        iii_drone_interfaces::msg::ArmingAuthorityStatus Status() const;

        ArmingHoldRegistry & registry() { return registry_; }

    private:
        void onHold(
            const std::shared_ptr<iii_drone_interfaces::srv::SetArmingHold::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::SetArmingHold::Response> response
        );
        void onExpiry();
        void publishStatus();

        void px4Loop();
        bool px4Visible() const;
        bool registerWithPx4();
        void dropPx4Registration(const std::string & why);
        void setPx4State(bool registered, const std::string & detail);
        bool px4Registered() const;
        void waitFor(std::chrono::milliseconds period);
        void logDenial(const std::vector<ArmingHoldEntry> & holds);

        rclcpp::Node::SharedPtr node_;
        Options options_;
        ArmingHoldRegistry registry_;

        rclcpp::Service<iii_drone_interfaces::srv::SetArmingHold>::SharedPtr hold_service_;
        rclcpp::Publisher<iii_drone_interfaces::msg::ArmingAuthorityStatus>::SharedPtr status_pub_;
        rclcpp::TimerBase::SharedPtr status_timer_;
        rclcpp::TimerBase::SharedPtr expiry_timer_;
        std::mutex publish_mutex_;

        mutable std::mutex state_mutex_;
        bool px4_registered_ = false;
        std::string px4_detail_ = "not registered with PX4 yet";
        std::optional<Clock::time_point> last_px4_request_;
        uint32_t px4_requests_ = 0;

        // The registration thread's own (it alone touches them).
        rclcpp::Node::SharedPtr px4_node_;
        std::unique_ptr<px4_ros2::HealthAndArmingChecks> px4_checks_;
        std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> px4_executor_;
        Clock::time_point px4_registered_at_{};
        std::string last_registration_failure_;
        // Since when the registration fails (reset by a registration), and
        // whether that already was an ERROR.
        std::optional<Clock::time_point> registration_failing_since_;
        bool registration_failure_escalated_ = false;
        // The owners PX4 was last told about (answers run on one thread).
        std::set<std::string> denied_owners_;

        std::thread px4_thread_;
        std::atomic<bool> running_{false};
        std::mutex wake_mutex_;
        std::condition_variable wake_;

    };

} // namespace arming
} // namespace iii_drone

// The arming authority against a stand-in PX4 over real ROS: px4_ros2's
// registration and arming check protocol (register_ext_component_request/
// reply, arming_check_request/reply, unregister_ext_component), the hold
// service and the status topic.

#include <gtest/gtest.h>

#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>

#include <px4_msgs/msg/arming_check_reply.hpp>
#include <px4_msgs/msg/arming_check_request.hpp>
#include <px4_msgs/msg/register_ext_component_reply.hpp>
#include <px4_msgs/msg/register_ext_component_request.hpp>
#include <px4_msgs/msg/unregister_ext_component.hpp>

#include <iii_drone_interfaces/msg/arming_authority_status.hpp>
#include <iii_drone_interfaces/srv/set_arming_hold.hpp>

#include <iii_drone_mission/arming/arming_authority.hpp>

#include "ros_test_isolation.hpp"

using iii_drone::arming::ArmingAuthority;
using iii_drone::arming::ArmingHoldEventId;
using iii_drone_interfaces::msg::ArmingAuthorityStatus;
using iii_drone_interfaces::srv::SetArmingHold;
using namespace std::chrono_literals;

namespace {

// PX4's side of the protocol, as the commander's ExternalChecks answers it.
class FakePx4 {
public:
    FakePx4() : node_(std::make_shared<rclcpp::Node>("fake_px4")) {
        register_sub_ = node_->create_subscription<px4_msgs::msg::RegisterExtComponentRequest>(
            "/fmu/in/register_ext_component_request", rclcpp::QoS(10).reliable(),
            [this](px4_msgs::msg::RegisterExtComponentRequest::UniquePtr request) {
                px4_msgs::msg::RegisterExtComponentReply reply{};
                reply.request_id = request->request_id;
                reply.name = request->name;
                reply.px4_ros2_api_version = px4_msgs::msg::RegisterExtComponentRequest::LATEST_PX4_ROS2_API_VERSION;
                reply.success = accept_registrations_.load();
                reply.arming_check_id = static_cast<int8_t>(next_id_++);
                reply.mode_id = -1;
                reply.mode_executor_id = -1;
                registrations_.fetch_add(1);
                registration_id_.store(reply.arming_check_id);
                reply_pub_->publish(reply);
            });
        reply_pub_ = node_->create_publisher<px4_msgs::msg::RegisterExtComponentReply>(
            "/fmu/out/register_ext_component_reply", rclcpp::QoS(10).reliable());
        unregister_sub_ = node_->create_subscription<px4_msgs::msg::UnregisterExtComponent>(
            "/fmu/in/unregister_ext_component", rclcpp::QoS(10).reliable(),
            [this](px4_msgs::msg::UnregisterExtComponent::UniquePtr) { unregistrations_.fetch_add(1); });
        reply_sub_ = node_->create_subscription<px4_msgs::msg::ArmingCheckReply>(
            "/fmu/in/arming_check_reply", rclcpp::QoS(10).reliable(),
            [this](px4_msgs::msg::ArmingCheckReply::UniquePtr reply) {
                std::lock_guard<std::mutex> lock(mutex_);
                if (reply->request_id == last_request_id_) {
                    last_reply_ = *reply;
                }
            });
    }

    void CreateRequestPublisher() {
        request_pub_ = node_->create_publisher<px4_msgs::msg::ArmingCheckRequest>(
            "/fmu/out/arming_check_request", rclcpp::QoS(1).best_effort().transient_local());
    }

    void DestroyRequestPublisher() { request_pub_.reset(); }

    // Publishes one request and waits for its reply.
    std::optional<px4_msgs::msg::ArmingCheckReply> Ask(std::chrono::milliseconds timeout = 3000ms) {
        if (!request_pub_) {
            return std::nullopt;
        }
        uint8_t id;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            id = ++last_request_id_;
            last_reply_.reset();
        }
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        auto next_publish = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() < deadline) {
            if (std::chrono::steady_clock::now() >= next_publish) {
                px4_msgs::msg::ArmingCheckRequest request{};
                request.request_id = id;
                request_pub_->publish(request);
                next_publish += 300ms;
            }
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (last_reply_.has_value()) {
                    return last_reply_;
                }
            }
            std::this_thread::sleep_for(10ms);
        }
        return std::nullopt;
    }

    rclcpp::Node::SharedPtr node() const { return node_; }
    int registrations() const { return registrations_.load(); }
    int unregistrations() const { return unregistrations_.load(); }
    int registration_id() const { return registration_id_.load(); }
    void accept_registrations(bool accept) { accept_registrations_.store(accept); }

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<px4_msgs::msg::RegisterExtComponentRequest>::SharedPtr register_sub_;
    rclcpp::Publisher<px4_msgs::msg::RegisterExtComponentReply>::SharedPtr reply_pub_;
    rclcpp::Subscription<px4_msgs::msg::UnregisterExtComponent>::SharedPtr unregister_sub_;
    rclcpp::Subscription<px4_msgs::msg::ArmingCheckReply>::SharedPtr reply_sub_;
    rclcpp::Publisher<px4_msgs::msg::ArmingCheckRequest>::SharedPtr request_pub_;
    std::atomic<int> next_id_{3};
    std::atomic<int> registrations_{0};
    std::atomic<int> unregistrations_{0};
    std::atomic<int> registration_id_{-1};
    std::atomic<bool> accept_registrations_{true};
    std::mutex mutex_;
    uint8_t last_request_id_ = 0;
    std::optional<px4_msgs::msg::ArmingCheckReply> last_reply_;
};

class ArmingAuthorityTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { iii_drone_test::IsolatedInit(); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void SetUp() override {
        authority_node_ = std::make_shared<rclcpp::Node>("arming_authority", "/arming_authority");
        client_node_ = std::make_shared<rclcpp::Node>("arming_authority_test_client");
        status_sub_ = client_node_->create_subscription<ArmingAuthorityStatus>(
            ArmingAuthority::kStatusTopic, rclcpp::QoS(1).reliable().transient_local(),
            [this](ArmingAuthorityStatus::UniquePtr status) {
                std::lock_guard<std::mutex> lock(status_mutex_);
                status_ = *status;
            });
        hold_client_ = client_node_->create_client<SetArmingHold>(ArmingAuthority::kHoldService);
        fake_ = std::make_unique<FakePx4>();
        executor_.add_node(client_node_);
        executor_.add_node(fake_->node());
    }

    void TearDown() override {
        if (authority_) {
            authority_->Stop();
        }
        stopSpinning();
        authority_.reset();
    }

    void startAuthority(ArmingAuthority::Options options) {
        options.registration_retry = 300ms;
        options.px4_absent_poll = 100ms;
        authority_ = std::make_unique<ArmingAuthority>(authority_node_, options);
        executor_.add_node(authority_node_);
        spinning_ = true;
        spin_thread_ = std::thread([this]() {
            while (spinning_) {
                executor_.spin_some(50ms);
                std::this_thread::sleep_for(5ms);
            }
        });
        authority_->Start();
    }

    void stopSpinning() {
        spinning_ = false;
        if (spin_thread_.joinable()) {
            spin_thread_.join();
        }
    }

    std::shared_ptr<SetArmingHold::Response> call(uint8_t op, const std::string & owner,
                                                  const std::string & reason = "", double ttl_s = 0.0) {
        if (!hold_client_->wait_for_service(5s)) {
            return nullptr;
        }
        auto request = std::make_shared<SetArmingHold::Request>();
        request->op = op;
        request->owner = owner;
        request->reason = reason;
        request->ttl_s = ttl_s;
        auto future = hold_client_->async_send_request(request);
        if (future.wait_for(5s) != std::future_status::ready) {
            return nullptr;
        }
        return future.get();
    }

    bool waitForStatus(const std::function<bool(const ArmingAuthorityStatus &)> & predicate,
                       std::chrono::milliseconds timeout = 10000ms) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            {
                std::lock_guard<std::mutex> lock(status_mutex_);
                if (status_.has_value() && predicate(*status_)) {
                    return true;
                }
            }
            std::this_thread::sleep_for(20ms);
        }
        return false;
    }

    // Answers PX4's requests until the authority's registration is in.
    void registerWithFakePx4() {
        fake_->CreateRequestPublisher();
        ASSERT_TRUE(waitForStatus([](const auto & s) { return s.px4_registered; }))
            << "the authority did not register with the stand-in PX4";
    }

    ArmingAuthorityStatus status() {
        std::lock_guard<std::mutex> lock(status_mutex_);
        return status_.value_or(ArmingAuthorityStatus{});
    }

    rclcpp::Node::SharedPtr authority_node_;
    rclcpp::Node::SharedPtr client_node_;
    std::unique_ptr<FakePx4> fake_;
    std::unique_ptr<ArmingAuthority> authority_;
    rclcpp::executors::MultiThreadedExecutor executor_;
    std::thread spin_thread_;
    std::atomic<bool> spinning_{false};
    rclcpp::Subscription<ArmingAuthorityStatus>::SharedPtr status_sub_;
    rclcpp::Client<SetArmingHold>::SharedPtr hold_client_;
    std::mutex status_mutex_;
    std::optional<ArmingAuthorityStatus> status_;
};

// The authority's registration log lines (severity, text), captured from rcutils.
class RegistrationLog {
public:
    RegistrationLog() {
        previous_ = rcutils_logging_get_output_handler();
        Instance() = this;
        rcutils_logging_set_output_handler(&RegistrationLog::Handle);
    }
    ~RegistrationLog() {
        rcutils_logging_set_output_handler(previous_);
        Instance() = nullptr;
    }

    std::vector<std::pair<int, std::string>> Lines() {
        std::lock_guard<std::mutex> lock(mutex_);
        return lines_;
    }

    int Count(int severity) {
        int count = 0;
        for (const auto & line : Lines()) {
            count += line.first == severity ? 1 : 0;
        }
        return count;
    }

private:
    static RegistrationLog *& Instance() {
        static RegistrationLog * instance = nullptr;
        return instance;
    }

    static void Handle(const rcutils_log_location_t * location, int severity, const char * name,
                       rcutils_time_point_value_t timestamp, const char * format, va_list * args) {
        RegistrationLog * self = Instance();
        if (self == nullptr) {
            return;
        }
        va_list copy;
        va_copy(copy, *args);
        char text[1024];
        std::vsnprintf(text, sizeof(text), format, copy);
        va_end(copy);
        if (std::string(text).find("Arming authority: PX4 arming check") != std::string::npos ||
            std::string(text).find("Arming authority: registered PX4") != std::string::npos) {
            std::lock_guard<std::mutex> lock(self->mutex_);
            self->lines_.emplace_back(severity, text);
        }
        if (self->previous_ != nullptr) {
            self->previous_(location, severity, name, timestamp, format, args);
        }
    }

    rcutils_logging_output_handler_t previous_ = nullptr;
    std::mutex mutex_;
    std::vector<std::pair<int, std::string>> lines_;
};

}  // namespace

TEST_F(ArmingAuthorityTest, DeniesArmingWhileAHoldIsActiveAndReportsItsReason) {
    startAuthority({});
    registerWithFakePx4();
    EXPECT_EQ(fake_->registrations(), 1);

    auto reply = fake_->Ask();
    ASSERT_TRUE(reply.has_value());
    EXPECT_TRUE(reply->can_arm_and_run);
    EXPECT_EQ(reply->num_events, 0);
    EXPECT_EQ(reply->registration_id, fake_->registration_id());

    const std::string owner = "system_daemon/px4_log_download";
    auto response = call(SetArmingHold::Request::OP_HOLD, owner, "PX4 log download running", 10.0);
    ASSERT_NE(response, nullptr);
    ASSERT_TRUE(response->accepted) << response->message;
    EXPECT_TRUE(response->px4_registered);
    EXPECT_DOUBLE_EQ(response->ttl_s, 10.0);

    reply = fake_->Ask();
    ASSERT_TRUE(reply.has_value());
    EXPECT_FALSE(reply->can_arm_and_run);
    ASSERT_EQ(reply->num_events, 1);
    EXPECT_EQ(reply->events[0].id, ArmingHoldEventId(owner));

    ASSERT_TRUE(waitForStatus([&](const auto & s) {
        return s.arming_denied && s.holds.size() == 1 && s.holds[0].owner == owner && s.holds[0].reported_to_px4;
    }));
    EXPECT_EQ(status().holds[0].reason, "PX4 log download running");
    EXPECT_GT(status().px4_requests, 0U);

    response = call(SetArmingHold::Request::OP_RELEASE, owner);
    ASSERT_NE(response, nullptr);
    EXPECT_TRUE(response->accepted);
    reply = fake_->Ask();
    ASSERT_TRUE(reply.has_value());
    EXPECT_TRUE(reply->can_arm_and_run);
    EXPECT_EQ(reply->num_events, 0);
    ASSERT_TRUE(waitForStatus([](const auto & s) { return !s.arming_denied && s.holds.empty(); }));
}

TEST_F(ArmingAuthorityTest, EveryOwnersHoldIsReportedAndOnlyTheirReleaseAllowsArming) {
    startAuthority({});
    registerWithFakePx4();
    ASSERT_TRUE(call(SetArmingHold::Request::OP_HOLD, "a", "first", 10.0)->accepted);
    ASSERT_TRUE(call(SetArmingHold::Request::OP_HOLD, "b", "second", 10.0)->accepted);
    auto reply = fake_->Ask();
    ASSERT_TRUE(reply.has_value());
    EXPECT_FALSE(reply->can_arm_and_run);
    ASSERT_EQ(reply->num_events, 2);
    EXPECT_EQ(reply->events[0].id, ArmingHoldEventId("a"));
    EXPECT_EQ(reply->events[1].id, ArmingHoldEventId("b"));

    ASSERT_TRUE(call(SetArmingHold::Request::OP_RELEASE, "a")->accepted);
    reply = fake_->Ask();
    ASSERT_TRUE(reply.has_value());
    EXPECT_FALSE(reply->can_arm_and_run);
    ASSERT_EQ(reply->num_events, 1);
    EXPECT_EQ(reply->events[0].id, ArmingHoldEventId("b"));

    // Six holds fill the reply's five events: the last says there are more.
    for (const char * owner : {"c", "d", "e", "f", "g"}) {
        ASSERT_TRUE(call(SetArmingHold::Request::OP_HOLD, owner, "more", 10.0)->accepted);
    }
    reply = fake_->Ask();
    ASSERT_TRUE(reply.has_value());
    EXPECT_FALSE(reply->can_arm_and_run);
    EXPECT_EQ(reply->num_events, ArmingAuthority::kMaxPx4Events);
    EXPECT_EQ(reply->events[4].id, px4_ros2::events::ID("iii_arming_hold_more"));
}

TEST_F(ArmingAuthorityTest, AHoldNotRefreshedExpiresAndArmingIsAllowedAgain) {
    startAuthority({});
    registerWithFakePx4();
    auto response = call(SetArmingHold::Request::OP_HOLD, "dying_owner", "owner died", 1.0);
    ASSERT_NE(response, nullptr);
    ASSERT_TRUE(response->accepted);
    auto reply = fake_->Ask();
    ASSERT_TRUE(reply.has_value());
    EXPECT_FALSE(reply->can_arm_and_run);
    ASSERT_TRUE(waitForStatus([](const auto & s) { return s.holds.empty(); }, 5000ms));
    reply = fake_->Ask();
    ASSERT_TRUE(reply.has_value());
    EXPECT_TRUE(reply->can_arm_and_run);
}

TEST_F(ArmingAuthorityTest, SettingsComeFromTheEnvironment) {
    setenv("III_ARMING_AUTHORITY_MAX_TTL_S", "12", 1);
    setenv("III_ARMING_AUTHORITY_REGISTRATION_NAME", "iii_test_authority", 1);
    setenv("III_ARMING_AUTHORITY_PX4_LOST_AFTER_S", "5", 1);
    auto options = ArmingAuthority::OptionsFromEnvironment(authority_node_->get_logger());
    EXPECT_DOUBLE_EQ(options.max_ttl_s, 12.0);
    EXPECT_EQ(options.registration_name, "iii_test_authority");
    EXPECT_EQ(options.px4_lost_after, std::chrono::milliseconds(5000));
    // Out of range or too long: the defaults.
    setenv("III_ARMING_AUTHORITY_MAX_TTL_S", "100000", 1);
    setenv("III_ARMING_AUTHORITY_REGISTRATION_NAME", "a_registration_name_far_too_long", 1);
    setenv("III_ARMING_AUTHORITY_PX4_LOST_AFTER_S", "nonsense", 1);
    options = ArmingAuthority::OptionsFromEnvironment(authority_node_->get_logger());
    EXPECT_DOUBLE_EQ(options.max_ttl_s, iii_drone::arming::ArmingHoldRegistry::kMaxTtlSeconds);
    EXPECT_EQ(options.registration_name, ArmingAuthority::kRegistrationName);
    EXPECT_EQ(options.px4_lost_after, std::chrono::milliseconds(10000));
    unsetenv("III_ARMING_AUTHORITY_MAX_TTL_S");
    unsetenv("III_ARMING_AUTHORITY_REGISTRATION_NAME");
    unsetenv("III_ARMING_AUTHORITY_PX4_LOST_AFTER_S");

    options.max_ttl_s = 5.0;
    startAuthority(options);
    auto response = call(SetArmingHold::Request::OP_HOLD, "owner", "reason", 30.0);
    ASSERT_NE(response, nullptr);
    EXPECT_DOUBLE_EQ(response->ttl_s, 5.0);
}

TEST_F(ArmingAuthorityTest, TheTtlIsCutToTheMaximum) {
    startAuthority({});
    auto response = call(SetArmingHold::Request::OP_HOLD, "greedy", "forever", 3600.0);
    ASSERT_NE(response, nullptr);
    ASSERT_TRUE(response->accepted);
    EXPECT_DOUBLE_EQ(response->ttl_s, iii_drone::arming::ArmingHoldRegistry::kMaxTtlSeconds);
    ASSERT_TRUE(waitForStatus([](const auto & s) {
        return s.holds.size() == 1 && s.holds[0].expires_in_s <= 30.0 && s.max_ttl_s == 30.0;
    }));
    response = call(SetArmingHold::Request::OP_HOLD, "", "no owner", 1.0);
    ASSERT_NE(response, nullptr);
    EXPECT_FALSE(response->accepted);
    response = call(7, "owner", "bad op", 1.0);
    ASSERT_NE(response, nullptr);
    EXPECT_FALSE(response->accepted);
}

TEST_F(ArmingAuthorityTest, WithoutPx4HoldsAreKeptAndReportedOncePx4Appears) {
    startAuthority({});
    ASSERT_TRUE(waitForStatus([](const auto & s) {
        return !s.px4_registered && s.px4_detail.find("waiting for PX4") != std::string::npos;
    }));
    auto response = call(SetArmingHold::Request::OP_HOLD, "runtime/clock", "onboard clock is not settled", 30.0);
    ASSERT_NE(response, nullptr);
    ASSERT_TRUE(response->accepted);
    EXPECT_FALSE(response->px4_registered);
    EXPECT_FALSE(status().arming_denied);

    registerWithFakePx4();
    auto reply = fake_->Ask();
    ASSERT_TRUE(reply.has_value());
    EXPECT_FALSE(reply->can_arm_and_run);
    ASSERT_TRUE(waitForStatus([](const auto & s) { return s.arming_denied; }));
}

TEST_F(ArmingAuthorityTest, RegistersAgainWhenPx4StopsAskingAndKeepsTheHolds) {
    ArmingAuthority::Options options;
    options.px4_lost_after = 1500ms;
    startAuthority(options);
    registerWithFakePx4();
    ASSERT_TRUE(call(SetArmingHold::Request::OP_HOLD, "owner", "held across a PX4 reboot", 30.0)->accepted);
    ASSERT_TRUE(fake_->Ask().has_value());
    ASSERT_TRUE(waitForStatus([](const auto & s) { return s.arming_denied; }));

    // PX4 goes away (a reboot): no requests, no publisher.
    fake_->DestroyRequestPublisher();
    ASSERT_TRUE(waitForStatus([](const auto & s) { return !s.px4_registered; }, 5000ms));
    EXPECT_GE(fake_->unregistrations(), 1);
    EXPECT_FALSE(status().arming_denied);
    ASSERT_EQ(status().holds.size(), 1U);
    EXPECT_FALSE(status().holds[0].reported_to_px4);

    // PX4 is back: a new registration, and the kept hold denies arming at once.
    registerWithFakePx4();
    EXPECT_EQ(fake_->registrations(), 2);
    auto reply = fake_->Ask();
    ASSERT_TRUE(reply.has_value());
    EXPECT_EQ(reply->registration_id, fake_->registration_id());
    EXPECT_FALSE(reply->can_arm_and_run);
}

TEST_F(ArmingAuthorityTest, ARefusedRegistrationIsRetried) {
    fake_->accept_registrations(false);
    startAuthority({});
    fake_->CreateRequestPublisher();
    ASSERT_TRUE(waitForStatus([this](const auto & s) {
        return fake_->registrations() >= 1 && !s.px4_registered &&
            s.px4_detail.find("PX4 refused") != std::string::npos;
    }));
    fake_->accept_registrations(true);
    ASSERT_TRUE(waitForStatus([](const auto & s) { return s.px4_registered; }));
    EXPECT_GE(fake_->registrations(), 2);
}

// W7 early pass 2, soak: PX4 SITL that was just starting did not answer the
// first registration, and that expected start-up retry was logged as an ERROR.
TEST_F(ArmingAuthorityTest, ARegistrationRefusedWhilePx4StartsIsNotAnError) {
    RegistrationLog log;
    fake_->accept_registrations(false);
    ArmingAuthority::Options options;
    options.registration_grace = 20s;
    startAuthority(options);
    fake_->CreateRequestPublisher();
    ASSERT_TRUE(waitForStatus([this](const auto & s) {
        return fake_->registrations() >= 2 && !s.px4_registered;
    }));
    fake_->accept_registrations(true);
    ASSERT_TRUE(waitForStatus([](const auto & s) { return s.px4_registered; }));
    EXPECT_EQ(log.Count(RCUTILS_LOG_SEVERITY_ERROR), 0);
    EXPECT_EQ(log.Count(RCUTILS_LOG_SEVERITY_WARN), 0);
    EXPECT_EQ(log.Count(RCUTILS_LOG_SEVERITY_INFO), 2);  // not registered yet (once), registered
}

TEST_F(ArmingAuthorityTest, ARegistrationStillRefusedAfterTheGraceIsAnError) {
    RegistrationLog log;
    fake_->accept_registrations(false);
    ArmingAuthority::Options options;
    options.registration_grace = 1500ms;
    startAuthority(options);
    fake_->CreateRequestPublisher();
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (log.Count(RCUTILS_LOG_SEVERITY_ERROR) == 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(50ms);
    }
    EXPECT_EQ(log.Count(RCUTILS_LOG_SEVERITY_ERROR), 1);
    ASSERT_FALSE(log.Lines().empty());
    EXPECT_EQ(log.Lines().front().first, RCUTILS_LOG_SEVERITY_INFO);
    // Further refusals of the same kind are not logged again.
    std::this_thread::sleep_for(1s);
    EXPECT_EQ(log.Count(RCUTILS_LOG_SEVERITY_ERROR), 1);
    fake_->accept_registrations(true);
    ASSERT_TRUE(waitForStatus([](const auto & s) { return s.px4_registered; }));
}

TEST_F(ArmingAuthorityTest, StoppingWithdrawsTheRegistration) {
    startAuthority({});
    registerWithFakePx4();
    RegistrationLog log;
    authority_->Stop();
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (fake_->unregistrations() < 1 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(20ms);
    }
    EXPECT_GE(fake_->unregistrations(), 1);
    // Every III shutdown stops it: the withdrawal is not a warning.
    EXPECT_EQ(log.Count(RCUTILS_LOG_SEVERITY_WARN), 0);
    EXPECT_EQ(log.Count(RCUTILS_LOG_SEVERITY_INFO), 1);
}

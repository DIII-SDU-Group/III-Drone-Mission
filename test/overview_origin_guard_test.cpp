// Use-time origin checks: a mission node that uses stored overview
// coordinates fails (the mode then ends in Hold) with the reason when PX4 has
// moved its EKF origin since the overview was read, when the origin is
// unknown, and when the pylon overview is not in the world frame.

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include <behaviortree_cpp/bt_factory.h>
#include <rcutils/logging.h>
#include <tf2_ros/buffer.h>

#include <iii_drone_mission/behavior/action_nodes/phase_waypoint_provider_action_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/verify_powerline_detected_condition_node.hpp>
#include <iii_drone_mission/behavior/overview_origin_guard.hpp>
#include <iii_drone_mission/mission/overview_gnss_persistence.hpp>
#include "ros_test_isolation.hpp"

namespace {

using iii_drone::behavior::OverviewOriginRejection;
using iii_drone::behavior::WorldOriginCache;
using iii_drone_interfaces::msg::LocalFrameOrigin;
using iii_drone_interfaces::msg::PylonOverview;
using iii_drone_interfaces::msg::Powerline;

class ScopedLogCapture {
public:
    ScopedLogCapture() : previous_(rcutils_logging_get_output_handler()) {
        std::lock_guard<std::mutex> lock(mutex());
        entries().clear();
        rcutils_logging_set_output_handler(&ScopedLogCapture::handler);
    }
    ~ScopedLogCapture() { rcutils_logging_set_output_handler(previous_); }

    size_t count(const std::string & needle) const {
        std::lock_guard<std::mutex> lock(mutex());
        return static_cast<size_t>(std::count_if(entries().begin(), entries().end(),
            [&needle](const auto & entry) { return entry.find(needle) != std::string::npos; }));
    }

private:
    static void handler(const rcutils_log_location_t *, int, const char *,
                        rcutils_time_point_value_t, const char * format, va_list * args) {
        va_list copy;
        va_copy(copy, *args);
        char buffer[8192];
        std::vsnprintf(buffer, sizeof(buffer), format, copy);
        va_end(copy);
        std::lock_guard<std::mutex> lock(mutex());
        entries().emplace_back(buffer);
    }
    static std::mutex & mutex() { static std::mutex value; return value; }
    static std::vector<std::string> & entries() { static std::vector<std::string> value; return value; }
    rcutils_logging_output_handler_t previous_;
};

LocalFrameOrigin origin(std::uint64_t timestamp, double lat = 55.3675, double lon = 10.4312, float alt = 12.0F) {
    LocalFrameOrigin value;
    value.valid = true;
    value.ref_timestamp = timestamp;
    value.ref_lat = lat;
    value.ref_lon = lon;
    value.ref_alt = alt;
    return value;
}

WorldOriginCache::Sample sample(const LocalFrameOrigin & message, const rclcpp::Time & received) {
    return WorldOriginCache::Sample{message, received, 1};
}

PylonOverview pylons(const LocalFrameOrigin & world_origin, const std::string & frame_id = "world") {
    PylonOverview overview;
    overview.frame_id = frame_id;
    overview.world_origin = world_origin;
    iii_drone_interfaces::msg::Pylon a;
    a.id = 1;
    a.x = 0.0;
    a.y = -5.0;
    iii_drone_interfaces::msg::Pylon b;
    b.id = 2;
    b.x = 40.0;
    b.y = -5.0;
    overview.pylons = {a, b};
    return overview;
}

Powerline overviewPowerline() {
    Powerline powerline;
    powerline.projection_plane.normal.x = 1.0;
    const double heights[] = {8.0, 8.0, 11.0, 11.0};
    const double offsets[] = {-1.5, 1.5, -1.0, 1.0};
    for (int index = 0; index < 4; ++index) {
        iii_drone_interfaces::msg::SingleLine line;
        line.header.frame_id = "world";
        line.id = index + 1;
        line.in_field_of_view = true;
        line.pose.orientation.w = 1.0;
        line.pose.position.x = 20.0;
        line.pose.position.y = offsets[index];
        line.pose.position.z = heights[index];
        line.projected_position = line.pose.position;
        powerline.lines.push_back(line);
    }
    return powerline;
}

}  // namespace

TEST(OverviewOriginGuard, AcceptsOnlyTheCurrentOrigin) {
    const rclcpp::Time now(100, 0, RCL_ROS_TIME);
    const auto a = origin(5000000);
    EXPECT_EQ(OverviewOriginRejection(a, pylons(a), sample(a, now), now), "");
    EXPECT_EQ(OverviewOriginRejection(a, std::nullopt, sample(a, now), now), "");

    // SET_GPS_GLOBAL_ORIGIN or a flight-controller reboot: another origin.
    const auto b = origin(900000000, 55.3676797, 10.4312, 17.0F);
    std::string reason = OverviewOriginRejection(a, pylons(a), sample(b, now), now);
    EXPECT_NE(reason.find("the stored powerline overview is in the world frame of PX4 origin"), std::string::npos) << reason;
    EXPECT_NE(reason.find("PX4 now uses origin 55.3676797"), std::string::npos) << reason;

    // The same reboot origin identity after a restart with another PX4_HOME.
    reason = OverviewOriginRejection(a, std::nullopt, sample(origin(5000000, 47.39, 8.54), now), now);
    EXPECT_NE(reason.find("PX4 now uses origin"), std::string::npos);

    // Pylons read under another origin than the powerline.
    reason = OverviewOriginRejection(b, pylons(a), sample(b, now), now);
    EXPECT_NE(reason.find("the stored pylon overview is in the world frame"), std::string::npos) << reason;
}

TEST(OverviewOriginGuard, FailsClosedWithoutACurrentOrigin) {
    const rclcpp::Time now(100, 0, RCL_ROS_TIME);
    const auto a = origin(5000000);
    EXPECT_NE(OverviewOriginRejection(a, std::nullopt, std::nullopt, now).find("unknown"), std::string::npos);
    EXPECT_NE(
        OverviewOriginRejection(a, std::nullopt, sample(a, now - rclcpp::Duration::from_seconds(3.5)), now).find("stale"),
        std::string::npos
    );
    LocalFrameOrigin invalid;
    EXPECT_NE(OverviewOriginRejection(a, std::nullopt, sample(invalid, now), now).find("no valid origin"), std::string::npos);
    EXPECT_NE(OverviewOriginRejection(std::nullopt, std::nullopt, sample(a, now), now).find("not wired"), std::string::npos);
    EXPECT_NE(OverviewOriginRejection(invalid, std::nullopt, sample(a, now), now).find("carries no valid PX4 origin"),
              std::string::npos);
}

TEST(OverviewOriginGuard, RefusesAPylonOverviewOutsideTheWorldFrame) {
    const rclcpp::Time now(100, 0, RCL_ROS_TIME);
    const auto a = origin(5000000);
    const std::string reason = OverviewOriginRejection(a, pylons(a, "map"), sample(a, now), now);
    EXPECT_NE(reason.find("frame 'map', not world"), std::string::npos) << reason;
}

class OverviewOriginNodeTest : public ::testing::Test {
protected:
    void SetUp() override {
        iii_drone_test::IsolatedInit();
        node_ = std::make_shared<rclcpp::Node>("overview_origin_guard_test");
        origin_publisher_ = node_->create_publisher<LocalFrameOrigin>(
            iii_drone::behavior::kWorldOriginTopic, rclcpp::QoS(1).reliable().transient_local());
        powerline_publisher_ = node_->create_publisher<Powerline>("/perception/pl_mapper/powerline", 10);
        world_origin_ = iii_drone::behavior::MakeWorldOriginCache(*node_);
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    }

    void TearDown() override {
        world_origin_.reset();
        origin_publisher_.reset();
        powerline_publisher_.reset();
        node_.reset();
        rclcpp::shutdown();
    }

    void publishCurrentOrigin(const LocalFrameOrigin & current) {
        origin_publisher_->publish(current);
        for (int attempt = 0; attempt < 100; ++attempt) {
            rclcpp::spin_some(node_);
            const auto latest = world_origin_->latest();
            if (latest && latest->message.ref_timestamp == current.ref_timestamp &&
                latest->message.ref_lat == current.ref_lat) {
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        FAIL() << "world origin not received";
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<LocalFrameOrigin>::SharedPtr origin_publisher_;
    rclcpp::Publisher<Powerline>::SharedPtr powerline_publisher_;
    std::shared_ptr<WorldOriginCache> world_origin_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
};

TEST_F(OverviewOriginNodeTest, PhaseWaypointProviderFailsIntoHoldOnAnOriginChange) {
    ScopedLogCapture logs;
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<iii_drone::behavior::PhaseWaypointProviderActionNode>(
        "PhaseWaypointProvider",
        node_.get(),
        iii_drone::configuration::Configuration::SharedPtr(),
        world_origin_
    );
    const std::string xml = R"(
        <root BTCPP_format="4"><BehaviorTree ID="T">
            <PhaseWaypointProvider stored_powerline="{pl}" stored_powerline_origin="{origin}"
                stored_pylon_overview="{pylons}" start_state="{start}" waypoints="{wp}"
                loop_start_index="{a}" loop_route_offset="{b}" waypoint_target_yaw="{c}" selected_route="{d}"/>
        </BehaviorTree></root>)";
    const auto captured = origin(5000000);
    auto blackboard = BT::Blackboard::create();
    blackboard->set("pl", overviewPowerline());
    blackboard->set("origin", captured);
    blackboard->set("pylons", pylons(captured));
    blackboard->set("start", iii_drone::control::State());
    auto tree = factory.createTreeFromText(xml, blackboard);

    publishCurrentOrigin(origin(900000000, 55.3676797, 10.4312, 17.0F));
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
    EXPECT_EQ(logs.count("Refusing the stored overviews: the stored powerline overview is in the world frame of PX4 origin"), 1U);

    // Under the origin the overviews were read with, the check passes (the
    // route itself is not the subject here).
    publishCurrentOrigin(captured);
    tree.tickOnce();
    EXPECT_EQ(logs.count("Refusing the stored overviews"), 1U);
}

TEST_F(OverviewOriginNodeTest, PhaseWaypointProviderNeedsTheOriginPortWired) {
    ScopedLogCapture logs;
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<iii_drone::behavior::PhaseWaypointProviderActionNode>(
        "PhaseWaypointProvider",
        node_.get(),
        iii_drone::configuration::Configuration::SharedPtr(),
        world_origin_
    );
    const std::string xml = R"(
        <root BTCPP_format="4"><BehaviorTree ID="T">
            <PhaseWaypointProvider stored_powerline="{pl}" stored_pylon_overview="{pylons}" start_state="{start}"
                waypoints="{wp}" loop_start_index="{a}" loop_route_offset="{b}" waypoint_target_yaw="{c}" selected_route="{d}"/>
        </BehaviorTree></root>)";
    const auto captured = origin(5000000);
    auto blackboard = BT::Blackboard::create();
    blackboard->set("pl", overviewPowerline());
    blackboard->set("pylons", pylons(captured));
    blackboard->set("start", iii_drone::control::State());
    auto tree = factory.createTreeFromText(xml, blackboard);
    publishCurrentOrigin(captured);
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
    EXPECT_EQ(logs.count("stored_powerline_origin is not wired"), 1U);
}

TEST_F(OverviewOriginNodeTest, VerifyPowerlineDetectedRefusesAnOverviewFromAnotherOrigin) {
    ScopedLogCapture logs;
    BT::BehaviorTreeFactory factory;
    BT::RosNodeParams params;
    params.nh = node_;
    params.default_port_value = "/perception/pl_mapper/powerline";
    factory.registerNodeType<iii_drone::behavior::VerifyPowerlineDetectedConditionNode>(
        "VerifyPowerlineDetected", params, tf_buffer_, world_origin_);
    const std::string xml = R"(
        <root BTCPP_format="4"><BehaviorTree ID="T">
            <VerifyPowerlineDetected required_n_lines="2" powerline_overview="{pl}"
                powerline_overview_origin="{origin}" powerline_overview_required_line_id="3"
                line_match_distance_threshold_m="0.45" relaxed_line_match_distance_threshold_m="0.85"
                line_match_ambiguity_margin_m="0.35" matched_detected_line_id="{matched}"
                matched_line_distance_m="{distance}"/>
        </BehaviorTree></root>)";
    const auto captured = origin(5000000);
    auto blackboard = BT::Blackboard::create();
    blackboard->set("pl", overviewPowerline());
    blackboard->set("origin", captured);
    auto tree = factory.createTreeFromText(xml, blackboard);

    publishCurrentOrigin(captured);
    // The live lines are where the overview says: matched.
    BT::NodeStatus status = BT::NodeStatus::FAILURE;
    for (int attempt = 0; attempt < 100 && status != BT::NodeStatus::SUCCESS; ++attempt) {
        powerline_publisher_->publish(overviewPowerline());
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        rclcpp::spin_some(node_);
        status = tree.tickOnce();
    }
    EXPECT_EQ(status, BT::NodeStatus::SUCCESS);
    EXPECT_EQ(blackboard->get<int>("matched"), 3);

    // PX4 moved its origin: the same live lines must not confirm the overview.
    publishCurrentOrigin(origin(900000000, 55.3676797, 10.4312, 17.0F));
    powerline_publisher_->publish(overviewPowerline());
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
    EXPECT_GE(logs.count("Refusing the stored overview: the stored powerline overview is in the world frame"), 1U);
}

// Node-level tests of the overview providers: projection into the current PX4
// origin on every read, origin changes while running, the capture gate,
// per-profile files, durable writes and memory-after-write ordering.

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

#include <gtest/gtest.h>
#include <rcutils/logging.h>
#include <cstdarg>

#include <rclcpp/rclcpp.hpp>
#include <lifecycle_msgs/msg/state.hpp>

#include <iii_drone_interfaces/srv/pl_mapper_command.hpp>
#include <iii_drone_mission/mission/overview_gnss_persistence.hpp>
#include <iii_drone_mission/mission/powerline_overview_provider_node/powerline_overview_provider_node.hpp>
#include <iii_drone_mission/mission/pylon_overview_provider_node/pylon_overview_provider_node.hpp>
#include "ros_test_isolation.hpp"

namespace {

namespace og = iii_drone::mission::overview_gnss;
using namespace std::chrono_literals;
using iii_drone::mission::powerline_overview_provider_node::PowerlineOverviewProviderNode;
using iii_drone::mission::pylon_overview_provider_node::PylonOverviewProviderNode;
using Eigen::Vector3d;

og::Origin makeOrigin(double lat, double lon, float alt, std::uint64_t timestamp) {
    og::Origin origin;
    origin.ref_timestamp_us = timestamp;
    origin.ref_lat_deg = lat;
    origin.ref_lon_deg = lon;
    origin.ref_alt_m = alt;
    return origin;
}

og::Origin moved(const og::Origin & from, double north, double up, std::uint64_t timestamp) {
    const auto point = og::worldToGnss(Vector3d(north, 0.0, up), from);
    return makeOrigin(point.latitude_deg, point.longitude_deg, static_cast<float>(point.altitude_m), timestamp);
}

std::filesystem::path freshDirectory(const std::string & name) {
    const auto directory = std::filesystem::temp_directory_path()
        / ("iii_overview_node_test_" + std::to_string(::getpid())) / name;
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);
    return directory;
}

std::string readText(const std::filesystem::path & path) {
    std::ifstream stream(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
}

/** Publishes PX4 local position, GNSS and odometry at 50 Hz from a settable state. */
class FakePx4 {
public:
    explicit FakePx4(const rclcpp::Node::SharedPtr & node) : node_(node) {
        local_position_ = node_->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", rclcpp::SensorDataQoS());
        gps_ = node_->create_publisher<px4_msgs::msg::SensorGps>("/fmu/out/vehicle_gps_position", rclcpp::SensorDataQoS());
        odometry_ = node_->create_publisher<px4_msgs::msg::VehicleOdometry>("/fmu/out/vehicle_odometry", rclcpp::SensorDataQoS());
        thread_ = std::thread([this]() {
            while (running_) {
                publish();
                std::this_thread::sleep_for(20ms);
            }
        });
    }
    ~FakePx4() {
        running_ = false;
        thread_.join();
    }

    void setOrigin(const std::optional<og::Origin> & origin) {
        std::lock_guard<std::mutex> lock(mutex_);
        origin_ = origin;
    }
    /** The aircraft at a world (x north, y west, z up) position, at rest. */
    void setWorldPosition(const Vector3d & world) {
        std::lock_guard<std::mutex> lock(mutex_);
        world_ = world;
    }
    void setFix(std::uint8_t fix_type, float eph, float epv) {
        std::lock_guard<std::mutex> lock(mutex_);
        fix_type_ = fix_type;
        eph_ = eph;
        epv_ = epv;
    }
    void setPublishing(bool publishing) { publishing_ = publishing; }

private:
    void publish() {
        if (!publishing_) {
            return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        px4_msgs::msg::VehicleLocalPosition position;
        position.timestamp = 1;
        position.xy_valid = position.z_valid = true;
        position.x = static_cast<float>(world_.x());
        position.y = static_cast<float>(-world_.y());
        position.z = static_cast<float>(-world_.z());
        position.eph = 0.3F;
        position.epv = 0.4F;
        if (origin_.has_value()) {
            position.xy_global = position.z_global = true;
            position.ref_timestamp = origin_->ref_timestamp_us;
            position.ref_lat = origin_->ref_lat_deg;
            position.ref_lon = origin_->ref_lon_deg;
            position.ref_alt = origin_->ref_alt_m;
        }
        local_position_->publish(position);

        px4_msgs::msg::SensorGps gps;
        gps.fix_type = fix_type_;
        gps.eph = eph_;
        gps.epv = epv_;
        gps_->publish(gps);

        px4_msgs::msg::VehicleOdometry odometry;
        odometry.timestamp = 1;
        odometry.position = {position.x, position.y, position.z};
        odometry.velocity = {0.0F, 0.0F, 0.0F};
        odometry.q = {1.0F, 0.0F, 0.0F, 0.0F};
        odometry_->publish(odometry);
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_;
    rclcpp::Publisher<px4_msgs::msg::SensorGps>::SharedPtr gps_;
    rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_;
    std::mutex mutex_;
    std::optional<og::Origin> origin_;
    Vector3d world_ = Vector3d::Zero();
    std::uint8_t fix_type_ = 3;
    float eph_ = 0.9F;
    float epv_ = 1.78F;
    std::atomic<bool> running_{true};
    std::atomic<bool> publishing_{true};
    std::thread thread_;
};

class OverviewProviderNodeTest : public ::testing::Test {
protected:
    void SetUp() override {
        // The providers look for a pre-v3 overview under $CONFIG_BASE_DIR/overviews.
        // A private, empty root per test: never the workspace's living
        // configuration, which the devcontainer shell exports.
        if (const char * previous = std::getenv("CONFIG_BASE_DIR"); previous != nullptr) {
            previous_config_base_ = previous;
        }
        config_base_ = freshDirectory("config_base");
        ::setenv("CONFIG_BASE_DIR", config_base_.c_str(), 1);
        iii_drone_test::IsolatedInit();
        client_node_ = std::make_shared<rclcpp::Node>("overview_provider_test_client");
        px4_ = std::make_unique<FakePx4>(client_node_);
    }

    void TearDown() override {
        stopProviders();
        px4_.reset();
        client_node_.reset();
        rclcpp::shutdown();
        if (previous_config_base_.has_value()) {
            ::setenv("CONFIG_BASE_DIR", previous_config_base_->c_str(), 1);
        } else {
            ::unsetenv("CONFIG_BASE_DIR");
        }
    }

    rclcpp::NodeOptions options(const std::string & profile, const std::filesystem::path & file) {
        rclcpp::NodeOptions value;
        value.parameter_overrides({
            rclcpp::Parameter("iii_runtime_profile", profile),
            rclcpp::Parameter("gnss_persistence_path", file.string()),
            rclcpp::Parameter("capture_stationary_dwell_s", 0.3),
        });
        return value;
    }

    template <typename NodeT>
    std::shared_ptr<NodeT> start(const std::string & profile, const std::filesystem::path & file) {
        const bool powerline = std::is_same_v<NodeT, PowerlineOverviewProviderNode>;
        auto node = std::make_shared<NodeT>(
            powerline ? "powerline_overview_provider" : "pylon_overview_provider",
            powerline ? "/mission/powerline_overview_provider" : "/mission/pylon_overview_provider",
            options(profile, file)
        );
        node->configure();
        node->activate();
        executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
        executor_->add_node(node->get_node_base_interface());
        // The fixture keeps the node until its executor has stopped: a test's
        // own handle goes out of scope before TearDown, and destroying a node
        // while the executor waits on its subscriptions crashes in rmw_wait.
        nodes_.push_back(node);
        spin_thread_ = std::thread([executor = executor_]() { executor->spin(); });
        return node;
    }

    void stopProviders() {
        if (executor_) {
            executor_->cancel();
            if (spin_thread_.joinable()) spin_thread_.join();
            executor_.reset();
        }
        nodes_.clear();
    }

    template <typename ServiceT>
    typename ServiceT::Response::SharedPtr call(
        const std::string & name,
        typename ServiceT::Request::SharedPtr request = std::make_shared<typename ServiceT::Request>()
    ) {
        auto client = client_node_->create_client<ServiceT>(name);
        EXPECT_TRUE(client->wait_for_service(5s)) << name;
        auto future = client->async_send_request(request);
        if (rclcpp::spin_until_future_complete(client_node_, future, 10s) != rclcpp::FutureReturnCode::SUCCESS) {
            ADD_FAILURE() << "no response from " << name;
            return nullptr;
        }
        return future.get();
    }

    std::filesystem::path config_base_;
    std::optional<std::string> previous_config_base_;
    rclcpp::Node::SharedPtr client_node_;
    std::unique_ptr<FakePx4> px4_;
    std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::vector<std::shared_ptr<rclcpp_lifecycle::LifecycleNode>> nodes_;
    std::thread spin_thread_;
};

iii_drone_interfaces::msg::Powerline worldPowerline() {
    iii_drone_interfaces::msg::Powerline powerline;
    powerline.projection_plane.point.x = 30.0;
    powerline.projection_plane.point.y = 0.0;
    powerline.projection_plane.point.z = 9.0;
    powerline.projection_plane.normal.x = 1.0;
    const double heights[] = {8.0, 8.0, 11.0, 11.0};
    const double offsets[] = {-1.5, 1.5, -1.0, 1.0};
    for (int index = 0; index < 4; ++index) {
        iii_drone_interfaces::msg::SingleLine line;
        line.header.frame_id = "world";
        line.id = index + 1;
        line.in_field_of_view = true;
        line.pose.orientation.w = 1.0;
        line.pose.position.x = 30.0;
        line.pose.position.y = offsets[index];
        line.pose.position.z = heights[index];
        line.projected_position = line.pose.position;
        powerline.lines.push_back(line);
    }
    return powerline;
}

og::CaptureMetadata metadata(const std::string & profile, const og::Origin & origin) {
    og::CaptureMetadata value;
    value.profile = profile;
    value.captured_at_unix_ns = 1796378400000000000LL;
    value.source = "live_mapper_store";
    value.capture_origin = origin;
    value.quality.fix_type = 3;
    value.quality.gnss_eph = 0.9F;
    value.quality.gnss_epv = 1.78F;
    return value;
}

void writeOverview(const std::filesystem::path & file, const std::string & profile, const og::Origin & origin) {
    std::string error;
    ASSERT_TRUE(og::writeFileDurably(
        file,
        og::encodePowerlineOverview(og::powerlineToStored(worldPowerline(), origin, metadata(profile, origin))),
        error
    )) << error;
}

}  // namespace

using GetPowerline = iii_drone_interfaces::srv::GetPowerlineOverview;
using ClearPowerline = iii_drone_interfaces::srv::ClearPowerlineOverview;
using UpdatePowerline = iii_drone_interfaces::srv::UpdatePowerlineOverview;
using GetPylons = iii_drone_interfaces::srv::GetPylonOverview;
using CapturePylon = iii_drone_interfaces::srv::CaptureCurrentPylon;
using StorePylon = iii_drone_interfaces::srv::StorePylonOverview;
using ClearPylons = iii_drone_interfaces::srv::ClearPylonOverview;

constexpr const char * kGetPowerline = "/mission/powerline_overview_provider/get_powerline_overview";
constexpr const char * kClearPowerline = "/mission/powerline_overview_provider/clear_powerline_overview";
constexpr const char * kUpdatePowerline = "/mission/powerline_overview_provider/update_powerline_overview";
constexpr const char * kGetPylons = "/mission/pylon_overview_provider/get_pylon_overview";
constexpr const char * kCapturePylon = "/mission/pylon_overview_provider/capture_current_pylon";
constexpr const char * kStorePylon = "/mission/pylon_overview_provider/store_pylon_overview";
constexpr const char * kClearPylons = "/mission/pylon_overview_provider/clear_pylon_overview";

TEST_F(OverviewProviderNodeTest, PowerlineIsReprojectedOnEveryGetWhenTheOriginChanges) {
    const auto directory = freshDirectory("powerline_reprojection");
    const auto file = directory / "powerline_overview.yaml";
    const og::Origin a = makeOrigin(55.3675, 10.4312, 12.0F, 5000000);
    writeOverview(file, "sim", a);

    // The current origin as the mission sees it.
    std::mutex origin_mutex;
    std::optional<iii_drone_interfaces::msg::LocalFrameOrigin> published_origin;
    auto origin_subscription = client_node_->create_subscription<iii_drone_interfaces::msg::LocalFrameOrigin>(
        "/mission/powerline_overview_provider/world_origin", rclcpp::QoS(1).reliable().transient_local(),
        [&](const iii_drone_interfaces::msg::LocalFrameOrigin & message) {
            std::lock_guard<std::mutex> lock(origin_mutex);
            published_origin = message;
        });

    px4_->setOrigin(a);
    auto provider = start<PowerlineOverviewProviderNode>("sim", file);
    std::this_thread::sleep_for(300ms);

    auto response = call<GetPowerline>(kGetPowerline);
    ASSERT_TRUE(response && response->success) << (response ? response->message : "");
    EXPECT_TRUE(response->overview_in_frame);
    EXPECT_EQ(response->overview_source, "loaded_from_disk");
    EXPECT_EQ(response->world_origin.ref_timestamp, a.ref_timestamp_us);
    EXPECT_EQ(response->capture.profile, "sim");
    EXPECT_EQ(response->capture.format_version, 3U);
    EXPECT_EQ(response->capture.captured_at.sec, 1796378400);
    ASSERT_EQ(response->stored_powerline.lines.size(), 4U);
    EXPECT_NEAR(response->stored_powerline.lines[0].pose.position.x, 30.0, 1e-6);
    EXPECT_NEAR(response->stored_powerline.lines[0].pose.position.y, -1.5, 1e-6);
    EXPECT_NEAR(response->stored_powerline.lines[0].pose.position.z, 8.0, 1e-6);

    // SET_GPS_GLOBAL_ORIGIN 20 m north and 5 m up while III runs.
    const og::Origin b = moved(a, 20.0, 5.0, 900000000);
    px4_->setOrigin(b);
    std::this_thread::sleep_for(200ms);
    response = call<GetPowerline>(kGetPowerline);
    ASSERT_TRUE(response && response->success) << (response ? response->message : "");
    EXPECT_EQ(response->world_origin.ref_timestamp, b.ref_timestamp_us);
    EXPECT_DOUBLE_EQ(response->world_origin.ref_lat, b.ref_lat_deg);
    for (std::size_t index = 0; index < 4; ++index) {
        const auto & point = response->stored_powerline.lines[index].pose.position;
        EXPECT_NEAR(point.x, 30.0 - 20.0, 1e-3);
        EXPECT_NEAR(point.z, (index < 2 ? 8.0 : 11.0) - 5.0, 1e-3);
    }
    // The capture record keeps the origin it was captured under.
    EXPECT_EQ(response->capture.capture_origin.ref_timestamp, a.ref_timestamp_us);

    for (int attempt = 0; attempt < 100; ++attempt) {
        rclcpp::spin_some(client_node_);
        std::lock_guard<std::mutex> lock(origin_mutex);
        if (published_origin && published_origin->ref_timestamp == b.ref_timestamp_us) break;
        std::this_thread::sleep_for(20ms);
    }
    {
        std::lock_guard<std::mutex> lock(origin_mutex);
        ASSERT_TRUE(published_origin.has_value());
        EXPECT_TRUE(published_origin->valid);
        EXPECT_EQ(published_origin->ref_timestamp, b.ref_timestamp_us);
    }

    // No (or a stale) origin: fail closed, the overview is stored but not placeable.
    px4_->setPublishing(false);
    std::this_thread::sleep_for(1300ms);
    response = call<GetPowerline>(kGetPowerline);
    ASSERT_TRUE(response);
    EXPECT_FALSE(response->success);
    EXPECT_TRUE(response->overview_gnss_only);
    EXPECT_NE(response->message.find("stale"), std::string::npos) << response->message;
    px4_->setPublishing(true);
    px4_->setOrigin(std::nullopt);
    std::this_thread::sleep_for(200ms);
    response = call<GetPowerline>(kGetPowerline);
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("no global origin"), std::string::npos) << response->message;
}

TEST_F(OverviewProviderNodeTest, PowerlineClearIsDurableAndMemoryFollowsTheDisk) {
    const auto directory = freshDirectory("powerline_clear");
    const auto file = directory / "powerline_overview.yaml";
    const og::Origin a = makeOrigin(55.3675, 10.4312, 12.0F, 5000000);
    writeOverview(file, "sim", a);
    px4_->setOrigin(a);
    auto provider = start<PowerlineOverviewProviderNode>("sim", file);
    std::this_thread::sleep_for(300ms);

    if (::geteuid() != 0) {
        ::chmod(directory.c_str(), 0555);
        auto cleared = call<ClearPowerline>(kClearPowerline);
        ::chmod(directory.c_str(), 0755);
        ASSERT_TRUE(cleared);
        EXPECT_FALSE(cleared->success);
        EXPECT_NE(cleared->message.find("could not be removed and is unchanged"), std::string::npos);
        EXPECT_TRUE(call<GetPowerline>(kGetPowerline)->success);
    }

    auto cleared = call<ClearPowerline>(kClearPowerline);
    ASSERT_TRUE(cleared && cleared->success);
    EXPECT_FALSE(std::filesystem::exists(file));
    auto response = call<GetPowerline>(kGetPowerline);
    EXPECT_FALSE(response->success);
    EXPECT_FALSE(response->overview_gnss_only);
    EXPECT_NE(response->message.find("no powerline overview is stored for profile 'sim'"), std::string::npos);
}

TEST_F(OverviewProviderNodeTest, PowerlineRefusesAnotherProfilesFileAndRecoversFromBackup) {
    const auto directory = freshDirectory("powerline_profiles");
    const auto file = directory / "powerline_overview.yaml";
    const og::Origin a = makeOrigin(55.3675, 10.4312, 12.0F, 5000000);
    writeOverview(file, "sim", a);
    px4_->setOrigin(a);
    {
        auto provider = start<PowerlineOverviewProviderNode>("hil", file);
        std::this_thread::sleep_for(300ms);
        auto response = call<GetPowerline>(kGetPowerline);
        EXPECT_FALSE(response->success);
        EXPECT_NE(response->message.find("captured under profile 'sim', not 'hil'"), std::string::npos)
            << response->message;
        stopProviders();
    }

    // A second capture keeps the first as backup; then the file is torn.
    writeOverview(file, "sim", a);
    const std::string full = readText(file);
    {
        std::ofstream torn(file, std::ios::binary | std::ios::trunc);
        torn << full.substr(0, full.size() / 3);
    }
    auto provider = start<PowerlineOverviewProviderNode>("sim", file);
    std::this_thread::sleep_for(300ms);
    auto response = call<GetPowerline>(kGetPowerline);
    ASSERT_TRUE(response->success) << response->message;
    EXPECT_EQ(response->overview_source, "loaded_from_backup");
}

TEST_F(OverviewProviderNodeTest, RealProfileCaptureNeedsRtkFixed) {
    const auto directory = freshDirectory("powerline_rtk");
    const og::Origin a = makeOrigin(55.3675, 10.4312, 12.0F, 5000000);
    px4_->setOrigin(a);
    px4_->setFix(3, 1.2F, 2.0F);
    auto provider = start<PowerlineOverviewProviderNode>("real", directory / "powerline_overview.yaml");
    std::this_thread::sleep_for(300ms);
    auto request = std::make_shared<UpdatePowerline::Request>();
    request->timeout_s = 2;
    auto response = call<UpdatePowerline>(kUpdatePowerline, request);
    ASSERT_TRUE(response);
    EXPECT_FALSE(response->success);
    EXPECT_EQ(response->message.rfind("RTK not fixed: fix_type 3 (3D fix), receiver eph 1.20 m", 0), 0U)
        << response->message;
    EXPECT_FALSE(std::filesystem::exists(directory / "powerline_overview.yaml"));
}

TEST_F(OverviewProviderNodeTest, PylonSlotCapturedAfterAnOriginChangeKeepsTheFirstSlotsGnss) {
    const auto directory = freshDirectory("pylons");
    const auto file = directory / "pylon_overview.yaml";
    const og::Origin a = makeOrigin(55.3675, 10.4312, 12.0F, 5000000);
    px4_->setOrigin(a);
    px4_->setWorldPosition(Vector3d(10.0, 5.0, 3.0));
    auto provider = start<PylonOverviewProviderNode>("sim", file);
    std::this_thread::sleep_for(600ms);

    auto request = std::make_shared<CapturePylon::Request>();
    request->id = 1;
    request->flight_id = "2026-12-04T09-58-01Z";
    auto captured = call<CapturePylon>(kCapturePylon, request);
    ASSERT_TRUE(captured && captured->success) << (captured ? captured->message : "");
    EXPECT_NEAR(captured->captured_pylon.x, 10.0, 1e-4);
    EXPECT_NEAR(captured->captured_pylon.y, 5.0, 1e-4);
    EXPECT_EQ(captured->capture.flight_id, "2026-12-04T09-58-01Z");
    EXPECT_EQ(captured->capture.source, "operator_capture");
    EXPECT_EQ(captured->capture.gnss_fix_type, 3);
    EXPECT_GT(captured->capture.captured_at.sec, 0);
    std::string error;
    const auto after_first = og::decodePylonOverview(readText(file), "sim", error);
    ASSERT_TRUE(after_first.has_value()) << error;
    const og::GnssPoint slot_1 = after_first->pylons.at(1).position;

    // PX4 moves its origin 20 m north and 5 m up; the aircraft stays put.
    const og::Origin b = moved(a, 20.0, 5.0, 900000000);
    px4_->setOrigin(b);
    px4_->setWorldPosition(Vector3d(10.0 - 20.0, 5.0, 3.0 - 5.0));
    std::this_thread::sleep_for(80ms);
    request->id = 2;
    captured = call<CapturePylon>(kCapturePylon, request);
    ASSERT_TRUE(captured);
    EXPECT_FALSE(captured->success);
    EXPECT_NE(captured->message.find("reset within the dwell time"), std::string::npos) << captured->message;

    // Fly to the second pylon, hold still, capture.
    px4_->setWorldPosition(Vector3d(30.0, 5.0, 3.0));
    std::this_thread::sleep_for(600ms);
    captured = call<CapturePylon>(kCapturePylon, request);
    ASSERT_TRUE(captured && captured->success) << (captured ? captured->message : "");

    const auto after_second = og::decodePylonOverview(readText(file), "sim", error);
    ASSERT_TRUE(after_second.has_value()) << error;
    EXPECT_DOUBLE_EQ(after_second->pylons.at(1).position.latitude_deg, slot_1.latitude_deg);
    EXPECT_DOUBLE_EQ(after_second->pylons.at(1).position.longitude_deg, slot_1.longitude_deg);
    EXPECT_DOUBLE_EQ(after_second->pylons.at(1).position.altitude_m, slot_1.altitude_m);
    EXPECT_TRUE(after_second->pylons.at(1).metadata.capture_origin.sameAs(a));
    EXPECT_TRUE(after_second->pylons.at(2).metadata.capture_origin.sameAs(b));

    auto overview = call<GetPylons>(kGetPylons);
    ASSERT_TRUE(overview && overview->valid) << overview->message;
    EXPECT_EQ(overview->stored_pylon_overview.world_origin.ref_timestamp, b.ref_timestamp_us);
    ASSERT_EQ(overview->stored_pylon_overview.pylons.size(), 2U);
    EXPECT_NEAR(overview->stored_pylon_overview.pylons[0].x, -10.0, 1e-3);
    EXPECT_NEAR(overview->stored_pylon_overview.pylons[0].y, 5.0, 1e-3);
    EXPECT_NEAR(overview->stored_pylon_overview.pylons[1].x, 30.0, 1e-3);
    ASSERT_EQ(overview->captures.size(), 2U);
    EXPECT_EQ(overview->captures[0].capture_origin.ref_timestamp, a.ref_timestamp_us);

    // Memory follows the disk: a capture that cannot be saved changes nothing.
    if (::geteuid() != 0) {
        // A valid replacement of slot 1 (not at slot 2's place), then the disk refuses it.
        px4_->setWorldPosition(Vector3d(-5.0, 5.0, 3.0));
        std::this_thread::sleep_for(500ms);
        const std::string before = readText(file);
        ::chmod(directory.c_str(), 0555);
        request->id = 1;
        request->replace_existing = true;
        captured = call<CapturePylon>(kCapturePylon, request);
        auto cleared = call<ClearPylons>(kClearPylons);
        ::chmod(directory.c_str(), 0755);
        ASSERT_TRUE(captured && cleared);
        EXPECT_FALSE(captured->success);
        EXPECT_NE(captured->message.find("could not be saved"), std::string::npos) << captured->message;
        EXPECT_FALSE(cleared->success);
        EXPECT_EQ(readText(file), before);
        overview = call<GetPylons>(kGetPylons);
        ASSERT_TRUE(overview->valid);
        EXPECT_NEAR(overview->stored_pylon_overview.pylons[0].x, -10.0, 1e-3);
    }

    // The two slots survive a restart in GNSS and load under the current origin.
    stopProviders();
    provider.reset();
    auto restarted = start<PylonOverviewProviderNode>("sim", file);
    std::this_thread::sleep_for(300ms);
    overview = call<GetPylons>(kGetPylons);
    ASSERT_TRUE(overview && overview->valid) << overview->message;
    EXPECT_EQ(overview->overview_source, "loaded_from_disk");
    EXPECT_NEAR(overview->stored_pylon_overview.pylons[1].x, 30.0, 1e-3);

    // A stale PX4 frame: stored, but not placeable.
    px4_->setPublishing(false);
    std::this_thread::sleep_for(1300ms);
    overview = call<GetPylons>(kGetPylons);
    EXPECT_FALSE(overview->valid);
    EXPECT_TRUE(overview->overview_gnss_only);
    EXPECT_TRUE(overview->stored_pylon_overview.pylons.empty());
    EXPECT_NE(overview->message.find("stale"), std::string::npos) << overview->message;
    px4_->setPublishing(true);

    auto cleared = call<ClearPylons>(kClearPylons);
    ASSERT_TRUE(cleared && cleared->success);
    EXPECT_FALSE(std::filesystem::exists(file));
    EXPECT_FALSE(std::filesystem::exists(og::backupPath(file)));
}

TEST_F(OverviewProviderNodeTest, RealProfilePylonCaptureNeedsRtkAndRefusesTypedCoordinates) {
    const auto directory = freshDirectory("pylons_real");
    const auto file = directory / "pylon_overview.yaml";
    px4_->setOrigin(makeOrigin(55.3675, 10.4312, 12.0F, 5000000));
    px4_->setWorldPosition(Vector3d(10.0, 5.0, 3.0));
    auto provider = start<PylonOverviewProviderNode>("real", file);
    std::this_thread::sleep_for(600ms);

    auto request = std::make_shared<CapturePylon::Request>();
    request->id = 1;
    auto captured = call<CapturePylon>(kCapturePylon, request);
    ASSERT_TRUE(captured);
    EXPECT_FALSE(captured->success);
    EXPECT_NE(captured->message.find("RTK not fixed: fix_type 3"), std::string::npos) << captured->message;

    auto store = std::make_shared<StorePylon::Request>();
    store->id = 1;
    store->x = 1.0;
    store->y = 2.0;
    store->frame_id = "world";
    auto stored = call<StorePylon>(kStorePylon, store);
    ASSERT_TRUE(stored);
    EXPECT_FALSE(stored->success);
    EXPECT_NE(stored->message.find("refused on the real profile"), std::string::npos);

    px4_->setFix(6, 0.014F, 0.02F);
    std::this_thread::sleep_for(200ms);
    captured = call<CapturePylon>(kCapturePylon, request);
    ASSERT_TRUE(captured && captured->success) << (captured ? captured->message : "");
    EXPECT_EQ(captured->capture.gnss_fix_type, 6);
    EXPECT_FLOAT_EQ(captured->capture.gnss_eph, 0.014F);
    EXPECT_EQ(captured->capture.profile, "real");
    EXPECT_TRUE(std::filesystem::exists(file));
}

TEST_F(OverviewProviderNodeTest, PreV3OverviewIsLookedForOnlyInTheConfiguredRoot) {
    // The fixture's private root holds the configuration; a pre-v3 pylon file
    // there is reported, and its path is the private one.
    ASSERT_EQ(og::overviewRootDirectory(), config_base_ / "overviews");
    const auto legacy = og::legacyOverviewFile("pylon_overview.yaml");
    std::filesystem::create_directories(legacy.parent_path());
    std::ofstream(legacy) << "pylons: []\n";

    const auto directory = freshDirectory("pylons_legacy");
    auto provider = start<PylonOverviewProviderNode>("sim", directory / "pylon_overview.yaml");
    std::this_thread::sleep_for(300ms);
    auto overview = call<GetPylons>(kGetPylons);
    ASSERT_TRUE(overview);
    EXPECT_FALSE(overview->valid);
    EXPECT_NE(overview->message.find("pre-v3 format at " + legacy.string()), std::string::npos)
        << overview->message;
}

namespace {

// Severity and text of the providers' lines that mention the pre-v3 file.
class PreV3LogCapture {
public:
    PreV3LogCapture() : previous_(rcutils_logging_get_output_handler()) {
        std::lock_guard<std::mutex> lock(mutex());
        lines().clear();
        rcutils_logging_set_output_handler(&PreV3LogCapture::handler);
    }
    ~PreV3LogCapture() { rcutils_logging_set_output_handler(previous_); }
    int count(int severity) const {
        std::lock_guard<std::mutex> lock(mutex());
        return static_cast<int>(std::count_if(lines().begin(), lines().end(),
            [severity](const auto & line) { return line.first == severity; }));
    }
    std::string text() const {
        std::lock_guard<std::mutex> lock(mutex());
        std::string all;
        for (const auto & line : lines()) all += line.second + "\n";
        return all;
    }

private:
    static void handler(const rcutils_log_location_t *, int severity, const char *,
                        rcutils_time_point_value_t, const char * format, va_list * args) {
        va_list copy;
        va_copy(copy, *args);
        char buffer[4096];
        std::vsnprintf(buffer, sizeof(buffer), format, copy);
        va_end(copy);
        if (std::string(buffer).find("pre-v3") == std::string::npos) return;
        std::lock_guard<std::mutex> lock(mutex());
        lines().emplace_back(severity, buffer);
    }
    static std::mutex & mutex() { static std::mutex value; return value; }
    static std::vector<std::pair<int, std::string>> & lines() {
        static std::vector<std::pair<int, std::string>> value;
        return value;
    }
    rcutils_logging_output_handler_t previous_;
};

}  // namespace

// Field 2026-12-14: a pre-v3 powerline_overview.yaml at the old location next
// to the profile's valid overview gave a WARN with "capture again" at every
// start. Now: INFO once, without "capture again", and the file is moved to
// overviews/retired/ (never deleted).
TEST_F(OverviewProviderNodeTest, PreV3PowerlineFileNextToAValidOverviewIsAnInfoAndRetired) {
    const auto legacy = og::legacyOverviewFile("powerline_overview.yaml");
    std::filesystem::create_directories(legacy.parent_path());
    std::ofstream(legacy) << "lines: []\n";
    const auto directory = freshDirectory("powerline_legacy_valid");
    const auto file = directory / "powerline_overview.yaml";
    const og::Origin a = makeOrigin(55.3675, 10.4312, 12.0F, 5000000);
    writeOverview(file, "sim", a);
    px4_->setOrigin(a);

    PreV3LogCapture capture;
    auto provider = start<PowerlineOverviewProviderNode>("sim", file);
    std::this_thread::sleep_for(300ms);
    EXPECT_EQ(capture.count(RCUTILS_LOG_SEVERITY_INFO), 1) << capture.text();
    EXPECT_EQ(capture.count(RCUTILS_LOG_SEVERITY_WARN), 0) << capture.text();
    EXPECT_EQ(capture.text().find("capture again"), std::string::npos) << capture.text();
    EXPECT_FALSE(std::filesystem::exists(legacy));
    EXPECT_TRUE(std::filesystem::exists(config_base_ / "overviews" / "retired" / "powerline_overview.pre-v3.yaml"));
    auto response = call<GetPowerline>(kGetPowerline);
    ASSERT_TRUE(response && response->success) << (response ? response->message : "");
    EXPECT_EQ(response->message.find("pre-v3"), std::string::npos) << response->message;
}

// Without a usable overview of the profile's own, the pre-v3 file is worth a
// WARN (capture again); it is retired all the same.
TEST_F(OverviewProviderNodeTest, PreV3PowerlineFileWithoutAValidOverviewWarns) {
    const auto legacy = og::legacyOverviewFile("powerline_overview.yaml");
    std::filesystem::create_directories(legacy.parent_path());
    std::ofstream(legacy) << "lines: []\n";
    const auto directory = freshDirectory("powerline_legacy_none");

    PreV3LogCapture capture;
    auto provider = start<PowerlineOverviewProviderNode>("sim", directory / "powerline_overview.yaml");
    std::this_thread::sleep_for(300ms);
    EXPECT_EQ(capture.count(RCUTILS_LOG_SEVERITY_WARN), 1) << capture.text();
    EXPECT_NE(capture.text().find("capture the overview again"), std::string::npos) << capture.text();
    EXPECT_TRUE(std::filesystem::exists(config_base_ / "overviews" / "retired" / "powerline_overview.pre-v3.yaml"));
}

// The pylon provider: a valid pylon overview next to a pre-v3 file is an INFO.
TEST_F(OverviewProviderNodeTest, PreV3PylonFileNextToAValidOverviewIsAnInfoAndRetired) {
    // An earlier retired copy is kept: the new one gets a numbered name.
    const auto retired = config_base_ / "overviews" / "retired" / "pylon_overview.pre-v3.yaml";
    std::filesystem::create_directories(retired.parent_path());
    std::ofstream(retired) << "earlier\n";
    const auto legacy = og::legacyOverviewFile("pylon_overview.yaml");
    std::ofstream(legacy) << "pylons: []\n";

    const auto directory = freshDirectory("pylons_legacy_valid");
    const auto file = directory / "pylon_overview.yaml";
    const og::Origin a = makeOrigin(55.3675, 10.4312, 12.0F, 5000000);
    og::StoredPylonOverview stored;
    for (int id = 1; id <= 2; ++id) {
        og::StoredPylon pylon;
        pylon.id = id;
        pylon.position = og::worldToGnss(Eigen::Vector3d(id * 40.0, 5.0, 3.0), a);
        pylon.metadata = metadata("sim", a);
        pylon.metadata.source = "operator_capture";
        pylon.metadata.item_count = 1;
        pylon.metadata.captured_at_unix_ns += id;
        stored.pylons[id] = pylon;
    }
    std::string error;
    ASSERT_TRUE(og::writeFileDurably(file, og::encodePylonOverview(stored), error)) << error;
    px4_->setOrigin(a);

    PreV3LogCapture capture;
    auto provider = start<PylonOverviewProviderNode>("sim", file);
    std::this_thread::sleep_for(300ms);
    EXPECT_EQ(capture.count(RCUTILS_LOG_SEVERITY_WARN), 0) << capture.text();
    EXPECT_EQ(capture.count(RCUTILS_LOG_SEVERITY_INFO), 1) << capture.text();
    EXPECT_FALSE(std::filesystem::exists(legacy));
    EXPECT_EQ(readText(retired), "earlier\n");
    EXPECT_TRUE(std::filesystem::exists(retired.parent_path() / "pylon_overview.pre-v3.1.yaml"));
}

namespace {

/** The PL mapper's side of a capture: its lines, and a command service that
 * records every command it receives. */
class FakeMapper {
public:
    FakeMapper(const rclcpp::Node::SharedPtr & node, std::uint8_t estimate) : node_(node), estimate_(estimate) {
        publisher_ = node_->create_publisher<iii_drone_interfaces::msg::Powerline>("/perception/pl_mapper/powerline", 10);
        service_ = node_->create_service<iii_drone_interfaces::srv::PLMapperCommand>(
            "/perception/pl_mapper/pl_mapper_command",
            [this](
                const std::shared_ptr<iii_drone_interfaces::srv::PLMapperCommand::Request> request,
                std::shared_ptr<iii_drone_interfaces::srv::PLMapperCommand::Response> response) {
                commands_.fetch_add(1);
                last_command_ = request->pl_mapper_cmd.command;
                response->pl_mapper_ack = iii_drone_interfaces::srv::PLMapperCommand::Response::PL_MAPPER_ACK_SUCCESS;
            });
        thread_ = std::thread([this]() {
            while (running_) {
                auto powerline = worldPowerline();
                powerline.stamp = node_->now();
                powerline.estimate = estimate_;
                publisher_->publish(powerline);
                std::this_thread::sleep_for(50ms);
            }
        });
    }
    ~FakeMapper() {
        running_ = false;
        thread_.join();
    }
    int commands() const { return commands_.load(); }

private:
    rclcpp::Node::SharedPtr node_;
    std::uint8_t estimate_;
    rclcpp::Publisher<iii_drone_interfaces::msg::Powerline>::SharedPtr publisher_;
    rclcpp::Service<iii_drone_interfaces::srv::PLMapperCommand>::SharedPtr service_;
    std::atomic<int> commands_{0};
    std::atomic<std::uint8_t> last_command_{0};
    std::atomic<bool> running_{true};
    std::thread thread_;
};

}  // namespace

// User decision 2026-12-11: storing the overview only stores it. The
// provider takes the running mapper's measured lines and sends the mapper no
// command (it used to send START; the Runtime then froze, later stopped it).
TEST_F(OverviewProviderNodeTest, StoringTheOverviewSendsThePlMapperNoCommand) {
    const auto directory = freshDirectory("powerline_store_only");
    const auto file = directory / "powerline_overview.yaml";
    px4_->setOrigin(makeOrigin(55.3675, 10.4312, 12.0F, 5000000));
    FakeMapper mapper(client_node_, iii_drone_interfaces::msg::Powerline::ESTIMATE_MEASURED);
    auto provider = start<PowerlineOverviewProviderNode>("sim", file);
    std::this_thread::sleep_for(300ms);

    auto request = std::make_shared<UpdatePowerline::Request>();
    request->timeout_s = 8;
    auto response = call<UpdatePowerline>(kUpdatePowerline, request);
    ASSERT_TRUE(response);
    EXPECT_TRUE(response->success) << response->message;
    EXPECT_TRUE(std::filesystem::exists(file));
    EXPECT_EQ(mapper.commands(), 0);
}

// Held lines are no overview: a frozen mapper's lines are refused, and the
// capture neither starts nor otherwise commands the mapper.
TEST_F(OverviewProviderNodeTest, HeldMapperLinesAreRefusedAndTheMapperKeepsItsState) {
    const auto directory = freshDirectory("powerline_store_held");
    const auto file = directory / "powerline_overview.yaml";
    px4_->setOrigin(makeOrigin(55.3675, 10.4312, 12.0F, 5000000));
    FakeMapper mapper(client_node_, iii_drone_interfaces::msg::Powerline::ESTIMATE_FROZEN);
    auto provider = start<PowerlineOverviewProviderNode>("sim", file);
    std::this_thread::sleep_for(300ms);

    auto request = std::make_shared<UpdatePowerline::Request>();
    request->timeout_s = 2;
    auto response = call<UpdatePowerline>(kUpdatePowerline, request);
    ASSERT_TRUE(response);
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("lines are frozen"), std::string::npos) << response->message;
    EXPECT_NE(response->message.find("not measured"), std::string::npos) << response->message;
    EXPECT_FALSE(std::filesystem::exists(file));
    EXPECT_EQ(mapper.commands(), 0);
}

namespace {

size_t ThreadCount() {
    size_t count = 0;
    if (DIR * directory = ::opendir("/proc/self/task")) {
        while (dirent * entry = ::readdir(directory)) {
            if (entry->d_name[0] != '.') ++count;
        }
        ::closedir(directory);
    }
    return count;
}

// Busy threads on every CPU (twice over), as on a loaded Pi.
class CpuStress {
public:
    CpuStress() {
        const unsigned count = std::max(2U, std::thread::hardware_concurrency()) * 2U;
        for (unsigned i = 0; i < count; ++i) {
            threads_.emplace_back([this]() {
                volatile std::uint64_t spin = 0;
                while (!stop_.load(std::memory_order_relaxed)) ++spin;
            });
        }
    }
    ~CpuStress() {
        stop_ = true;
        for (auto & thread : threads_) thread.join();
    }
private:
    std::atomic<bool> stop_{false};
    std::vector<std::thread> threads_;
};

}  // namespace

// N94: each provider's sensor ingress runs its own executor thread, started by
// on_activate and stopped by on_deactivate. A deactivation right after an
// activation, with every CPU busy, used to lose the executor's cancel when the
// new thread had not yet entered spin(), and the join then hung the
// transition. Activate/deactivate cycles (back to back and with PX4 traffic
// in between) must all complete and leave no thread behind.
template <typename NodeT>
void CycleUnderLoad(rclcpp_lifecycle::LifecycleNode & node) {
    node.deactivate();
    node.activate();
    std::this_thread::sleep_for(200ms);
    const size_t baseline = ThreadCount();
    {
        CpuStress stress;
        std::promise<void> done;
        auto finished = done.get_future();
        std::thread cycles([&]() {
            for (int cycle = 0; cycle < 60; ++cycle) {
                EXPECT_EQ(node.deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
                EXPECT_EQ(node.activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
                if (cycle % 4 == 0) std::this_thread::sleep_for(30ms);
            }
            done.set_value();
        });
        ASSERT_EQ(finished.wait_for(240s), std::future_status::ready) << node.get_name() << ": a transition hung";
        cycles.join();
    }
    // A thread just joined can still be listed while the kernel finishes
    // its exit: wait up to 3 s for the count to settle.
    size_t count = ThreadCount();
    for (int i = 0; i < 150 && count > baseline; ++i) {
        std::this_thread::sleep_for(20ms);
        count = ThreadCount();
    }
    EXPECT_EQ(count, baseline) << node.get_name();
}

TEST_F(OverviewProviderNodeTest, PowerlineActivateDeactivateCyclesLeaveNoThreadUnderLoad) {
    const auto directory = freshDirectory("powerline_lifecycle_cycles");
    px4_->setOrigin(makeOrigin(55.3675, 10.4312, 12.0F, 5000000));
    auto provider = start<PowerlineOverviewProviderNode>("sim", directory / "powerline_overview.yaml");
    CycleUnderLoad<PowerlineOverviewProviderNode>(*provider);
    auto response = call<GetPowerline>(kGetPowerline);
    EXPECT_NE(response, nullptr) << "the provider no longer answers after the cycles";
}

TEST_F(OverviewProviderNodeTest, PylonActivateDeactivateCyclesLeaveNoThreadUnderLoad) {
    const auto directory = freshDirectory("pylon_lifecycle_cycles");
    px4_->setOrigin(makeOrigin(55.3675, 10.4312, 12.0F, 5000000));
    auto provider = start<PylonOverviewProviderNode>("sim", directory / "pylon_overview.yaml");
    CycleUnderLoad<PylonOverviewProviderNode>(*provider);
}

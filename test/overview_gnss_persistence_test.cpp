#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>

#include <sys/stat.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <iii_drone_mission/mission/overview_gnss_persistence.hpp>

namespace {

namespace og = iii_drone::mission::overview_gnss;
using Eigen::Vector3d;

og::Origin origin(double lat, double lon, float alt, std::uint64_t timestamp = 1000000) {
    og::Origin value;
    value.ref_timestamp_us = timestamp;
    value.ref_lat_deg = lat;
    value.ref_lon_deg = lon;
    value.ref_alt_m = alt;
    return value;
}

std::filesystem::path freshDirectory(const std::string & name) {
    const auto directory = std::filesystem::temp_directory_path()
        / ("iii_overview_test_" + std::to_string(::getpid())) / name;
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);
    return directory;
}

std::string readText(const std::filesystem::path & path) {
    std::ifstream stream(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
}

void writeText(const std::filesystem::path & path, const std::string & text) {
    std::ofstream stream(path, std::ios::binary | std::ios::trunc);
    stream << text;
}

og::CaptureMetadata metadata(const std::string & profile, const og::Origin & capture_origin) {
    og::CaptureMetadata value;
    value.profile = profile;
    value.captured_at_unix_ns = 1796378400123000000LL;   // 2026-12-04T10:00:00.123Z
    value.flight_id = "2026-12-04T09-58-01Z";
    value.source = "live_mapper_store";
    value.capture_origin = capture_origin;
    value.quality.fix_type = 6;
    value.quality.gnss_eph = 0.014F;
    value.quality.gnss_epv = 0.021F;
    value.quality.position_eph = 0.31F;
    value.quality.position_epv = 0.42F;
    value.quality.dead_reckoning = false;
    return value;
}

/** A four-conductor overview 30 m north-west of the origin, lines along x. */
iii_drone_interfaces::msg::Powerline worldPowerline() {
    iii_drone_interfaces::msg::Powerline powerline;
    powerline.projection_plane.point.x = 30.0;
    powerline.projection_plane.point.y = 12.0;
    powerline.projection_plane.point.z = 9.0;
    powerline.projection_plane.normal.x = 1.0;
    powerline.projection_plane.normal.y = 0.0;
    powerline.projection_plane.normal.z = 0.0;
    const double heights[] = {8.0, 8.0, 11.0, 11.0};
    const double offsets[] = {-1.5, 1.5, -1.0, 1.0};
    for (int index = 0; index < 4; ++index) {
        iii_drone_interfaces::msg::SingleLine line;
        line.header.frame_id = "world";
        line.id = index + 1;
        line.in_field_of_view = true;
        line.pose.orientation.w = 1.0;
        line.pose.position.x = 30.0;
        line.pose.position.y = 12.0 + offsets[index];
        line.pose.position.z = heights[index];
        line.projected_position = line.pose.position;
        powerline.lines.push_back(line);
    }
    return powerline;
}

/** The origin PX4 sets with SET_GPS_GLOBAL_ORIGIN at `north` m, `east` m, `up` m from `from`. */
og::Origin movedOrigin(const og::Origin & from, double north, double east, double up, std::uint64_t timestamp) {
    const og::GnssPoint moved = og::worldToGnss(Vector3d(north, -east, up), from);
    return origin(moved.latitude_deg, moved.longitude_deg, static_cast<float>(moved.altitude_m), timestamp);
}

// Values from PX4's own MapProjection (PX4-Autopilot/src/lib/geo/geo.cpp,
// compiled unchanged): reproject(x north, y east) and project(lat, lon).
struct ReprojectCase { double lat0, lon0; float x, y; double lat, lon; };
const ReprojectCase kPx4Reproject[] = {
    {55.367500000, 10.431200000, 0.000F, 0.000F, 55.367500000000, 10.431200000000},
    {55.367500000, 10.431200000, 123.250F, -47.500F, 55.368608411574, 10.430448316403},
    {55.367500000, 10.431200000, 1500.000F, 2500.000F, 55.380983434910, 10.470774673087},
    {55.367500000, 10.431200000, -4200.000F, 3100.000F, 55.329718683284, 10.480209092996},
    {47.397742000, 8.545594000, 812.500F, -1937.750F, 47.405046105731, 8.519845894351},
    {-33.900000000, 18.400000000, -2500.000F, -1200.000F, -33.922482356881, 18.386994522429},
};
struct ProjectCase { double lat0, lon0, lat, lon, x, y; };
const ProjectCase kPx4Project[] = {
    {55.367500000, 10.431200000, 55.376500000, 10.451200000, 1000.9358, 1263.5775},
    {55.367500000, 10.431200000, 55.350000000, 10.390000000, -1945.1407, -2604.7131},
    {47.397742000, 8.545594000, 47.410000000, 8.520000000, 1363.3441, -1925.9712},
};

}  // namespace

TEST(OverviewProjection, MatchesPx4MapProjectionReproject) {
    for (const auto & c : kPx4Reproject) {
        const auto point = og::worldToGnss(Vector3d(c.x, -c.y, 0.0), origin(c.lat0, c.lon0, 0.0F));
        // 1e-9 deg is about 0.1 mm.
        EXPECT_NEAR(point.latitude_deg, c.lat, 1e-9) << c.x << ", " << c.y;
        EXPECT_NEAR(point.longitude_deg, c.lon, 1e-9) << c.x << ", " << c.y;
    }
}

TEST(OverviewProjection, MatchesPx4MapProjectionProject) {
    for (const auto & c : kPx4Project) {
        const Vector3d world = og::gnssToWorld({c.lat, c.lon, 0.0}, origin(c.lat0, c.lon0, 0.0F));
        // PX4 returns float metres (0.1 mm resolution at km range).
        EXPECT_NEAR(world.x(), c.x, 1e-3);
        EXPECT_NEAR(-world.y(), c.y, 1e-3);
    }
}

TEST(OverviewProjection, WorldAxesAreNorthWestUpAboutRefAlt) {
    const og::Origin o = origin(55.0, 10.0, 37.5F);
    const auto north = og::worldToGnss(Vector3d(100.0, 0.0, 0.0), o);
    EXPECT_GT(north.latitude_deg, 55.0);
    EXPECT_NEAR(north.longitude_deg, 10.0, 1e-12);
    const auto west = og::worldToGnss(Vector3d(0.0, 100.0, 0.0), o);
    EXPECT_LT(west.longitude_deg, 10.0);
    const auto up = og::worldToGnss(Vector3d(0.0, 0.0, 10.0), o);
    EXPECT_DOUBLE_EQ(up.altitude_m, 47.5);
    EXPECT_NEAR(og::gnssToWorld({55.0, 10.0, 47.5}, o).z(), 10.0, 1e-12);
}

TEST(OverviewProjection, RoundTripsUnderDifferentOrigins) {
    std::mt19937 random(4);
    std::uniform_real_distribution<double> metres(-3000.0, 3000.0);
    const og::Origin origins[] = {
        origin(55.3675, 10.4312, 12.0F),
        origin(-33.9, 18.4, 3.0F),
        origin(69.65, 18.95, 120.0F),
        origin(0.001, -179.999, -20.0F),
    };
    for (const auto & o : origins) {
        for (int index = 0; index < 200; ++index) {
            const Vector3d world(metres(random), metres(random), metres(random) / 30.0);
            const Vector3d back = og::gnssToWorld(og::worldToGnss(world, o), o);
            EXPECT_NEAR((back - world).norm(), 0.0, 1e-6);
        }
    }
}

TEST(OverviewProjection, OriginChangeShiftsWorldByTheOriginDelta) {
    const og::Origin a = origin(55.3675, 10.4312, 12.0F, 5000000);
    // SET_GPS_GLOBAL_ORIGIN 20 m north, 5 m up; and one 35 m east, 2 m down.
    const og::Origin b = movedOrigin(a, 20.0, 0.0, 5.0, 900000000);
    const og::Origin c = movedOrigin(a, 0.0, 35.0, -2.0, 950000000);
    const auto stored = og::powerlineToStored(worldPowerline(), a, metadata("real", a));
    const auto under_a = og::storedToWorldPowerline(stored, a, builtin_interfaces::msg::Time());
    const auto under_b = og::storedToWorldPowerline(stored, b, builtin_interfaces::msg::Time());
    const auto under_c = og::storedToWorldPowerline(stored, c, builtin_interfaces::msg::Time());
    ASSERT_EQ(under_b.lines.size(), 4U);
    for (std::size_t index = 0; index < under_a.lines.size(); ++index) {
        const auto & pa = under_a.lines[index].pose.position;
        const auto & pb = under_b.lines[index].pose.position;
        const auto & pc = under_c.lines[index].pose.position;
        EXPECT_NEAR(pb.x, pa.x - 20.0, 1e-3);
        EXPECT_NEAR(pb.y, pa.y, 1e-3);
        EXPECT_NEAR(pb.z, pa.z - 5.0, 1e-4);
        EXPECT_NEAR(pc.x, pa.x, 1e-3);
        EXPECT_NEAR(pc.y, pa.y + 35.0, 1e-3);   // world y is west
        EXPECT_NEAR(pc.z, pa.z + 2.0, 1e-4);
        EXPECT_EQ(under_b.lines[index].header.frame_id, "world");
    }
    EXPECT_NEAR(under_b.projection_plane.point.x, 30.0 - 20.0, 1e-3);
    EXPECT_NEAR(under_b.projection_plane.normal.x, 1.0, 1e-12);
}

TEST(OverviewOrigin, RequiresPx4GlobalOrigin) {
    px4_msgs::msg::VehicleLocalPosition position;
    position.xy_global = true;
    position.z_global = true;
    position.ref_timestamp = 42;
    position.ref_lat = 55.0;
    position.ref_lon = 10.0;
    position.ref_alt = 12.0F;
    std::string reason;
    ASSERT_TRUE(og::originFromLocalPosition(position, reason).has_value());

    auto missing = position;
    missing.xy_global = false;
    EXPECT_FALSE(og::originFromLocalPosition(missing, reason).has_value());
    EXPECT_NE(reason.find("no global origin"), std::string::npos);

    missing = position;
    missing.z_global = false;
    EXPECT_FALSE(og::originFromLocalPosition(missing, reason).has_value());

    missing = position;
    missing.ref_timestamp = 0;
    EXPECT_FALSE(og::originFromLocalPosition(missing, reason).has_value());

    missing = position;
    missing.ref_lat = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(og::originFromLocalPosition(missing, reason).has_value());
    EXPECT_NE(reason.find("invalid"), std::string::npos);
}

TEST(OverviewOrigin, IdentityIsTheWholeTupleAndMismatchNamesBoth) {
    const og::Origin a = origin(55.0, 10.0, 12.0F, 100);
    og::Origin b = a;
    EXPECT_TRUE(a.sameAs(b));
    b.ref_timestamp_us = 101;
    EXPECT_FALSE(a.sameAs(b));
    b = a;
    b.ref_alt_m = 12.5F;
    EXPECT_FALSE(a.sameAs(b));
    b = a;
    b.ref_lon_deg = 10.0000001;
    EXPECT_FALSE(a.sameAs(b));

    EXPECT_EQ(og::originMismatchReason("x", og::originToMsg(a), og::originToMsg(a)), "");
    const std::string reason = og::originMismatchReason("the overview", og::originToMsg(a), og::originToMsg(b));
    EXPECT_NE(reason.find("the overview is in the world frame of PX4 origin"), std::string::npos);
    EXPECT_NE(reason.find("10.0000001"), std::string::npos);
    EXPECT_NE(
        og::originMismatchReason("x", og::originToMsg(a), og::originToMsg(std::nullopt)).find("unavailable"),
        std::string::npos
    );
}

TEST(OverviewFrameMonitor, RefusesStaleSamplesAndTracksFrameChanges) {
    using Clock = og::Px4FrameMonitor::Clock;
    og::Px4FrameMonitor monitor;
    const auto t0 = Clock::now();
    std::string reason;
    EXPECT_FALSE(monitor.currentOrigin(t0, reason).has_value());
    EXPECT_NE(reason.find("has been received"), std::string::npos);

    px4_msgs::msg::VehicleLocalPosition position;
    position.xy_global = true;
    position.z_global = true;
    position.ref_timestamp = 42;
    position.ref_lat = 55.0;
    position.ref_lon = 10.0;
    position.ref_alt = 12.0F;
    position.eph = 0.3F;
    position.epv = 0.4F;
    EXPECT_TRUE(monitor.onLocalPosition(position, t0));
    EXPECT_FALSE(monitor.onLocalPosition(position, t0 + std::chrono::milliseconds(10)));
    ASSERT_TRUE(monitor.currentOrigin(t0 + std::chrono::milliseconds(500), reason).has_value());
    EXPECT_FALSE(monitor.currentOrigin(t0 + std::chrono::milliseconds(1500), reason).has_value());
    EXPECT_NE(reason.find("stale"), std::string::npos);

    // GNSS quality needs a fresh receiver sample too.
    EXPECT_FALSE(monitor.currentQuality(t0, reason).has_value());
    px4_msgs::msg::SensorGps gps;
    gps.fix_type = 6;
    gps.eph = 0.02F;
    gps.epv = 0.03F;
    monitor.onGps(gps, t0);
    const auto quality = monitor.currentQuality(t0 + std::chrono::milliseconds(100), reason);
    ASSERT_TRUE(quality.has_value());
    EXPECT_EQ(quality->fix_type, 6);
    EXPECT_FLOAT_EQ(quality->position_eph, 0.3F);
    EXPECT_FALSE(monitor.currentQuality(t0 + std::chrono::milliseconds(1200), reason).has_value());

    // A position reset restarts the stable window; an origin change is reported.
    const auto stable_since = monitor.frameStableSince();
    ASSERT_TRUE(stable_since.has_value());
    EXPECT_EQ(*stable_since, t0);
    position.xy_reset_counter = 1;
    EXPECT_FALSE(monitor.onLocalPosition(position, t0 + std::chrono::seconds(2)));
    EXPECT_EQ(*monitor.frameStableSince(), t0 + std::chrono::seconds(2));
    position.ref_timestamp = 43;
    EXPECT_TRUE(monitor.onLocalPosition(position, t0 + std::chrono::seconds(3)));
    EXPECT_EQ(monitor.currentOrigin(t0 + std::chrono::seconds(3), reason)->ref_timestamp_us, 43U);
    position.xy_global = false;
    EXPECT_TRUE(monitor.onLocalPosition(position, t0 + std::chrono::seconds(4)));
}

TEST(OverviewCaptureGate, RealRequiresRtkFixedWithTightAccuracy) {
    const auto gate = og::captureGateForProfile("real");
    og::GnssQuality quality;
    quality.fix_type = 6;
    quality.gnss_eph = 0.014F;
    quality.gnss_epv = 0.02F;
    quality.position_eph = 0.3F;
    quality.position_epv = 0.4F;
    EXPECT_EQ(og::captureQualityRejection(quality, gate), "");

    auto weak = quality;
    weak.fix_type = 3;
    weak.gnss_eph = 1.2F;
    const std::string reason = og::captureQualityRejection(weak, gate);
    EXPECT_EQ(reason.rfind("RTK not fixed: fix_type 3 (3D fix), receiver eph 1.20 m", 0), 0U) << reason;
    EXPECT_NE(reason.find("wait for the RTK base survey-in and corrections in QGroundControl"), std::string::npos);

    weak = quality;
    weak.fix_type = 5;
    EXPECT_NE(og::captureQualityRejection(weak, gate).find("RTK float"), std::string::npos);
    weak = quality;
    weak.gnss_eph = 0.15F;
    EXPECT_NE(og::captureQualityRejection(weak, gate).find("receiver accuracy too low"), std::string::npos);
    weak = quality;
    weak.gnss_epv = 0.25F;
    EXPECT_NE(og::captureQualityRejection(weak, gate).find("receiver accuracy too low"), std::string::npos);
    weak = quality;
    weak.dead_reckoning = true;
    EXPECT_NE(og::captureQualityRejection(weak, gate).find("dead reckoning"), std::string::npos);
    weak = quality;
    weak.position_eph = 1.2F;
    EXPECT_NE(og::captureQualityRejection(weak, gate).find("estimate accuracy too low"), std::string::npos);
    weak = quality;
    weak.gnss_eph = std::numeric_limits<float>::quiet_NaN();
    EXPECT_NE(og::captureQualityRejection(weak, gate), "");

    // Any profile other than sim and hil gets the real gate.
    EXPECT_TRUE(og::captureGateForProfile("").rtk_fixed_required);
    EXPECT_TRUE(og::captureGateForProfile("opti_track").rtk_fixed_required);
}

TEST(OverviewCaptureGate, SimAndHilAcceptThePx4SitlReceiver) {
    for (const std::string profile : {"sim", "hil"}) {
        const auto gate = og::captureGateForProfile(profile);
        og::GnssQuality sitl;
        sitl.fix_type = 3;
        sitl.gnss_eph = 0.9F;
        sitl.gnss_epv = 1.78F;
        sitl.position_eph = 0.5F;
        sitl.position_epv = 0.8F;
        EXPECT_EQ(og::captureQualityRejection(sitl, gate), "") << profile;
        sitl.fix_type = 2;
        EXPECT_NE(og::captureQualityRejection(sitl, gate).find("GNSS fix too weak"), std::string::npos);
        sitl.fix_type = 8;
        EXPECT_NE(og::captureQualityRejection(sitl, gate), "");
        sitl.fix_type = 3;
        sitl.dead_reckoning = true;
        EXPECT_NE(og::captureQualityRejection(sitl, gate), "");
    }
}

TEST(OverviewFormat, PowerlineV3RoundTripsWithMetadata) {
    const og::Origin a = origin(55.3675, 10.4312, 12.0F, 5000000);
    const auto stored = og::powerlineToStored(worldPowerline(), a, metadata("real", a));
    const std::string text = og::encodePowerlineOverview(stored);
    EXPECT_NE(text.find("format_version: 3"), std::string::npos);
    EXPECT_NE(text.find("captured_at_utc: 2026-12-04T10:00:00.123Z"), std::string::npos);
    EXPECT_NE(text.find("fix: RTK fixed"), std::string::npos);
    EXPECT_NE(text.find("integrity_fnv1a64: "), std::string::npos);

    std::string error;
    const auto decoded = og::decodePowerlineOverview(text, "real", error);
    ASSERT_TRUE(decoded.has_value()) << error;
    EXPECT_EQ(decoded->metadata.profile, "real");
    EXPECT_EQ(decoded->metadata.captured_at_unix_ns, 1796378400123000000LL);
    EXPECT_EQ(decoded->metadata.flight_id, "2026-12-04T09-58-01Z");
    EXPECT_EQ(decoded->metadata.source, "live_mapper_store");
    EXPECT_TRUE(decoded->metadata.capture_origin.sameAs(a));
    EXPECT_EQ(decoded->metadata.quality.fix_type, 6);
    EXPECT_FLOAT_EQ(decoded->metadata.quality.gnss_eph, 0.014F);
    EXPECT_FLOAT_EQ(decoded->metadata.quality.position_epv, 0.42F);
    EXPECT_EQ(decoded->metadata.item_count, 4U);
    ASSERT_EQ(decoded->lines.size(), 4U);
    for (std::size_t index = 0; index < 4; ++index) {
        EXPECT_DOUBLE_EQ(decoded->lines[index].position.latitude_deg, stored.lines[index].position.latitude_deg);
        EXPECT_DOUBLE_EQ(decoded->lines[index].position.longitude_deg, stored.lines[index].position.longitude_deg);
        EXPECT_DOUBLE_EQ(decoded->lines[index].position.altitude_m, stored.lines[index].position.altitude_m);
    }

    const auto message = og::metadataToMsg(decoded->metadata);
    EXPECT_EQ(message.format_version, 3U);
    EXPECT_EQ(message.captured_at.sec, 1796378400);
    EXPECT_EQ(message.captured_at.nanosec, 123000000U);
    EXPECT_TRUE(message.capture_origin.valid);
    EXPECT_EQ(message.capture_origin.ref_timestamp, 5000000U);
    EXPECT_EQ(message.gnss_fix_type, 6);
    EXPECT_EQ(message.item_count, 4U);
}

TEST(OverviewFormat, PylonV3RoundTripsPerSlotMetadataAndChecksPlausibility) {
    const og::Origin a = origin(55.3675, 10.4312, 12.0F, 5000000);
    og::StoredPylonOverview pylons;
    for (int id = 1; id <= 2; ++id) {
        og::StoredPylon pylon;
        pylon.id = id;
        pylon.position = og::worldToGnss(Vector3d(id * 40.0, 5.0, 3.0), a);
        pylon.metadata = metadata("real", a);
        pylon.metadata.source = "operator_capture";
        pylon.metadata.item_count = 1;
        pylon.metadata.captured_at_unix_ns += id;
        pylons.pylons[id] = pylon;
    }
    std::string error;
    const auto decoded = og::decodePylonOverview(og::encodePylonOverview(pylons), "real", error);
    ASSERT_TRUE(decoded.has_value()) << error;
    ASSERT_EQ(decoded->pylons.size(), 2U);
    EXPECT_EQ(decoded->pylons.at(2).metadata.captured_at_unix_ns, 1796378400123000002LL);
    EXPECT_EQ(decoded->pylons.at(1).metadata.source, "operator_capture");

    // Two endpoints in the same place are not a span.
    auto collapsed = pylons;
    collapsed.pylons[2].position = collapsed.pylons[1].position;
    EXPECT_FALSE(og::decodePylonOverview(og::encodePylonOverview(collapsed), "real", error).has_value());
    EXPECT_NE(error.find("apart"), std::string::npos);

    const auto world = og::storedToWorldPylons(*decoded, a, builtin_interfaces::msg::Time());
    EXPECT_EQ(world.frame_id, "world");
    EXPECT_TRUE(world.world_origin.valid);
    ASSERT_EQ(world.pylons.size(), 2U);
    EXPECT_NEAR(world.pylons[0].x, 40.0, 1e-6);
    EXPECT_NEAR(world.pylons[1].y, 5.0, 1e-6);
    EXPECT_EQ(og::pylonGeometryRejection(world), "");
}

TEST(OverviewFormat, RefusesAnotherProfilesOverviewAndOldFormats) {
    const og::Origin a = origin(55.0, 10.0, 12.0F);
    const std::string text = og::encodePowerlineOverview(og::powerlineToStored(worldPowerline(), a, metadata("hil", a)));
    std::string error;
    EXPECT_FALSE(og::decodePowerlineOverview(text, "real", error).has_value());
    EXPECT_NE(error.find("captured under profile 'hil', not 'real'"), std::string::npos) << error;
    EXPECT_TRUE(og::decodePowerlineOverview(text, "hil", error).has_value());

    const std::string v2 =
        "format: iii_drone_powerline_overview_gnss_v2\nstored_frame_id: gnss_wgs84\nlines: []\n";
    EXPECT_FALSE(og::decodePowerlineOverview(v2, "real", error).has_value());

    EXPECT_NE(og::overviewDirectory("real"), og::overviewDirectory("hil"));
    EXPECT_EQ(og::overviewDirectory("real").filename(), "real");
    EXPECT_EQ(og::overviewDirectory("").filename(), "unprofiled");
    EXPECT_EQ(og::overviewDirectory("../x").filename(), "___x");
    EXPECT_EQ(og::legacyOverviewFile("powerline_overview.yaml").parent_path(), og::overviewRootDirectory());
}

TEST(OverviewDurability, WritesAtomicallyKeepsABackupAndRecoversFromTornFiles) {
    const auto directory = freshDirectory("durability");
    const auto file = directory / "powerline_overview.yaml";
    const og::Origin a = origin(55.0, 10.0, 12.0F);
    auto first = og::powerlineToStored(worldPowerline(), a, metadata("real", a));
    auto second = first;
    second.metadata.captured_at_unix_ns += 60000000000LL;

    std::string error;
    ASSERT_TRUE(og::writeFileDurably(file, og::encodePowerlineOverview(first), error)) << error;
    EXPECT_FALSE(std::filesystem::exists(og::backupPath(file)));
    ASSERT_TRUE(og::writeFileDurably(file, og::encodePowerlineOverview(second), error)) << error;
    EXPECT_TRUE(std::filesystem::exists(og::backupPath(file)));
    EXPECT_FALSE(std::filesystem::exists(file.string() + ".tmp"));

    auto loaded = og::loadPowerlineOverview(file, "real");
    ASSERT_TRUE(loaded.overview.has_value()) << loaded.error;
    EXPECT_FALSE(loaded.from_backup);
    EXPECT_EQ(loaded.overview->metadata.captured_at_unix_ns, second.metadata.captured_at_unix_ns);

    // Torn: the file cut in the middle (a power cut on a non-atomic copy).
    const std::string full = readText(file);
    writeText(file, full.substr(0, full.size() / 2));
    loaded = og::loadPowerlineOverview(file, "real");
    ASSERT_TRUE(loaded.overview.has_value());
    EXPECT_TRUE(loaded.from_backup);
    EXPECT_EQ(loaded.overview->metadata.captured_at_unix_ns, first.metadata.captured_at_unix_ns);
    EXPECT_NE(loaded.error.find("integrity"), std::string::npos) << loaded.error;

    // Truncated by one character only: still detected.
    writeText(file, full.substr(0, full.size() - 2));
    EXPECT_TRUE(og::loadPowerlineOverview(file, "real").from_backup);

    // A flipped digit inside a coordinate.
    std::string flipped = full;
    const auto digit = flipped.find("latitude_deg: 55.") + 20;
    flipped[digit] = flipped[digit] == '1' ? '2' : '1';
    writeText(file, flipped);
    loaded = og::loadPowerlineOverview(file, "real");
    EXPECT_TRUE(loaded.from_backup);
    EXPECT_NE(loaded.error.find("checksum"), std::string::npos) << loaded.error;

    // Empty file.
    writeText(file, "");
    loaded = og::loadPowerlineOverview(file, "real");
    EXPECT_TRUE(loaded.from_backup);
    EXPECT_NE(loaded.error.find("empty"), std::string::npos);

    // Missing file (crash between the two renames): the backup.
    std::filesystem::remove(file);
    loaded = og::loadPowerlineOverview(file, "real");
    EXPECT_TRUE(loaded.from_backup);
    EXPECT_TRUE(loaded.file_present);

    // Both broken: nothing loads, and the reason names both.
    writeText(file, "x");
    writeText(og::backupPath(file), "");
    loaded = og::loadPowerlineOverview(file, "real");
    EXPECT_FALSE(loaded.overview.has_value());
    EXPECT_TRUE(loaded.file_present);
    EXPECT_NE(loaded.error.find("backup"), std::string::npos);

    ASSERT_TRUE(og::removeFileDurably(file, error)) << error;
    EXPECT_FALSE(std::filesystem::exists(file));
    EXPECT_FALSE(std::filesystem::exists(og::backupPath(file)));
    loaded = og::loadPowerlineOverview(file, "real");
    EXPECT_FALSE(loaded.file_present);
    EXPECT_EQ(loaded.error, "");
}

TEST(OverviewDurability, AFailedWriteLeavesTheFileAndBackupUnchanged) {
    if (::geteuid() == 0) {
        GTEST_SKIP() << "root ignores directory permissions";
    }
    const auto directory = freshDirectory("read_only");
    const auto file = directory / "pylon_overview.yaml";
    const og::Origin a = origin(55.0, 10.0, 12.0F);
    og::StoredPylonOverview pylons;
    og::StoredPylon pylon;
    pylon.id = 1;
    pylon.position = og::worldToGnss(Vector3d(10.0, 0.0, 0.0), a);
    pylon.metadata = metadata("real", a);
    pylon.metadata.item_count = 1;
    pylons.pylons[1] = pylon;

    std::string error;
    ASSERT_TRUE(og::writeFileDurably(file, og::encodePylonOverview(pylons), error)) << error;
    const std::string before = readText(file);

    ::chmod(directory.c_str(), 0555);
    pylons.pylons[1].position.latitude_deg += 0.001;
    EXPECT_FALSE(og::writeFileDurably(file, og::encodePylonOverview(pylons), error));
    EXPECT_NE(error.find("Permission denied"), std::string::npos) << error;
    EXPECT_FALSE(og::removeFileDurably(file, error));
    ::chmod(directory.c_str(), 0755);

    EXPECT_EQ(readText(file), before);
    EXPECT_FALSE(std::filesystem::exists(og::backupPath(file)));

    // A directory that cannot be created.
    EXPECT_FALSE(og::writeFileDurably(file / "below_a_file" / "x.yaml", "x", error));
}

TEST(OverviewPlausibility, NamesTheDistanceFromTheOriginInsteadOfANonFinitePoint) {
    auto powerline = worldPowerline();
    for (auto & line : powerline.lines) {
        line.pose.position.x = 123.4;
        line.projected_position.x = 123.4;
    }
    const std::string reason = og::powerlineGeometryRejection(iii_drone::adapters::PowerlineAdapter(powerline));
    EXPECT_NE(reason.find("lies 123.40 m from the PX4 local origin (limit 100.00 m per axis)"), std::string::npos)
        << reason;
    EXPECT_EQ(reason.find("non-finite"), std::string::npos);

    powerline = worldPowerline();
    powerline.lines[0].pose.position.z = std::numeric_limits<double>::quiet_NaN();
    EXPECT_NE(og::powerlineGeometryRejection(iii_drone::adapters::PowerlineAdapter(powerline)).find("non-finite"),
              std::string::npos);

    EXPECT_EQ(og::powerlineGeometryRejection(iii_drone::adapters::PowerlineAdapter(worldPowerline())), "");
}

#pragma once

/*
 * Stored powerline and pylon overviews.
 *
 * An overview is captured in the III world frame and stored in WGS84 (AMSL
 * altitude), in memory and on disk. The world frame is PX4's local frame about
 * its EKF origin (vehicle_local_position ref_lat/ref_lon/ref_alt) with
 * x = north, y = west (-east) and z = up (altitude - ref_alt). PX4 maps between
 * WGS84 and the local frame with an azimuthal equidistant projection about the
 * origin and an Earth radius of 6371000 m (PX4 lib/geo MapProjection); the
 * functions here are the same projection, so a stored point maps to the world
 * coordinates PX4 gives the same place under any origin.
 *
 * Every read projects the stored overview with the origin PX4 reports at that
 * moment, and returns the origin with it: world coordinates under two origins
 * are not comparable.
 */

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <geometry_msgs/msg/quaternion.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <rclcpp/time.hpp>

#include <iii_drone_interfaces/msg/local_frame_origin.hpp>
#include <iii_drone_interfaces/msg/overview_capture_metadata.hpp>
#include <iii_drone_interfaces/msg/powerline.hpp>
#include <iii_drone_interfaces/msg/pylon_overview.hpp>

#include <iii_drone_core/adapters/powerline_adapter.hpp>

namespace iii_drone {
namespace mission {
namespace overview_gnss {

/** PX4 lib/geo CONSTANTS_RADIUS_OF_EARTH. */
inline constexpr double kPx4EarthRadiusM = 6371000.0;

/** Persistence format written and read here; v2 and older files are ignored. */
inline constexpr std::uint32_t kFormatVersion = 3;

inline constexpr const char * kPowerlineOverviewFileName = "powerline_overview.yaml";
inline constexpr const char * kPylonOverviewFileName = "pylon_overview.yaml";

/** A PX4 sample older than this is not a current origin or GNSS quality. */
inline constexpr double kMaximumPx4SampleAgeS = 1.0;

struct GnssPoint {
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    double altitude_m = 0.0;   // AMSL
};

/** The PX4 EKF origin; its identity is the whole tuple. */
struct Origin {
    std::uint64_t ref_timestamp_us = 0;
    double ref_lat_deg = 0.0;
    double ref_lon_deg = 0.0;
    float ref_alt_m = 0.0F;

    bool sameAs(const Origin & other) const;
    std::string describe() const;
};

/**
 * The origin of a vehicle_local_position sample, or nullopt with the reason
 * when PX4 has none: xy_global and z_global set, ref_timestamp non-zero and
 * finite, in-range reference coordinates are required.
 */
std::optional<Origin> originFromLocalPosition(
    const px4_msgs::msg::VehicleLocalPosition & local_position,
    std::string & reason
);

iii_drone_interfaces::msg::LocalFrameOrigin originToMsg(const std::optional<Origin> & origin);
std::optional<Origin> originFromMsg(const iii_drone_interfaces::msg::LocalFrameOrigin & message);

/** "<what> was captured under origin A, the current origin is B" or "" when equal. */
std::string originMismatchReason(
    const std::string & what,
    const iii_drone_interfaces::msg::LocalFrameOrigin & overview_origin,
    const iii_drone_interfaces::msg::LocalFrameOrigin & current_origin
);

/** World (x north, y west, z up) about the origin -> WGS84, PX4 MapProjection::reproject. */
GnssPoint worldToGnss(const Eigen::Vector3d & world, const Origin & origin);

/** WGS84 -> world about the origin, PX4 MapProjection::project. */
Eigen::Vector3d gnssToWorld(const GnssPoint & point, const Origin & origin);

/** GNSS quality at a capture: the receiver (vehicle_gps_position) and the fused estimate. */
struct GnssQuality {
    std::uint8_t fix_type = 0;
    float gnss_eph = 0.0F;
    float gnss_epv = 0.0F;
    float position_eph = 0.0F;
    float position_epv = 0.0F;
    bool dead_reckoning = false;
};

/** Limits a capture must meet; per profile (captureGateForProfile). */
struct CaptureGate {
    bool rtk_fixed_required = true;
    std::uint8_t minimum_fix_type = px4_msgs::msg::SensorGps::FIX_TYPE_RTK_FIXED;
    float maximum_gnss_eph = 0.10F;
    float maximum_gnss_epv = 0.20F;
    float maximum_position_eph = 1.0F;
    float maximum_position_epv = 1.5F;
};

/**
 * The real profile (and any profile not named below) requires an RTK fixed
 * receiver solution. The sim and hil profiles fly PX4 SITL, whose simulated
 * receiver always reports a 3D fix with eph 0.9 m and epv 1.78 m: they require
 * a 3D fix and SITL-sized limits.
 */
CaptureGate captureGateForProfile(const std::string & profile);

/** "" when the quality meets the gate, else an actionable reason. */
std::string captureQualityRejection(const GnssQuality & quality, const CaptureGate & gate);

struct CaptureMetadata {
    std::uint32_t format_version = kFormatVersion;
    std::string profile;
    std::int64_t captured_at_unix_ns = 0;   // UTC
    std::string flight_id;
    std::string source;
    Origin capture_origin;
    GnssQuality quality;
    std::uint32_t item_count = 0;
};

iii_drone_interfaces::msg::OverviewCaptureMetadata metadataToMsg(const CaptureMetadata & metadata);

/** ISO 8601 UTC with milliseconds, e.g. 2026-12-04T10:11:12.345Z. */
std::string formatUtc(std::int64_t unix_ns);

struct StoredLine {
    std::int32_t id = 0;
    bool in_field_of_view = false;
    geometry_msgs::msg::Quaternion orientation;
    GnssPoint position;
    GnssPoint projected_position;
};

struct StoredPowerlineOverview {
    CaptureMetadata metadata;
    GnssPoint plane_point;
    Eigen::Vector3d plane_normal_neu = Eigen::Vector3d::Zero();   // north, east, up
    std::vector<StoredLine> lines;
};

struct StoredPylon {
    std::int32_t id = 0;
    GnssPoint position;   // the aircraft position at capture
    CaptureMetadata metadata;
};

struct StoredPylonOverview {
    std::map<std::int32_t, StoredPylon> pylons;
};

/** A world-frame powerline (lines in frame "world") -> stored form. */
StoredPowerlineOverview powerlineToStored(
    const iii_drone_interfaces::msg::Powerline & world_powerline,
    const Origin & origin,
    const CaptureMetadata & metadata
);

/** Stored form -> world-frame powerline about the origin, lines in frame "world". */
iii_drone_interfaces::msg::Powerline storedToWorldPowerline(
    const StoredPowerlineOverview & stored,
    const Origin & origin,
    const builtin_interfaces::msg::Time & stamp
);

/** Stored pylons -> world-frame pylon overview about the origin, carrying it. */
iii_drone_interfaces::msg::PylonOverview storedToWorldPylons(
    const StoredPylonOverview & stored,
    const Origin & origin,
    const builtin_interfaces::msg::Time & stamp
);

/**
 * The PX4 frame as the overview providers see it: the latest
 * vehicle_local_position (origin, reset counters, fused accuracy) and
 * vehicle_gps_position (receiver fix and accuracy) with their receipt times.
 * Thread safe; samples older than kMaximumPx4SampleAgeS are not current.
 */
class Px4FrameMonitor {
public:
    using Clock = std::chrono::steady_clock;

    /** Returns true when the origin identity (or its validity) changed with this sample. */
    bool onLocalPosition(const px4_msgs::msg::VehicleLocalPosition & message, Clock::time_point received);
    void onGps(const px4_msgs::msg::SensorGps & message, Clock::time_point received);

    /** The current origin, or nullopt with an operator-readable reason. */
    std::optional<Origin> currentOrigin(Clock::time_point now, std::string & reason) const;

    /** The current GNSS quality, or nullopt with the reason (missing or stale samples). */
    std::optional<GnssQuality> currentQuality(Clock::time_point now, std::string & reason) const;

    /** Since when the origin identity and the position reset counters have been unchanged. */
    std::optional<Clock::time_point> frameStableSince() const;

    /** An identity of the local frame: the origin and the xy/z reset counters. */
    struct FrameIdentity {
        std::optional<Origin> origin;
        std::uint8_t xy_reset_counter = 0;
        std::uint8_t z_reset_counter = 0;
        bool sameAs(const FrameIdentity & other) const;
    };
    std::optional<FrameIdentity> frameIdentity() const;

private:
    mutable std::mutex mutex_;
    std::optional<px4_msgs::msg::VehicleLocalPosition> local_position_;
    Clock::time_point local_position_received_{};
    std::optional<px4_msgs::msg::SensorGps> gps_;
    Clock::time_point gps_received_{};
    std::optional<FrameIdentity> frame_;
    Clock::time_point frame_since_{};
};

/** A stored powerline overview has at least this many visible lines. */
inline constexpr std::size_t kMinimumPowerlineOverviewLines = 4;
inline constexpr double kMinimumPowerlineOverviewVerticalSpanM = 2.0;
inline constexpr double kMaximumPowerlineOverviewVerticalSpanM = 12.0;
/** Overview lines lie within this distance (per axis) of the PX4 local origin. */
inline constexpr double kMaximumPowerlineOverviewCoordinateMagnitudeM = 100.0;
/** Pylon endpoints lie within this distance (per axis) of the PX4 local origin. */
inline constexpr double kMaximumPylonCoordinateMagnitudeM = 10000.0;

/** "" when a world-frame overview is plausible, else the reason. */
std::string powerlineGeometryRejection(const iii_drone::adapters::PowerlineAdapter & adapter);

/** "" when projected pylon endpoints are finite and near the origin, else the reason. */
std::string pylonGeometryRejection(const iii_drone_interfaces::msg::PylonOverview & overview);

/*****************************************************************************/
// Persistence
/*****************************************************************************/

/** $CONFIG_BASE_DIR (or ~/.config/iii_drone) /overviews. */
std::filesystem::path overviewRootDirectory();

/**
 * The profile's own overview directory, overviews/<profile>; an empty profile
 * uses overviews/unprofiled. Profiles never read each other's overviews.
 */
std::filesystem::path overviewDirectory(const std::string & profile);

/** The shared pre-v3 location overviews/<file> that is no longer read. */
std::filesystem::path legacyOverviewFile(const std::string & file_name);

/** Where a retired pre-v3 overviews/<stem>.yaml goes: overviews/retired/<stem>.pre-v3.yaml. */
std::filesystem::path retiredLegacyOverviewFile(const std::string & file_name);

/** What retireLegacyOverview found and did. */
struct LegacyOverviewRetirement {
    // A pre-v3 file was at the old location.
    bool found = false;
    std::filesystem::path legacy;
    // Where it was moved (empty when it could not be moved).
    std::filesystem::path retired;
    // Why it could not be moved.
    std::string error;
};

/**
 * Move a pre-v3 overviews/<file> out of the way, to overviews/retired/
 * (retiredLegacyOverviewFile; a numbered name when that exists). It is never
 * deleted; provisioning does the same (deployment/ansible filesystem role).
 */
LegacyOverviewRetirement retireLegacyOverview(const std::string & file_name);

/** "the old pre-v3 overview file at <legacy> (moved to <retired>)". */
std::string describeLegacyOverview(const LegacyOverviewRetirement & retirement);

std::filesystem::path backupPath(const std::filesystem::path & file);

std::string encodePowerlineOverview(const StoredPowerlineOverview & overview);
std::string encodePylonOverview(const StoredPylonOverview & overview);

/**
 * Parse and validate (format, version, profile, required keys, line count,
 * finite and in-range values). nullopt with the reason when invalid.
 */
std::optional<StoredPowerlineOverview> decodePowerlineOverview(
    const std::string & text,
    const std::string & expected_profile,
    std::string & error
);
std::optional<StoredPylonOverview> decodePylonOverview(
    const std::string & text,
    const std::string & expected_profile,
    std::string & error
);

/**
 * Replace the file durably: write a temporary file in the same directory,
 * check the stream, fsync it, keep the current file as <file>.bak, rename the
 * temporary file over the file and fsync the directory. On failure the file
 * and its backup are unchanged and error says why.
 */
bool writeFileDurably(
    const std::filesystem::path & file,
    const std::string & content,
    std::string & error
);

/** Remove the file, its backup and a leftover temporary file; fsync the directory. */
bool removeFileDurably(const std::filesystem::path & file, std::string & error);

template <typename OverviewT>
struct LoadResult {
    std::optional<OverviewT> overview;
    bool from_backup = false;
    bool file_present = false;     // the file or its backup exists
    std::string error;             // why the file (and backup) did not load
};

/** Load the file; if it is missing or invalid, its backup. */
LoadResult<StoredPowerlineOverview> loadPowerlineOverview(
    const std::filesystem::path & file,
    const std::string & expected_profile
);
LoadResult<StoredPylonOverview> loadPylonOverview(
    const std::filesystem::path & file,
    const std::string & expected_profile
);

} // namespace overview_gnss
} // namespace mission
} // namespace iii_drone

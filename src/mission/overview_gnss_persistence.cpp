#include <iii_drone_mission/mission/overview_gnss_persistence.hpp>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>

#include <fcntl.h>
#include <unistd.h>

#include <yaml-cpp/yaml.h>

namespace iii_drone {
namespace mission {
namespace overview_gnss {

namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr const char * kPowerlineFormat = "iii_drone_powerline_overview";
constexpr const char * kPylonFormat = "iii_drone_pylon_overview";
constexpr const char * kIntegrityKey = "integrity_fnv1a64: ";
constexpr double kMinimumAltitudeM = -1000.0;
constexpr double kMaximumAltitudeM = 10000.0;

std::string formatMetres(double value)
{
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(2) << value;
    return stream.str();
}

std::string fixTypeName(std::uint8_t fix_type)
{
    switch (fix_type) {
    case 0:
    case px4_msgs::msg::SensorGps::FIX_TYPE_NONE: return "no fix";
    case px4_msgs::msg::SensorGps::FIX_TYPE_2D: return "2D fix";
    case px4_msgs::msg::SensorGps::FIX_TYPE_3D: return "3D fix";
    case px4_msgs::msg::SensorGps::FIX_TYPE_RTCM_CODE_DIFFERENTIAL: return "DGPS";
    case px4_msgs::msg::SensorGps::FIX_TYPE_RTK_FLOAT: return "RTK float";
    case px4_msgs::msg::SensorGps::FIX_TYPE_RTK_FIXED: return "RTK fixed";
    case px4_msgs::msg::SensorGps::FIX_TYPE_EXTRAPOLATED: return "extrapolated";
    default: return "unknown";
    }
}

bool validLatLon(double latitude_deg, double longitude_deg)
{
    return std::isfinite(latitude_deg)
        && std::isfinite(longitude_deg)
        && std::abs(latitude_deg) <= 90.0
        && std::abs(longitude_deg) <= 180.0;
}

bool validGnssPoint(const GnssPoint & point)
{
    return validLatLon(point.latitude_deg, point.longitude_deg)
        && std::isfinite(point.altitude_m)
        && point.altitude_m >= kMinimumAltitudeM
        && point.altitude_m <= kMaximumAltitudeM;
}

bool validOrigin(const Origin & origin)
{
    return origin.ref_timestamp_us != 0
        && validLatLon(origin.ref_lat_deg, origin.ref_lon_deg)
        && std::isfinite(origin.ref_alt_m);
}

std::uint64_t fnv1a64(const std::string & text)
{
    std::uint64_t hash = 14695981039346656037ULL;
    for (const unsigned char character : text) {
        hash ^= character;
        hash *= 1099511628211ULL;
    }
    return hash;
}

std::string hex64(std::uint64_t value)
{
    std::ostringstream stream;
    stream << std::hex << std::setw(16) << std::setfill('0') << value;
    return stream.str();
}

/** Body plus the integrity trailer over it. */
std::string withIntegrity(const std::string & body_without_newline)
{
    const std::string body = body_without_newline + "\n";
    return body + kIntegrityKey + hex64(fnv1a64(body)) + "\n";
}

/** "" when the trailer matches the text before it. */
std::string integrityError(const std::string & text)
{
    if (text.empty()) {
        return "the file is empty";
    }
    const std::string marker = std::string("\n") + kIntegrityKey;
    const auto position = text.rfind(marker);
    if (position == std::string::npos) {
        return "the file has no integrity trailer (truncated or not written by this version)";
    }
    const std::string body = text.substr(0, position + 1);
    std::string recorded = text.substr(position + marker.size());
    while (!recorded.empty() && (recorded.back() == '\n' || recorded.back() == '\r' || recorded.back() == ' ')) {
        recorded.pop_back();
    }
    if (recorded != hex64(fnv1a64(body))) {
        return "the file content does not match its integrity checksum (torn or corrupted)";
    }
    return "";
}

void emitGnssPoint(YAML::Emitter & out, const GnssPoint & point)
{
    out << YAML::BeginMap;
    out << YAML::Key << "latitude_deg" << YAML::Value << point.latitude_deg;
    out << YAML::Key << "longitude_deg" << YAML::Value << point.longitude_deg;
    out << YAML::Key << "altitude_m" << YAML::Value << point.altitude_m;
    out << YAML::EndMap;
}

GnssPoint gnssPointFromYaml(const YAML::Node & node, const std::string & what)
{
    if (!node || !node.IsMap()) {
        throw std::runtime_error(what + " is missing");
    }
    GnssPoint point;
    point.latitude_deg = node["latitude_deg"].as<double>();
    point.longitude_deg = node["longitude_deg"].as<double>();
    point.altitude_m = node["altitude_m"].as<double>();
    if (!validGnssPoint(point)) {
        throw std::runtime_error(what + " is not a finite, in-range WGS84 position");
    }
    return point;
}

void emitMetadata(YAML::Emitter & out, const CaptureMetadata & metadata)
{
    out << YAML::Key << "profile" << YAML::Value << metadata.profile;
    out << YAML::Key << "captured_at_utc" << YAML::Value << formatUtc(metadata.captured_at_unix_ns);
    out << YAML::Key << "captured_at_unix_ns" << YAML::Value << metadata.captured_at_unix_ns;
    out << YAML::Key << "flight_id" << YAML::Value << metadata.flight_id;
    out << YAML::Key << "source" << YAML::Value << metadata.source;
    out << YAML::Key << "capture_origin" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "ref_timestamp_us" << YAML::Value << static_cast<unsigned long long>(metadata.capture_origin.ref_timestamp_us);
    out << YAML::Key << "ref_lat_deg" << YAML::Value << metadata.capture_origin.ref_lat_deg;
    out << YAML::Key << "ref_lon_deg" << YAML::Value << metadata.capture_origin.ref_lon_deg;
    out << YAML::Key << "ref_alt_m" << YAML::Value << static_cast<double>(metadata.capture_origin.ref_alt_m);
    out << YAML::EndMap;
    out << YAML::Key << "gnss" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "fix_type" << YAML::Value << static_cast<int>(metadata.quality.fix_type);
    out << YAML::Key << "fix" << YAML::Value << fixTypeName(metadata.quality.fix_type);
    out << YAML::Key << "receiver_eph_m" << YAML::Value << static_cast<double>(metadata.quality.gnss_eph);
    out << YAML::Key << "receiver_epv_m" << YAML::Value << static_cast<double>(metadata.quality.gnss_epv);
    out << YAML::Key << "position_eph_m" << YAML::Value << static_cast<double>(metadata.quality.position_eph);
    out << YAML::Key << "position_epv_m" << YAML::Value << static_cast<double>(metadata.quality.position_epv);
    out << YAML::Key << "dead_reckoning" << YAML::Value << metadata.quality.dead_reckoning;
    out << YAML::EndMap;
    out << YAML::Key << "item_count" << YAML::Value << metadata.item_count;
}

CaptureMetadata metadataFromYaml(const YAML::Node & node, const std::string & expected_profile)
{
    CaptureMetadata metadata;
    metadata.format_version = kFormatVersion;
    metadata.profile = node["profile"].as<std::string>();
    if (metadata.profile != expected_profile) {
        throw std::runtime_error(
            "it was captured under profile '" + metadata.profile + "', not '" + expected_profile + "'"
        );
    }
    metadata.captured_at_unix_ns = node["captured_at_unix_ns"].as<std::int64_t>();
    if (metadata.captured_at_unix_ns <= 0) {
        throw std::runtime_error("its capture time is missing");
    }
    metadata.flight_id = node["flight_id"].as<std::string>();
    metadata.source = node["source"].as<std::string>();
    const YAML::Node origin = node["capture_origin"];
    if (!origin || !origin.IsMap()) {
        throw std::runtime_error("its capture origin is missing");
    }
    metadata.capture_origin.ref_timestamp_us = origin["ref_timestamp_us"].as<unsigned long long>();
    metadata.capture_origin.ref_lat_deg = origin["ref_lat_deg"].as<double>();
    metadata.capture_origin.ref_lon_deg = origin["ref_lon_deg"].as<double>();
    metadata.capture_origin.ref_alt_m = static_cast<float>(origin["ref_alt_m"].as<double>());
    if (!validOrigin(metadata.capture_origin)) {
        throw std::runtime_error("its capture origin is invalid");
    }
    const YAML::Node gnss = node["gnss"];
    if (!gnss || !gnss.IsMap()) {
        throw std::runtime_error("its GNSS quality record is missing");
    }
    metadata.quality.fix_type = static_cast<std::uint8_t>(gnss["fix_type"].as<int>());
    metadata.quality.gnss_eph = static_cast<float>(gnss["receiver_eph_m"].as<double>());
    metadata.quality.gnss_epv = static_cast<float>(gnss["receiver_epv_m"].as<double>());
    metadata.quality.position_eph = static_cast<float>(gnss["position_eph_m"].as<double>());
    metadata.quality.position_epv = static_cast<float>(gnss["position_epv_m"].as<double>());
    metadata.quality.dead_reckoning = gnss["dead_reckoning"].as<bool>();
    metadata.item_count = node["item_count"].as<std::uint32_t>();
    return metadata;
}

void checkHeader(const YAML::Node & root, const char * format)
{
    if (!root || !root.IsMap()) {
        throw std::runtime_error("the file is not a YAML map");
    }
    if (!root["format"] || root["format"].as<std::string>() != format) {
        throw std::runtime_error(std::string("the file is not an ") + format + " file");
    }
    if (!root["format_version"] || root["format_version"].as<std::uint32_t>() != kFormatVersion) {
        throw std::runtime_error(
            "unsupported format version (this version reads v" + std::to_string(kFormatVersion) + ")"
        );
    }
}

Eigen::Vector3d worldVector(const geometry_msgs::msg::Point & point)
{
    return Eigen::Vector3d(point.x, point.y, point.z);
}

geometry_msgs::msg::Point pointMsg(const Eigen::Vector3d & point)
{
    geometry_msgs::msg::Point message;
    message.x = point.x();
    message.y = point.y();
    message.z = point.z();
    return message;
}

std::string readFile(const std::filesystem::path & file, std::string & error)
{
    std::ifstream stream(file, std::ios::binary);
    if (!stream) {
        error = "cannot open " + file.string() + ": " + std::strerror(errno);
        return "";
    }
    std::ostringstream content;
    content << stream.rdbuf();
    if (stream.bad()) {
        error = "cannot read " + file.string();
        return "";
    }
    return content.str();
}

bool fsyncDirectory(const std::filesystem::path & directory, std::string & error)
{
    const int fd = ::open(directory.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) {
        error = "cannot open directory " + directory.string() + ": " + std::strerror(errno);
        return false;
    }
    const bool synced = ::fsync(fd) == 0;
    const int sync_errno = errno;
    ::close(fd);
    if (!synced) {
        error = "cannot sync directory " + directory.string() + ": " + std::strerror(sync_errno);
        return false;
    }
    return true;
}

std::filesystem::path temporaryPath(const std::filesystem::path & file)
{
    return file.string() + ".tmp";
}

template <typename OverviewT, typename DecodeT>
LoadResult<OverviewT> loadWithBackup(
    const std::filesystem::path & file,
    const std::string & expected_profile,
    DecodeT decode
)
{
    LoadResult<OverviewT> result;
    std::error_code ignored;
    const bool file_exists = std::filesystem::exists(file, ignored);
    const auto backup = backupPath(file);
    const bool backup_exists = std::filesystem::exists(backup, ignored);
    result.file_present = file_exists || backup_exists;

    std::string primary_error;
    if (file_exists) {
        std::string read_error;
        const std::string text = readFile(file, read_error);
        if (read_error.empty()) {
            auto overview = decode(text, expected_profile, primary_error);
            if (overview.has_value()) {
                result.overview = std::move(overview);
                return result;
            }
        } else {
            primary_error = read_error;
        }
        primary_error = file.string() + ": " + primary_error;
    } else {
        primary_error = file.string() + " is missing";
    }

    if (backup_exists) {
        std::string backup_error;
        std::string read_error;
        const std::string text = readFile(backup, read_error);
        if (read_error.empty()) {
            auto overview = decode(text, expected_profile, backup_error);
            if (overview.has_value()) {
                result.overview = std::move(overview);
                result.from_backup = true;
                result.error = primary_error;
                return result;
            }
        } else {
            backup_error = read_error;
        }
        result.error = primary_error + "; backup " + backup.string() + ": " + backup_error;
        return result;
    }

    result.error = file_exists ? primary_error : "";
    return result;
}

} // namespace

/*****************************************************************************/
// Origin
/*****************************************************************************/

bool Origin::sameAs(const Origin & other) const
{
    return ref_timestamp_us == other.ref_timestamp_us
        && ref_lat_deg == other.ref_lat_deg
        && ref_lon_deg == other.ref_lon_deg
        && ref_alt_m == other.ref_alt_m;
}

std::string Origin::describe() const
{
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(7) << ref_lat_deg << ", " << ref_lon_deg
           << std::setprecision(2) << ", " << ref_alt_m << " m AMSL (set at PX4 time "
           << ref_timestamp_us << " us)";
    return stream.str();
}

std::optional<Origin> originFromLocalPosition(
    const px4_msgs::msg::VehicleLocalPosition & local_position,
    std::string & reason
)
{
    if (!local_position.xy_global || !local_position.z_global || local_position.ref_timestamp == 0) {
        reason = "PX4 has no global origin for its local frame yet (vehicle_local_position xy_global/z_global unset): wait for a GNSS fix";
        return std::nullopt;
    }
    Origin origin;
    origin.ref_timestamp_us = local_position.ref_timestamp;
    origin.ref_lat_deg = local_position.ref_lat;
    origin.ref_lon_deg = local_position.ref_lon;
    origin.ref_alt_m = local_position.ref_alt;
    if (!validOrigin(origin)) {
        reason = "PX4 reports an invalid global origin for its local frame";
        return std::nullopt;
    }
    reason.clear();
    return origin;
}

iii_drone_interfaces::msg::LocalFrameOrigin originToMsg(const std::optional<Origin> & origin)
{
    iii_drone_interfaces::msg::LocalFrameOrigin message;
    if (!origin.has_value()) {
        message.valid = false;
        return message;
    }
    message.valid = true;
    message.ref_timestamp = origin->ref_timestamp_us;
    message.ref_lat = origin->ref_lat_deg;
    message.ref_lon = origin->ref_lon_deg;
    message.ref_alt = origin->ref_alt_m;
    return message;
}

std::optional<Origin> originFromMsg(const iii_drone_interfaces::msg::LocalFrameOrigin & message)
{
    if (!message.valid) {
        return std::nullopt;
    }
    Origin origin;
    origin.ref_timestamp_us = message.ref_timestamp;
    origin.ref_lat_deg = message.ref_lat;
    origin.ref_lon_deg = message.ref_lon;
    origin.ref_alt_m = message.ref_alt;
    if (!validOrigin(origin)) {
        return std::nullopt;
    }
    return origin;
}

std::string originMismatchReason(
    const std::string & what,
    const iii_drone_interfaces::msg::LocalFrameOrigin & overview_origin,
    const iii_drone_interfaces::msg::LocalFrameOrigin & current_origin
)
{
    const auto overview = originFromMsg(overview_origin);
    if (!overview.has_value()) {
        return what + " carries no valid PX4 origin";
    }
    const auto current = originFromMsg(current_origin);
    if (!current.has_value()) {
        return "the current PX4 origin is unavailable, so " + what + " cannot be placed";
    }
    if (!overview->sameAs(*current)) {
        return what + " is in the world frame of PX4 origin " + overview->describe()
            + ", but PX4 now uses origin " + current->describe()
            + " (flight-controller reboot or SET_GPS_GLOBAL_ORIGIN): its coordinates no longer match the aircraft's";
    }
    return "";
}

GnssPoint worldToGnss(const Eigen::Vector3d & world, const Origin & origin)
{
    // PX4 MapProjection::reproject with local x = north, y = east.
    const double x_rad = world.x() / kPx4EarthRadiusM;
    const double y_rad = -world.y() / kPx4EarthRadiusM;
    const double c = std::sqrt(x_rad * x_rad + y_rad * y_rad);
    const double ref_lat = origin.ref_lat_deg * kDegToRad;
    const double ref_lon = origin.ref_lon_deg * kDegToRad;
    const double ref_sin_lat = std::sin(ref_lat);
    const double ref_cos_lat = std::cos(ref_lat);

    GnssPoint point;
    if (std::abs(c) > 0.0) {
        const double sin_c = std::sin(c);
        const double cos_c = std::cos(c);
        const double lat_rad = std::asin(cos_c * ref_sin_lat + (x_rad * sin_c * ref_cos_lat) / c);
        const double lon_rad = ref_lon + std::atan2(
            y_rad * sin_c,
            c * ref_cos_lat * cos_c - x_rad * ref_sin_lat * sin_c
        );
        point.latitude_deg = lat_rad * kRadToDeg;
        point.longitude_deg = lon_rad * kRadToDeg;
    } else {
        point.latitude_deg = origin.ref_lat_deg;
        point.longitude_deg = origin.ref_lon_deg;
    }
    // PX4: local z (down) = -(altitude - ref_alt); world z is up.
    point.altitude_m = world.z() + static_cast<double>(origin.ref_alt_m);
    return point;
}

Eigen::Vector3d gnssToWorld(const GnssPoint & point, const Origin & origin)
{
    // PX4 MapProjection::project.
    const double lat_rad = point.latitude_deg * kDegToRad;
    const double lon_rad = point.longitude_deg * kDegToRad;
    const double ref_lat = origin.ref_lat_deg * kDegToRad;
    const double ref_lon = origin.ref_lon_deg * kDegToRad;
    const double ref_sin_lat = std::sin(ref_lat);
    const double ref_cos_lat = std::cos(ref_lat);
    const double sin_lat = std::sin(lat_rad);
    const double cos_lat = std::cos(lat_rad);
    const double cos_d_lon = std::cos(lon_rad - ref_lon);
    const double arg = std::clamp(ref_sin_lat * sin_lat + ref_cos_lat * cos_lat * cos_d_lon, -1.0, 1.0);
    const double c = std::acos(arg);
    double k = 1.0;
    if (std::abs(c) > 0.0) {
        k = c / std::sin(c);
    }
    const double north = k * (ref_cos_lat * sin_lat - ref_sin_lat * cos_lat * cos_d_lon) * kPx4EarthRadiusM;
    const double east = k * cos_lat * std::sin(lon_rad - ref_lon) * kPx4EarthRadiusM;
    return Eigen::Vector3d(north, -east, point.altitude_m - static_cast<double>(origin.ref_alt_m));
}

/*****************************************************************************/
// Capture quality
/*****************************************************************************/

CaptureGate captureGateForProfile(const std::string & profile)
{
    CaptureGate gate;
    if (profile == "sim" || profile == "hil") {
        gate.rtk_fixed_required = false;
        gate.minimum_fix_type = px4_msgs::msg::SensorGps::FIX_TYPE_3D;
        gate.maximum_gnss_eph = 2.0F;
        gate.maximum_gnss_epv = 3.0F;
        gate.maximum_position_eph = 2.0F;
        gate.maximum_position_epv = 3.0F;
    }
    return gate;
}

std::string captureQualityRejection(const GnssQuality & quality, const CaptureGate & gate)
{
    const std::string receiver =
        "fix_type " + std::to_string(quality.fix_type) + " (" + fixTypeName(quality.fix_type)
        + "), receiver eph " + formatMetres(quality.gnss_eph) + " m, epv " + formatMetres(quality.gnss_epv) + " m";
    if (gate.rtk_fixed_required) {
        if (quality.fix_type != px4_msgs::msg::SensorGps::FIX_TYPE_RTK_FIXED) {
            return "RTK not fixed: " + receiver
                + "; wait for the RTK base survey-in and corrections in QGroundControl until PX4 reports RTK fixed";
        }
    } else if (quality.fix_type < gate.minimum_fix_type
               || quality.fix_type == px4_msgs::msg::SensorGps::FIX_TYPE_EXTRAPOLATED) {
        return "GNSS fix too weak: " + receiver + "; a 3D fix or better is required";
    }
    if (!std::isfinite(quality.gnss_eph) || !std::isfinite(quality.gnss_epv)
        || quality.gnss_eph > gate.maximum_gnss_eph || quality.gnss_epv > gate.maximum_gnss_epv) {
        return "GNSS receiver accuracy too low: " + receiver + " (limits eph "
            + formatMetres(gate.maximum_gnss_eph) + " m, epv " + formatMetres(gate.maximum_gnss_epv)
            + " m)" + (gate.rtk_fixed_required ? "; wait for the RTK corrections to converge" : "");
    }
    if (quality.dead_reckoning) {
        return "PX4 position is dead reckoning (no GNSS aiding): wait until PX4 fuses GNSS again";
    }
    if (!std::isfinite(quality.position_eph) || !std::isfinite(quality.position_epv)
        || quality.position_eph > gate.maximum_position_eph || quality.position_epv > gate.maximum_position_epv) {
        return "PX4 position estimate accuracy too low: eph " + formatMetres(quality.position_eph)
            + " m, epv " + formatMetres(quality.position_epv) + " m (limits eph "
            + formatMetres(gate.maximum_position_eph) + " m, epv " + formatMetres(gate.maximum_position_epv)
            + " m): wait for the estimate to settle";
    }
    return "";
}

/*****************************************************************************/
// Metadata
/*****************************************************************************/

std::string formatUtc(std::int64_t unix_ns)
{
    if (unix_ns <= 0) {
        return "";
    }
    const std::time_t seconds = static_cast<std::time_t>(unix_ns / 1000000000LL);
    const int milliseconds = static_cast<int>((unix_ns % 1000000000LL) / 1000000LL);
    std::tm utc{};
    gmtime_r(&seconds, &utc);
    char buffer[32];
    std::strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%S", &utc);
    std::ostringstream stream;
    stream << buffer << "." << std::setw(3) << std::setfill('0') << milliseconds << "Z";
    return stream.str();
}

iii_drone_interfaces::msg::OverviewCaptureMetadata metadataToMsg(const CaptureMetadata & metadata)
{
    iii_drone_interfaces::msg::OverviewCaptureMetadata message;
    message.format_version = metadata.format_version;
    message.profile = metadata.profile;
    if (metadata.captured_at_unix_ns > 0) {
        message.captured_at.sec = static_cast<int32_t>(metadata.captured_at_unix_ns / 1000000000LL);
        message.captured_at.nanosec = static_cast<uint32_t>(metadata.captured_at_unix_ns % 1000000000LL);
    }
    message.flight_id = metadata.flight_id;
    message.source = metadata.source;
    message.capture_origin = originToMsg(
        metadata.captured_at_unix_ns > 0 ? std::optional<Origin>(metadata.capture_origin) : std::nullopt
    );
    message.gnss_fix_type = metadata.quality.fix_type;
    message.gnss_eph = metadata.quality.gnss_eph;
    message.gnss_epv = metadata.quality.gnss_epv;
    message.position_eph = metadata.quality.position_eph;
    message.position_epv = metadata.quality.position_epv;
    message.dead_reckoning = metadata.quality.dead_reckoning;
    message.item_count = metadata.item_count;
    return message;
}

/*****************************************************************************/
// World <-> stored
/*****************************************************************************/

StoredPowerlineOverview powerlineToStored(
    const iii_drone_interfaces::msg::Powerline & world_powerline,
    const Origin & origin,
    const CaptureMetadata & metadata
)
{
    StoredPowerlineOverview stored;
    stored.metadata = metadata;
    stored.metadata.item_count = static_cast<std::uint32_t>(world_powerline.lines.size());
    stored.plane_point = worldToGnss(worldVector(world_powerline.projection_plane.point), origin);
    // World axes are north, west, up.
    stored.plane_normal_neu = Eigen::Vector3d(
        world_powerline.projection_plane.normal.x,
        -world_powerline.projection_plane.normal.y,
        world_powerline.projection_plane.normal.z
    );
    for (const auto & line : world_powerline.lines) {
        StoredLine stored_line;
        stored_line.id = line.id;
        stored_line.in_field_of_view = line.in_field_of_view;
        stored_line.orientation = line.pose.orientation;
        stored_line.position = worldToGnss(worldVector(line.pose.position), origin);
        stored_line.projected_position = worldToGnss(worldVector(line.projected_position), origin);
        stored.lines.push_back(stored_line);
    }
    return stored;
}

iii_drone_interfaces::msg::Powerline storedToWorldPowerline(
    const StoredPowerlineOverview & stored,
    const Origin & origin,
    const builtin_interfaces::msg::Time & stamp
)
{
    iii_drone_interfaces::msg::Powerline powerline;
    powerline.stamp = stamp;
    powerline.projection_plane.point = pointMsg(gnssToWorld(stored.plane_point, origin));
    powerline.projection_plane.normal.x = stored.plane_normal_neu.x();
    powerline.projection_plane.normal.y = -stored.plane_normal_neu.y();
    powerline.projection_plane.normal.z = stored.plane_normal_neu.z();
    for (const auto & stored_line : stored.lines) {
        iii_drone_interfaces::msg::SingleLine line;
        line.header.stamp = stamp;
        line.header.frame_id = "world";
        line.id = stored_line.id;
        line.in_field_of_view = stored_line.in_field_of_view;
        line.pose.orientation = stored_line.orientation;
        line.pose.position = pointMsg(gnssToWorld(stored_line.position, origin));
        line.projected_position = pointMsg(gnssToWorld(stored_line.projected_position, origin));
        powerline.lines.push_back(line);
    }
    return powerline;
}

iii_drone_interfaces::msg::PylonOverview storedToWorldPylons(
    const StoredPylonOverview & stored,
    const Origin & origin,
    const builtin_interfaces::msg::Time & stamp
)
{
    iii_drone_interfaces::msg::PylonOverview overview;
    overview.stamp = stamp;
    overview.frame_id = "world";
    overview.world_origin = originToMsg(origin);
    for (const auto & [id, stored_pylon] : stored.pylons) {
        const Eigen::Vector3d world = gnssToWorld(stored_pylon.position, origin);
        iii_drone_interfaces::msg::Pylon pylon;
        pylon.id = id;
        pylon.x = world.x();
        pylon.y = world.y();
        overview.pylons.push_back(pylon);
    }
    return overview;
}

/*****************************************************************************/
// PX4 frame monitor
/*****************************************************************************/

bool Px4FrameMonitor::FrameIdentity::sameAs(const FrameIdentity & other) const
{
    if (origin.has_value() != other.origin.has_value()) {
        return false;
    }
    if (origin.has_value() && !origin->sameAs(*other.origin)) {
        return false;
    }
    return xy_reset_counter == other.xy_reset_counter && z_reset_counter == other.z_reset_counter;
}

bool Px4FrameMonitor::onLocalPosition(
    const px4_msgs::msg::VehicleLocalPosition & message,
    Clock::time_point received
)
{
    std::string ignored;
    FrameIdentity identity;
    identity.origin = originFromLocalPosition(message, ignored);
    identity.xy_reset_counter = message.xy_reset_counter;
    identity.z_reset_counter = message.z_reset_counter;

    std::lock_guard<std::mutex> lock(mutex_);
    local_position_ = message;
    local_position_received_ = received;
    bool origin_changed = !frame_.has_value();
    if (frame_.has_value()) {
        const bool same_origin = frame_->origin.has_value() == identity.origin.has_value()
            && (!identity.origin.has_value() || frame_->origin->sameAs(*identity.origin));
        origin_changed = !same_origin;
    }
    if (!frame_.has_value() || !frame_->sameAs(identity)) {
        frame_ = identity;
        frame_since_ = received;
    }
    return origin_changed;
}

void Px4FrameMonitor::onGps(const px4_msgs::msg::SensorGps & message, Clock::time_point received)
{
    std::lock_guard<std::mutex> lock(mutex_);
    gps_ = message;
    gps_received_ = received;
}

std::optional<Origin> Px4FrameMonitor::currentOrigin(Clock::time_point now, std::string & reason) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!local_position_.has_value()) {
        reason = "no PX4 local position (/fmu/out/vehicle_local_position) has been received";
        return std::nullopt;
    }
    const double age_s = std::chrono::duration<double>(now - local_position_received_).count();
    if (age_s > kMaximumPx4SampleAgeS) {
        std::ostringstream stream;
        stream << "the PX4 local position (/fmu/out/vehicle_local_position) is stale ("
               << std::fixed << std::setprecision(1) << age_s << " s old)";
        reason = stream.str();
        return std::nullopt;
    }
    return originFromLocalPosition(*local_position_, reason);
}

std::optional<GnssQuality> Px4FrameMonitor::currentQuality(Clock::time_point now, std::string & reason) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!gps_.has_value()) {
        reason = "no PX4 GNSS receiver sample (/fmu/out/vehicle_gps_position) has been received";
        return std::nullopt;
    }
    const double gps_age_s = std::chrono::duration<double>(now - gps_received_).count();
    if (gps_age_s > kMaximumPx4SampleAgeS) {
        std::ostringstream stream;
        stream << "the PX4 GNSS receiver sample (/fmu/out/vehicle_gps_position) is stale ("
               << std::fixed << std::setprecision(1) << gps_age_s << " s old)";
        reason = stream.str();
        return std::nullopt;
    }
    if (!local_position_.has_value()) {
        reason = "no PX4 local position (/fmu/out/vehicle_local_position) has been received";
        return std::nullopt;
    }
    const double local_age_s = std::chrono::duration<double>(now - local_position_received_).count();
    if (local_age_s > kMaximumPx4SampleAgeS) {
        std::ostringstream stream;
        stream << "the PX4 local position (/fmu/out/vehicle_local_position) is stale ("
               << std::fixed << std::setprecision(1) << local_age_s << " s old)";
        reason = stream.str();
        return std::nullopt;
    }
    GnssQuality quality;
    quality.fix_type = gps_->fix_type;
    quality.gnss_eph = gps_->eph;
    quality.gnss_epv = gps_->epv;
    quality.position_eph = local_position_->eph;
    quality.position_epv = local_position_->epv;
    quality.dead_reckoning = local_position_->dead_reckoning;
    reason.clear();
    return quality;
}

std::optional<Px4FrameMonitor::Clock::time_point> Px4FrameMonitor::frameStableSince() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!frame_.has_value()) {
        return std::nullopt;
    }
    return frame_since_;
}

std::optional<Px4FrameMonitor::FrameIdentity> Px4FrameMonitor::frameIdentity() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return frame_;
}

/*****************************************************************************/
// Plausibility
/*****************************************************************************/

std::string powerlineGeometryRejection(const iii_drone::adapters::PowerlineAdapter & adapter)
{
    const auto visible_lines = adapter.GetVisibleLineAdapters();
    if (visible_lines.size() < kMinimumPowerlineOverviewLines) {
        return "not enough visible lines (" + std::to_string(visible_lines.size()) + ", need "
            + std::to_string(kMinimumPowerlineOverviewLines) + ")";
    }
    const auto & normal = adapter.projection_plane().normal;
    if (!std::isfinite(normal.x()) || !std::isfinite(normal.y()) || !std::isfinite(normal.z())
        || normal.norm() < 0.5) {
        return "invalid projection-plane normal";
    }
    double min_z = std::numeric_limits<double>::infinity();
    double max_z = -std::numeric_limits<double>::infinity();
    for (const auto & line : visible_lines) {
        for (const auto & point : {line.position(), line.projected_position()}) {
            if (!std::isfinite(point.x()) || !std::isfinite(point.y()) || !std::isfinite(point.z())) {
                return "line " + std::to_string(line.id()) + " has a non-finite point";
            }
            const double magnitude = std::max({
                std::abs(static_cast<double>(point.x())),
                std::abs(static_cast<double>(point.y())),
                std::abs(static_cast<double>(point.z()))
            });
            if (magnitude >= kMaximumPowerlineOverviewCoordinateMagnitudeM) {
                return "line " + std::to_string(line.id()) + " lies " + formatMetres(magnitude)
                    + " m from the PX4 local origin (limit "
                    + formatMetres(kMaximumPowerlineOverviewCoordinateMagnitudeM)
                    + " m per axis); PX4 sets the origin where it first had GNSS, so power up the aircraft closer to the line";
            }
        }
        min_z = std::min(min_z, static_cast<double>(line.position().z()));
        max_z = std::max(max_z, static_cast<double>(line.position().z()));
    }
    const double vertical_span = max_z - min_z;
    if (vertical_span < kMinimumPowerlineOverviewVerticalSpanM) {
        return "vertical span too small (" + formatMetres(vertical_span) + " m, need "
            + formatMetres(kMinimumPowerlineOverviewVerticalSpanM) + " m)";
    }
    if (vertical_span > kMaximumPowerlineOverviewVerticalSpanM) {
        return "vertical span too large (" + formatMetres(vertical_span) + " m, limit "
            + formatMetres(kMaximumPowerlineOverviewVerticalSpanM) + " m)";
    }
    return "";
}

std::string pylonGeometryRejection(const iii_drone_interfaces::msg::PylonOverview & overview)
{
    for (const auto & pylon : overview.pylons) {
        if (!std::isfinite(pylon.x) || !std::isfinite(pylon.y)) {
            return "pylon " + std::to_string(pylon.id) + " has a non-finite position";
        }
        const double magnitude = std::max(std::abs(pylon.x), std::abs(pylon.y));
        if (magnitude >= kMaximumPylonCoordinateMagnitudeM) {
            return "pylon " + std::to_string(pylon.id) + " lies " + formatMetres(magnitude)
                + " m from the PX4 local origin (limit " + formatMetres(kMaximumPylonCoordinateMagnitudeM)
                + " m per axis)";
        }
    }
    return "";
}

/*****************************************************************************/
// Encoding
/*****************************************************************************/

std::string encodePowerlineOverview(const StoredPowerlineOverview & overview)
{
    YAML::Emitter out;
    out.SetDoublePrecision(17);
    out.SetFloatPrecision(9);
    out << YAML::BeginMap;
    out << YAML::Key << "format" << YAML::Value << kPowerlineFormat;
    out << YAML::Key << "format_version" << YAML::Value << kFormatVersion;
    out << YAML::Key << "stored_frame_id" << YAML::Value << "gnss_wgs84_amsl";
    emitMetadata(out, overview.metadata);
    out << YAML::Key << "projection_plane" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "point" << YAML::Value;
    emitGnssPoint(out, overview.plane_point);
    out << YAML::Key << "normal" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "north" << YAML::Value << overview.plane_normal_neu.x();
    out << YAML::Key << "east" << YAML::Value << overview.plane_normal_neu.y();
    out << YAML::Key << "up" << YAML::Value << overview.plane_normal_neu.z();
    out << YAML::EndMap;
    out << YAML::EndMap;
    out << YAML::Key << "line_count" << YAML::Value << overview.lines.size();
    out << YAML::Key << "lines" << YAML::Value << YAML::BeginSeq;
    for (const auto & line : overview.lines) {
        out << YAML::BeginMap;
        out << YAML::Key << "id" << YAML::Value << line.id;
        out << YAML::Key << "in_field_of_view" << YAML::Value << line.in_field_of_view;
        out << YAML::Key << "orientation" << YAML::Value << YAML::BeginMap;
        out << YAML::Key << "w" << YAML::Value << line.orientation.w;
        out << YAML::Key << "x" << YAML::Value << line.orientation.x;
        out << YAML::Key << "y" << YAML::Value << line.orientation.y;
        out << YAML::Key << "z" << YAML::Value << line.orientation.z;
        out << YAML::EndMap;
        out << YAML::Key << "position" << YAML::Value;
        emitGnssPoint(out, line.position);
        out << YAML::Key << "projected_position" << YAML::Value;
        emitGnssPoint(out, line.projected_position);
        out << YAML::EndMap;
    }
    out << YAML::EndSeq;
    out << YAML::EndMap;
    return withIntegrity(out.c_str());
}

std::string encodePylonOverview(const StoredPylonOverview & overview)
{
    YAML::Emitter out;
    out.SetDoublePrecision(17);
    out.SetFloatPrecision(9);
    out << YAML::BeginMap;
    out << YAML::Key << "format" << YAML::Value << kPylonFormat;
    out << YAML::Key << "format_version" << YAML::Value << kFormatVersion;
    out << YAML::Key << "stored_frame_id" << YAML::Value << "gnss_wgs84_amsl";
    out << YAML::Key << "pylon_count" << YAML::Value << overview.pylons.size();
    out << YAML::Key << "pylons" << YAML::Value << YAML::BeginSeq;
    for (const auto & [id, pylon] : overview.pylons) {
        out << YAML::BeginMap;
        out << YAML::Key << "id" << YAML::Value << id;
        out << YAML::Key << "position" << YAML::Value;
        emitGnssPoint(out, pylon.position);
        emitMetadata(out, pylon.metadata);
        out << YAML::EndMap;
    }
    out << YAML::EndSeq;
    out << YAML::EndMap;
    return withIntegrity(out.c_str());
}

std::optional<StoredPowerlineOverview> decodePowerlineOverview(
    const std::string & text,
    const std::string & expected_profile,
    std::string & error
)
{
    error = integrityError(text);
    if (!error.empty()) {
        return std::nullopt;
    }
    try {
        const YAML::Node root = YAML::Load(text);
        checkHeader(root, kPowerlineFormat);
        StoredPowerlineOverview overview;
        overview.metadata = metadataFromYaml(root, expected_profile);
        const YAML::Node plane = root["projection_plane"];
        if (!plane || !plane.IsMap()) {
            throw std::runtime_error("the projection plane is missing");
        }
        overview.plane_point = gnssPointFromYaml(plane["point"], "the projection-plane point");
        overview.plane_normal_neu = Eigen::Vector3d(
            plane["normal"]["north"].as<double>(),
            plane["normal"]["east"].as<double>(),
            plane["normal"]["up"].as<double>()
        );
        if (!overview.plane_normal_neu.allFinite() || overview.plane_normal_neu.norm() < 0.5) {
            throw std::runtime_error("the projection-plane normal is invalid");
        }
        const YAML::Node lines = root["lines"];
        if (!lines || !lines.IsSequence()) {
            throw std::runtime_error("the line list is missing");
        }
        const auto line_count = root["line_count"].as<std::size_t>();
        if (line_count != lines.size() || line_count != overview.metadata.item_count) {
            throw std::runtime_error(
                "the line list has " + std::to_string(lines.size()) + " lines, the header says "
                + std::to_string(line_count)
            );
        }
        if (line_count == 0) {
            throw std::runtime_error("the overview has no lines");
        }
        std::set<std::int32_t> ids;
        for (const auto & item : lines) {
            StoredLine line;
            line.id = item["id"].as<std::int32_t>();
            if (!ids.insert(line.id).second) {
                throw std::runtime_error("line id " + std::to_string(line.id) + " appears twice");
            }
            line.in_field_of_view = item["in_field_of_view"].as<bool>();
            line.orientation.w = item["orientation"]["w"].as<double>();
            line.orientation.x = item["orientation"]["x"].as<double>();
            line.orientation.y = item["orientation"]["y"].as<double>();
            line.orientation.z = item["orientation"]["z"].as<double>();
            const double norm = std::sqrt(
                line.orientation.w * line.orientation.w + line.orientation.x * line.orientation.x
                + line.orientation.y * line.orientation.y + line.orientation.z * line.orientation.z
            );
            if (!std::isfinite(norm) || std::abs(norm - 1.0) > 0.01) {
                throw std::runtime_error("line " + std::to_string(line.id) + " has an invalid orientation");
            }
            line.position = gnssPointFromYaml(item["position"], "line " + std::to_string(line.id) + " position");
            line.projected_position = gnssPointFromYaml(
                item["projected_position"],
                "line " + std::to_string(line.id) + " projected position"
            );
            overview.lines.push_back(line);
        }
        error.clear();
        return overview;
    } catch (const std::exception & exception) {
        error = std::string("invalid powerline overview: ") + exception.what();
        return std::nullopt;
    }
}

std::optional<StoredPylonOverview> decodePylonOverview(
    const std::string & text,
    const std::string & expected_profile,
    std::string & error
)
{
    error = integrityError(text);
    if (!error.empty()) {
        return std::nullopt;
    }
    try {
        const YAML::Node root = YAML::Load(text);
        checkHeader(root, kPylonFormat);
        const YAML::Node pylons = root["pylons"];
        if (!pylons || !pylons.IsSequence()) {
            throw std::runtime_error("the pylon list is missing");
        }
        const auto pylon_count = root["pylon_count"].as<std::size_t>();
        if (pylon_count != pylons.size()) {
            throw std::runtime_error(
                "the pylon list has " + std::to_string(pylons.size()) + " endpoints, the header says "
                + std::to_string(pylon_count)
            );
        }
        if (pylon_count > 2) {
            throw std::runtime_error("more than two pylon endpoints are stored");
        }
        StoredPylonOverview overview;
        for (const auto & item : pylons) {
            StoredPylon pylon;
            pylon.id = item["id"].as<std::int32_t>();
            if (pylon.id != 1 && pylon.id != 2) {
                throw std::runtime_error("pylon id " + std::to_string(pylon.id) + " is not slot 1 or 2");
            }
            if (overview.pylons.count(pylon.id) > 0) {
                throw std::runtime_error("pylon slot " + std::to_string(pylon.id) + " appears twice");
            }
            pylon.position = gnssPointFromYaml(item["position"], "pylon " + std::to_string(pylon.id) + " position");
            pylon.metadata = metadataFromYaml(item, expected_profile);
            overview.pylons[pylon.id] = pylon;
        }
        if (overview.pylons.size() == 2) {
            // Plausibility: the two endpoints are distinct places on one span.
            const Origin about_first{
                1,
                overview.pylons.at(1).position.latitude_deg,
                overview.pylons.at(1).position.longitude_deg,
                static_cast<float>(overview.pylons.at(1).position.altitude_m)
            };
            const Eigen::Vector3d second = gnssToWorld(overview.pylons.at(2).position, about_first);
            const double span = std::hypot(second.x(), second.y());
            if (span < 1.0 || span > 2000.0) {
                throw std::runtime_error(
                    "the two pylon endpoints are " + formatMetres(span) + " m apart (plausible: 1 to 2000 m)"
                );
            }
        }
        error.clear();
        return overview;
    } catch (const std::exception & exception) {
        error = std::string("invalid pylon overview: ") + exception.what();
        return std::nullopt;
    }
}

/*****************************************************************************/
// Files
/*****************************************************************************/

std::filesystem::path overviewRootDirectory()
{
    if (const char * config_base = std::getenv("CONFIG_BASE_DIR"); config_base != nullptr && std::string(config_base) != "") {
        return std::filesystem::path(config_base) / "overviews";
    }
    if (const char * home = std::getenv("HOME"); home != nullptr && std::string(home) != "") {
        return std::filesystem::path(home) / ".config" / "iii_drone" / "overviews";
    }
    return std::filesystem::path("/tmp/iii_drone/config/overviews");
}

std::filesystem::path overviewDirectory(const std::string & profile)
{
    std::string directory = profile.empty() ? std::string("unprofiled") : profile;
    for (char & character : directory) {
        const bool safe = std::isalnum(static_cast<unsigned char>(character)) || character == '_' || character == '-';
        if (!safe) {
            character = '_';
        }
    }
    return overviewRootDirectory() / directory;
}

std::filesystem::path legacyOverviewFile(const std::string & file_name)
{
    return overviewRootDirectory() / file_name;
}

std::filesystem::path retiredLegacyOverviewFile(const std::string & file_name)
{
    const std::filesystem::path name(file_name);
    return overviewRootDirectory() / "retired" / (name.stem().string() + ".pre-v3.yaml");
}

LegacyOverviewRetirement retireLegacyOverview(const std::string & file_name)
{
    LegacyOverviewRetirement result;
    result.legacy = legacyOverviewFile(file_name);
    std::error_code error;
    if (!std::filesystem::is_regular_file(result.legacy, error)) {
        return result;
    }
    result.found = true;
    auto target = retiredLegacyOverviewFile(file_name);
    std::filesystem::create_directories(target.parent_path(), error);
    if (error) {
        result.error = "cannot create " + target.parent_path().string() + ": " + error.message();
        return result;
    }
    // Never overwrite an earlier retired copy.
    for (int index = 1; std::filesystem::exists(target, error) && index < 100; ++index) {
        target = target.parent_path() /
            (std::filesystem::path(file_name).stem().string() + ".pre-v3." + std::to_string(index) + ".yaml");
    }
    std::filesystem::rename(result.legacy, target, error);
    if (error) {
        result.error = "cannot move it to " + target.string() + ": " + error.message();
        return result;
    }
    result.retired = target;
    return result;
}

std::string describeLegacyOverview(const LegacyOverviewRetirement & retirement)
{
    std::string text = "the old pre-v3 overview file at " + retirement.legacy.string();
    if (!retirement.retired.empty()) {
        text += " (moved to " + retirement.retired.string() + ")";
    } else if (!retirement.error.empty()) {
        text += " (" + retirement.error + ")";
    }
    return text;
}

std::filesystem::path backupPath(const std::filesystem::path & file)
{
    return file.string() + ".bak";
}

bool writeFileDurably(
    const std::filesystem::path & file,
    const std::string & content,
    std::string & error
)
{
    const auto directory = file.parent_path().empty() ? std::filesystem::path(".") : file.parent_path();
    std::error_code directory_error;
    std::filesystem::create_directories(directory, directory_error);
    if (directory_error) {
        error = "cannot create " + directory.string() + ": " + directory_error.message();
        return false;
    }

    const auto temporary = temporaryPath(file);
    const int fd = ::open(temporary.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        error = "cannot create " + temporary.string() + ": " + std::strerror(errno);
        return false;
    }
    std::size_t written = 0;
    while (written < content.size()) {
        const ssize_t result = ::write(fd, content.data() + written, content.size() - written);
        if (result < 0) {
            if (errno == EINTR) {
                continue;
            }
            error = "cannot write " + temporary.string() + ": " + std::strerror(errno);
            ::close(fd);
            ::unlink(temporary.c_str());
            return false;
        }
        written += static_cast<std::size_t>(result);
    }
    if (::fsync(fd) != 0) {
        error = "cannot sync " + temporary.string() + ": " + std::strerror(errno);
        ::close(fd);
        ::unlink(temporary.c_str());
        return false;
    }
    if (::close(fd) != 0) {
        error = "cannot close " + temporary.string() + ": " + std::strerror(errno);
        ::unlink(temporary.c_str());
        return false;
    }

    std::error_code exists_error;
    const bool had_file = std::filesystem::exists(file, exists_error);
    const auto backup = backupPath(file);
    if (had_file && ::rename(file.c_str(), backup.c_str()) != 0) {
        error = "cannot keep the previous file as " + backup.string() + ": " + std::strerror(errno);
        ::unlink(temporary.c_str());
        return false;
    }
    if (::rename(temporary.c_str(), file.c_str()) != 0) {
        error = "cannot replace " + file.string() + ": " + std::strerror(errno);
        if (had_file) {
            ::rename(backup.c_str(), file.c_str());
        }
        ::unlink(temporary.c_str());
        return false;
    }
    return fsyncDirectory(directory, error);
}

bool removeFileDurably(const std::filesystem::path & file, std::string & error)
{
    const auto directory = file.parent_path().empty() ? std::filesystem::path(".") : file.parent_path();
    for (const auto & path : {file, backupPath(file), temporaryPath(file)}) {
        if (::unlink(path.c_str()) != 0 && errno != ENOENT) {
            error = "cannot remove " + path.string() + ": " + std::strerror(errno);
            return false;
        }
    }
    std::error_code exists_error;
    if (!std::filesystem::exists(directory, exists_error)) {
        return true;
    }
    return fsyncDirectory(directory, error);
}

LoadResult<StoredPowerlineOverview> loadPowerlineOverview(
    const std::filesystem::path & file,
    const std::string & expected_profile
)
{
    return loadWithBackup<StoredPowerlineOverview>(file, expected_profile, decodePowerlineOverview);
}

LoadResult<StoredPylonOverview> loadPylonOverview(
    const std::filesystem::path & file,
    const std::string & expected_profile
)
{
    return loadWithBackup<StoredPylonOverview>(file, expected_profile, decodePylonOverview);
}

} // namespace overview_gnss
} // namespace mission
} // namespace iii_drone

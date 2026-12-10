#include <iii_drone_mission/behavior/overview_origin_guard.hpp>

#include <iii_drone_mission/mission/overview_gnss_persistence.hpp>

#include <iomanip>
#include <sstream>

namespace iii_drone {
namespace behavior {

std::shared_ptr<WorldOriginCache> MakeWorldOriginCache(rclcpp::Node & node)
{
    return std::make_shared<WorldOriginCache>(
        node,
        kWorldOriginTopic,
        rclcpp::QoS(1).reliable().transient_local()
    );
}

std::string OverviewOriginRejection(
    const std::optional<iii_drone_interfaces::msg::LocalFrameOrigin> & powerline_origin,
    const std::optional<iii_drone_interfaces::msg::PylonOverview> & pylon_overview,
    const std::optional<WorldOriginCache::Sample> & current_origin,
    const rclcpp::Time & now
)
{
    namespace overview_gnss = iii_drone::mission::overview_gnss;

    if (!current_origin.has_value()) {
        return "the current PX4 origin is unknown (no " + std::string(kWorldOriginTopic)
            + " sample): the overview cannot be checked against it";
    }
    const double age_s = (now - current_origin->receive_time).seconds();
    if (age_s > kWorldOriginMaxAgeS) {
        std::ostringstream stream;
        stream << "the current PX4 origin sample is stale (" << std::fixed << std::setprecision(1)
               << age_s << " s old): the overview cannot be checked against it";
        return stream.str();
    }
    if (!current_origin->message.valid) {
        return "PX4 has no valid origin now: the overview cannot be placed";
    }
    if (!powerline_origin.has_value()) {
        return "the powerline overview's PX4 origin was not provided (stored_powerline_origin is not wired)";
    }
    std::string reason = overview_gnss::originMismatchReason(
        "the stored powerline overview",
        *powerline_origin,
        current_origin->message
    );
    if (!reason.empty()) {
        return reason;
    }
    if (pylon_overview.has_value()) {
        if (pylon_overview->frame_id != "world") {
            return "the stored pylon overview is in frame '" + pylon_overview->frame_id + "', not world";
        }
        reason = overview_gnss::originMismatchReason(
            "the stored pylon overview",
            pylon_overview->world_origin,
            current_origin->message
        );
        if (!reason.empty()) {
            return reason;
        }
    }
    return "";
}

} // namespace behavior
} // namespace iii_drone

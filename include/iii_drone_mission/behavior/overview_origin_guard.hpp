#pragma once

/*
 * Use-time check of stored overviews against the current PX4 EKF origin.
 *
 * The overview providers project the stored (WGS84) overviews into the world
 * frame of the PX4 origin at the moment of each Get, and return that origin
 * with them. A behavior node that uses those world coordinates later checks
 * that PX4 still uses the same origin; after a flight-controller reboot or
 * SET_GPS_GLOBAL_ORIGIN the coordinates no longer describe the same places,
 * and the node fails (the mission then ends in Hold) with the reason.
 */

#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <iii_drone_interfaces/msg/local_frame_origin.hpp>
#include <iii_drone_interfaces/msg/pylon_overview.hpp>

#include <iii_drone_mission/behavior/latest_message_subscription.hpp>

namespace iii_drone {
namespace behavior {

    using WorldOriginCache = LatestMessageSubscription<iii_drone_interfaces::msg::LocalFrameOrigin>;

    /** Published by the powerline overview provider on change and at 1 Hz. */
    inline constexpr char kWorldOriginTopic[] = "/mission/powerline_overview_provider/world_origin";

    /** A current-origin sample older than this is not current. */
    inline constexpr double kWorldOriginMaxAgeS = 3.0;

    std::shared_ptr<WorldOriginCache> MakeWorldOriginCache(rclcpp::Node & node);

    /**
     * "" when the overview data may be used now, else the reason:
     *  - the powerline overview's origin (required) and the pylon overview's
     *    (when given) equal the current origin;
     *  - the pylon overview is in frame "world";
     *  - a current origin sample exists, is valid and is at most
     *    kWorldOriginMaxAgeS old at `now`.
     */
    std::string OverviewOriginRejection(
        const std::optional<iii_drone_interfaces::msg::LocalFrameOrigin> & powerline_origin,
        const std::optional<iii_drone_interfaces::msg::PylonOverview> & pylon_overview,
        const std::optional<WorldOriginCache::Sample> & current_origin,
        const rclcpp::Time & now
    );

} // namespace behavior
} // namespace iii_drone

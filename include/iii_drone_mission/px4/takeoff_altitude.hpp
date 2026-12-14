#pragma once

#include <algorithm>
#include <cmath>

namespace iii_drone::px4 {

/**
 * The altitude above mean sea level a mission take-off climbs to: the take-off
 * altitude above the point the vehicle takes off from.
 *
 * The take-off point is normally the ground estimate. Core does not learn a
 * rest after a flight far above the ground estimate as ground (a PX4 Land onto
 * a conductor, a pylon or a structure; GroundAltitudeEstimator), so the
 * vehicle can rest above the estimate; the climb then counts from where it
 * rests, never from the lower ground, which could put the take-off target at
 * or below the vehicle. A vehicle resting at or below the estimate climbs
 * from the estimate, as before.
 *
 * @param ground_altitude_amsl The ground estimate above mean sea level [m].
 * @param ground_altitude_local The ground estimate in the local frame, z up [m].
 * @param vehicle_altitude_local The vehicle's local z, up [m]; NaN when unknown.
 * @param takeoff_altitude The take-off altitude above the take-off point [m].
 */
inline double TakeoffAltitudeAmsl(
    double ground_altitude_amsl,
    double ground_altitude_local,
    double vehicle_altitude_local,
    double takeoff_altitude
) {
    const double rest_above_ground =
        std::isfinite(vehicle_altitude_local) && std::isfinite(ground_altitude_local)
            ? std::max(0.0, vehicle_altitude_local - ground_altitude_local)
            : 0.0;
    return ground_altitude_amsl + rest_above_ground + takeoff_altitude;
}

}  // namespace iii_drone::px4

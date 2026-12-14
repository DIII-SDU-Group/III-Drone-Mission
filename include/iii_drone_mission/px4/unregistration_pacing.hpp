#pragma once

#include <chrono>
#include <thread>

namespace iii_drone::px4 {

/**
 * Spacing between two PX4 unregistrations (modes, mode executor, arming
 * checks) of the same stop.
 *
 * PX4's unregister_ext_component has a uORB queue of one: unregistration
 * requests that reach the commander within one of its updates overwrite each
 * other, and the lost components keep their mode and arming-check slots until
 * PX4 times them out as unresponsive. A burst at a mission switch filled the
 * slots (PX4 has 8 external modes and 8 arming checks): the next mission's
 * last registrations, III Mission and the PX4 log download arming check,
 * failed ("No free slots for modes").
 */
inline constexpr std::chrono::milliseconds kPx4UnregistrationSpacing{150};

inline void PaceUnregistration() {
    std::this_thread::sleep_for(kPx4UnregistrationSpacing);
}

}  // namespace iii_drone::px4

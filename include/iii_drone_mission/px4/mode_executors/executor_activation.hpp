#pragma once

#include <string>
#include <vector>

#include <px4_ros2/components/mode_executor.hpp>

#include <iii_drone_mission/mission/capabilities.hpp>
#include <iii_drone_mission/mission/mission_specification.hpp>

namespace iii_drone::px4 {

/**
 * A mission arms the vehicle only where its specification lets a mode run
 * disarmed (allow_activate_when_disarmed).
 *
 * px4_ros2 keeps an ActivateOnlyWhenArmed executor in charge only while the
 * vehicle is armed: selecting the owned mode while disarmed leaves the
 * executor inactive (it activates once something else arms the vehicle), and
 * a disarm deactivates it. A mission none of whose modes may run disarmed
 * registers that way. A mission with a mode that runs disarmed, such as
 * charging on the cable between disarm and re-arm, needs ActivateAlways to
 * stay in charge through that mode; onActivate then decides with
 * DecideActivationArming() whether it may arm.
 */
inline px4_ros2::ModeExecutorBase::Settings::Activation ExecutorActivation(
    const std::vector<iii_drone::mission::mission_specification_entry_t> & entries
) {
    for (const auto & entry : entries) {
        if (entry.allow_activate_when_disarmed) {
            return px4_ros2::ModeExecutorBase::Settings::Activation::ActivateAlways;
        }
    }
    return px4_ros2::ModeExecutorBase::Settings::Activation::ActivateOnlyWhenArmed;
}

/// What the mode executor does with the vehicle's arming state on activation.
enum class ActivationArming {
    ScheduleOwnedMode,  ///< Armed: schedule the owned mode.
    ArmFirst,           ///< Disarmed, and the owned mode may run disarmed: arm, then schedule it.
    Refuse,             ///< Disarmed, and the owned mode may not run disarmed: never arm.
};

/**
 * Perception runs only while a mission or the operator needs it. A mission
 * that does not declare the perception capability stops the PL mapper when it
 * starts: a mapper an operator left running (a look at the lines, a stored
 * overview) would otherwise run through the whole mission, costing CPU and
 * publishing lines nothing in the mission uses (F6 on 2026-12-08). A
 * perception mission starts the mapper itself (PLMapperCommand start).
 */
inline bool MissionStartStopsPlMapper(const std::vector<std::string> & required_capabilities) {
    for (const auto & capability : required_capabilities) {
        if (capability == iii_drone::mission::kCapabilityPerception) {
            return false;
        }
    }
    return true;
}

inline ActivationArming DecideActivationArming(bool armed, bool owned_mode_allows_activation_when_disarmed) {
    if (armed) {
        return ActivationArming::ScheduleOwnedMode;
    }
    return owned_mode_allows_activation_when_disarmed ? ActivationArming::ArmFirst : ActivationArming::Refuse;
}

/**
 * Whether the mode executor must activate itself on this vehicle status.
 *
 * px4_ros2 keeps an ActivateAlways executor in charge through the landing and
 * disarm that end a run (the executor scheduled the mission-done mode itself,
 * so PX4 never released it), and re-activates an executor whose owned mode is
 * selected again only while armed. A second ground start of the same mission
 * (field-cycle, field-mode-loop) would select the owned mode and nothing would
 * run. True when the owned mode was just selected again while px4_ros2 already
 * had the executor in charge, its run is over and the vehicle is disarmed; the
 * first activation (the executor not in charge before) stays px4_ros2's.
 */
inline bool ReactivateOnOwnedModeReselection(
    bool owned_mode_selected,
    bool owned_mode_selected_before,
    bool in_charge_before,
    bool run_active,
    bool armed
) {
    return owned_mode_selected && !owned_mode_selected_before && in_charge_before && !run_active && !armed;
}

}  // namespace iii_drone::px4

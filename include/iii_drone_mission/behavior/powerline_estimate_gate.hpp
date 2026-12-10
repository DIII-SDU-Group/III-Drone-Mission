#pragma once

#include <cstdint>
#include <string>

#include <iii_drone_interfaces/msg/powerline.hpp>

namespace iii_drone {
namespace behavior {

    /**
     * @brief Whether a Powerline message holds lines the PL mapper did not
     * measure: Paused (predicted from the odometry), Frozen (held relative to
     * the drone) or stopped. Detection, target selection and the overview
     * capture refuse such lines; an unstated estimate (other publishers,
     * recordings before the field) is taken as it comes.
     */
    inline bool IsHeldPowerlineEstimate(uint8_t estimate) {
        using Msg = iii_drone_interfaces::msg::Powerline;
        return estimate == Msg::ESTIMATE_PREDICTED
            || estimate == Msg::ESTIMATE_FROZEN
            || estimate == Msg::ESTIMATE_NONE;
    }

    inline std::string PowerlineEstimateLabel(uint8_t estimate) {
        using Msg = iii_drone_interfaces::msg::Powerline;
        switch (estimate) {
            case Msg::ESTIMATE_MEASURED: return "measured";
            case Msg::ESTIMATE_PREDICTED: return "predicted (mapper paused or radar silent)";
            case Msg::ESTIMATE_FROZEN: return "frozen (held relative to the drone)";
            case Msg::ESTIMATE_NONE: return "none (mapper stopped)";
            case Msg::ESTIMATE_UNSPECIFIED: return "unspecified";
            default: return "unknown (" + std::to_string(static_cast<int>(estimate)) + ")";
        }
    }

} // namespace behavior
} // namespace iii_drone

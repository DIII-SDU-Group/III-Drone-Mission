#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <optional>
#include <string>

#include <iii_drone_interfaces/msg/maneuver_reason_code.hpp>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone::mission {

/**
 * @brief Why a Custom Operation did not succeed: the stable code
 * (ManeuverReasonCode) its result carries in error_code, the operator-readable
 * message in error, and whether Core refused the underlying goal at admission.
 * Clients decide on the code, never on the message's wording.
 */
struct OperationFailure {
    std::string code;
    std::string message;
    bool goal_refused = false;
};

/** A ManeuverGoalRejection the Custom Operation received for its request. */
struct PublishedManeuverRejection {
    std::string reason;
    std::string code;
    bool admission = false;
};

/**
 * @brief The failure of an accepted underlying maneuver. The action result's
 * own code and message decide; a head without them (empty code) falls back
 * to the failure published on goal_rejections, then to MANEUVER_FAILED.
 */
inline OperationFailure FailedManeuver(
    const std::string & result_code,
    const std::string & result_reason,
    const std::optional<PublishedManeuverRejection> & published
) {
    using Code = iii_drone_interfaces::msg::ManeuverReasonCode;
    OperationFailure failure;
    std::string reason;
    if (!result_code.empty()) {
        failure.code = result_code;
        reason = !result_reason.empty() ? result_reason : (published ? published->reason : std::string());
    } else if (published) {
        failure.code = published->code.empty() ? Code::MANEUVER_FAILED : published->code;
        reason = published->reason;
    } else {
        failure.code = Code::MANEUVER_FAILED;
    }
    failure.message = reason.empty() ? std::string("underlying maneuver action failed")
                                     : "underlying maneuver action failed: " + reason;
    return failure;
}

/**
 * @brief Core refused the underlying goal at admission. The refusal's code
 * from goal_rejections decides (GOAL_REFUSED when none arrived in time).
 */
inline OperationFailure RefusedManeuver(
    const std::string & operation,
    const std::optional<PublishedManeuverRejection> & published
) {
    using Code = iii_drone_interfaces::msg::ManeuverReasonCode;
    OperationFailure failure;
    failure.goal_refused = true;
    failure.code = published && !published->code.empty() ? published->code : Code::GOAL_REFUSED;
    failure.message = operation + " rejected: " +
        (published && !published->reason.empty() ? published->reason
                                                 : std::string("the maneuver controller refused the goal"));
    return failure;
}

}  // namespace iii_drone::mission

#pragma once

#include <chrono>
#include <mutex>
#include <optional>
#include <string>

namespace iii_drone {
namespace mission {

/**
 * @brief The camera's cable-direction availability in this process, and the
 * mission's explicit hold on it.
 *
 * The mission executor feeds Report() from
 * /perception/pl_dir_computer/camera_direction_status ("available" or
 * "unavailable: <reason>"). GetGripperAlignmentYaw refuses to take a cable
 * yaw while a fresh report says unavailable and records the hold
 * (NoteHold()); the mission status reports a current hold as a degraded
 * reason, so the operator sees "camera direction unavailable" instead of a
 * mission that silently waits.
 */
class CameraDirectionState {
public:
    using Clock = std::chrono::steady_clock;

    static CameraDirectionState & Process() {
        static CameraDirectionState instance;
        return instance;
    }

    void Report(const std::string & status, Clock::time_point at = Clock::now()) {
        std::lock_guard<std::mutex> lock(mutex_);
        available_ = status.rfind("unavailable", 0) != 0;
        reason_ = available_ ? std::string() : status;
        reported_at_ = at;
    }

    void Clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        reported_at_.reset();
        hold_at_.reset();
        available_ = true;
        reason_.clear();
        hold_reason_.clear();
    }

    /** The reason, when a report at most max_age old says unavailable. */
    std::optional<std::string> Unavailable(
        Clock::time_point now = Clock::now(),
        Clock::duration max_age = std::chrono::seconds(3)) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!reported_at_ || available_ || now - *reported_at_ > max_age) {
            return std::nullopt;
        }
        return reason_;
    }

    /** The mission holds instead of taking a cable yaw. */
    void NoteHold(const std::string & reason, Clock::time_point at = Clock::now()) {
        std::lock_guard<std::mutex> lock(mutex_);
        hold_reason_ = reason;
        hold_at_ = at;
    }

    /** The hold reason while the last hold is at most max_age old. */
    std::optional<std::string> CurrentHold(
        Clock::time_point now = Clock::now(),
        Clock::duration max_age = std::chrono::seconds(5)) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!hold_at_ || now - *hold_at_ > max_age) {
            return std::nullopt;
        }
        return hold_reason_;
    }

private:
    mutable std::mutex mutex_;
    std::optional<Clock::time_point> reported_at_;
    bool available_ = true;
    std::string reason_;
    std::optional<Clock::time_point> hold_at_;
    std::string hold_reason_;
};

}  // namespace mission
}  // namespace iii_drone

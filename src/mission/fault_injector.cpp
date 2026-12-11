#include <iii_drone_mission/mission/fault_injector.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace iii_drone {
namespace mission {

namespace {

const std::vector<std::pair<FaultKind, const char *>> & KindNames()
{
    static const std::vector<std::pair<FaultKind, const char *>> names = {
        {FaultKind::BatteryVoltageLow, "battery_voltage_low"},
        {FaultKind::BatteryVoltageMissing, "battery_voltage_missing"},
        {FaultKind::ChargerStatusMissing, "charger_status_missing"},
        {FaultKind::PowerlineNotDetected, "powerline_not_detected"},
        {FaultKind::CableYawUnsettled, "cable_yaw_unsettled"},
        {FaultKind::CableLandingAborted, "cable_landing_aborted"},
        {FaultKind::GripperNotClosed, "gripper_not_closed"},
        {FaultKind::CableTakeoffRejected, "cable_takeoff_rejected"},
        {FaultKind::CurrentStateUnavailable, "current_state_unavailable"},
        {FaultKind::OperatorIntent, "operator_intent"},
        {FaultKind::GripperCloseNotSent, "gripper_close_not_sent"},
        {FaultKind::CablePushFailed, "cable_push_failed"},
        {FaultKind::ReleaseThrustDrop, "release_thrust_drop"},
        {FaultKind::ReleaseHoverUnconfirmed, "release_hover_unconfirmed"},
        {FaultKind::ReleaseOpenUnconfirmed, "release_open_unconfirmed"},
    };
    return names;
}

std::chrono::steady_clock::duration Seconds(double seconds)
{
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(seconds));
}

}  // namespace

std::string FaultKindName(FaultKind kind)
{
    for (const auto & [value, name] : KindNames()) {
        if (value == kind) {
            return name;
        }
    }
    return "unknown";
}

std::optional<FaultKind> FaultKindFromName(const std::string & name)
{
    for (const auto & [value, text] : KindNames()) {
        if (name == text) {
            return value;
        }
    }
    return std::nullopt;
}

std::vector<std::string> FaultKindNames()
{
    std::vector<std::string> names;
    for (const auto & entry : KindNames()) {
        names.emplace_back(entry.second);
    }
    return names;
}

FaultInjector & FaultInjector::Instance()
{
    static FaultInjector injector;
    return injector;
}

FaultInjector::FaultInjector(ClockFunction clock) : clock_(std::move(clock)) {}

void FaultInjector::SetPermittedMission(const std::string & catalog_id)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (catalog_id != permitted_mission_) {
        armed_.clear();
        active_mode_.clear();
        updateAnyArmedLocked();
    }
    permitted_mission_ = catalog_id;
}

bool FaultInjector::Permitted() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return permitted_mission_.rfind(kMissionPrefix, 0) == 0 &&
        permitted_mission_.size() > std::char_traits<char>::length(kMissionPrefix);
}

std::string FaultInjector::PermittedMission() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return permitted_mission_;
}

bool FaultInjector::Arm(const FaultSpec & spec, std::string & error)
{
    if (!Permitted()) {
        error = "fault injection is available only in a fault-* mission (selected: " +
            (PermittedMission().empty() ? std::string("none") : PermittedMission()) + ")";
        return false;
    }
    if (spec.mode.empty()) {
        error = "fault " + FaultKindName(spec.kind) + " names no mode";
        return false;
    }
    if (!std::isfinite(spec.duration_s) || spec.duration_s <= 0.0 || spec.duration_s > kMaxDurationS) {
        error = "fault " + FaultKindName(spec.kind) + " needs 0 < duration_s <= 900";
        return false;
    }
    if (!std::isfinite(spec.delay_s) || spec.delay_s < 0.0 || spec.delay_s >= spec.duration_s) {
        error = "fault " + FaultKindName(spec.kind) + " needs 0 <= delay_s < duration_s";
        return false;
    }
    if (spec.count < 0) {
        error = "fault " + FaultKindName(spec.kind) + " needs count >= 0";
        return false;
    }
    if (!std::isfinite(spec.value)) {
        error = "fault " + FaultKindName(spec.kind) + " needs a finite value";
        return false;
    }
    if (spec.kind == FaultKind::OperatorIntent && spec.intent_flag.empty()) {
        error = "fault operator_intent names no intent_flag";
        return false;
    }
    if (spec.kind != FaultKind::OperatorIntent && !spec.intent_flag.empty()) {
        error = "only fault operator_intent takes an intent_flag";
        return false;
    }

    const auto now = clock_();
    std::lock_guard<std::mutex> lock(mutex_);
    Armed armed;
    armed.spec = spec;
    armed.armed_at = now;
    armed.deadline = now + Seconds(spec.duration_s);
    armed_.push_back(std::move(armed));
    updateAnyArmedLocked();
    return true;
}

void FaultInjector::SetActiveMode(const std::string & mode_key)
{
    std::lock_guard<std::mutex> lock(mutex_);
    active_mode_ = mode_key;
}

std::optional<FaultEffect> FaultInjector::Take(FaultKind kind)
{
    if (!AnyArmed() || kind == FaultKind::OperatorIntent) {
        return std::nullopt;
    }
    const auto now = clock_();
    std::lock_guard<std::mutex> lock(mutex_);
    dropExpiredLocked(now);
    return takeLocked(kind, now);
}

std::optional<FaultEffect> FaultInjector::takeLocked(FaultKind kind, Clock::time_point now)
{
    for (auto it = armed_.begin(); it != armed_.end(); ++it) {
        if (it->spec.kind != kind || it->spec.mode != active_mode_) {
            continue;
        }
        if (!it->first_consult) {
            it->first_consult = now;
        }
        if (now < *it->first_consult + Seconds(it->spec.delay_s)) {
            return std::nullopt;
        }
        FaultEffect effect;
        effect.kind = kind;
        effect.value = it->spec.value;
        effect.effect_number = ++it->effects;
        if (it->spec.count > 0 && it->effects >= it->spec.count) {
            armed_.erase(it);
            updateAnyArmedLocked();
        }
        return effect;
    }
    return std::nullopt;
}

void FaultInjector::Spend(FaultKind kind)
{
    if (!AnyArmed()) {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    armed_.erase(
        std::remove_if(
            armed_.begin(),
            armed_.end(),
            [&](const Armed & armed) { return armed.spec.kind == kind && armed.spec.mode == active_mode_; }),
        armed_.end());
    updateAnyArmedLocked();
}

std::vector<FaultEffect> FaultInjector::TakeDueIntents()
{
    std::vector<FaultEffect> due;
    if (!AnyArmed()) {
        return due;
    }
    const auto now = clock_();
    std::lock_guard<std::mutex> lock(mutex_);
    dropExpiredLocked(now);
    for (auto it = armed_.begin(); it != armed_.end();) {
        if (it->spec.kind != FaultKind::OperatorIntent || it->spec.mode != active_mode_) {
            ++it;
            continue;
        }
        if (!it->first_consult) {
            it->first_consult = now;
        }
        if (now < *it->first_consult + Seconds(it->spec.delay_s)) {
            ++it;
            continue;
        }
        FaultEffect effect;
        effect.kind = FaultKind::OperatorIntent;
        effect.intent_flag = it->spec.intent_flag;
        effect.effect_number = 1;
        due.push_back(effect);
        it = armed_.erase(it);
    }
    updateAnyArmedLocked();
    return due;
}

std::size_t FaultInjector::ClearAll()
{
    std::lock_guard<std::mutex> lock(mutex_);
    const std::size_t cleared = armed_.size();
    armed_.clear();
    active_mode_.clear();
    updateAnyArmedLocked();
    return cleared;
}

std::size_t FaultInjector::ArmedCount()
{
    const auto now = clock_();
    std::lock_guard<std::mutex> lock(mutex_);
    dropExpiredLocked(now);
    return armed_.size();
}

void FaultInjector::dropExpiredLocked(Clock::time_point now)
{
    armed_.erase(
        std::remove_if(
            armed_.begin(),
            armed_.end(),
            [now](const Armed & armed) { return now >= armed.deadline; }),
        armed_.end());
    updateAnyArmedLocked();
}

void FaultInjector::updateAnyArmedLocked()
{
    any_armed_.store(!armed_.empty(), std::memory_order_release);
}

} // namespace mission
} // namespace iii_drone

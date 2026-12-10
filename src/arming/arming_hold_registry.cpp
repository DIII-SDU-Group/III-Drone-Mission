/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/arming/arming_hold_registry.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <sstream>

#include <px4_ros2/components/events.hpp>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone {
namespace arming {

namespace {

std::string formatSeconds(double seconds) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(1) << seconds;
    return text.str();
}

bool printable(const std::string & text) {
    return std::all_of(text.begin(), text.end(), [](unsigned char c) { return std::isprint(c) != 0; });
}

std::vector<ArmingHoldEntry> oldestFirst(std::vector<ArmingHoldEntry> entries) {
    std::sort(entries.begin(), entries.end(), [](const ArmingHoldEntry & a, const ArmingHoldEntry & b) {
        if (a.placed_at != b.placed_at) {
            return a.placed_at < b.placed_at;
        }
        return a.owner < b.owner;
    });
    return entries;
}

} // namespace

ArmingHoldRegistry::ArmingHoldRegistry(double max_ttl_s)
    : max_ttl_s_((std::isfinite(max_ttl_s) && max_ttl_s > 0.0) ? max_ttl_s : kMaxTtlSeconds) {}

bool ArmingHoldRegistry::expired(const ArmingHoldEntry & entry, Clock::time_point now) {
    return now >= entry.expires_at;
}

ArmingHoldResult ArmingHoldRegistry::Hold(
    const std::string & owner,
    const std::string & reason,
    double ttl_s,
    Clock::time_point now
) {
    ArmingHoldResult result;
    if (owner.empty() || owner.size() > kMaxOwnerLength || !printable(owner)) {
        result.message = "the owner must be 1 to " + std::to_string(kMaxOwnerLength) + " printable characters";
        return result;
    }
    if (reason.empty() || reason.size() > kMaxReasonLength || !printable(reason)) {
        result.message = "the reason must be 1 to " + std::to_string(kMaxReasonLength) + " printable characters";
        return result;
    }
    if (!std::isfinite(ttl_s) || ttl_s <= 0.0) {
        result.message = "the ttl must be a positive number of seconds";
        return result;
    }
    const double applied = std::min(ttl_s, max_ttl_s_);
    const auto expires_at = now + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(applied));

    std::lock_guard<std::mutex> lock(mutex_);
    auto found = holds_.find(owner);
    if (found != holds_.end() && expired(found->second, now)) {
        // Expired but not swept yet: a new hold, not a refresh.
        holds_.erase(found);
        found = holds_.end();
    }
    if (found == holds_.end()) {
        std::size_t active = 0;
        for (const auto & [key, entry] : holds_) {
            if (!expired(entry, now)) {
                ++active;
            }
        }
        if (active >= kMaxHolds) {
            result.message = "too many holds (" + std::to_string(kMaxHolds) + ")";
            return result;
        }
        ArmingHoldEntry entry;
        entry.owner = owner;
        entry.reason = reason;
        entry.placed_at = now;
        entry.expires_at = expires_at;
        entry.ttl_s = applied;
        holds_[owner] = entry;
        result.changed = true;
    } else {
        ArmingHoldEntry & entry = found->second;
        result.changed = entry.reason != reason;
        entry.reason = reason;
        entry.expires_at = expires_at;
        entry.ttl_s = applied;
    }
    result.accepted = true;
    result.ttl_s = applied;
    result.message = applied < ttl_s
        ? "held for " + formatSeconds(applied) + " s (the most the authority grants); refresh before it ends"
        : "held for " + formatSeconds(applied) + " s; refresh before it ends";
    return result;
}

bool ArmingHoldRegistry::Release(const std::string & owner, Clock::time_point now) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto found = holds_.find(owner);
    if (found == holds_.end()) {
        return false;
    }
    const bool was_active = !expired(found->second, now);
    holds_.erase(found);
    return was_active;
}

std::vector<ArmingHoldEntry> ArmingHoldRegistry::Active(Clock::time_point now) const {
    std::vector<ArmingHoldEntry> active;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto & [owner, entry] : holds_) {
            if (!expired(entry, now)) {
                active.push_back(entry);
            }
        }
    }
    return oldestFirst(std::move(active));
}

std::vector<ArmingHoldEntry> ArmingHoldRegistry::ReportToPx4(Clock::time_point now) {
    std::vector<ArmingHoldEntry> active;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto & [owner, entry] : holds_) {
            if (!expired(entry, now) && entry.placed_at <= now) {
                entry.reported_to_px4 = true;
                active.push_back(entry);
            }
        }
    }
    return oldestFirst(std::move(active));
}

void ArmingHoldRegistry::ClearReported() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto & [owner, entry] : holds_) {
        entry.reported_to_px4 = false;
    }
}

std::vector<ArmingHoldEntry> ArmingHoldRegistry::Expire(Clock::time_point now) {
    std::vector<ArmingHoldEntry> gone;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto it = holds_.begin(); it != holds_.end();) {
            if (expired(it->second, now)) {
                gone.push_back(it->second);
                it = holds_.erase(it);
            } else {
                ++it;
            }
        }
    }
    return oldestFirst(std::move(gone));
}

bool ArmingHoldRegistry::AnyActive(Clock::time_point now) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::any_of(holds_.begin(), holds_.end(), [now](const auto & item) {
        return !expired(item.second, now);
    });
}

uint32_t ArmingHoldEventId(const std::string & owner) {
    std::string name = "iii_arming_hold_";
    for (unsigned char c : owner) {
        const unsigned char lower = static_cast<unsigned char>(std::tolower(c));
        name.push_back((std::isalnum(lower) != 0) ? static_cast<char>(lower) : '_');
    }
    // As px4_ros2::events::ID: the name's FNV-1a hash in the autopilot
    // component's id space.
    constexpr uint32_t kAutopilotComponent = 1U << 24;
    return (0xffffffU & px4_ros2::events::util::hash32Fnv1aConst(name.c_str())) | kAutopilotComponent;
}

} // namespace arming
} // namespace iii_drone

#pragma once

#include <filesystem>
#include <optional>
#include <string>

#include <rclcpp/time.hpp>

#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

namespace iii_drone::mission
{

class MissionCatalog;

/**
 * The mission selection is drone state, persisted on the vehicle
 * (docs/mission-and-behavior-layer.md, "Mission selection").
 *
 * The executor stores the operator's selection (catalog ID and entry hash)
 * in <state dir>/selection.json: III_MISSION_STATE_DIR, else
 * $HOME/.local/state/iii/mission. The file lives outside the deployed
 * workspace, so it survives GUI reloads, Runtime API and daemon restarts,
 * III shutdown and boot, reboots and power cycles. No file means the profile
 * default. Only `iii mission select --default` (and its GUI, Runtime API and
 * MCP equivalents), `iii deploy dev` and `iii host provision` remove it.
 */
struct StoredMissionSelection
{
    std::string catalog_id;
    std::string entry_hash;
    std::string profile;
    // UTC, ISO 8601; informational.
    std::string selected_at;
};

class MissionSelectionStore
{
public:
    static constexpr const char * kSchema = "iii.mission-selection/v1";
    static constexpr const char * kFileName = "selection.json";
    static constexpr const char * kDirectoryEnvironment = "III_MISSION_STATE_DIR";

    /// What Load() found: nothing (no file), a selection, or why it is unreadable.
    struct LoadResult
    {
        std::optional<StoredMissionSelection> selection;
        std::string error;
    };

    explicit MissionSelectionStore(std::filesystem::path directory);

    /// III_MISSION_STATE_DIR, else $HOME/.local/state/iii/mission; empty when neither is set.
    static std::filesystem::path DefaultDirectory();

    const std::filesystem::path & directory() const { return directory_; }
    std::filesystem::path path() const { return directory_ / kFileName; }

    LoadResult Load() const;

    /// Writes atomically and durably (temporary file, fsync, rename, fsync of
    /// the directory): after a power cut the file holds the old or the new
    /// selection, never a partial one. Throws std::runtime_error.
    void Save(const StoredMissionSelection & selection) const;

    /// Removes the stored selection (the profile default from now on).
    /// Throws std::runtime_error; no file is not an error.
    void Clear() const;

private:
    std::filesystem::path directory_;
};

/// The selection the executor starts with.
struct MissionSelectionRestore
{
    // "default", "restored" or "fallback".
    std::string source;
    std::string catalog_id;
    // Why the stored selection was not restored ("fallback" only).
    std::string note;
};

/**
 * The entry to configure at start from what the store holds: the stored
 * entry when it is installed with the same entry hash and available in this
 * profile ("restored"); else the profile default, "fallback" with the reason
 * when something was stored, "default" when nothing was. Throws when the
 * catalog has no default for the profile.
 */
MissionSelectionRestore ResolveStoredSelection(
    const MissionSelectionStore::LoadResult & stored,
    const MissionCatalog & catalog,
    const std::string & profile
);

/// UTC now as ISO 8601 (seconds).
std::string UtcNowIso8601();

/// PX4 vehicle state as the executor last received it.
struct SelectionVehicleEvidence
{
    std::optional<px4_msgs::msg::VehicleStatus> status;
    rclcpp::Time status_received{0, 0, RCL_STEADY_TIME};
    std::optional<px4_msgs::msg::VehicleLandDetected> land;
    rclcpp::Time land_received{0, 0, RCL_STEADY_TIME};
};

/// PX4 republishes vehicle_status and its land detector at least at 1 Hz.
inline constexpr double kSelectionVehicleSampleMaxAgeS = 2.5;

/**
 * Why a mission may not be selected now (empty: it may). A mission never
 * changes under an armed or flying aircraft: refused on every profile when
 * PX4 reports the vehicle armed or in the air. On the aircraft profiles
 * (real, opti_track) the vehicle must also be confirmed disarmed and landed
 * by fresh samples; sim and hil pass without them, as the Runtime API's
 * gates do.
 */
std::string SelectionVehicleRefusal(
    const SelectionVehicleEvidence & evidence,
    const rclcpp::Time & now,
    const std::string & profile
);

}  // namespace iii_drone::mission

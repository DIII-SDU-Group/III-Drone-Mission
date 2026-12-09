#include <iii_drone_mission/mission/mission_selection.hpp>

#include <iii_drone_mission/mission/mission_catalog.hpp>

#include <behaviortree_cpp/contrib/json.hpp>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace iii_drone::mission
{
namespace
{

const std::regex kEntryHashPattern("sha256:[a-f0-9]{64}");

std::string ErrnoText(const std::string & what, const std::filesystem::path & path)
{
    return what + " " + path.string() + ": " + std::strerror(errno);
}

void WriteAll(int fd, const std::string & bytes, const std::filesystem::path & path)
{
    std::size_t written = 0;
    while (written < bytes.size()) {
        const auto result = ::write(fd, bytes.data() + written, bytes.size() - written);
        if (result < 0) {
            if (errno == EINTR) continue;
            throw std::runtime_error(ErrnoText("cannot write", path));
        }
        written += static_cast<std::size_t>(result);
    }
}

void FsyncDirectory(const std::filesystem::path & directory)
{
    const int fd = ::open(directory.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) {
        throw std::runtime_error(ErrnoText("cannot open the directory", directory));
    }
    const int result = ::fsync(fd);
    const int saved = errno;
    ::close(fd);
    if (result != 0) {
        errno = saved;
        throw std::runtime_error(ErrnoText("cannot sync the directory", directory));
    }
}

bool IsLogicalCatalogId(const std::string & value)
{
    return !value.empty() && value.find_first_of("/\\~$") == std::string::npos;
}

std::string ShortHash(const std::string & hash)
{
    const std::string prefix = "sha256:";
    if (hash.rfind(prefix, 0) == 0 && hash.size() >= prefix.size() + 12) {
        return hash.substr(prefix.size(), 12);
    }
    return hash;
}

}  // namespace

MissionSelectionStore::MissionSelectionStore(std::filesystem::path directory)
    : directory_(std::move(directory)) {}

std::filesystem::path MissionSelectionStore::DefaultDirectory()
{
    if (const char * configured = std::getenv(kDirectoryEnvironment); configured != nullptr && *configured != '\0') {
        return std::filesystem::path(configured);
    }
    if (const char * home = std::getenv("HOME"); home != nullptr && *home != '\0') {
        return std::filesystem::path(home) / ".local" / "state" / "iii" / "mission";
    }
    return {};
}

MissionSelectionStore::LoadResult MissionSelectionStore::Load() const
{
    LoadResult result;
    const auto file = path();
    std::error_code error;
    if (!std::filesystem::exists(file, error)) {
        if (error) {
            result.error = "cannot read " + file.string() + ": " + error.message();
        }
        return result;
    }
    std::ifstream stream(file, std::ios::binary);
    if (!stream) {
        result.error = "cannot read " + file.string();
        return result;
    }
    std::ostringstream bytes;
    bytes << stream.rdbuf();
    nlohmann::json document;
    try {
        document = nlohmann::json::parse(bytes.str());
    } catch (const nlohmann::json::exception & exception) {
        result.error = file.string() + " is not valid JSON: " + exception.what();
        return result;
    }
    auto text = [&document](const char * key) -> std::string {
        if (!document.is_object() || !document.contains(key) || !document.at(key).is_string()) {
            return {};
        }
        return document.at(key).get<std::string>();
    };
    if (!document.is_object() || text("schema") != kSchema) {
        result.error = file.string() + " is not a " + std::string(kSchema) + " document";
        return result;
    }
    StoredMissionSelection selection{text("catalog_id"), text("entry_hash"), text("profile"), text("selected_at")};
    if (!IsLogicalCatalogId(selection.catalog_id)) {
        result.error = file.string() + " has no valid catalog_id";
        return result;
    }
    if (!std::regex_match(selection.entry_hash, kEntryHashPattern)) {
        result.error = file.string() + " has no valid entry_hash";
        return result;
    }
    if (selection.profile.empty()) {
        result.error = file.string() + " names no profile";
        return result;
    }
    result.selection = selection;
    return result;
}

void MissionSelectionStore::Save(const StoredMissionSelection & selection) const
{
    if (directory_.empty()) {
        throw std::runtime_error(
            "no mission state directory (set III_MISSION_STATE_DIR or HOME)"
        );
    }
    if (!IsLogicalCatalogId(selection.catalog_id) || !std::regex_match(selection.entry_hash, kEntryHashPattern)) {
        throw std::runtime_error("refusing to store a selection without a catalog ID and an entry hash");
    }
    std::error_code error;
    std::filesystem::create_directories(directory_, error);
    if (error) {
        throw std::runtime_error("cannot create " + directory_.string() + ": " + error.message());
    }
    nlohmann::json document = {
        {"schema", kSchema},
        {"catalog_id", selection.catalog_id},
        {"entry_hash", selection.entry_hash},
        {"profile", selection.profile},
        {"selected_at", selection.selected_at},
    };
    const std::string bytes = document.dump(2) + "\n";
    const auto file = path();
    const auto temporary = directory_ / (std::string(kFileName) + ".tmp-" + std::to_string(::getpid()));
    const int fd = ::open(temporary.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        throw std::runtime_error(ErrnoText("cannot create", temporary));
    }
    try {
        WriteAll(fd, bytes, temporary);
        if (::fsync(fd) != 0) {
            throw std::runtime_error(ErrnoText("cannot sync", temporary));
        }
    } catch (...) {
        ::close(fd);
        ::unlink(temporary.c_str());
        throw;
    }
    ::close(fd);
    if (::rename(temporary.c_str(), file.c_str()) != 0) {
        const auto message = ErrnoText("cannot replace", file);
        ::unlink(temporary.c_str());
        throw std::runtime_error(message);
    }
    FsyncDirectory(directory_);
}

void MissionSelectionStore::Clear() const
{
    if (directory_.empty()) {
        return;
    }
    const auto file = path();
    if (::unlink(file.c_str()) != 0) {
        if (errno == ENOENT) {
            return;
        }
        throw std::runtime_error(ErrnoText("cannot remove", file));
    }
    FsyncDirectory(directory_);
}

MissionSelectionRestore ResolveStoredSelection(
    const MissionSelectionStore::LoadResult & stored,
    const MissionCatalog & catalog,
    const std::string & profile
)
{
    MissionSelectionRestore restore;
    restore.catalog_id = catalog.defaultEntry(profile).id;
    if (!stored.error.empty()) {
        restore.source = "fallback";
        restore.note = "the stored mission selection is unreadable (" + stored.error + "); the profile default runs";
        return restore;
    }
    if (!stored.selection) {
        restore.source = "default";
        return restore;
    }
    const auto & selection = *stored.selection;
    restore.source = "fallback";
    if (selection.profile != profile) {
        restore.note = "the stored mission selection " + selection.catalog_id + " was made in the " +
            selection.profile + " profile, not in " + profile + "; the profile default runs";
        return restore;
    }
    const MissionCatalogEntry * entry = nullptr;
    try {
        entry = &catalog.entry(selection.catalog_id);
    } catch (const std::exception &) {
        restore.note = "the stored mission selection " + selection.catalog_id +
            " is no longer installed; the profile default runs";
        return restore;
    }
    if (entry->entry_hash != selection.entry_hash) {
        restore.note = "the stored mission selection " + selection.catalog_id +
            " changed since it was selected (entry hash " + ShortHash(selection.entry_hash) + " is now " +
            ShortHash(entry->entry_hash) + "); the profile default runs";
        return restore;
    }
    if (!entry->allowedForProfile(profile)) {
        restore.note = "the stored mission selection " + selection.catalog_id +
            " is not available in the " + profile + " profile; the profile default runs";
        return restore;
    }
    restore.source = "restored";
    restore.catalog_id = selection.catalog_id;
    return restore;
}

std::string UtcNowIso8601()
{
    const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm utc{};
    gmtime_r(&now, &utc);
    char buffer[32];
    std::strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%SZ", &utc);
    return buffer;
}

std::string SelectionVehicleRefusal(
    const SelectionVehicleEvidence & evidence,
    const rclcpp::Time & now,
    const std::string & profile
)
{
    const bool aircraft = profile == "real" || profile == "opti_track";
    char text[160];
    if (evidence.status) {
        const double age = (now - evidence.status_received).seconds();
        if (age <= kSelectionVehicleSampleMaxAgeS) {
            if (evidence.status->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED) {
                return "PX4 reports the vehicle armed";
            }
        } else if (aircraft) {
            std::snprintf(text, sizeof(text), "PX4 vehicle status is %.1f s old: the vehicle is not confirmed disarmed", age);
            return text;
        }
    } else if (aircraft) {
        return "no PX4 vehicle status: the vehicle is not confirmed disarmed";
    }
    if (evidence.land) {
        const double age = (now - evidence.land_received).seconds();
        if (age <= kSelectionVehicleSampleMaxAgeS) {
            if (!evidence.land->landed) {
                return "PX4 reports the vehicle in the air";
            }
        } else if (aircraft) {
            std::snprintf(text, sizeof(text), "PX4 land detector is %.1f s old: the vehicle is not confirmed landed", age);
            return text;
        }
    } else if (aircraft) {
        return "no PX4 land detector: the vehicle is not confirmed landed";
    }
    return {};
}

}  // namespace iii_drone::mission

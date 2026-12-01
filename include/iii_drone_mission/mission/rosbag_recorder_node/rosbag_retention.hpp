#pragma once

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <system_error>
#include <vector>

namespace iii_drone::mission::rosbag_recorder_node {

struct RetentionResult {
    std::size_t removed = 0;
    std::uint64_t removed_bytes = 0;
    std::uint64_t kept_bytes = 0;
};

namespace detail {

inline bool isRecording(const std::filesystem::path & directory) {
    std::error_code error;
    if (std::filesystem::exists(directory / "metadata.yaml", error)) {
        return true;
    }
    for (const auto & entry : std::filesystem::directory_iterator(directory, error)) {
        const auto extension = entry.path().extension();
        if (extension == ".mcap" || extension == ".db3") {
            return true;
        }
    }
    return false;
}

inline std::uint64_t directoryBytes(const std::filesystem::path & directory) {
    std::uint64_t bytes = 0;
    std::error_code error;
    for (auto it = std::filesystem::recursive_directory_iterator(directory, error);
         !error && it != std::filesystem::recursive_directory_iterator();
         it.increment(error)) {
        std::error_code entry_error;
        if (it->is_regular_file(entry_error)) {
            bytes += it->file_size(entry_error);
        }
    }
    return bytes;
}

inline bool isKept(const std::filesystem::path & directory, const std::vector<std::filesystem::path> & keep) {
    for (const auto & kept : keep) {
        std::error_code error;
        if (!kept.empty() && std::filesystem::equivalent(directory, kept, error)) {
            return true;
        }
    }
    return false;
}

// Recordings below directory: <date>/<segment>/<leaf>/ in the automatic
// layout, directly below the rosbags directory in the older flat one. A recording's
// own subdirectories are not searched.
inline void findRecordings(
    const std::filesystem::path & directory,
    std::vector<std::filesystem::path> & recordings,
    int depth
) {
    std::error_code error;
    for (const auto & entry : std::filesystem::directory_iterator(directory, error)) {
        std::error_code entry_error;
        if (!entry.is_directory(entry_error) || entry.is_symlink(entry_error)) {
            continue;
        }
        if (isRecording(entry.path())) {
            recordings.push_back(entry.path());
        } else if (depth > 1) {
            findRecordings(entry.path(), recordings, depth - 1);
        }
    }
}

// Removes the now empty segment and date directories above a removed recording.
inline void removeEmptyParents(std::filesystem::path directory, const std::filesystem::path & rosbags_root) {
    while (!directory.empty()) {
        std::error_code error;
        if (std::filesystem::equivalent(directory, rosbags_root, error) || error) {
            return;
        }
        if (!std::filesystem::is_empty(directory, error) || error) {
            return;
        }
        std::filesystem::remove(directory, error);
        if (error) {
            return;
        }
        directory = directory.parent_path();
    }
}

}  // namespace detail

/**
 * Keeps the newest recordings under rosbags_root (one profile's rosbags
 * directory, <flight_data_root>/<profile>/rosbags) within max_bytes and
 * removes the older ones (user decision 2026-10-05: keep the newest 10 GB;
 * every mission adds a recording and nothing removed them). Recordings are
 * ordered by their directory's modification time; once the newest ones fill
 * max_bytes, that recording and every older one are removed; the newest
 * finished recording is always kept. A recording is a directory that holds a
 * metadata.yaml or bag files, found in the <date>/<segment>/<leaf> layout
 * (and the older flat one); other entries and `keep` (the recordings still
 * being written) are never touched. Date and segment directories left empty
 * are removed.
 */
inline RetentionResult pruneRecordings(
    const std::filesystem::path & rosbags_root,
    std::uint64_t max_bytes,
    const std::vector<std::filesystem::path> & keep = {}
) {
    struct Recording {
        std::filesystem::path path;
        std::filesystem::file_time_type modified;
        std::uint64_t bytes;
    };
    RetentionResult result;
    std::vector<std::filesystem::path> found;
    detail::findRecordings(rosbags_root, found, 3);
    std::vector<Recording> recordings;
    for (const auto & path : found) {
        if (detail::isKept(path, keep)) {
            result.kept_bytes += detail::directoryBytes(path);
            continue;
        }
        std::error_code error;
        recordings.push_back({path, std::filesystem::last_write_time(path, error), detail::directoryBytes(path)});
    }
    std::sort(recordings.begin(), recordings.end(), [](const Recording & a, const Recording & b) {
        return a.modified > b.modified;
    });
    bool over = false;
    for (std::size_t i = 0; i < recordings.size(); ++i) {
        const auto & recording = recordings[i];
        // The newest finished recording is always kept, whatever its size:
        // retention runs when a recording stops, and a soak recording larger
        // than the cap was removed seconds after its run ended, before it was
        // copied off the Pi (HIL soak run 39, 2026-11-25).
        if (i == 0) {
            result.kept_bytes += recording.bytes;
            continue;
        }
        if (!over && result.kept_bytes + recording.bytes <= max_bytes) {
            result.kept_bytes += recording.bytes;
            continue;
        }
        over = true;
        std::error_code remove_error;
        std::filesystem::remove_all(recording.path, remove_error);
        if (!remove_error) {
            ++result.removed;
            result.removed_bytes += recording.bytes;
            detail::removeEmptyParents(recording.path.parent_path(), rosbags_root);
        }
    }
    return result;
}

}  // namespace iii_drone::mission::rosbag_recorder_node

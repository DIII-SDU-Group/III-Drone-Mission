#pragma once

#include <cctype>
#include <chrono>
#include <ctime>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace iii_drone::mission::rosbag_recorder_node {

// On disk: <flight_data_root>/<profile>/rosbags/<YYYY-MM-DD>/<segment>/
// <YYYY-MM-DD_HH-MM-SSZ>/, all UTC, the same per-profile tree as the ground
// computer's. The recording id is that path relative to the profile's
// rosbags directory.

/// The profile directory of recordings whose runtime profile is not known.
inline constexpr char kUnknownProfileDirectory[] = "unknown";

namespace detail {

inline std::string formatUtc(std::chrono::system_clock::time_point time, const char * format) {
    const auto seconds = std::chrono::system_clock::to_time_t(time);
    std::tm tm{};
    gmtime_r(&seconds, &tm);
    char buffer[64];
    const auto length = std::strftime(buffer, sizeof(buffer), format, &tm);
    return std::string(buffer, length);
}

}  // namespace detail

/// "2026-12-01": the date folder of a segment started at time.
inline std::string utcDateFolder(std::chrono::system_clock::time_point time) {
    return detail::formatUtc(time, "%Y-%m-%d");
}

/// "2026-12-01_14-15-02Z": leaf names and flight ids.
inline std::string utcLeafName(std::chrono::system_clock::time_point time) {
    return detail::formatUtc(time, "%Y-%m-%d_%H-%M-%SZ");
}

/// "2026-12-01T14:15:02Z".
inline std::string utcIso8601(std::chrono::system_clock::time_point time) {
    return detail::formatUtc(time, "%Y-%m-%dT%H:%M:%SZ");
}

namespace detail {

inline std::string directoryName(const std::string & value, const char * fallback) {
    std::string name;
    for (const char c : value) {
        const bool safe = std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || c == '.';
        name.push_back(safe ? c : '_');
    }
    if (name.empty() || name == "." || name == "..") {
        return fallback;
    }
    return name;
}

}  // namespace detail

/// A segment name usable as one directory level.
inline std::string segmentDirectoryName(const std::string & segment) {
    return detail::directoryName(segment, "segment");
}

/// The runtime profile as one directory level; "unknown" when not resolved.
inline std::string profileDirectoryName(const std::string & profile) {
    return detail::directoryName(profile, kUnknownProfileDirectory);
}

/**
 * Where the recordings of a runtime profile go:
 * <flight_data_root>/<profile>/rosbags, <flight_data_root>/unknown/rosbags
 * for an unresolved (empty) profile, so a flight is recorded regardless.
 */
inline std::filesystem::path profileRosbagsDirectory(
    const std::filesystem::path & flight_data_root,
    const std::string & profile
) {
    return flight_data_root / profileDirectoryName(profile) / "rosbags";
}

/**
 * The recording id of a segment started at time: "<date>/<segment>/<leaf>",
 * with _2, _3 ... appended to the leaf while taken(id) holds. taken covers
 * both existing directories and recordings whose ros2 bag has not created
 * its directory yet.
 */
inline std::string recordingId(
    const std::string & segment,
    std::chrono::system_clock::time_point time,
    const std::function<bool(const std::string &)> & taken
) {
    const auto base = utcDateFolder(time) + "/" + segmentDirectoryName(segment) + "/" + utcLeafName(time);
    auto id = base;
    for (unsigned suffix = 2; taken(id); ++suffix) {
        id = base + "_" + std::to_string(suffix);
    }
    return id;
}

/// The topic selection of a recording, as segment.yaml and the status report it.
struct TopicSelection {
    bool all_topics = false;
    std::vector<std::string> topics;
    std::vector<std::string> exclude_topic_types;
    std::string exclude_regex;
};

/// segment.yaml of a recording; ended_at and end_reason are set at close.
struct SegmentRecord {
    std::string segment;
    std::string mission_id;
    std::string flight_id;
    // The runtime session (system run) the recording belongs to; "" outside one.
    std::string session_id;
    std::string started_at;
    std::string start_reason;
    std::string ended_at;
    std::string end_reason;
    std::string profile;
    TopicSelection selection;
};

inline std::string segmentYaml(const SegmentRecord & record) {
    YAML::Emitter out;
    out << YAML::BeginMap;
    out << YAML::Key << "segment" << YAML::Value << YAML::DoubleQuoted << record.segment;
    out << YAML::Key << "mission_id" << YAML::Value << YAML::DoubleQuoted << record.mission_id;
    out << YAML::Key << "flight_id" << YAML::Value << YAML::DoubleQuoted << record.flight_id;
    out << YAML::Key << "session_id" << YAML::Value << YAML::DoubleQuoted << record.session_id;
    out << YAML::Key << "started_at" << YAML::Value << YAML::DoubleQuoted << record.started_at;
    out << YAML::Key << "start_reason" << YAML::Value << record.start_reason;
    if (!record.ended_at.empty()) {
        out << YAML::Key << "ended_at" << YAML::Value << YAML::DoubleQuoted << record.ended_at;
        out << YAML::Key << "end_reason" << YAML::Value << record.end_reason;
    }
    out << YAML::Key << "profile" << YAML::Value << YAML::DoubleQuoted << record.profile;
    if (record.selection.all_topics) {
        out << YAML::Key << "topics" << YAML::Value << "all";
        out << YAML::Key << "exclude_topic_types" << YAML::Value << YAML::BeginSeq;
        for (const auto & type : record.selection.exclude_topic_types) {
            out << type;
        }
        out << YAML::EndSeq;
        out << YAML::Key << "exclude_regex" << YAML::Value << YAML::DoubleQuoted << record.selection.exclude_regex;
    } else {
        out << YAML::Key << "topics" << YAML::Value << YAML::BeginSeq;
        for (const auto & topic : record.selection.topics) {
            out << topic;
        }
        out << YAML::EndSeq;
    }
    out << YAML::EndMap;
    return std::string(out.c_str()) + "\n";
}

/// The environment variables Supervision gives every entity of a session.
inline constexpr char kSessionIdEnvironment[] = "III_SESSION_ID";
inline constexpr char kSessionDirEnvironment[] = "III_SESSION_DIR";
/// The session's list of its flights, one flight id per line.
inline constexpr char kSessionFlightsFile[] = "flights.txt";

/// The runtime session this process runs in: id and folder, "" outside one.
struct RuntimeSession {
    std::string id;
    std::filesystem::path directory;
};

inline RuntimeSession runtimeSessionFromEnvironment() {
    const auto value = [](const char * name) {
        const char * text = std::getenv(name);
        return std::string(text != nullptr ? text : "");
    };
    return RuntimeSession{value(kSessionIdEnvironment), value(kSessionDirEnvironment)};
}

/**
 * Append a new flight's id to <session_directory>/flights.txt (created if
 * missing). Nothing outside a session (empty directory); false when the
 * line could not be written.
 */
inline bool appendSessionFlight(const std::filesystem::path & session_directory, const std::string & flight_id) {
    if (session_directory.empty() || flight_id.empty()) {
        return true;
    }
    std::ofstream out(session_directory / kSessionFlightsFile, std::ios::app);
    out << flight_id << '\n';
    out.flush();
    return out.good();
}

/**
 * A profile's recording manifest (config/recording/<profile>.yaml): an
 * explicit topic list, or every topic but exclude_regex and the recorder's
 * excluded (image) types.
 */
struct RecordingManifest {
    std::vector<std::string> topics;
    bool all_topics = false;
    bool include_hidden_topics = false;
    std::string exclude_regex;
};

inline RecordingManifest parseRecordingManifest(const YAML::Node & document) {
    if (!document.IsMap()) {
        throw std::runtime_error("recording manifest must be a YAML mapping");
    }
    RecordingManifest manifest;
    manifest.all_topics = document["all_topics"].as<bool>(false);
    manifest.include_hidden_topics = document["include_hidden_topics"].as<bool>(false);
    manifest.exclude_regex = document["exclude_regex"].as<std::string>("");
    if (const auto topics = document["topics"]; topics) {
        if (!topics.IsSequence()) {
            throw std::runtime_error("recording manifest topics must be a list");
        }
        std::set<std::string> seen;
        for (const auto & topic : topics) {
            const auto name = topic.as<std::string>();
            if (name.empty() || name.front() != '/') {
                throw std::runtime_error("recording manifest topic is not absolute: " + name);
            }
            if (seen.insert(name).second) {
                manifest.topics.push_back(name);
            }
        }
    }
    if (!manifest.all_topics && manifest.topics.empty()) {
        throw std::runtime_error("recording manifest records nothing: no topics and all_topics is false");
    }
    if (!manifest.all_topics && !manifest.exclude_regex.empty()) {
        // ros2 bag exits at once on exclusions without --all-topics.
        throw std::runtime_error("recording manifest exclude_regex needs all_topics");
    }
    return manifest;
}

inline RecordingManifest loadRecordingManifest(const std::filesystem::path & path) {
    try {
        return parseRecordingManifest(YAML::LoadFile(path.string()));
    } catch (const YAML::Exception & error) {
        throw std::runtime_error("cannot read recording manifest " + path.string() + ": " + error.what());
    }
}

/**
 * The topics of a segment: the manifest's, then the mission overlay's not
 * already listed. An all-topics manifest already covers any overlay.
 */
inline TopicSelection selectTopics(
    const RecordingManifest & manifest,
    const std::vector<std::string> & overlay,
    const std::vector<std::string> & exclude_topic_types
) {
    TopicSelection selection;
    selection.all_topics = manifest.all_topics;
    if (manifest.all_topics) {
        selection.exclude_topic_types = exclude_topic_types;
        selection.exclude_regex = manifest.exclude_regex;
        return selection;
    }
    std::set<std::string> seen;
    for (const auto * list : {&manifest.topics, &overlay}) {
        for (const auto & topic : *list) {
            if (seen.insert(topic).second) {
                selection.topics.push_back(topic);
            }
        }
    }
    return selection;
}

}  // namespace iii_drone::mission::rosbag_recorder_node

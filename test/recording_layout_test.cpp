#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <vector>

#include <unistd.h>

#include <yaml-cpp/yaml.h>

#include <iii_drone_mission/mission/rosbag_recorder_node/recording_layout.hpp>

using namespace iii_drone::mission::rosbag_recorder_node;

namespace {

// 2026-12-01T14:15:02Z
std::chrono::system_clock::time_point SegmentStart() {
    return std::chrono::system_clock::from_time_t(1796134502);
}

const std::vector<std::string> kImageTypes = {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"};

}  // namespace

TEST(RecordingLayout, UtcNames) {
    EXPECT_EQ(utcDateFolder(SegmentStart()), "2026-12-01");
    EXPECT_EQ(utcLeafName(SegmentStart()), "2026-12-01_14-15-02Z");
    EXPECT_EQ(utcIso8601(SegmentStart()), "2026-12-01T14:15:02Z");
}

TEST(RecordingLayout, RecordingIdIsDateSegmentLeaf) {
    const auto never = [](const std::string &) { return false; };
    EXPECT_EQ(recordingId("manual", SegmentStart(), never), "2026-12-01/manual/2026-12-01_14-15-02Z");
    EXPECT_EQ(recordingId("opti-track-hover", SegmentStart(), never),
        "2026-12-01/opti-track-hover/2026-12-01_14-15-02Z");
    EXPECT_EQ(recordingId("custom-operation", SegmentStart(), never),
        "2026-12-01/custom-operation/2026-12-01_14-15-02Z");
}

TEST(RecordingLayout, NameClashAppendsASuffix) {
    const std::set<std::string> taken = {
        "2026-12-01/manual/2026-12-01_14-15-02Z",
        "2026-12-01/manual/2026-12-01_14-15-02Z_2",
    };
    const auto id = recordingId("manual", SegmentStart(), [&taken](const std::string & candidate) {
        return taken.count(candidate) != 0;
    });
    EXPECT_EQ(id, "2026-12-01/manual/2026-12-01_14-15-02Z_3");
}

TEST(RecordingLayout, SegmentNamesStayOneDirectoryLevel) {
    EXPECT_EQ(segmentDirectoryName("opti-track-hover"), "opti-track-hover");
    EXPECT_EQ(segmentDirectoryName("../etc"), ".._etc");
    EXPECT_EQ(segmentDirectoryName(".."), "segment");
    EXPECT_EQ(segmentDirectoryName(""), "segment");
}

TEST(RecordingLayout, RecordingsGoToTheProfilesRosbagsDirectory) {
    const std::filesystem::path root = "/home/iii/ws/flight-data";
    EXPECT_EQ(profileRosbagsDirectory(root, "sim"), "/home/iii/ws/flight-data/sim/rosbags");
    EXPECT_EQ(profileRosbagsDirectory(root, "hil"), "/home/iii/ws/flight-data/hil/rosbags");
    EXPECT_EQ(profileRosbagsDirectory(root, "opti_track"), "/home/iii/ws/flight-data/opti_track/rosbags");
    EXPECT_EQ(profileRosbagsDirectory(root, "real"), "/home/iii/ws/flight-data/real/rosbags");

    const auto never = [](const std::string &) { return false; };
    EXPECT_EQ(profileRosbagsDirectory(root, "opti_track") / recordingId("opti-track-hover", SegmentStart(), never),
        "/home/iii/ws/flight-data/opti_track/rosbags/2026-12-01/opti-track-hover/2026-12-01_14-15-02Z");
}

TEST(RecordingLayout, AnUnresolvedProfileStillRecordsUnderUnknown) {
    const std::filesystem::path root = "/home/iii/ws/flight-data";
    EXPECT_EQ(profileRosbagsDirectory(root, ""), "/home/iii/ws/flight-data/unknown/rosbags");
    // A profile is one directory level, never a way out of the tree.
    EXPECT_EQ(profileRosbagsDirectory(root, ".."), "/home/iii/ws/flight-data/unknown/rosbags");
    EXPECT_EQ(profileRosbagsDirectory(root, "../etc"), "/home/iii/ws/flight-data/.._etc/rosbags");
}

TEST(SegmentYaml, OpenSegmentOfAMission) {
    SegmentRecord record;
    record.segment = "opti-track-hover";
    record.mission_id = "opti-track-hover";
    record.flight_id = "2026-12-01_14-10-00Z";
    record.session_id = "2026-12-01_14-00-00Z";
    record.started_at = "2026-12-01T14:15:02Z";
    record.start_reason = "mission_started";
    record.profile = "opti_track";
    record.selection.topics = {"/mission/status", "/mission/modes/ot_hover/status"};

    const auto document = YAML::Load(segmentYaml(record));
    EXPECT_EQ(document["segment"].as<std::string>(), "opti-track-hover");
    EXPECT_EQ(document["mission_id"].as<std::string>(), "opti-track-hover");
    EXPECT_EQ(document["flight_id"].as<std::string>(), "2026-12-01_14-10-00Z");
    EXPECT_EQ(document["session_id"].as<std::string>(), "2026-12-01_14-00-00Z");
    EXPECT_EQ(document["started_at"].as<std::string>(), "2026-12-01T14:15:02Z");
    EXPECT_EQ(document["start_reason"].as<std::string>(), "mission_started");
    EXPECT_EQ(document["profile"].as<std::string>(), "opti_track");
    EXPECT_FALSE(document["ended_at"]);
    EXPECT_FALSE(document["end_reason"]);
    EXPECT_EQ(document["topics"].as<std::vector<std::string>>(), record.selection.topics);
}

TEST(SegmentYaml, ClosedAllTopicsSegment) {
    SegmentRecord record;
    record.segment = "manual";
    record.flight_id = "2026-12-01_14-15-02Z";
    record.started_at = "2026-12-01T14:15:02Z";
    record.start_reason = "takeoff";
    record.ended_at = "2026-12-01T14:20:00Z";
    record.end_reason = "landed";
    record.profile = "sim";
    record.selection.all_topics = true;
    record.selection.exclude_topic_types = kImageTypes;
    record.selection.exclude_regex = "(/compressed|/theora)$";

    const auto document = YAML::Load(segmentYaml(record));
    EXPECT_EQ(document["mission_id"].as<std::string>(), "");
    // Recorded outside a runtime session.
    EXPECT_EQ(document["session_id"].as<std::string>(), "");
    EXPECT_EQ(document["ended_at"].as<std::string>(), "2026-12-01T14:20:00Z");
    EXPECT_EQ(document["end_reason"].as<std::string>(), "landed");
    EXPECT_EQ(document["topics"].as<std::string>(), "all");
    EXPECT_EQ(document["exclude_topic_types"].as<std::vector<std::string>>(), kImageTypes);
    EXPECT_EQ(document["exclude_regex"].as<std::string>(), "(/compressed|/theora)$");
}

TEST(RuntimeSession, ReadFromTheEnvironment) {
    ::setenv(kSessionIdEnvironment, "2026-12-01_14-00-00Z", 1);
    ::setenv(kSessionDirEnvironment, "/home/iii/ws/flight-data/real/logs/2026-12-01/2026-12-01_14-00-00Z", 1);
    const auto session = runtimeSessionFromEnvironment();
    EXPECT_EQ(session.id, "2026-12-01_14-00-00Z");
    EXPECT_EQ(session.directory, "/home/iii/ws/flight-data/real/logs/2026-12-01/2026-12-01_14-00-00Z");

    ::unsetenv(kSessionIdEnvironment);
    ::unsetenv(kSessionDirEnvironment);
    const auto none = runtimeSessionFromEnvironment();
    EXPECT_TRUE(none.id.empty());
    EXPECT_TRUE(none.directory.empty());
}

TEST(RuntimeSession, NewFlightsAreListedInFlightsTxt) {
    const auto directory = std::filesystem::temp_directory_path() /
        ("iii_session_flights_" + std::to_string(::getpid()));
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);

    EXPECT_TRUE(appendSessionFlight(directory, "2026-12-01_14-15-02Z"));
    EXPECT_TRUE(appendSessionFlight(directory, "2026-12-01_14-40-10Z"));

    std::ifstream in(directory / "flights.txt");
    std::vector<std::string> lines;
    for (std::string line; std::getline(in, line);) {
        lines.push_back(line);
    }
    EXPECT_EQ(lines, (std::vector<std::string>{"2026-12-01_14-15-02Z", "2026-12-01_14-40-10Z"}));
    std::filesystem::remove_all(directory);
}

TEST(RuntimeSession, OutsideASessionNothingIsListed) {
    EXPECT_TRUE(appendSessionFlight("", "2026-12-01_14-15-02Z"));
    // A session folder that is gone is reported, not created.
    EXPECT_FALSE(appendSessionFlight("/nonexistent/iii/session", "2026-12-01_14-15-02Z"));
}

TEST(RecordingManifest, ExplicitListMergesTheMissionOverlay) {
    const auto manifest = parseRecordingManifest(YAML::Load(
        "topics: [/tf, /mission/status, /tf]\n"));
    EXPECT_FALSE(manifest.all_topics);
    EXPECT_EQ(manifest.topics, (std::vector<std::string>{"/tf", "/mission/status"}));

    const auto selection = selectTopics(
        manifest, {"/mission/status", "/mission/modes/ot_hover/status"}, kImageTypes);
    EXPECT_FALSE(selection.all_topics);
    EXPECT_EQ(selection.topics,
        (std::vector<std::string>{"/tf", "/mission/status", "/mission/modes/ot_hover/status"}));
    EXPECT_TRUE(selection.exclude_topic_types.empty());
    EXPECT_TRUE(selection.exclude_regex.empty());
}

TEST(RecordingManifest, AllTopicsIgnoresTheOverlayAndCarriesExclusions) {
    const auto manifest = parseRecordingManifest(YAML::Load(
        "all_topics: true\ninclude_hidden_topics: true\nexclude_regex: \"(/compressed)$\"\n"));
    EXPECT_TRUE(manifest.include_hidden_topics);
    const auto selection = selectTopics(manifest, {"/mission/modes/ot_hover/status"}, kImageTypes);
    EXPECT_TRUE(selection.all_topics);
    EXPECT_TRUE(selection.topics.empty());
    EXPECT_EQ(selection.exclude_topic_types, kImageTypes);
    EXPECT_EQ(selection.exclude_regex, "(/compressed)$");
}

TEST(RecordingManifest, RejectsManifestsRosbagCannotRecord) {
    EXPECT_THROW(parseRecordingManifest(YAML::Load("all_topics: false\n")), std::runtime_error);
    EXPECT_THROW(parseRecordingManifest(YAML::Load("topics: [tf]\n")), std::runtime_error);
    EXPECT_THROW(parseRecordingManifest(YAML::Load("topics: /tf\n")), std::runtime_error);
    // ros2 bag exits at once on exclusions next to a topic list.
    EXPECT_THROW(parseRecordingManifest(YAML::Load("topics: [/tf]\nexclude_regex: x\n")), std::runtime_error);
}

TEST(RecordingManifest, TheInstalledProfilesParse) {
    const std::filesystem::path directory = III_DRONE_MISSION_RECORDING_MANIFEST_DIR;
    for (const auto * profile : {"real", "hil", "sim"}) {
        const auto manifest = loadRecordingManifest(directory / (std::string(profile) + ".yaml"));
        EXPECT_TRUE(manifest.all_topics) << profile;
        EXPECT_TRUE(manifest.include_hidden_topics) << profile;
        EXPECT_EQ(manifest.exclude_regex, "(/compressed|/compressedDepth|/theora|/zstd)$") << profile;
    }
    const auto opti_track = loadRecordingManifest(directory / "opti_track.yaml");
    EXPECT_FALSE(opti_track.all_topics);
    const std::set<std::string> topics(opti_track.topics.begin(), opti_track.topics.end());
    for (const auto * topic : {
            "/opti_track/pose_relay/health", "/opti_track/pose_relay/fresh",
            "/opti_track/pose_relay/calibration", "/fmu/in/vehicle_visual_odometry",
            "/fmu/out/vehicle_land_detected", "/fmu/in/vehicle_command", "/mission/status",
            "/mission/custom_operation/mode_status", "/control/maneuver_controller/reference"}) {
        EXPECT_EQ(topics.count(topic), 1U) << topic;
    }
    // Mission mode status topics come from the missions' overlays.
    for (const auto & topic : opti_track.topics) {
        EXPECT_EQ(topic.rfind("/mission/modes/", 0), std::string::npos) << topic;
    }
}

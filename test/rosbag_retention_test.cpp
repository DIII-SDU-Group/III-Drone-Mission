#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

#include <iii_drone_mission/mission/rosbag_recorder_node/rosbag_retention.hpp>

using iii_drone::mission::rosbag_recorder_node::pruneRecordings;

namespace {

std::filesystem::path makeRecording(
    const std::filesystem::path & root, const std::string & name, std::size_t bytes, int age_s
) {
    const auto directory = root / name;
    std::filesystem::create_directories(directory);
    std::ofstream(directory / (directory.filename().string() + "_0.mcap")) << std::string(bytes, 'x');
    std::ofstream(directory / "metadata.yaml") << "m";
    std::filesystem::last_write_time(
        directory, std::filesystem::file_time_type::clock::now() - std::chrono::seconds(age_s));
    return directory;
}

}  // namespace

// User decision 2026-10-05: keep the newest 10 GB of recordings. Here the cap
// fits the two newest; the older ones go, other directories stay.
TEST(RosbagRetention, KeepsTheNewestRecordingsWithinTheCap) {
    const auto root = std::filesystem::temp_directory_path() / "iii_rosbag_retention_test";
    std::filesystem::remove_all(root);
    makeRecording(root, "newest", 1000, 10);
    makeRecording(root, "second", 1000, 20);
    makeRecording(root, "third", 1000, 30);
    makeRecording(root, "oldest", 10, 40);
    std::filesystem::create_directories(root / "not_a_recording");
    std::ofstream(root / "not_a_recording" / "notes.txt") << std::string(5000, 'n');

    const auto result = pruneRecordings(root, 2500);

    EXPECT_EQ(result.removed, 2u);
    EXPECT_TRUE(std::filesystem::exists(root / "newest"));
    EXPECT_TRUE(std::filesystem::exists(root / "second"));
    // Once the cap is reached every older recording goes, small ones too.
    EXPECT_FALSE(std::filesystem::exists(root / "third"));
    EXPECT_FALSE(std::filesystem::exists(root / "oldest"));
    EXPECT_TRUE(std::filesystem::exists(root / "not_a_recording" / "notes.txt"));
    std::filesystem::remove_all(root);
}

TEST(RosbagRetention, NeverRemovesTheActiveRecording) {
    const auto root = std::filesystem::temp_directory_path() / "iii_rosbag_retention_active_test";
    std::filesystem::remove_all(root);
    const auto active = makeRecording(root, "active", 5000, 100);
    makeRecording(root, "newer", 1000, 10);
    makeRecording(root, "older", 1000, 50);

    const auto result = pruneRecordings(root, 2000, {active});

    EXPECT_TRUE(std::filesystem::exists(active));
    // The active recording already uses the cap: the newest finished one is
    // still kept, the older one goes.
    EXPECT_TRUE(std::filesystem::exists(root / "newer"));
    EXPECT_FALSE(std::filesystem::exists(root / "older"));
    EXPECT_EQ(result.removed, 1u);
    std::filesystem::remove_all(root);
}

// HIL soak run 39: the stopped 13.5 GB recording, larger than the 10 GB cap,
// was removed when it stopped. The newest finished recording always stays.
TEST(RosbagRetention, KeepsTheNewestFinishedRecordingLargerThanTheCap) {
    const auto root = std::filesystem::temp_directory_path() / "iii_rosbag_retention_newest_test";
    std::filesystem::remove_all(root);
    makeRecording(root, "just_stopped", 5000, 5);
    makeRecording(root, "previous", 1000, 500);

    const auto result = pruneRecordings(root, 2000);

    EXPECT_TRUE(std::filesystem::exists(root / "just_stopped"));
    EXPECT_FALSE(std::filesystem::exists(root / "previous"));
    EXPECT_EQ(result.removed, 1u);
    std::filesystem::remove_all(root);
}

// Automatic flight recording: <date>/<segment>/<leaf>/. Retention sees the
// leaves, skips the recordings still being written and removes date and
// segment directories it leaves empty.
TEST(RosbagRetention, FindsRecordingsInTheDateSegmentLayout) {
    const auto root = std::filesystem::temp_directory_path() / "iii_rosbag_retention_nested_test";
    std::filesystem::remove_all(root);
    const auto active = makeRecording(root, "2026-12-01/manual/2026-12-01_14-15-02Z", 5000, 1);
    const auto closing = makeRecording(root, "2026-12-01/opti-track-hover/2026-12-01_14-10-00Z", 5000, 2);
    makeRecording(root, "2026-12-01/opti-track-hover/2026-12-01_14-00-00Z", 1000, 10);
    makeRecording(root, "2026-12-01/manual/2026-12-01_13-00-00Z", 1000, 20);
    makeRecording(root, "2026-11-30/custom-operation/2026-11-30_10-00-00Z", 1000, 30);
    makeRecording(root, "2026-11-30/manual/2026-11-30_09-00-00Z", 1000, 40);
    // An older flat recording counts as well.
    makeRecording(root, "opti_track_hover_20261129_120000", 1000, 50);
    // A segment directory whose ros2 bag has not created its leaf yet.
    std::filesystem::create_directories(root / "2026-12-02" / "manual");

    const auto result = pruneRecordings(root, 12000, {active, closing});

    EXPECT_TRUE(std::filesystem::exists(active));
    EXPECT_TRUE(std::filesystem::exists(closing));
    EXPECT_TRUE(std::filesystem::exists(root / "2026-12-01/opti-track-hover/2026-12-01_14-00-00Z"));
    EXPECT_FALSE(std::filesystem::exists(root / "2026-12-01/manual/2026-12-01_13-00-00Z"));
    EXPECT_FALSE(std::filesystem::exists(root / "opti_track_hover_20261129_120000"));
    // Every recording of 2026-11-30 went, and with them their directories.
    EXPECT_FALSE(std::filesystem::exists(root / "2026-11-30"));
    EXPECT_TRUE(std::filesystem::exists(root / "2026-12-01" / "manual"));
    // Retention only removes directories its removals emptied.
    EXPECT_TRUE(std::filesystem::exists(root / "2026-12-02" / "manual"));
    EXPECT_EQ(result.removed, 4u);
    std::filesystem::remove_all(root);
}

TEST(RosbagRetention, DoesNotDescendIntoARecording) {
    const auto root = std::filesystem::temp_directory_path() / "iii_rosbag_retention_inner_test";
    std::filesystem::remove_all(root);
    const auto newest = makeRecording(root, "2026-12-01/manual/2026-12-01_14-15-02Z", 100, 1);
    // A bag-like file inside a recording is part of it, not another recording.
    std::filesystem::create_directories(newest / "extra");
    std::ofstream(newest / "extra" / "inner.mcap") << "x";
    makeRecording(root, "2026-12-01/manual/2026-12-01_13-00-00Z", 100, 20);

    const auto result = pruneRecordings(root, 150);

    EXPECT_EQ(result.removed, 1u);
    EXPECT_FALSE(std::filesystem::exists(root / "2026-12-01/manual/2026-12-01_13-00-00Z"));
    EXPECT_TRUE(std::filesystem::exists(newest / "extra" / "inner.mcap"));
    std::filesystem::remove_all(root);
}

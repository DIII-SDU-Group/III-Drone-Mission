#include <gtest/gtest.h>

#include <iii_drone_mission/mission/rosbag_recorder_node/rosbag_record_arguments.hpp>

using iii_drone::mission::rosbag_recorder_node::topicSelectionArguments;

namespace {

const std::vector<std::string> kExcludedTypes = {
    "sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"};
const std::string kExcludedRegex = "(/compressed|/compressedDepth|/theora|/zstd)$";

}  // namespace

TEST(RosbagRecordArguments, AllTopicsCarriesTheExclusions) {
    EXPECT_EQ(topicSelectionArguments(true, {}, kExcludedTypes, kExcludedRegex),
        (std::vector<std::string>{"--all-topics",
            "--exclude-topic-types", "sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage",
            "--exclude-regex", kExcludedRegex}));
}

// HIL rehearsal 2026-11-30: ros2 bag rejects exclusions next to a topic list.
TEST(RosbagRecordArguments, TopicListHasNoExclusions) {
    EXPECT_EQ(topicSelectionArguments(false, {"/tf", "/fmu/out/vehicle_status_v1"},
            kExcludedTypes, kExcludedRegex),
        (std::vector<std::string>{"--topics", "/tf", "/fmu/out/vehicle_status_v1"}));
}

TEST(RosbagRecordArguments, AllTopicsWithoutExclusions) {
    EXPECT_EQ(topicSelectionArguments(true, {}, {}, ""),
        (std::vector<std::string>{"--all-topics"}));
}

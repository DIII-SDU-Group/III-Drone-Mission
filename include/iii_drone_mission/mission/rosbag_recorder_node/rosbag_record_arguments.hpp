#pragma once

#include <string>
#include <vector>

namespace iii_drone::mission::rosbag_recorder_node {

// Topic selection of `ros2 bag record`. Exclusions refine an all-topics
// selection only: with an explicit topic list ros2 bag rejects them and exits
// at once ("--exclude-regex argument requires either --all, ..."), which
// ended every recording of the OptiTrack missions half a second after it
// started (HIL rehearsal, 2026-11-30). An explicit list has nothing to exclude.
inline std::vector<std::string> topicSelectionArguments(
    bool all_topics,
    const std::vector<std::string> & topics,
    const std::vector<std::string> & exclude_topic_types,
    const std::string & exclude_regex
) {
    std::vector<std::string> args;
    if (!all_topics) {
        if (!topics.empty()) {
            args.push_back("--topics");
            args.insert(args.end(), topics.begin(), topics.end());
        }
        return args;
    }
    args.push_back("--all-topics");
    if (!exclude_topic_types.empty()) {
        args.push_back("--exclude-topic-types");
        args.insert(args.end(), exclude_topic_types.begin(), exclude_topic_types.end());
    }
    if (!exclude_regex.empty()) {
        args.push_back("--exclude-regex");
        args.push_back(exclude_regex);
    }
    return args;
}

}  // namespace iii_drone::mission::rosbag_recorder_node

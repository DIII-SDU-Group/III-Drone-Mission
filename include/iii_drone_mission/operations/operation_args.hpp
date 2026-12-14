#pragma once

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <vector>

#include <iii_drone_interfaces/msg/waypoint.hpp>
#include <yaml-cpp/yaml.h>

namespace iii_drone {
namespace mission {
namespace operations {

/**
 * @brief The JSON arguments of a Custom Operation goal (arguments_json).
 */
class OperationArgs {
public:
    explicit OperationArgs(const std::string & json) {
        try {
            root_ = json.empty() ? YAML::Node(YAML::NodeType::Map) : YAML::Load(json);
        } catch (const YAML::Exception & error) {
            throw std::runtime_error(std::string("invalid arguments_json: ") + error.what());
        }
        if (!root_ || !root_.IsMap()) {
            throw std::runtime_error("arguments_json must be an object");
        }
    }

    bool has(const std::string & key) const {
        return static_cast<bool>(root_[key]);
    }

    std::string stringValue(const std::string & key, const std::string & fallback) const {
        const auto node = root_[key];
        if (!node) {
            return fallback;
        }
        try {
            return node.as<std::string>();
        } catch (const YAML::Exception & error) {
            throw std::runtime_error("argument '" + key + "' must be a string: " + error.what());
        }
    }

    double doubleValue(const std::string & key, double fallback) const {
        const auto node = root_[key];
        if (!node) {
            return fallback;
        }
        try {
            return node.as<double>();
        } catch (const YAML::Exception & error) {
            throw std::runtime_error("argument '" + key + "' must be numeric: " + error.what());
        }
    }

    int intValue(const std::string & key, int fallback) const {
        const auto node = root_[key];
        if (!node) {
            return fallback;
        }
        try {
            return node.as<int>();
        } catch (const YAML::Exception & error) {
            throw std::runtime_error("argument '" + key + "' must be an integer: " + error.what());
        }
    }

    bool boolValue(const std::string & key, bool fallback) const {
        const auto node = root_[key];
        if (!node) {
            return fallback;
        }
        try {
            return node.as<bool>();
        } catch (const YAML::Exception & error) {
            throw std::runtime_error("argument '" + key + "' must be boolean: " + error.what());
        }
    }

    std::vector<iii_drone_interfaces::msg::Waypoint> waypoints() const {
        const auto nodes = root_["waypoints"];
        if (!nodes || !nodes.IsSequence() || nodes.size() < 1) {
            throw std::runtime_error("argument 'waypoints' must be a non-empty array");
        }

        std::vector<iii_drone_interfaces::msg::Waypoint> result;
        result.reserve(nodes.size());
        for (std::size_t index = 0; index < nodes.size(); ++index) {
            const auto node = nodes[index];
            if (!node.IsMap()) {
                throw std::runtime_error("waypoints[" + std::to_string(index) + "] must be an object");
            }
            const auto position = node["position"] && node["position"].IsMap()
                ? node["position"]
                : node;
            try {
                iii_drone_interfaces::msg::Waypoint waypoint;
                waypoint.position.x = position["x"].as<double>();
                waypoint.position.y = position["y"].as<double>();
                waypoint.position.z = position["z"].as<double>();
                waypoint.yaw = node["yaw"] ? node["yaw"].as<float>() : 0.0F;
                waypoint.transition_mode = node["transition_mode"]
                    ? node["transition_mode"].as<uint8_t>()
                    : iii_drone_interfaces::msg::Waypoint::TRANSITION_BLEND;
                waypoint.blend_radius_m = node["blend_radius_m"]
                    ? node["blend_radius_m"].as<float>()
                    : 0.0F;
                waypoint.speed_limit_m_s = node["speed_limit_m_s"]
                    ? node["speed_limit_m_s"].as<float>()
                    : 0.0F;
                result.push_back(waypoint);
            } catch (const YAML::Exception & error) {
                throw std::runtime_error(
                    "invalid waypoints[" + std::to_string(index) + "]: " + error.what()
                );
            }
        }
        return result;
    }

    double nestedDouble(
        const std::initializer_list<std::string> & path,
        const std::string & flat_key,
        double fallback
    ) const {
        auto node = nested(path);
        if (node) {
            try {
                return node.as<double>();
            } catch (const YAML::Exception & error) {
                if (root_[flat_key]) {
                    return doubleValue(flat_key, fallback);
                }
                try {
                    return std::stod(node.Scalar());
                } catch (const std::exception &) {
                    return fallback;
                }
            }
        }
        return doubleValue(flat_key, fallback);
    }

private:
    YAML::Node root_;

    // A YAML::Node copy shares its node: the former "node = node[key]" walk
    // replaced root_ itself with the first nested value (and inserted missing
    // keys), so every nested argument (a target_transform) and the flat
    // fallback after it read as missing: a Custom Operation object target
    // always had a zero offset, the aircraft on the object (SIM 2026-12-11).
    // reset() rebinds the walking handle; const access never inserts.
    YAML::Node nested(const std::initializer_list<std::string> & path) const {
        YAML::Node node;
        node.reset(root_);
        for (const auto & key : path) {
            if (!node || !node.IsMap()) {
                return YAML::Node(YAML::NodeType::Undefined);
            }
            const YAML::Node & view = node;
            const YAML::Node child = view[key];
            if (!child) {
                // Missing (an invalid node, which reset() would throw on).
                return YAML::Node(YAML::NodeType::Undefined);
            }
            node.reset(child);
        }
        return node;
    }
};

/**
 * @brief The reference frame of a Custom Operation object target
 * (fly_to_object, hover_by_object): the drone frame by default (also for an
 * empty value), as the mission trees use it. Only the drone frame and frames
 * fixed to it are accepted (user decision 2026-12-11); "world" and the other
 * fixed frames of the world tree are refused here with the reason, and Core
 * refuses any frame its TF tree does not attach to the drone.
 */
inline std::string ObjectTargetReferenceFrame(const OperationArgs & args) {
    std::string frame = args.stringValue("reference_frame_id", "drone");
    if (frame.empty()) {
        frame = "drone";
    }
    if (frame == "world" || frame == "map" || frame == "ground") {
        throw std::runtime_error(
            "reference_frame_id '" + frame + "' is refused: fly_to_object and hover_by_object take only the "
            "drone frame 'drone' or a frame fixed to it (e.g. cable_gripper); target_transform is the object "
            "relative to that frame at the target");
    }
    return frame;
}

}  // namespace operations
}  // namespace mission
}  // namespace iii_drone

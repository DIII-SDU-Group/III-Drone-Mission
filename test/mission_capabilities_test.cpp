// Mission capabilities: a missing peripheral refuses only the missions that
// declare its capability, with a reason naming the provider node.

#include <iii_drone_mission/mission/capabilities.hpp>
#include <iii_drone_mission/mission/mission_catalog.hpp>
#include <iii_drone_mission/mission/mission_specification.hpp>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "ros_test_isolation.hpp"

namespace mission = iii_drone::mission;

using lifecycle_msgs::msg::State;
using Clock = std::chrono::steady_clock;

namespace
{

// What supervision passes the executor in the real profile
// (system_spec.SystemProfileSpec.capability_lifecycle_nodes()).
const std::vector<std::string> kRealCapabilityNodes = {
    "overview=/mission/powerline_overview_provider/powerline_overview_provider",
    "overview=/mission/pylon_overview_provider/pylon_overview_provider",
    "payload=/payload/charger_gripper/charger_gripper",
    "perception=/managed_nodes/cable_camera_manager",
    "perception=/perception/hough_transformer/hough_transformer",
    "perception=/perception/pl_dir_computer/pl_dir_computer",
    "perception=/perception/pl_mapper/pl_mapper",
    "perception=/sensor/mmwave/mmwave",
};

// Every mission registered for the real profile.
const std::vector<std::string> kRealMissions = {
    "inspection-production",
    "reach-charge-leave-experimental",
    "field-hover",
    "field-maneuvers",
    "field-cycle",
    "field-mode-loop",
};

std::map<std::string, mission::LifecycleNodeObservation> AllActive(
    const std::map<std::string, std::vector<std::string>> & providers,
    Clock::time_point now
)
{
    std::map<std::string, mission::LifecycleNodeObservation> observations;
    for (const auto & [capability, nodes] : providers) {
        (void)capability;
        for (const auto & node : nodes) {
            auto & observation = observations[node];
            observation.answered = true;
            observation.state_id = State::PRIMARY_STATE_ACTIVE;
            observation.label = "active";
            observation.answered_at = now;
        }
    }
    return observations;
}

std::set<std::string> RefusedMissions(
    const std::map<std::string, mission::LifecycleNodeObservation> & observations,
    const std::map<std::string, std::vector<std::string>> & providers,
    Clock::time_point now
)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    std::set<std::string> refused;
    for (const auto & id : kRealMissions) {
        const auto & entry = catalog->entryForProfile(id, "real");
        const mission::MissionSpecification specification(catalog, entry, nullptr);
        const auto missing = mission::MissingCapabilities(
            specification.required_capabilities(), providers, observations, now, std::chrono::seconds(6));
        if (!mission::CapabilityRefusalReason(entry.id, missing).empty()) {
            refused.insert(entry.id);
        }
    }
    return refused;
}

}  // namespace

TEST(MissionCapabilitiesTest, ParsesTheSupervisionWatchList)
{
    const auto providers = mission::ParseCapabilityLifecycleNodes(kRealCapabilityNodes);
    EXPECT_EQ(providers.at("payload"), (std::vector<std::string>{"/payload/charger_gripper/charger_gripper"}));
    EXPECT_EQ(providers.at("perception").size(), 5U);
    EXPECT_EQ(providers.at("overview").size(), 2U);

    EXPECT_THROW(mission::ParseCapabilityLifecycleNodes({"perception"}), std::invalid_argument);
    EXPECT_THROW(mission::ParseCapabilityLifecycleNodes({"camera=/sensor/camera"}), std::invalid_argument);
    EXPECT_THROW(mission::ParseCapabilityLifecycleNodes({"payload=charger_gripper"}), std::invalid_argument);
    EXPECT_TRUE(mission::ParseCapabilityLifecycleNodes({}).empty());
}

TEST(MissionCapabilitiesTest, EachMissingPeripheralRefusesOnlyTheMissionsThatNeedIt)
{
    const auto providers = mission::ParseCapabilityLifecycleNodes(kRealCapabilityNodes);
    const auto now = Clock::now();
    const std::set<std::string> cable_missions = {"inspection-production", "reach-charge-leave-experimental"};

    // Everything up: nothing is refused.
    EXPECT_TRUE(RefusedMissions(AllActive(providers, now), providers, now).empty());

    // A missing camera: the wrapper's activation failed (inactive), and the
    // perception chain behind it never started (unconfigured).
    auto camera = AllActive(providers, now);
    camera["/managed_nodes/cable_camera_manager"].state_id = State::PRIMARY_STATE_INACTIVE;
    camera["/managed_nodes/cable_camera_manager"].label = "inactive";
    for (const auto * node : {"/perception/hough_transformer/hough_transformer",
                              "/perception/pl_dir_computer/pl_dir_computer",
                              "/perception/pl_mapper/pl_mapper"}) {
        camera[node].state_id = State::PRIMARY_STATE_UNCONFIGURED;
        camera[node].label = "unconfigured";
    }
    EXPECT_EQ(RefusedMissions(camera, providers, now), cable_missions);

    // A missing radar: its configure fails and it ends up finalized.
    auto radar = AllActive(providers, now);
    radar["/sensor/mmwave/mmwave"].state_id = State::PRIMARY_STATE_FINALIZED;
    radar["/sensor/mmwave/mmwave"].label = "finalized";
    EXPECT_EQ(RefusedMissions(radar, providers, now), cable_missions);

    // A missing charger/gripper serial port: its activation fails.
    auto charger = AllActive(providers, now);
    charger["/payload/charger_gripper/charger_gripper"].state_id = State::PRIMARY_STATE_UNCONFIGURED;
    charger["/payload/charger_gripper/charger_gripper"].label = "unconfigured";
    EXPECT_EQ(RefusedMissions(charger, providers, now), cable_missions);

    // The flight-basics missions are never among the refused ones.
    for (const auto * id : {"field-hover", "field-maneuvers", "field-cycle", "field-mode-loop"}) {
        EXPECT_EQ(RefusedMissions(camera, providers, now).count(id), 0U) << id;
        EXPECT_EQ(RefusedMissions(radar, providers, now).count(id), 0U) << id;
        EXPECT_EQ(RefusedMissions(charger, providers, now).count(id), 0U) << id;
    }
}

TEST(MissionCapabilitiesTest, TheReasonNamesTheCapabilityAndTheNodeThatIsDown)
{
    const auto providers = mission::ParseCapabilityLifecycleNodes(kRealCapabilityNodes);
    const auto now = Clock::now();
    auto observations = AllActive(providers, now);
    observations["/payload/charger_gripper/charger_gripper"].state_id = State::PRIMARY_STATE_UNCONFIGURED;
    observations["/payload/charger_gripper/charger_gripper"].label = "unconfigured";
    observations["/sensor/mmwave/mmwave"].problem = "not running";

    const auto missing = mission::MissingCapabilities(
        {"payload", "perception", "overview"}, providers, observations, now, std::chrono::seconds(6));
    ASSERT_EQ(missing.size(), 2U);
    EXPECT_EQ(
        mission::CapabilityRefusalReason("inspection-production", missing),
        "mission inspection-production needs payload, which is not active (charger_gripper: unconfigured); "
        "and perception, which is not active (mmwave: not running); see `iii system status`"
    );
}

TEST(MissionCapabilitiesTest, StaleOrMissingAnswersCountAsNotActive)
{
    const auto providers = mission::ParseCapabilityLifecycleNodes({"payload=/payload/charger_gripper/charger_gripper"});
    const auto now = Clock::now();

    EXPECT_EQ(
        mission::MissingCapabilities({"payload"}, providers, {}, now, std::chrono::seconds(6)).at(0).detail,
        "charger_gripper: not checked yet"
    );
    auto observations = AllActive(providers, now - std::chrono::seconds(10));
    EXPECT_EQ(
        mission::MissingCapabilities({"payload"}, providers, observations, now, std::chrono::seconds(6)).at(0).detail,
        "charger_gripper: no recent answer"
    );
}

TEST(MissionCapabilitiesTest, ACapabilityTheProfileDoesNotProvideIsAvailable)
{
    // HIL: the workstation simulates the payload; no onboard node provides it.
    const auto providers = mission::ParseCapabilityLifecycleNodes(
        {"perception=/perception/pl_mapper/pl_mapper"});
    const auto now = Clock::now();
    EXPECT_TRUE(mission::MissingCapabilities({"payload"}, providers, {}, now, std::chrono::seconds(6)).empty());
    // And without a monitor (opti_track, or no supervision) nothing is refused.
    mission::CapabilityGate::Process().Clear();
    EXPECT_EQ(mission::CapabilityGate::Process().RefusalFor("inspection-production", {"payload", "perception"}), "");
}

TEST(MissionCapabilitiesTest, TheMonitorReadsLifecycleStatesWithoutBlocking)
{
    iii_drone_test::IsolatedInit();
    {
        auto camera = std::make_shared<rclcpp_lifecycle::LifecycleNode>("cable_camera_manager", "/managed_nodes");
        auto charger = std::make_shared<rclcpp_lifecycle::LifecycleNode>("charger_gripper", "/payload/charger_gripper");
        auto executor_node = std::make_shared<rclcpp::Node>("capability_monitor_test");
        camera->configure();
        camera->activate();
        charger->configure();  // its activation failed: inactive

        auto monitor = mission::CapabilityMonitor::Create(
            *executor_node,
            mission::ParseCapabilityLifecycleNodes({
                "perception=/managed_nodes/cable_camera_manager",
                "payload=/payload/charger_gripper/charger_gripper",
                "overview=/mission/pylon_overview_provider/pylon_overview_provider",
            })
        );

        rclcpp::executors::MultiThreadedExecutor executor;
        executor.add_node(camera->get_node_base_interface());
        executor.add_node(charger->get_node_base_interface());
        executor.add_node(executor_node);
        std::thread spinner([&executor]() { executor.spin(); });

        std::vector<mission::MissingCapability> missing;
        const auto deadline = Clock::now() + std::chrono::seconds(20);
        while (Clock::now() < deadline) {
            monitor->Poll();
            missing = monitor->Missing({"payload", "perception", "overview"});
            if (missing.size() == 2U &&
                missing[0].detail.find("not checked") == std::string::npos &&
                missing[1].detail.find("not checked") == std::string::npos) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        executor.cancel();
        spinner.join();

        ASSERT_EQ(missing.size(), 2U);
        EXPECT_EQ(missing[0].capability, "overview");
        EXPECT_EQ(missing[0].detail, "pylon_overview_provider: not running");
        EXPECT_EQ(missing[1].capability, "payload");
        EXPECT_EQ(missing[1].detail, "charger_gripper: inactive");
    }
    rclcpp::shutdown();
}

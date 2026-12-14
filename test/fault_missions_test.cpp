// The field-test missions added for 2026-12-04: the fault-injection
// exercises (fault-*), the P2 approach without contact and the F9 endurance
// hover. Registration, modes, the faults each exercise arms, and the proof
// that production missions are unaffected: no other mission can inject, and
// every production mode a fault exercise runs is the production tree itself.

#include <iii_drone_mission/behavior/action_nodes/inject_fault_action_node.hpp>
#include <iii_drone_mission/behavior/behavior_node_registry.hpp>
#include <iii_drone_mission/mission/fault_injector.hpp>
#include <iii_drone_mission/mission/mission_catalog.hpp>
#include <iii_drone_mission/mission/mission_specification.hpp>

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/contrib/json.hpp>

#include <gtest/gtest.h>

#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace mission = iii_drone::mission;
namespace behavior = iii_drone::behavior;

namespace
{

constexpr std::size_t kMaximumModeNameLength = 24;

// Fault exercise -> the production mission whose modes it runs after arming.
const std::map<std::string, std::string> kFaultMissions = {
    {"fault-start-state-retry", "inspection-production"},
    {"fault-battery-topic-missing", "inspection-production"},
    {"fault-battery-low-recharge", "inspection-production"},
    {"fault-manual-recharge", "inspection-production"},
    {"fault-charger-status-missing", "inspection-production"},
    {"fault-powerline-not-detected", "reach-charge-leave-experimental"},
    {"fault-cable-yaw-unsettled", "reach-charge-leave-experimental"},
    {"fault-cable-landing-abort", "reach-charge-leave-experimental"},
    {"fault-cable-takeoff-retry", "reach-charge-leave-experimental"},
    {"fault-gripper-close-not-sent", "reach-charge-leave-experimental"},
    {"fault-cable-push-failed", "reach-charge-leave-experimental"},
    {"fault-release-thrust-drop", "reach-charge-leave-experimental"},
    {"fault-release-confirm-timeout", "reach-charge-leave-experimental"},
    {"fault-open-confirm-timeout", "reach-charge-leave-experimental"},
};

// The faults each exercise arms: fault kind @ mode.
const std::map<std::string, std::multiset<std::string>> kArmedFaults = {
    {"fault-start-state-retry", {"current_state_unavailable@inspection_demo"}},
    {"fault-battery-topic-missing", {"battery_voltage_missing@inspection_demo"}},
    {"fault-battery-low-recharge", {
        "battery_voltage_low@inspection_demo", "operator_intent@cable_charging", "operator_intent@cable_charging"}},
    {"fault-manual-recharge", {"operator_intent@inspection_demo", "operator_intent@cable_charging"}},
    {"fault-charger-status-missing", {
        "battery_voltage_low@inspection_demo", "charger_status_missing@cable_charging",
        "operator_intent@cable_charging"}},
    {"fault-powerline-not-detected", {"powerline_not_detected@reach_cable"}},
    {"fault-cable-yaw-unsettled", {"cable_yaw_unsettled@reach_cable"}},
    {"fault-cable-landing-abort", {"cable_landing_aborted@reach_cable"}},
    {"fault-cable-takeoff-retry", {"operator_intent@cable_charging", "cable_takeoff_rejected@leave_cable"}},
    {"fault-gripper-close-not-sent", {"gripper_close_not_sent@reach_cable"}},
    {"fault-cable-push-failed", {"operator_intent@cable_charging", "cable_push_failed@leave_cable"}},
    {"fault-release-thrust-drop", {"operator_intent@cable_charging", "release_thrust_drop@leave_cable"}},
    {"fault-release-confirm-timeout", {"cable_landing_aborted@reach_cable", "release_hover_unconfirmed@reach_cable"}},
    {"fault-open-confirm-timeout", {"cable_landing_aborted@reach_cable", "release_open_unconfirmed@reach_cable"}},
};

const std::vector<std::string> kNewMissions = {
    "fault-start-state-retry", "fault-battery-topic-missing", "fault-battery-low-recharge",
    "fault-manual-recharge", "fault-charger-status-missing", "fault-powerline-not-detected",
    "fault-cable-yaw-unsettled", "fault-cable-landing-abort", "fault-cable-takeoff-retry",
    "fault-gripper-close-not-sent", "fault-cable-push-failed", "fault-release-thrust-drop",
    "powerline-approach-experimental", "field-endurance-hover",
    // Cable landing rework (2026-12-11): the release deadline and the OPEN confirmation.
    "fault-release-confirm-timeout", "fault-open-confirm-timeout",
};

mission::MissionSpecification Specification(
    const mission::MissionCatalog::SharedPtr & catalog,
    const std::string & id,
    const std::string & profile = "real"
)
{
    return mission::MissionSpecification(catalog, catalog->entryForProfile(id, profile), nullptr);
}

std::string ReadFile(const std::string & path)
{
    std::ifstream stream(path);
    std::stringstream content;
    content << stream.rdbuf();
    return content.str();
}

std::vector<std::string> AllCatalogIds(const mission::MissionCatalog::SharedPtr & catalog)
{
    const auto document = nlohmann::json::parse(catalog->catalogJson("sim", true));
    std::vector<std::string> ids;
    for (const auto & entry : document.at("entries")) {
        ids.push_back(entry.at("id").get<std::string>());
    }
    return ids;
}

// Records each InjectFault's ports; every other III node succeeds.
struct InjectRecord
{
    std::string fault;
    std::string mode;
    double duration_s = 0.0;
    int count = 0;
};

class RecordingInject : public BT::SyncActionNode
{
public:
    RecordingInject(const std::string & name, const BT::NodeConfig & config, std::vector<InjectRecord> * records)
    : BT::SyncActionNode(name, config), records_(records) {}

    static BT::PortsList providedPorts() { return behavior::InjectFaultActionNode::providedPorts(); }

    BT::NodeStatus tick() override
    {
        InjectRecord record;
        record.fault = getInput<std::string>("fault").value();
        record.mode = getInput<std::string>("mode").value();
        record.duration_s = getInput<double>("duration_s").value();
        record.count = getInput<int>("count").value_or(0);
        records_->push_back(record);
        return BT::NodeStatus::SUCCESS;
    }

private:
    std::vector<InjectRecord> * records_;
};

class Succeed : public BT::SyncActionNode
{
public:
    Succeed(const std::string & name, const BT::NodeConfig & config) : BT::SyncActionNode(name, config) {}
    BT::NodeStatus tick() override { return BT::NodeStatus::SUCCESS; }
};

// The III nodes as stand-ins, except InjectFault: recording or the real one.
void RegisterArmNodes(BT::BehaviorTreeFactory & factory, std::vector<InjectRecord> * records)
{
    for (const auto & manifest : behavior::CustomBehaviorNodeManifests()) {
        if (manifest.registration_ID == "InjectFault") {
            if (records != nullptr) {
                factory.registerBuilder(manifest, [records](const std::string & name, const BT::NodeConfig & config) {
                    return std::make_unique<RecordingInject>(name, config, records);
                });
            } else {
                factory.registerNodeType<behavior::InjectFaultActionNode>(
                    "InjectFault", std::shared_ptr<rclcpp::Node>());
            }
        } else if (manifest.type == BT::NodeType::ACTION || manifest.type == BT::NodeType::CONDITION) {
            factory.registerBuilder(manifest, [](const std::string & name, const BT::NodeConfig & config) {
                return std::make_unique<Succeed>(name, config);
            });
        }
    }
}

}  // namespace

TEST(FieldTestMissions, RegisteredExperimentalForRealSimAndHilWithoutChangingTheDefaults)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    for (const auto & profile : {"real", "sim", "hil"}) {
        EXPECT_EQ(catalog->defaultEntry(profile).id, "inspection-production");
    }
    for (const auto & id : kNewMissions) {
        const auto & entry = catalog->entry(id);
        EXPECT_EQ(entry.profiles, (std::vector<std::string>{"hil", "real", "sim"})) << id;
        EXPECT_TRUE(entry.default_for.empty()) << id;
        EXPECT_EQ(entry.classification, "experimental") << id;
        EXPECT_THROW(catalog->entryForProfile(id, "opti_track"), std::exception) << id;
    }
}

TEST(FieldTestMissions, DeclareTheCapabilitiesTheyNeed)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    const std::vector<std::string> all = {"overview", "payload", "perception"};
    for (const auto & [id, production] : kFaultMissions) {
        EXPECT_EQ(Specification(catalog, id).required_capabilities(), all) << id;
    }
    EXPECT_EQ(
        Specification(catalog, "powerline-approach-experimental").required_capabilities(),
        (std::vector<std::string>{"overview", "perception"}));
    EXPECT_TRUE(Specification(catalog, "field-endurance-hover").required_capabilities().empty());
}

TEST(FieldTestMissions, ModeNamesFitPX4)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    for (const auto & id : kNewMissions) {
        std::set<std::string> names;
        for (const auto & entry : Specification(catalog, id).entries()) {
            EXPECT_LE(entry.mode_name.size(), kMaximumModeNameLength) << entry.mode_name;
            EXPECT_TRUE(names.insert(entry.mode_name).second) << id << ": " << entry.mode_name;
        }
    }
}

TEST(FieldTestMissions, OnlyFaultMissionsCanInjectAFault)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    std::size_t injecting = 0;
    for (const auto & id : AllCatalogIds(catalog)) {
        const auto & entry = catalog->entry(id);
        bool uses_inject = false;
        for (const auto & asset : entry.assets) {
            if (asset.kind != "behavior_tree") {
                continue;
            }
            const auto xml = ReadFile(catalog->resolveAsset(asset.asset_id).string());
            uses_inject = uses_inject || xml.find("<InjectFault") != std::string::npos;
        }
        const bool fault_mission = id.rfind("fault-", 0) == 0;
        EXPECT_EQ(uses_inject, fault_mission) << id;
        if (uses_inject) {
            ++injecting;
            EXPECT_NE(entry.classification, "production") << id;
            EXPECT_TRUE(entry.default_for.empty()) << id;
        }
    }
    EXPECT_EQ(injecting, kFaultMissions.size());
}

TEST(FieldTestMissions, FaultExercisesRunTheProductionTreesUnchanged)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    for (const auto & [id, production_id] : kFaultMissions) {
        SCOPED_TRACE(id);
        const auto exercise = Specification(catalog, id);
        const auto production = Specification(catalog, production_id);
        EXPECT_EQ(exercise.executor_owned_mode(), "fault_arm");
        const auto arm = exercise.GetMissionSpecificationEntry("fault_arm");
        EXPECT_FALSE(arm.allow_activate_when_disarmed);
        EXPECT_EQ(arm.next_mode, production.executor_owned_mode());

        std::set<std::string> production_keys;
        for (const auto & entry : production.entries()) {
            production_keys.insert(entry.key);
            const auto copy = exercise.GetMissionSpecificationEntry(entry.key);
            // Content-addressed: the same asset path is the same bytes.
            EXPECT_EQ(copy.behavior_tree_xml_file, entry.behavior_tree_xml_file) << entry.key;
            EXPECT_EQ(copy.mode_name, entry.mode_name) << entry.key;
            EXPECT_EQ(copy.next_mode, entry.next_mode) << entry.key;
            EXPECT_EQ(copy.allow_activate_when_disarmed, entry.allow_activate_when_disarmed) << entry.key;
        }
        std::set<std::string> exercise_keys;
        for (const auto & entry : exercise.entries()) {
            exercise_keys.insert(entry.key);
        }
        production_keys.insert("fault_arm");
        EXPECT_EQ(exercise_keys, production_keys);
    }
}

TEST(FieldTestMissions, EachExerciseArmsItsBoundedFaultsForLaterModes)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    for (const auto & [id, production_id] : kFaultMissions) {
        SCOPED_TRACE(id);
        const auto exercise = Specification(catalog, id);
        std::vector<InjectRecord> records;
        BT::BehaviorTreeFactory factory;
        RegisterArmNodes(factory, &records);
        auto tree = factory.createTreeFromFile(exercise.GetMissionSpecificationEntry("fault_arm").behavior_tree_xml_file);
        EXPECT_EQ(tree.tickWhileRunning(), BT::NodeStatus::SUCCESS);

        std::multiset<std::string> armed;
        for (const auto & record : records) {
            armed.insert(record.fault + "@" + record.mode);
            EXPECT_GT(record.duration_s, 0.0);
            EXPECT_LE(record.duration_s, mission::FaultInjector::kMaxDurationS);
            EXPECT_NE(record.mode, "fault_arm");
            EXPECT_NO_THROW(exercise.GetMissionSpecificationEntry(record.mode)) << record.mode;
        }
        EXPECT_EQ(armed, kArmedFaults.at(id));
    }
}

// The retries-exhausted exercise aborts every attempt, whatever
// /behavior/cable_landing_max_attempts says (its maximum is 10); the two
// release exercises abort only the first landing, so they end after one
// attempt in the branch they exist for.
TEST(FieldTestMissions, LandingAbortsCoverTheAttemptsEachExerciseNeeds)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    const std::map<std::string, int> expected = {
        {"fault-cable-landing-abort", 10},
        {"fault-release-confirm-timeout", 1},
        {"fault-open-confirm-timeout", 1},
    };
    for (const auto & [id, count] : expected) {
        SCOPED_TRACE(id);
        std::vector<InjectRecord> records;
        BT::BehaviorTreeFactory factory;
        RegisterArmNodes(factory, &records);
        auto tree = factory.createTreeFromFile(
            Specification(catalog, id).GetMissionSpecificationEntry("fault_arm").behavior_tree_xml_file);
        EXPECT_EQ(tree.tickWhileRunning(), BT::NodeStatus::SUCCESS);
        bool found = false;
        for (const auto & record : records) {
            if (record.fault == "cable_landing_aborted") {
                found = true;
                EXPECT_EQ(record.count, count);
            } else if (record.fault.rfind("release_", 0) == 0) {
                EXPECT_EQ(record.count, 1) << record.fault;
            }
        }
        EXPECT_TRUE(found);
    }
}

TEST(FieldTestMissions, ArmModeArmsOnlyForItsOwnMissionAndTheRunEndClearsIt)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    auto & injector = mission::FaultInjector::Instance();
    for (const auto & [id, production_id] : kFaultMissions) {
        SCOPED_TRACE(id);
        const auto tree_file =
            Specification(catalog, id).GetMissionSpecificationEntry("fault_arm").behavior_tree_xml_file;

        // Selected under a production mission the arm mode fails (Hold).
        injector.SetPermittedMission(production_id);
        {
            BT::BehaviorTreeFactory factory;
            RegisterArmNodes(factory, nullptr);
            auto tree = factory.createTreeFromFile(tree_file);
            EXPECT_EQ(tree.tickWhileRunning(), BT::NodeStatus::FAILURE);
        }
        EXPECT_FALSE(injector.AnyArmed());

        injector.SetPermittedMission(id);
        {
            BT::BehaviorTreeFactory factory;
            RegisterArmNodes(factory, nullptr);
            auto tree = factory.createTreeFromFile(tree_file);
            EXPECT_EQ(tree.tickWhileRunning(), BT::NodeStatus::SUCCESS);
        }
        EXPECT_EQ(injector.ArmedCount(), kArmedFaults.at(id).size());
        EXPECT_EQ(injector.ClearAll(), kArmedFaults.at(id).size());
        EXPECT_FALSE(injector.AnyArmed());
    }
    injector.SetPermittedMission("");
}

TEST(FieldTestMissions, PowerlineApproachNeverTouchesTheCable)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    const auto specification = Specification(catalog, "powerline-approach-experimental");
    ASSERT_EQ(specification.entries().size(), 1U);
    const auto entry = specification.entries().front();
    EXPECT_FALSE(entry.allow_activate_when_disarmed);
    EXPECT_TRUE(entry.next_mode.empty());
    const auto xml = ReadFile(entry.behavior_tree_xml_file);
    for (const auto & node : {"CableLanding", "CableTakeoff", "GripperCommand", "HoverOnCable", "ModeExecutorAction", "InjectFault"}) {
        EXPECT_EQ(xml.find(std::string("\"") + node + "\""), std::string::npos) << node;
        EXPECT_EQ(xml.find(std::string("<") + node), std::string::npos) << node;
    }
    EXPECT_NE(xml.find("ID=\"FlyToObject\""), std::string::npos);
    EXPECT_NE(xml.find("ID=\"HoverByObject\""), std::string::npos);
}

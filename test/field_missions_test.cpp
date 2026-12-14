// The outdoor flight-basics missions (field-*): registration, modes, and the
// geometry their trees fly relative to the mission origin.

#include <iii_drone_mission/behavior/action_nodes/mission_origin_nodes.hpp>
#include <iii_drone_mission/behavior/behavior_node_registry.hpp>
#include <iii_drone_mission/behavior/port_types.hpp>
#include <iii_drone_mission/mission/mission_catalog.hpp>
#include <iii_drone_mission/mission/mission_specification.hpp>

#include <behaviortree_cpp/bt_factory.h>

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace mission = iii_drone::mission;
namespace behavior = iii_drone::behavior;

using iii_drone::types::point_t;

namespace
{

// PX4 RegisterExtComponentRequest carries the mode name in char[25].
constexpr std::size_t kMaximumModeNameLength = 24;
constexpr float kPi = 3.14159265F;

// Where the stand-in StoreMissionOrigin puts the mission origin: a ground
// point away from the world origin (as outdoors, where the world origin is
// the EKF origin) and a heading that is not a multiple of 90 degrees.
const point_t kOrigin(12.0F, -7.0F, 0.6F);
constexpr float kOriginYaw = 0.7F;

const std::vector<std::string> kFieldMissions = {
    "field-hover",
    "field-maneuvers",
    "field-cycle",
    "field-mode-loop",
    "field-endurance-hover",
};

struct Target
{
    std::string node;
    std::string frame_id;
    point_t position;
    float yaw;
};

// Stands in for every III action with its authoritative manifest, except the
// mission-origin nodes: the offset nodes run for real and StoreMissionOrigin
// stores kOrigin. BlackboardBool fails, so every maneuver branch is ticked.
class RecordingAction : public BT::SyncActionNode
{
public:
    RecordingAction(
        const std::string & name,
        const BT::NodeConfig & config,
        std::string id,
        std::vector<Target> * targets,
        std::vector<float> * takeoff_altitudes
    ) : BT::SyncActionNode(name, config), id_(std::move(id)), targets_(targets),
        takeoff_altitudes_(takeoff_altitudes) {}

    BT::NodeStatus tick() override
    {
        if (id_ == "BlackboardBool") {
            return BT::NodeStatus::FAILURE;
        }
        if (id_ == "WaitForPX4Airborne") {
            // On the ground: the probe fails, so the takeoff branch runs.
            const auto probe = getInput<bool>("probe");
            return probe && *probe ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
        }
        if (id_ == "StoreMissionOrigin") {
            setOutput("origin", kOrigin);
            setOutput("origin_yaw", kOriginYaw);
            return BT::NodeStatus::SUCCESS;
        }
        if (id_ == "ModeExecutorAction") {
            const auto altitude = getInput<float>("takeoff_altitude");
            if (altitude) {
                takeoff_altitudes_->push_back(*altitude);
            }
        }
        if (id_ == "FlyToPosition") {
            const auto frame_id = getInput<std::string>("frame_id");
            const auto position = getInput<point_t>("target_position");
            const auto yaw = getInput<float>("target_yaw");
            if (!frame_id || !position || !yaw) {
                throw std::runtime_error(name() + ": FlyToPosition input is unavailable");
            }
            targets_->push_back({name(), *frame_id, *position, *yaw});
        }
        if (id_ == "FollowWaypointPath") {
            const auto frame_id = getInput<std::string>("frame_id");
            const auto waypoints = getInput<BT::SharedQueue<point_t>>("waypoints");
            const auto yaw = getInput<float>("target_yaw");
            if (!frame_id || !waypoints || !*waypoints || (*waypoints)->empty() || !yaw) {
                throw std::runtime_error(name() + ": FollowWaypointPath input is unavailable");
            }
            // Paths fly at the parameter set's interpolation limits: a tree
            // sets no speed of its own.
            EXPECT_EQ(config().input_ports.count("nominal_speed_m_s"), 0U) << name();
            for (const auto & waypoint : **waypoints) {
                targets_->push_back({name(), *frame_id, waypoint, *yaw});
            }
        }
        return BT::NodeStatus::SUCCESS;
    }

private:
    std::string id_;
    std::vector<Target> * targets_;
    std::vector<float> * takeoff_altitudes_;
};

class PassThroughDecorator : public BT::DecoratorNode
{
public:
    PassThroughDecorator(const std::string & name, const BT::NodeConfig & config)
    : BT::DecoratorNode(name, config) {}

    BT::NodeStatus tick() override
    {
        return child()->executeTick();
    }
};

void RegisterNodes(BT::BehaviorTreeFactory & factory, std::vector<Target> * targets, std::vector<float> * takeoffs)
{
    for (const auto & manifest : behavior::CustomBehaviorNodeManifests()) {
        const auto id = manifest.registration_ID;
        if (id == "OffsetFromOrigin" || id == "OffsetPathFromOrigin") {
            continue;
        }
        if (manifest.type == BT::NodeType::DECORATOR) {
            factory.registerBuilder(manifest, [](const std::string & name, const BT::NodeConfig & config) {
                return std::make_unique<PassThroughDecorator>(name, config);
            });
        } else if (manifest.type == BT::NodeType::ACTION || manifest.type == BT::NodeType::CONDITION) {
            factory.registerBuilder(manifest, [id, targets, takeoffs](const std::string & name, const BT::NodeConfig & config) {
                return std::make_unique<RecordingAction>(name, config, id, targets, takeoffs);
            });
        } else {
            throw std::logic_error("no stand-in for behavior node type of " + id);
        }
    }
    behavior::RegisterMissionOriginOffsetNodes(factory);
}

mission::MissionSpecification Specification(
    const mission::MissionCatalog::SharedPtr & catalog,
    const std::string & id,
    const std::string & profile = "real"
)
{
    return mission::MissionSpecification(catalog, catalog->entryForProfile(id, profile), nullptr);
}

// Runs a mission's modes in order (the executor's run): one global
// blackboard, each mode's tree on a child of it.
std::vector<Target> FlyMission(
    const mission::MissionCatalog::SharedPtr & catalog,
    const std::string & id,
    std::vector<float> * takeoffs
)
{
    auto specification = Specification(catalog, id);
    auto global = BT::Blackboard::create();
    std::vector<Target> targets;
    std::set<std::string> flown;
    std::string key = specification.executor_owned_mode();
    while (!key.empty() && flown.insert(key).second) {
        const auto entry = specification.GetMissionSpecificationEntry(key);
        BT::BehaviorTreeFactory factory;
        RegisterNodes(factory, &targets, takeoffs);
        auto tree = factory.createTreeFromFile(entry.behavior_tree_xml_file, BT::Blackboard::create(global));
        EXPECT_EQ(tree.tickWhileRunning(), BT::NodeStatus::SUCCESS) << id << " mode " << key;
        key = entry.next_mode;
    }
    return targets;
}

point_t InOriginFrame(const point_t & world)
{
    const float dx = world[0] - kOrigin[0];
    const float dy = world[1] - kOrigin[1];
    point_t local;
    local[0] = std::cos(kOriginYaw) * dx + std::sin(kOriginYaw) * dy;
    local[1] = -std::sin(kOriginYaw) * dx + std::cos(kOriginYaw) * dy;
    local[2] = world[2] - kOrigin[2];
    return local;
}

float YawDifference(float a, float b)
{
    return std::fabs(behavior::WrapYaw(a - b));
}

}  // namespace

TEST(FieldMissionsTest, RegisteredExperimentalForRealSimAndHilWithoutChangingTheDefaults)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    EXPECT_EQ(catalog->defaultEntry("real").id, "inspection-production");
    EXPECT_EQ(catalog->defaultEntry("sim").id, "inspection-production");
    EXPECT_EQ(catalog->defaultEntry("hil").id, "inspection-production");
    for (const auto & id : kFieldMissions) {
        const auto & entry = catalog->entry(id);
        EXPECT_EQ(entry.profiles, (std::vector<std::string>{"hil", "real", "sim"})) << id;
        EXPECT_TRUE(entry.default_for.empty()) << id;
        // Experimental, not test: the field-candidate catalog carries it and
        // the Pi's installed (local) catalog loads it.
        EXPECT_EQ(entry.classification, "experimental") << id;
        EXPECT_NO_THROW(catalog->entryForProfile(id, "real")) << id;
        EXPECT_THROW(catalog->entryForProfile(id, "opti_track"), std::exception) << id;
    }
}

TEST(FieldMissionsTest, NeedNoCapabilitiesWhileTheCableMissionsNeedThemAll)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    for (const auto & id : kFieldMissions) {
        EXPECT_TRUE(Specification(catalog, id).required_capabilities().empty()) << id;
    }
    const std::vector<std::string> all = {"overview", "payload", "perception"};
    EXPECT_EQ(Specification(catalog, "inspection-production").required_capabilities(), all);
    EXPECT_EQ(Specification(catalog, "reach-charge-leave-experimental").required_capabilities(), all);
}

TEST(FieldMissionsTest, ModeKeysAndNamesAreUniqueAndFitPX4)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    std::set<std::string> keys;
    std::set<std::string> names;
    for (const auto & id : kFieldMissions) {
        for (const auto & entry : Specification(catalog, id).entries()) {
            EXPECT_LE(entry.mode_name.size(), kMaximumModeNameLength) << entry.mode_name;
            EXPECT_TRUE(keys.insert(entry.key).second) << entry.key;
            EXPECT_TRUE(names.insert(entry.mode_name).second) << entry.mode_name;
        }
    }
    for (const auto & id : {"opti-track-hover", "opti-track-maneuvers", "opti-track-cycle", "opti-track-mode-loop"}) {
        for (const auto & entry : Specification(catalog, id, "sim").entries()) {
            EXPECT_EQ(keys.count(entry.key), 0U) << entry.key;
            EXPECT_EQ(names.count(entry.mode_name), 0U) << entry.mode_name;
        }
    }
}

TEST(FieldMissionsTest, EveryTargetIsAModestOffsetFromTheMissionOrigin)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    for (const auto & id : kFieldMissions) {
        SCOPED_TRACE(id);
        std::vector<float> takeoffs;
        const auto targets = FlyMission(catalog, id, &takeoffs);
        ASSERT_FALSE(targets.empty());
        for (const auto & target : targets) {
            EXPECT_EQ(target.frame_id, "world") << target.node;
            const point_t local = InOriginFrame(target.position);
            // About 3 m above the take-off point, never lower, at most 4 m.
            EXPECT_GE(local[2], 3.0F - 1e-4F) << target.node;
            EXPECT_LE(local[2], 4.0F + 1e-4F) << target.node;
            EXPECT_LE(std::hypot(local[0], local[1]), 2.5F + 1e-4F) << target.node;
        }
        const bool takes_off = id == "field-cycle" || id == "field-mode-loop" || id == "field-endurance-hover";
        EXPECT_EQ(takeoffs, takes_off ? std::vector<float>{3.0F} : std::vector<float>{});
    }
}

TEST(FieldMissionsTest, HoverMovesOnlyVerticallyAboveTheHandoverPointAtTheStartHeading)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    std::vector<float> takeoffs;
    const auto targets = FlyMission(catalog, "field-hover", &takeoffs);
    ASSERT_EQ(targets.size(), 3U);
    const std::vector<float> heights = {3.0F, 4.0F, 3.0F};
    for (std::size_t index = 0; index < targets.size(); ++index) {
        const point_t local = InOriginFrame(targets[index].position);
        EXPECT_NEAR(local[0], 0.0F, 1e-4F);
        EXPECT_NEAR(local[1], 0.0F, 1e-4F);
        EXPECT_NEAR(local[2], heights[index], 1e-4F);
        EXPECT_LT(YawDifference(targets[index].yaw, kOriginYaw), 1e-4F);
    }
    EXPECT_TRUE(takeoffs.empty());
}

TEST(FieldMissionsTest, ManeuversStepTheYawRelativeToTheStartHeading)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    std::vector<float> takeoffs;
    const auto targets = FlyMission(catalog, "field-maneuvers", &takeoffs);
    std::vector<float> yaw_steps;
    for (const auto & target : targets) {
        if (target.node.rfind("yaw_to_", 0) == 0) {
            yaw_steps.push_back(behavior::WrapYaw(target.yaw - kOriginYaw));
        }
    }
    ASSERT_EQ(yaw_steps.size(), 4U);
    EXPECT_NEAR(yaw_steps[0], kPi / 2.0F, 1e-4F);
    EXPECT_NEAR(std::fabs(yaw_steps[1]), kPi, 1e-4F);
    EXPECT_NEAR(yaw_steps[2], -kPi / 2.0F, 1e-4F);
    EXPECT_NEAR(yaw_steps[3], 0.0F, 1e-4F);
}

TEST(FieldMissionsTest, EnduranceHoversStraightAboveTheTakeoffPointThenLands)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    std::vector<float> takeoffs;
    const auto targets = FlyMission(catalog, "field-endurance-hover", &takeoffs);
    ASSERT_EQ(targets.size(), 1U);
    const point_t local = InOriginFrame(targets.front().position);
    EXPECT_NEAR(local[0], 0.0F, 1e-4F);
    EXPECT_NEAR(local[1], 0.0F, 1e-4F);
    EXPECT_NEAR(local[2], 3.0F, 1e-4F);
    EXPECT_LT(YawDifference(targets.front().yaw, kOriginYaw), 1e-4F);
    EXPECT_EQ(takeoffs, (std::vector<float>{3.0F}));
}

TEST(FieldMissionsTest, CycleTakesOffToThreeMetresAndShuttlesAlongTheStartHeading)
{
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    std::vector<float> takeoffs;
    const auto targets = FlyMission(catalog, "field-cycle", &takeoffs);
    std::vector<point_t> shuttle;
    for (const auto & target : targets) {
        if (target.node == "fly_to_forward_end" || target.node == "fly_to_back_end") {
            shuttle.push_back(InOriginFrame(target.position));
            const float travel = target.node == "fly_to_forward_end" ? 0.0F : kPi;
            EXPECT_LT(YawDifference(target.yaw, kOriginYaw + travel), 1e-4F) << target.node;
        }
    }
    ASSERT_EQ(shuttle.size(), 2U);
    EXPECT_EQ(takeoffs, (std::vector<float>{3.0F}));
    EXPECT_NEAR(shuttle[0][0], 2.0F, 1e-4F);
    EXPECT_NEAR(shuttle[0][1], 0.0F, 1e-4F);
    EXPECT_NEAR(shuttle[1][0], -2.0F, 1e-4F);
}

TEST(FieldMissionsTest, ALaterModeWithoutTheStoredOriginFails)
{
    // Field Shuttle selected on its own: the executor's global blackboard has
    // no origin (it is cleared when a run ends), so the mode fails instead of
    // flying somewhere else.
    const auto catalog = mission::MissionCatalog::LoadInstalled();
    const auto entry = Specification(catalog, "field-cycle").GetMissionSpecificationEntry("field_cycle_shuttle");
    std::vector<Target> targets;
    std::vector<float> takeoffs;
    BT::BehaviorTreeFactory factory;
    RegisterNodes(factory, &targets, &takeoffs);
    auto tree = factory.createTreeFromFile(entry.behavior_tree_xml_file, BT::Blackboard::create(BT::Blackboard::create()));
    EXPECT_EQ(tree.tickWhileRunning(), BT::NodeStatus::FAILURE);
    EXPECT_TRUE(targets.empty());
}

TEST(MissionOriginNodesTest, OffsetsAreForwardLeftUpInTheOriginHeading)
{
    const point_t origin(1.0F, 2.0F, 0.5F);
    const point_t forward(2.0F, 0.0F, 3.0F);
    const point_t left(0.0F, 1.0F, 3.0F);

    const auto east = behavior::OffsetFromOrigin(origin, 0.0F, forward);
    EXPECT_NEAR(east[0], 3.0F, 1e-5F);
    EXPECT_NEAR(east[1], 2.0F, 1e-5F);
    EXPECT_NEAR(east[2], 3.5F, 1e-5F);

    const auto north = behavior::OffsetFromOrigin(origin, kPi / 2.0F, forward);
    EXPECT_NEAR(north[0], 1.0F, 1e-5F);
    EXPECT_NEAR(north[1], 4.0F, 1e-5F);

    const auto west = behavior::OffsetFromOrigin(origin, kPi / 2.0F, left);
    EXPECT_NEAR(west[0], 0.0F, 1e-5F);
    EXPECT_NEAR(west[1], 2.0F, 1e-5F);

    EXPECT_NEAR(behavior::WrapYaw(3.0F * kPi / 2.0F), -kPi / 2.0F, 1e-5F);
    EXPECT_NEAR(behavior::WrapYaw(-kPi), kPi, 1e-5F);
}

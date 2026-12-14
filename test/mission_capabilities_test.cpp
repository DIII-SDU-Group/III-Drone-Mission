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
#include <atomic>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <vector>
#include <rcutils/logging.h>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <mutex>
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
        "mission inspection-production needs payload, which is not active "
        "(charger_gripper: unconfigured (get_state answer 0.0 s ago)); "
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
        "charger_gripper: no get_state answer for 10.0 s"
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
        EXPECT_EQ(missing[1].detail.rfind("charger_gripper: inactive (get_state answer ", 0), 0U) << missing[1].detail;
    }
    rclcpp::shutdown();
}

namespace
{

// Polls like the executor's status timer until `done` holds or `timeout`.
template<typename Done>
bool PollUntil(const mission::CapabilityMonitor::SharedPtr & monitor, Done done, std::chrono::seconds timeout)
{
    const auto deadline = Clock::now() + timeout;
    while (Clock::now() < deadline) {
        monitor->Poll();
        if (done()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return false;
}

}  // namespace

// The field case of 2026-12-08: the camera wrapper left ACTIVE on its own,
// later came back. No transition event is involved: every state the gate
// uses is a get_state answer, so a node that changes state without the
// executor seeing an event (activated before the executor started,
// deactivated by its own process monitor, restarted by supervision) is seen
// within one poll period, in both directions.
TEST(MissionCapabilitiesTest, TheGateFollowsStateChangesTheExecutorNeverSawAnEventFor)
{
    iii_drone_test::IsolatedInit();
    {
        auto camera = std::make_shared<rclcpp_lifecycle::LifecycleNode>("cable_camera_manager", "/managed_nodes");
        auto executor_node = std::make_shared<rclcpp::Node>("capability_gate_follow_test");
        // Activated before the executor watches it: no event will ever reach it.
        camera->configure();
        camera->activate();

        auto monitor = mission::CapabilityMonitor::Create(
            *executor_node,
            mission::ParseCapabilityLifecycleNodes({"perception=/managed_nodes/cable_camera_manager"})
        );
        mission::CapabilityGate::Process().SetMonitor(monitor);

        rclcpp::executors::MultiThreadedExecutor executor;
        executor.add_node(camera->get_node_base_interface());
        executor.add_node(executor_node);
        std::thread spinner([&executor]() { executor.spin(); });

        const auto refusal = []() {
            return mission::CapabilityGate::Process().RefusalFor("powerline-approach-experimental", {"perception"});
        };

        // The startup query finds it active: the selection is accepted.
        EXPECT_TRUE(PollUntil(monitor, [&]() { return refusal().empty(); }, std::chrono::seconds(10)));

        // It deactivates on its own (the wrapper's process monitor): refused,
        // with the state, where it came from and its age.
        camera->deactivate();
        EXPECT_TRUE(PollUntil(monitor, [&]() { return !refusal().empty(); }, std::chrono::seconds(10)));
        const auto reason = refusal();
        EXPECT_NE(
            reason.find("needs perception, which is not active (cable_camera_manager: inactive (get_state answer "),
            std::string::npos
        ) << reason;

        // Supervision restarts it (cleanup, configure, activate): accepted again.
        camera->cleanup();
        camera->configure();
        camera->activate();
        EXPECT_TRUE(PollUntil(monitor, [&]() { return refusal().empty(); }, std::chrono::seconds(10)));

        executor.cancel();
        spinner.join();
        mission::CapabilityGate::Process().Clear();
    }
    rclcpp::shutdown();
}

// Supervision's health refuses a capability whose entity it knows is down,
// while the lifecycle answers would still say ACTIVE; a stale or missing
// sample, or an entity it does not list, decides nothing.
TEST(MissionCapabilitiesTest, SupervisionsHealthRefusesAnEntityItKnowsIsDown)
{
    const auto entities = mission::ParseCapabilitySupervisionEntities(
        {"perception=sim_assets", "perception=hough_transformer", "payload=charger_gripper"});
    EXPECT_EQ(entities.at("perception"), (std::vector<std::string>{"sim_assets", "hough_transformer"}));
    EXPECT_THROW(mission::ParseCapabilitySupervisionEntities({"perception"}), std::invalid_argument);
    EXPECT_THROW(mission::ParseCapabilitySupervisionEntities({"camera=x"}), std::invalid_argument);

    const auto now = Clock::now();
    mission::SupervisionHealthSample sample;
    sample.received = true;
    sample.received_at = now;
    sample.entities["sim_assets"] = {false, "failed: killed by SIGKILL"};
    sample.entities["hough_transformer"] = {true, ""};
    sample.entities["charger_gripper"] = {true, ""};

    auto missing = mission::SupervisionDownCapabilities(
        {"perception", "payload"}, entities, sample, now, std::chrono::seconds(5));
    ASSERT_EQ(missing.size(), 1U);
    EXPECT_EQ(missing[0].capability, "perception");
    EXPECT_EQ(missing[0].detail, "supervision: sim_assets: failed: killed by SIGKILL");

    // Only the missions that need it.
    EXPECT_TRUE(mission::SupervisionDownCapabilities({"payload"}, entities, sample, now, std::chrono::seconds(5)).empty());
    // A stale sample, or none, decides nothing.
    EXPECT_TRUE(mission::SupervisionDownCapabilities(
        {"perception"}, entities, sample, now + std::chrono::seconds(6), std::chrono::seconds(5)).empty());
    EXPECT_TRUE(mission::SupervisionDownCapabilities(
        {"perception"}, entities, mission::SupervisionHealthSample{}, now, std::chrono::seconds(5)).empty());

    // Merged with the lifecycle answers: one entry per capability.
    const auto merged = mission::MergeMissingCapabilities(
        {{"perception", "sim_assets_launch_manager: inactive (get_state answer 0.4 s ago)"}}, missing);
    ASSERT_EQ(merged.size(), 1U);
    EXPECT_EQ(
        mission::CapabilityRefusalReason("reach-cable-simple-test", merged),
        "mission reach-cable-simple-test needs perception, which is not active "
        "(sim_assets_launch_manager: inactive (get_state answer 0.4 s ago); "
        "supervision: sim_assets: failed: killed by SIGKILL); see `iii system status`");
}

// SIM 2026-12-10: a selection 1 s after sim_assets' recovery gave up was
// accepted, its wrapper still answering ACTIVE. The gate refuses as soon as
// supervision's health says the entity is down, and accepts again when it is
// back.
TEST(MissionCapabilitiesTest, TheGateRefusesAtOnceWhenSupervisionReportsTheEntityDown)
{
    iii_drone_test::IsolatedInit();
    {
        auto wrapper = std::make_shared<rclcpp_lifecycle::LifecycleNode>("sim_assets_launch_manager", "/managed_nodes");
        auto executor_node = std::make_shared<rclcpp::Node>("capability_gate_supervision_test");
        wrapper->configure();
        wrapper->activate();

        auto monitor = mission::CapabilityMonitor::Create(
            *executor_node,
            mission::ParseCapabilityLifecycleNodes({"perception=/managed_nodes/sim_assets_launch_manager"})
        );
        monitor->SetSupervisionEntities(mission::ParseCapabilitySupervisionEntities({"perception=sim_assets"}));
        mission::CapabilityGate::Process().SetMonitor(monitor);

        rclcpp::executors::MultiThreadedExecutor executor;
        executor.add_node(wrapper->get_node_base_interface());
        executor.add_node(executor_node);
        std::thread spinner([&executor]() { executor.spin(); });

        const auto refusal = []() {
            return mission::CapabilityGate::Process().RefusalFor("reach-cable-simple-test", {"perception"});
        };
        EXPECT_TRUE(PollUntil(monitor, [&]() { return refusal().empty(); }, std::chrono::seconds(10)));

        // The recovery gave up; the wrapper has not noticed yet (still ACTIVE).
        monitor->OnSupervisionHealth({{"sim_assets", {false, "failed: killed by SIGKILL"}}});
        const auto reason = refusal();
        EXPECT_NE(reason.find("needs perception, which is not active (supervision: sim_assets: failed"),
            std::string::npos) << reason;

        // The operator restarted it.
        monitor->OnSupervisionHealth({{"sim_assets", {true, ""}}});
        EXPECT_TRUE(refusal().empty()) << refusal();

        executor.cancel();
        spinner.join();
        mission::CapabilityGate::Process().Clear();
    }
    rclcpp::shutdown();
}

// A capability node whose get_state never answers (a wedged process) counts
// as not active, with the reason; and the monitor asks each node at most once
// per poll period with at most one request in flight, however often Poll()
// runs, so its cost is bounded by the number of watched nodes.
TEST(MissionCapabilitiesTest, AnUnansweredQueryIsNotActiveAndPollingIsRateBounded)
{
    using GetState = lifecycle_msgs::srv::GetState;
    iii_drone_test::IsolatedInit();
    {
        auto wedged = std::make_shared<rclcpp::Node>("cable_camera_manager", "/managed_nodes");
        std::atomic<int> wedged_requests{0};
        // Deferred response: the request is taken and never answered.
        auto wedged_service = wedged->create_service<GetState>(
            "/managed_nodes/cable_camera_manager/get_state",
            [&wedged_requests](std::shared_ptr<rmw_request_id_t>, std::shared_ptr<GetState::Request>) {
                ++wedged_requests;
            }
        );

        auto answering = std::make_shared<rclcpp::Node>("mmwave", "/sensor/mmwave");
        std::atomic<int> answered_requests{0};
        auto answering_service = answering->create_service<GetState>(
            "/sensor/mmwave/mmwave/get_state",
            [&answered_requests](const std::shared_ptr<GetState::Request>, std::shared_ptr<GetState::Response> response) {
                ++answered_requests;
                response->current_state.id = State::PRIMARY_STATE_ACTIVE;
                response->current_state.label = "active";
            }
        );

        auto executor_node = std::make_shared<rclcpp::Node>("capability_rate_test");
        auto monitor = mission::CapabilityMonitor::Create(
            *executor_node,
            mission::ParseCapabilityLifecycleNodes({
                "perception=/managed_nodes/cable_camera_manager",
                "perception=/sensor/mmwave/mmwave",
            })
        );

        rclcpp::executors::MultiThreadedExecutor executor;
        executor.add_node(wedged);
        executor.add_node(answering);
        executor.add_node(executor_node);
        std::thread spinner([&executor]() { executor.spin(); });

        // Wait for discovery before counting.
        const auto discovered = Clock::now() + std::chrono::seconds(10);
        while (answered_requests.load() == 0 && Clock::now() < discovered) {
            monitor->Poll();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        ASSERT_GT(answered_requests.load(), 0);

        // Poll at 20 Hz (ten times the executor's status timer) for a window.
        const int answered_before = answered_requests.load();
        const int wedged_before = wedged_requests.load();
        const auto window = std::chrono::milliseconds(
            std::chrono::duration_cast<std::chrono::milliseconds>(mission::CapabilityMonitor::kAnswerTimeout).count() +
            1500);
        const auto window_end = Clock::now() + window;
        while (Clock::now() < window_end) {
            monitor->Poll();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        const auto missing = monitor->Missing({"perception"});
        executor.cancel();
        spinner.join();

        const double window_s = std::chrono::duration<double>(window).count();
        const double period_s = std::chrono::duration<double>(mission::CapabilityMonitor::kPollPeriod).count();
        // One request per poll period, plus one for the phase.
        EXPECT_LE(answered_requests.load() - answered_before, static_cast<int>(window_s / period_s) + 1);
        // The wedged node holds its one request until the answer timeout:
        // it is asked again at most once more in the window.
        EXPECT_LE(wedged_requests.load() - wedged_before, 2);

        ASSERT_EQ(missing.size(), 1U);
        EXPECT_EQ(missing[0].detail, "cable_camera_manager: no answer to get_state");
    }
    rclcpp::shutdown();
}

namespace
{

// WARN lines of the capability monitor about unanswered get_state requests.
class GetStateWarnCapture
{
public:
    GetStateWarnCapture() : previous_(rcutils_logging_get_output_handler())
    {
        count() = 0;
        rcutils_logging_set_output_handler(&GetStateWarnCapture::handler);
    }
    ~GetStateWarnCapture() { rcutils_logging_set_output_handler(previous_); }
    int warnings() const { return count().load(); }

private:
    static void handler(const rcutils_log_location_t *, int severity, const char *,
                        rcutils_time_point_value_t, const char * format, va_list * args)
    {
        va_list copy;
        va_copy(copy, *args);
        char buffer[2048];
        std::vsnprintf(buffer, sizeof(buffer), format, copy);
        va_end(copy);
        if (severity >= RCUTILS_LOG_SEVERITY_WARN &&
            std::string(buffer).find("did not answer get_state") != std::string::npos) {
            ++count();
        }
    }
    static std::atomic<int> & count() { static std::atomic<int> value{0}; return value; }
    rcutils_logging_output_handler_t previous_;
};

struct GetStateRun
{
    int warnings = 0;
    int requests = 0;
    bool active_at_end = false;
};

// One capability node whose get_state answers request n (1-based) only when
// `answers(n)`; the monitor polls at 20 Hz with a 300 ms answer timeout for
// `window` after the first request.
GetStateRun RunWithDroppedReplies(const std::function<bool(int)> & answers, std::chrono::milliseconds window)
{
    using GetState = lifecycle_msgs::srv::GetState;
    GetStateRun run;
    iii_drone_test::IsolatedInit();
    {
        GetStateWarnCapture capture;
        auto provider = std::make_shared<rclcpp::Node>("mmwave", "/sensor/mmwave");
        std::atomic<int> requests{0};
        std::shared_ptr<rclcpp::Service<GetState>> service;
        std::mutex service_mutex;
        service = provider->create_service<GetState>(
            "/sensor/mmwave/mmwave/get_state",
            [&](std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<GetState::Request>) {
                const int number = ++requests;
                if (!answers(number)) {
                    return;  // the reply is lost
                }
                GetState::Response response;
                response.current_state.id = State::PRIMARY_STATE_ACTIVE;
                response.current_state.label = "active";
                std::lock_guard<std::mutex> lock(service_mutex);
                service->send_response(*header, response);
            }
        );

        auto executor_node = std::make_shared<rclcpp::Node>("capability_retry_test");
        auto monitor = mission::CapabilityMonitor::Create(
            *executor_node, mission::ParseCapabilityLifecycleNodes({"perception=/sensor/mmwave/mmwave"}));
        monitor->SetAnswerTimeout(std::chrono::milliseconds(300));

        rclcpp::executors::MultiThreadedExecutor executor;
        executor.add_node(provider);
        executor.add_node(executor_node);
        std::thread spinner([&executor]() { executor.spin(); });

        // Discovery first: no request is sent before the service is ready.
        const auto discovered = Clock::now() + std::chrono::seconds(10);
        while (requests.load() == 0 && Clock::now() < discovered) {
            monitor->Poll();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        const auto end = Clock::now() + window;
        while (Clock::now() < end) {
            monitor->Poll();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        run.active_at_end = monitor->Missing({"perception"}).empty();
        executor.cancel();
        spinner.join();
        run.warnings = capture.warnings();
        run.requests = requests.load();
    }
    rclcpp::shutdown();
    return run;
}

}  // namespace

// Field 2026-12-14 11:08: mmwave did not answer one get_state at stack start.
// A lost reply before the node ever answered is retried at once and is no
// WARN.
TEST(MissionCapabilitiesTest, OneLostReplyAtStartIsRetriedWithoutAWarning)
{
    const auto run = RunWithDroppedReplies([](int number) { return number > 1; }, std::chrono::milliseconds(1500));
    EXPECT_GE(run.requests, 2);
    EXPECT_EQ(run.warnings, 0);
    EXPECT_TRUE(run.active_at_end);
}

// Two misses before the first answer are no WARN either.
TEST(MissionCapabilitiesTest, TwoMissesAtStartAreNoWarning)
{
    const auto run = RunWithDroppedReplies([](int number) { return number > 2; }, std::chrono::milliseconds(1500));
    EXPECT_GE(run.requests, 3);
    EXPECT_EQ(run.warnings, 0);
    EXPECT_TRUE(run.active_at_end);
}

// A node that never answers: one WARN after three consecutive misses, not one
// per miss.
TEST(MissionCapabilitiesTest, ThreeConsecutiveMissesWarnOnce)
{
    const auto run = RunWithDroppedReplies([](int) { return false; }, std::chrono::milliseconds(2500));
    EXPECT_GE(run.requests, 5);
    EXPECT_EQ(run.warnings, 1);
    EXPECT_FALSE(run.active_at_end);
}

// A node that answered before and then stops answering: WARN at the first
// miss. Request 1 answers; request 2 follows a poll period (2 s) later and is
// lost; its miss (0.3 s later) warns.
TEST(MissionCapabilitiesTest, AMissAfterTheNodeAnsweredWarnsAtOnce)
{
    const auto run = RunWithDroppedReplies([](int number) { return number <= 1; }, std::chrono::milliseconds(2900));
    EXPECT_GE(run.requests, 2);
    EXPECT_EQ(run.warnings, 1);
    EXPECT_FALSE(run.active_at_end);
}

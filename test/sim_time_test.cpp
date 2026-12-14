// The mission executor's own nodes (behavior tree, PX4 mode) take its
// use_sim_time, and the gripper/PX4 sample subscriptions stamp on a given
// clock: in SIM their timeouts run on simulation time (2026-12-10, int2: the
// release gate timed out on wall time while the simulation ran at 0.3 x).

#include <chrono>
#include <memory>
#include <thread>

#include <gtest/gtest.h>

#include <rcl/time.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

#include <behaviortree_cpp/bt_factory.h>

#include <iii_drone_mission/behavior/gripper_safety_nodes.hpp>
#include <iii_drone_mission/behavior/latest_message_subscription.hpp>
#include <iii_drone_mission/utils/sim_time.hpp>
#include "ros_test_isolation.hpp"

using namespace std::chrono_literals;
using iii_drone::behavior::LatestMessageSubscription;
using iii_drone::mission::InheritedUseSimTime;

namespace {

class SimTimeTest : public ::testing::Test {
protected:
    void SetUp() override { iii_drone_test::IsolatedInit(); }
    void TearDown() override { rclcpp::shutdown(); }

    static std::shared_ptr<rclcpp::Node> Child(rclcpp::Node & parent, const std::string & name) {
        return std::make_shared<rclcpp::Node>(
            name,
            rclcpp::NodeOptions().use_global_arguments(false).parameter_overrides(
                {InheritedUseSimTime(*parent.get_node_parameters_interface())}));
    }
};

}  // namespace

TEST_F(SimTimeTest, AChildNodeTakesTheParentsSimTime)
{
    auto sim_parent = std::make_shared<rclcpp::Node>(
        "sim_parent", rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
    auto sim_child = Child(*sim_parent, "sim_child");
    EXPECT_TRUE(sim_child->get_parameter("use_sim_time").as_bool());
    EXPECT_TRUE(sim_child->get_clock()->ros_time_is_active());

    auto wall_parent = std::make_shared<rclcpp::Node>("wall_parent");
    auto wall_child = Child(*wall_parent, "wall_child");
    EXPECT_FALSE(wall_child->get_parameter("use_sim_time").as_bool());
    EXPECT_FALSE(wall_child->get_clock()->ros_time_is_active());
}

TEST_F(SimTimeTest, ALatestMessageSubscriptionStampsOnTheGivenClock)
{
    auto node = std::make_shared<rclcpp::Node>("stamping_node");
    auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    ASSERT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), 42'000'000'000LL), RCL_RET_OK);
    LatestMessageSubscription<std_msgs::msg::Float32> subscription(
        *node, "/sim_time_test/value", rclcpp::QoS(1), clock);
    auto publisher = node->create_publisher<std_msgs::msg::Float32>("/sim_time_test/value", rclcpp::QoS(1));
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!subscription.latest() && std::chrono::steady_clock::now() < deadline) {
        publisher->publish(std_msgs::msg::Float32());
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(20ms);
    }
    const auto sample = subscription.latest();
    ASSERT_TRUE(sample.has_value());
    EXPECT_EQ(sample->receive_time.nanoseconds(), 42'000'000'000LL);
}

namespace {

std::shared_ptr<rclcpp::Node> ClockedNode(const std::string & name, double seconds) {
    auto node = std::make_shared<rclcpp::Node>(name);
    EXPECT_EQ(rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()), RCL_RET_OK);
    EXPECT_EQ(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(), static_cast<int64_t>(seconds * 1e9)),
              RCL_RET_OK);
    return node;
}

void SetTime(const std::shared_ptr<rclcpp::Node> & node, double seconds) {
    ASSERT_EQ(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(), static_cast<int64_t>(seconds * 1e9)),
              RCL_RET_OK);
}

}  // namespace

// The trees' Delay and Sleep on the node's (simulation) time: they wait as
// long as the simulation, not the wall.
TEST_F(SimTimeTest, VehicleDelayAndSleepWaitInTheNodesTime)
{
    auto node = ClockedNode("vehicle_delay_node", 100.0);
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<iii_drone::behavior::VehicleDelayDecorator>("VehicleDelay", node);
    factory.registerNodeType<iii_drone::behavior::VehicleSleepActionNode>("VehicleSleep", node);
    auto tree = factory.createTreeFromText(R"(
<root BTCPP_format="4">
  <BehaviorTree ID="T">
    <Sequence>
      <Decorator ID="VehicleDelay" delay_msec="500"><AlwaysSuccess/></Decorator>
      <Action ID="VehicleSleep" msec="1000"/>
    </Sequence>
  </BehaviorTree>
</root>)");
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
    std::this_thread::sleep_for(600ms);  // the wall moves, the simulation does not
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
    SetTime(node, 100.5);
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);  // delay done, sleep started at 100.5
    SetTime(node, 101.4);
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
    SetTime(node, 101.5);
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
}

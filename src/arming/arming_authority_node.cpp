/*****************************************************************************/
// III's arming authority (docs/runtime-launch-and-node-graph.md, "Arming authority").
//
// Started by the system daemon at `iii system boot` (a boot service, not a
// lifecycle node), so stopping or starting the stack and restarting the
// mission executor never drop its PX4 registration. SIGINT/SIGTERM withdraw
// the registration from PX4 before the ROS context shuts down.
/*****************************************************************************/

#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <iii_drone_mission/arming/arming_authority.hpp>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void requestStop(int) {
    g_stop = 1;
}

} // namespace

int main(int argc, char ** argv) {

    // Own signal handling: the registration must be withdrawn while the
    // context is still valid.
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, requestStop);
    std::signal(SIGTERM, requestStop);

    auto node = std::make_shared<rclcpp::Node>("arming_authority", "/arming_authority");
    {
        // Settings from the environment only: a boot-level entity uses no III
        // managed parameters (docs/runtime-launch-and-node-graph.md).
        iii_drone::arming::ArmingAuthority authority(
            node, iii_drone::arming::ArmingAuthority::OptionsFromEnvironment(node->get_logger()));
        authority.Start();

        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        while (g_stop == 0 && rclcpp::ok()) {
            executor.spin_once(std::chrono::milliseconds(200));
        }
        RCLCPP_INFO(node->get_logger(), "Arming authority: stopping; withdrawing the PX4 registration.");
        executor.remove_node(node);
        authority.Stop();
    }
    node.reset();
    rclcpp::shutdown();
    return 0;

}

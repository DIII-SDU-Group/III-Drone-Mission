#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <iii_drone_interfaces/srv/set_arming_hold.hpp>

/*****************************************************************************/
// Classes:
/*****************************************************************************/

namespace iii_drone {
namespace arming {

    /**
     * @brief A C++ owner's holds at III's arming authority
     * (docs/runtime-launch-and-node-graph.md, "Arming authority").
     *
     * The same pattern as the system daemon's and the Runtime API's Python
     * clients: Hold() places a hold with a ttl (default 10 s) and the client
     * refreshes it every 3 s on its own thread until Release(); a dead owner
     * therefore blocks arming for at most the ttl. The client runs its own
     * node on its own single-threaded executor, never on the owner's
     * executor, so a service callback of the owner may hold and wait for the
     * authority's answer.
     *
     * When the authority does not answer (III not booted, a restart) Hold()
     * says so after reply_timeout (waiting that long for its service too)
     * and the hold is sent again at every refresh until it is released. An
     * operation that must not run unheld refuses on that answer
     * (RequiredHoldRefusal), as the other clients do for ground-only
     * operations (docs/runtime-launch-and-node-graph.md, "Arming
     * authority").
     *
     * Acquire() is an operation hold: an owner of its own (<name>/<n>), so
     * two overlapping operations never release each other's hold, and a
     * deadline after which the client releases it and logs a WARN even when
     * the operation never returns (arming audit D7).
     */
    class ArmingHoldClient final {

    public:
        static constexpr const char * kHoldService = "/arming_authority/hold";

        /**
         * @brief The options of the client's own node. It ignores the
         * process's global arguments: a launch-time `__node:=` remap of the
         * owner (mission_executor) would otherwise rename it too, and two
         * nodes of one name share one rosout publisher ("Publisher already
         * registered for node name"), whose logs stop when either goes.
         */
        static rclcpp::NodeOptions NodeOptions();

        struct Options {
            std::string hold_service = kHoldService;
            // The ttl asked for; the authority cuts it to its maximum.
            double ttl_s = 10.0;
            std::chrono::milliseconds refresh{3000};
            // How long Hold() waits for the authority's answer.
            std::chrono::milliseconds reply_timeout{1500};
            std::chrono::milliseconds poll{50};
        };

        /**
         * @brief The authority's answer to a hold (accepted false: refused, or no answer).
         */
        struct Placement {
            bool accepted = false;
            bool answered = false;
            std::string message;
            double ttl_s = 0.0;
            bool px4_registered = false;
        };

        ArmingHoldClient(const std::string & node_name, const std::string & node_namespace);
        ArmingHoldClient(const std::string & node_name, const std::string & node_namespace, Options options);
        ~ArmingHoldClient();

        ArmingHoldClient(const ArmingHoldClient &) = delete;
        ArmingHoldClient & operator=(const ArmingHoldClient &) = delete;

        /**
         * @brief Hold arming for owner with reason; refreshed until Release(owner).
         *
         * Waits at most reply_timeout for the authority's answer.
         */
        Placement Hold(const std::string & owner, const std::string & reason);

        /**
         * @brief An operation hold: placed under a fresh owner <name>/<n> and
         * ended at timeout unless released first. Waits like Hold().
         */
        struct Operation {
            std::string owner;
            Placement placement;
        };
        Operation Acquire(const std::string & name, const std::string & reason, std::chrono::milliseconds timeout);

        /**
         * @brief Releases the owner's hold (sent at once; never waits).
         */
        void Release(const std::string & owner);

        /**
         * @brief Why an operation that must hold arming may not run, or empty.
         *
         * Not accepted (no authority, its service not there, no answer, a
         * refusal) means PX4 would not deny arming meanwhile.
         */
        static std::string RequiredHoldRefusal(const Placement & placement);

        /**
         * @brief The owners this client holds for.
         */
        std::vector<std::string> Held() const;

        /**
         * @brief Holds for its lifetime (RAII); released when it goes out of scope.
         */
        class Scoped final {
        public:
            // An operation hold (Acquire) for the scope; it ends at timeout at the latest.
            Scoped(
                ArmingHoldClient & client,
                const std::string & name,
                const std::string & reason,
                std::chrono::milliseconds timeout
            ) : client_(client) {
                auto operation = client.Acquire(name, reason, timeout);
                owner_ = std::move(operation.owner);
                placement_ = std::move(operation.placement);
            }
            ~Scoped() { client_.Release(owner_); }
            Scoped(const Scoped &) = delete;
            Scoped & operator=(const Scoped &) = delete;
            const Placement & placement() const { return placement_; }
            const std::string & owner() const { return owner_; }
        private:
            ArmingHoldClient & client_;
            std::string owner_;
            Placement placement_;
        };

    private:
        using SetArmingHold = iii_drone_interfaces::srv::SetArmingHold;
        using Clock = std::chrono::steady_clock;

        struct Wanted {
            std::string reason;
            Clock::time_point sent_at{};
            bool sent = false;
            // An operation hold's end (Acquire); none for a Hold().
            std::optional<Clock::time_point> deadline;
        };

        // One answer Hold() waits for.
        struct Waiter {
            std::mutex mutex;
            std::condition_variable done;
            bool ready = false;
            Placement placement;
        };

        void run();
        void sendHold(const std::string & owner, const std::string & reason, std::shared_ptr<Waiter> waiter);
        void sendRelease(const std::string & owner);

        Options options_;
        rclcpp::Node::SharedPtr node_;
        rclcpp::Client<SetArmingHold>::SharedPtr client_;
        rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;

        mutable std::mutex mutex_;
        std::map<std::string, Wanted> wanted_;
        std::vector<std::string> releases_;
        std::uint64_t sequence_ = 0;

        std::atomic<bool> running_{false};
        std::thread thread_;

    };

} // namespace arming
} // namespace iii_drone

#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <tuple>
#include <typeindex>
#include <utility>
#include <vector>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace behavior {

    namespace latest_message_detail {

        /**
         * @brief The subscriptions of one node's latest-message caches, kept
         * for the node's lifetime.
         *
         * rcl keeps a per-node type cache that it updates without a lock on
         * every subscription init and fini. Behavior-tree nodes are created
         * on the tree worker thread, but a subscription they drop is often
         * finalized on an executor thread (the executor's wait set co-owns
         * every subscription while it waits). Created and destroyed per
         * tree node, the caches raced the two: a type's description was
         * destroyed while it was registered again, and destroyed twice later
         * (heap corruption, or rosidl's Sequence__fini assertion). Each
         * topic's subscription is therefore created once per node, from the
         * first cache that needs it, and fans out to every cache alive.
         *
         * The subscriptions are released when the node's context shuts down
         * (before rcl finalizes it: the node must not outlive it), or, for a
         * node destroyed earlier, at the next cache made after.
         */
        class Registry {
        public:
            struct Topic {
                std::shared_ptr<void> consumers;  // LatestMessageSubscription<MessageT>::Consumers
                rclcpp::SubscriptionBase::SharedPtr subscription;
            };

            static Registry & instance() {
                // Never destroyed: subscriptions outliving their node must not
                // be finalized during static destruction.
                static Registry * registry = new Registry();
                return *registry;
            }

            /// The topic entry for (node, topic, type, QoS); create() makes it on first use.
            template <typename CreateT>
            std::shared_ptr<Topic> get(
                rclcpp::Node & node,
                const std::string & topic,
                std::type_index type,
                const rclcpp::QoS & qos,
                CreateT && create
            ) {
                std::vector<std::shared_ptr<Topic>> expired;
                std::lock_guard<std::mutex> lock(mutex_);
                // Nodes gone since: release their subscriptions (outside the
                // lock, after this function returns).
                for (auto it = nodes_.begin(); it != nodes_.end();) {
                    if (it->second.owner.expired()) {
                        for (auto & entry : it->second.topics) {
                            expired.push_back(std::move(entry.second));
                        }
                        it = nodes_.erase(it);
                    } else {
                        ++it;
                    }
                }
                auto base = node.get_node_base_interface();
                auto & node_entry = nodes_[base.get()];
                if (node_entry.owner.expired()) {
                    node_entry.owner = base;
                    node_entry.generation = ++generation_;
                    const void * key = base.get();
                    const uint64_t generation = node_entry.generation;
                    base->get_context()->add_pre_shutdown_callback([this, key, generation]() {
                        release(key, generation);
                    });
                }
                const auto & profile = qos.get_rmw_qos_profile();
                const Key key{topic, type, static_cast<int>(profile.history), profile.depth,
                              static_cast<int>(profile.reliability), static_cast<int>(profile.durability)};
                auto & entry = node_entry.topics[key];
                if (!entry) {
                    entry = std::make_shared<Topic>();
                    create(*entry);
                }
                return entry;
            }

        private:
            using Key = std::tuple<std::string, std::type_index, int, size_t, int, int>;

            struct NodeEntry {
                std::weak_ptr<rclcpp::node_interfaces::NodeBaseInterface> owner;
                uint64_t generation = 0;
                std::map<Key, std::shared_ptr<Topic>> topics;
            };

            /// Releases a node's subscriptions (its context is shutting down).
            void release(const void * key, uint64_t generation) {
                std::map<Key, std::shared_ptr<Topic>> topics;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    auto it = nodes_.find(key);
                    if (it == nodes_.end() || it->second.generation != generation) {
                        return;
                    }
                    topics = std::move(it->second.topics);
                    nodes_.erase(it);
                }
                // The subscriptions are finalized here, outside the lock.
            }

            std::mutex mutex_;
            std::map<const void *, NodeEntry> nodes_;
            uint64_t generation_ = 0;
        };

    }  // namespace latest_message_detail

    /**
     * @brief Keeps the latest message of a topic for a behavior-tree node.
     *
     * Behavior-tree nodes are destroyed on the tree worker thread while the
     * mission executor's MultiThreadedExecutor may be delivering a message to
     * them at that moment. A subscription callback that captured the node's
     * `this` then writes into freed memory and corrupts the heap. Here the
     * delivery holds the cache alive while it writes, and the owning node
     * only ever reads snapshots.
     *
     * The subscription itself is shared by every cache of the same node,
     * topic, type and QoS and lives as long as the node: creating and
     * dropping one per tree node raced rcl's per-node type cache (see
     * latest_message_detail::Registry). A cache only sees messages delivered
     * after it was made, as a subscription of its own would; with
     * transient-local durability it also starts from the last message the
     * shared subscription received, as a late-joining reader would.
     *
     * Each cache stamps receive_time on its own clock (receive_clock, default
     * the node's): a mode node on wall time can judge PX4's samples on the
     * mission executor's clock, simulation time in SIM. A late joiner's
     * replayed sample is stamped its clock's now minus the sample's age in
     * steady time, so under a simulation slower than real time it looks
     * older, never fresher.
     */
    template <typename MessageT>
    class LatestMessageSubscription {
    public:
        struct Sample {
            MessageT message;
            rclcpp::Time receive_time;
            // Increments with every received message.
            uint64_t sequence;
        };

        LatestMessageSubscription(
            rclcpp::Node & node,
            const std::string & topic,
            const rclcpp::QoS & qos,
            rclcpp::Clock::SharedPtr receive_clock = nullptr
        ) : state_(std::make_shared<State>()) {
            const bool transient_local =
                qos.get_rmw_qos_profile().durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
            state_->clock = receive_clock ? receive_clock : node.get_clock();
            topic_ = latest_message_detail::Registry::instance().get(
                node, topic, std::type_index(typeid(MessageT)), qos,
                [&node, &topic, &qos, transient_local](latest_message_detail::Registry::Topic & entry) {
                    auto consumers = std::make_shared<Consumers>();
                    consumers->keep_last = transient_local;
                    entry.consumers = consumers;
                    std::weak_ptr<Consumers> weak_consumers = consumers;
                    entry.subscription = node.create_subscription<MessageT>(
                        topic,
                        qos,
                        [weak_consumers](typename MessageT::ConstSharedPtr message) {
                            if (auto shared = weak_consumers.lock()) {
                                shared->deliver(*message);
                            }
                        }
                    );
                }
            );
            std::static_pointer_cast<Consumers>(topic_->consumers)->add(state_);
        }

        std::optional<Sample> latest() const {
            std::lock_guard<std::mutex> lock(state_->mutex);
            return state_->sample;
        }

    private:
        struct State {
            std::mutex mutex;
            std::optional<Sample> sample;
            rclcpp::Clock::SharedPtr clock;  // stamps receive_time

            void store(const MessageT & message, const rclcpp::Time & receive_time) {
                std::lock_guard<std::mutex> lock(mutex);
                sample = Sample{message, receive_time, sample ? sample->sequence + 1 : 1};
            }
        };

        /// The caches a shared subscription delivers to.
        struct Consumers {
            std::mutex mutex;
            std::vector<std::weak_ptr<State>> states;
            bool keep_last = false;
            // The last message and when it arrived (steady), for late joiners.
            std::optional<std::pair<MessageT, std::chrono::steady_clock::time_point>> last;

            void add(const std::shared_ptr<State> & state) {
                std::lock_guard<std::mutex> lock(mutex);
                if (keep_last && last) {
                    const rclcpp::Time now = state->clock->now();
                    const int64_t age_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now() - last->second).count();
                    state->store(last->first, rclcpp::Time(
                        std::max<int64_t>(0, now.nanoseconds() - std::max<int64_t>(0, age_ns)),
                        now.get_clock_type()));
                }
                states.push_back(state);
            }

            void deliver(const MessageT & message) {
                std::lock_guard<std::mutex> lock(mutex);
                if (keep_last) {
                    last.emplace(message, std::chrono::steady_clock::now());
                }
                for (auto it = states.begin(); it != states.end();) {
                    if (auto state = it->lock()) {
                        state->store(message, state->clock->now());
                        ++it;
                    } else {
                        it = states.erase(it);
                    }
                }
            }
        };

        std::shared_ptr<State> state_;
        std::shared_ptr<latest_message_detail::Registry::Topic> topic_;
    };

} // namespace behavior
} // namespace iii_drone

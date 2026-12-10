#include <iii_drone_mission/arming/arming_hold_client.hpp>

#include <algorithm>
#include <utility>

namespace iii_drone {
namespace arming {

namespace {

// A request the authority never answered is forgotten after this long (it
// went away); the hold is sent again at the next refresh.
constexpr std::chrono::seconds kRequestTimeout{5};

}  // namespace

ArmingHoldClient::ArmingHoldClient(const std::string & node_name, const std::string & node_namespace)
    : ArmingHoldClient(node_name, node_namespace, Options{}) {}

rclcpp::NodeOptions ArmingHoldClient::NodeOptions() {
    return rclcpp::NodeOptions()
        .use_global_arguments(false)
        .start_parameter_services(false)
        .start_parameter_event_publisher(false);
}

ArmingHoldClient::ArmingHoldClient(
    const std::string & node_name,
    const std::string & node_namespace,
    Options options
) : options_(std::move(options)) {
    node_ = std::make_shared<rclcpp::Node>(node_name, node_namespace, NodeOptions());
    client_ = node_->create_client<SetArmingHold>(options_.hold_service);
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    running_ = true;
    thread_ = std::thread([this]() { run(); });
}

ArmingHoldClient::~ArmingHoldClient() {
    std::vector<std::string> owners = Held();
    for (const auto & owner : owners) {
        Release(owner);
    }
    // Give the releases a moment to leave; a hold not released expires with its ttl.
    const auto deadline = Clock::now() + std::chrono::milliseconds(200);
    while (Clock::now() < deadline) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (releases_.empty()) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    running_ = false;
    if (thread_.joinable()) {
        thread_.join();
    }
    executor_->remove_node(node_);
}

ArmingHoldClient::Placement ArmingHoldClient::Hold(const std::string & owner, const std::string & reason) {
    const auto started = Clock::now();
    if (!client_->service_is_ready()) {
        // An authority that is starting (a boot, a restart) gets the reply
        // window to offer its service.
        client_->wait_for_service(options_.reply_timeout);
    }
    const auto remaining = std::max(
        std::chrono::milliseconds(0),
        options_.reply_timeout - std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - started)
    );
    auto waiter = std::make_shared<Waiter>();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto & wanted = wanted_[owner];
        wanted.reason = reason;
        wanted.sent = true;
        wanted.sent_at = Clock::now();
        releases_.erase(std::remove(releases_.begin(), releases_.end(), owner), releases_.end());
    }
    sendHold(owner, reason, waiter);
    std::unique_lock<std::mutex> lock(waiter->mutex);
    if (!waiter->done.wait_for(lock, remaining, [&waiter]() { return waiter->ready; })) {
        Placement placement;
        placement.message = "III's arming authority did not answer within " +
            std::to_string(options_.reply_timeout.count()) + " ms; the hold is sent again until released";
        return placement;
    }
    return waiter->placement;
}

ArmingHoldClient::Operation ArmingHoldClient::Acquire(
    const std::string & name,
    const std::string & reason,
    std::chrono::milliseconds timeout
) {
    Operation operation;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        operation.owner = name + "/" + std::to_string(++sequence_);
        // The entry carries its reason from the start and counts as sent: the
        // refresh thread must not send it before Hold() below does, and never
        // without its reason (W7 precheck: the authority refused a hold of
        // mission_executor/mission_selection/1 with an empty reason).
        auto & wanted = wanted_[operation.owner];
        wanted.reason = reason;
        wanted.sent = true;
        wanted.sent_at = Clock::now();
        wanted.deadline = wanted.sent_at + timeout;
    }
    operation.placement = Hold(operation.owner, reason);
    if (!operation.placement.accepted) {
        RCLCPP_WARN(
            node_->get_logger(),
            "arming hold %s (%s) not in place: %s",
            operation.owner.c_str(), reason.c_str(), operation.placement.message.c_str()
        );
    }
    return operation;
}

std::string ArmingHoldClient::RequiredHoldRefusal(const Placement & placement) {
    if (placement.accepted) return "";
    if (placement.answered) {
        return "III's arming authority refused the hold: " + placement.message;
    }
    return placement.message.empty() ? std::string("III's arming authority did not answer") : placement.message;
}

void ArmingHoldClient::Release(const std::string & owner) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (wanted_.erase(owner) == 0) {
            return;
        }
        if (std::find(releases_.begin(), releases_.end(), owner) == releases_.end()) {
            releases_.push_back(owner);
        }
    }
    sendRelease(owner);
}

std::vector<std::string> ArmingHoldClient::Held() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> owners;
    for (const auto & [owner, wanted] : wanted_) {
        (void)wanted;
        owners.push_back(owner);
    }
    return owners;
}

void ArmingHoldClient::sendHold(
    const std::string & owner,
    const std::string & reason,
    std::shared_ptr<Waiter> waiter
) {
    auto finish = [waiter](Placement placement) {
        if (!waiter) return;
        std::lock_guard<std::mutex> lock(waiter->mutex);
        if (waiter->ready) return;
        waiter->placement = std::move(placement);
        waiter->ready = true;
        waiter->done.notify_all();
    };
    if (!client_->service_is_ready()) {
        Placement placement;
        placement.message = "III's arming authority is unavailable (" + options_.hold_service +
            " has no server); the hold is sent again until released";
        finish(std::move(placement));
        return;
    }
    auto request = std::make_shared<SetArmingHold::Request>();
    request->op = SetArmingHold::Request::OP_HOLD;
    request->owner = owner;
    request->reason = reason;
    request->ttl_s = options_.ttl_s;
    client_->async_send_request(
        request,
        [finish](rclcpp::Client<SetArmingHold>::SharedFuture future) {
            Placement placement;
            try {
                const auto response = future.get();
                placement.answered = true;
                placement.accepted = response->accepted;
                placement.message = response->message;
                placement.ttl_s = response->ttl_s;
                placement.px4_registered = response->px4_registered;
            } catch (const std::exception & exception) {
                placement.message = std::string("III's arming authority failed to answer: ") + exception.what();
            }
            finish(std::move(placement));
        }
    );
}

void ArmingHoldClient::sendRelease(const std::string & owner) {
    if (!client_->service_is_ready()) {
        // Sent again by the thread once the authority is back; meanwhile the
        // hold expires with its ttl anyway.
        return;
    }
    auto request = std::make_shared<SetArmingHold::Request>();
    request->op = SetArmingHold::Request::OP_RELEASE;
    request->owner = owner;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        releases_.erase(std::remove(releases_.begin(), releases_.end(), owner), releases_.end());
    }
    client_->async_send_request(request, [](rclcpp::Client<SetArmingHold>::SharedFuture) {});
}

void ArmingHoldClient::run() {
    while (running_ && rclcpp::ok(node_->get_node_base_interface()->get_context())) {
        try {
            executor_->spin_once(options_.poll);
        } catch (const std::exception &) {
            // The context is shutting down under us.
            break;
        }
        std::vector<std::pair<std::string, std::string>> refresh;
        std::vector<std::string> releases;
        std::vector<std::pair<std::string, std::string>> expired;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto now = Clock::now();
            for (auto it = wanted_.begin(); it != wanted_.end();) {
                if (it->second.deadline && now >= *it->second.deadline) {
                    // The operation outlived its timeout: its hold ends (D7).
                    expired.emplace_back(it->first, it->second.reason);
                    if (std::find(releases_.begin(), releases_.end(), it->first) == releases_.end()) {
                        releases_.push_back(it->first);
                    }
                    it = wanted_.erase(it);
                } else {
                    ++it;
                }
            }
            for (auto & [owner, wanted] : wanted_) {
                if (wanted.sent && now - wanted.sent_at < options_.refresh) continue;
                if (wanted.reason.empty()) continue;  // not placed yet: Hold() sends it with its reason
                wanted.sent = true;
                wanted.sent_at = now;
                refresh.emplace_back(owner, wanted.reason);
            }
            releases = releases_;
        }
        for (const auto & [owner, reason] : expired) {
            RCLCPP_WARN(
                node_->get_logger(),
                "arming hold %s (%s) ended at its operation's timeout while the operation still ran; "
                "arming is no longer held for it",
                owner.c_str(), reason.c_str()
            );
        }
        for (const auto & [owner, reason] : refresh) {
            sendHold(owner, reason, nullptr);
        }
        for (const auto & owner : releases) {
            sendRelease(owner);
        }
        client_->prune_requests_older_than(std::chrono::system_clock::now() - kRequestTimeout);
    }
}

} // namespace arming
} // namespace iii_drone

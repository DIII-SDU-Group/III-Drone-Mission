#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <chrono>
#include <cstdint>
#include <functional>

/*****************************************************************************/
// Mode start plan
/*****************************************************************************/

namespace iii_drone {
namespace px4 {

    /**
     * What a mission mode's start needs from the rest of the Mission process
     * to begin a new run from the beginning (ModeProvider wires it to the
     * TreeProvider).
     */
    struct FreshRunHooks {
        // A behavior tree of an earlier execution is still being torn down.
        std::function<bool()> earlier_tree_stopping;
        // Empty the global and every tree blackboard of earlier runs.
        std::function<void()> begin_fresh_run;
    };

    /**
     * A tree that is still running when a mode activates is resumed only by
     * a re-activation inside the mission run that started it (an executor
     * action such as a land or takeoff hands control back to the mode). A
     * tree an earlier run left running is never resumed: a new run, and a
     * standalone mode start (no active run), start from the beginning.
     */
    inline bool ResumesRunningTree(uint64_t tree_run, uint64_t active_run) {
        return active_run != 0 && tree_run == active_run;
    }

    /** One tick of a mode start that waits for earlier trees to stop. */
    enum class PendingStartStep : uint8_t {
        // An earlier tree is still stopping: hold position and try again.
        Wait,
        // No earlier tree is stopping: start.
        Proceed,
        // An earlier tree did not stop in time: fail the mode start.
        Fail
    };

    inline PendingStartStep NextPendingStartStep(
        bool earlier_tree_stopping,
        std::chrono::steady_clock::time_point now,
        std::chrono::steady_clock::time_point deadline
    ) {
        if (!earlier_tree_stopping) {
            return PendingStartStep::Proceed;
        }
        return now < deadline ? PendingStartStep::Wait : PendingStartStep::Fail;
    }

    /** How long a mode start holds position for an earlier tree to stop. */
    constexpr std::chrono::milliseconds kEarlierTreeStopTimeout{5000};

} // namespace px4
} // namespace iii_drone

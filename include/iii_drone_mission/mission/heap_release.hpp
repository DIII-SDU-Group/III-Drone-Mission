#pragma once

#include <string>

namespace iii_drone {
namespace mission {

// The process's memory as the C allocator (glibc malloc) sees it.
struct HeapUsage {
    // Resident set size (VmRSS), MB; negative when unreadable.
    double resident_mb = -1.0;
    // Bytes the program holds (in use in the arenas plus mmapped blocks), MB.
    double in_use_mb = -1.0;
    // Free bytes the allocator keeps inside its arenas, MB.
    double free_mb = -1.0;
};

struct HeapRelease {
    HeapUsage before;
    HeapUsage after;
    double seconds = 0.0;
};

HeapUsage ReadHeapUsage();

// Returns the allocator's free pages to the operating system
// (malloc_trim(0): every arena, not only the main one).
//
// glibc gives each thread its own arena and keeps what a thread freed for
// that thread's next allocations. A mission selection (and the catalog query
// the operator tools make around it) runs on whichever of the executor's
// threads (one per CPU) takes the service call and briefly uses about 10 MB
// there, so without a release every executor thread that once served one
// ends up holding that much free memory: soak-4b's mission_executor grew
// 240 -> 398 MB over 29 selections while its live heap stayed about 40 MB
// (S022, N93). The release keeps the resident size where the stack runs.
HeapRelease ReleaseFreeHeap();

// "9.6 MB of free heap returned to the system (resident 262.5 -> 252.9 MB; heap in use
// 43.1 MB, free in the allocator 12.0 MB; 4 ms)"
std::string DescribeHeapRelease(const HeapRelease & release);

}  // namespace mission
}  // namespace iii_drone

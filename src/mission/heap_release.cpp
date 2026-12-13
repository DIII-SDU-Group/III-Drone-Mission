#include <iii_drone_mission/mission/heap_release.hpp>

#include <malloc.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <fstream>

namespace iii_drone {
namespace mission {

namespace {

constexpr double kMb = 1024.0 * 1024.0;

double residentMb() {
    // /proc/self/statm: size resident shared text lib data dt (pages)
    std::ifstream statm("/proc/self/statm");
    long size_pages = 0;
    long resident_pages = 0;
    if (!(statm >> size_pages >> resident_pages)) {
        return -1.0;
    }
    return static_cast<double>(resident_pages) * static_cast<double>(sysconf(_SC_PAGESIZE)) / kMb;
}

}  // namespace

HeapUsage ReadHeapUsage() {
    HeapUsage usage;
    usage.resident_mb = residentMb();
#if defined(__GLIBC__) && (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 33))
    // Sums every arena.
    const struct mallinfo2 info = mallinfo2();
    usage.in_use_mb = static_cast<double>(info.uordblks + info.hblkhd) / kMb;
    usage.free_mb = static_cast<double>(info.fordblks) / kMb;
#endif
    return usage;
}

HeapRelease ReleaseFreeHeap() {
    HeapRelease release;
    const auto start = std::chrono::steady_clock::now();
    release.before = ReadHeapUsage();
#if defined(__GLIBC__)
    malloc_trim(0);
#endif
    release.after = ReadHeapUsage();
    release.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    return release;
}

std::string DescribeHeapRelease(const HeapRelease & release) {
    char text[256];
    const double returned = release.before.resident_mb >= 0.0 && release.after.resident_mb >= 0.0
        ? release.before.resident_mb - release.after.resident_mb
        : -1.0;
    std::snprintf(
        text,
        sizeof(text),
        "%.1f MB of free heap returned to the system (resident %.1f -> %.1f MB; heap in use %.1f MB, "
        "free in the allocator %.1f MB; %.0f ms)",
        returned,
        release.before.resident_mb,
        release.after.resident_mb,
        release.after.in_use_mb,
        release.before.free_mb,
        release.seconds * 1000.0
    );
    return text;
}

}  // namespace mission
}  // namespace iii_drone

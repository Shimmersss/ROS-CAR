// Only for network-isolated multi-process Nav2 fixtures. All ROS nodes share
// one monotonic timeline, even when the VM adjusts its wall clock backwards.
// Keep the DDS and OS clocks intact. Never link this into a robot package.
#include <stdint.h>
#include <time.h>

int rcutils_system_time_now(int64_t *now) {
    struct timespec ts;
    if (!now || clock_gettime(CLOCK_MONOTONIC, &ts)) return 1;
    *now = (ts.tv_sec + 1700000000LL) * 1000000000LL + ts.tv_nsec;
    return 0;
}

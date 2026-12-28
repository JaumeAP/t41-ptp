#pragma once

// A clock that can be stepped and steered, read off the system's: what the 1588
// timer is on the board. The system's own clock is never touched.

#include <cmath>
#include <cstdint>
#include <ctime>

class SimClock
{
public:
    static int64_t systemNow()
    {
        timespec t;
        clock_gettime(CLOCK_REALTIME, &t);
        return int64_t{t.tv_sec} * 1000000000 + t.tv_nsec;
    }

    // What this clock shows when the system's shows `system`.
    int64_t at(int64_t system) const
    {
        const int64_t elapsed = system - reference;
        return base + elapsed + std::llround(static_cast<double>(elapsed) * ratePpb * 1e-9);
    }

    void set(int64_t value)
    {
        reference = systemNow();
        base = value;
    }

    void step(int64_t ns) { base += ns; }

    void setRate(double ppb)
    {
        const int64_t now = systemNow();
        base = at(now);
        reference = now;
        ratePpb = ppb;
    }

    int64_t reference = systemNow();
    int64_t base = reference;
    double ratePpb = 0;
};

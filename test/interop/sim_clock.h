#pragma once

// A clock that can be stepped and steered, read off the system's: what the 1588
// timer is on the board. The system's own clock is never touched.

#include <cmath>
#include <cstdint>
#include <ctime>

inline int64_t toNs(const timespec &t)
{
    return int64_t{t.tv_sec} * 1000000000 + t.tv_nsec;
}

inline timespec toTimespec(int64_t ns)
{
    timespec t;
    t.tv_sec = ns / 1000000000;
    t.tv_nsec = ns % 1000000000;
    return t;
}

class SimClock
{
public:
    static int64_t systemNow()
    {
        timespec t;
        clock_gettime(CLOCK_REALTIME, &t);
        return toNs(t);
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

    void step(int64_t ns)
    {
        startFromNow();
        base += ns;
    }

    // Corrects the rate by this much, on top of what the crystal is off by.
    void steer(double ppb)
    {
        startFromNow();
        ratePpb = crystalPpb + ppb;
    }

    // How fast it runs by itself. It counts from the next steer() on.
    double crystalPpb = 0;

    // It showed `base` when the system's showed `reference`, and has run at
    // this rate since.
    int64_t reference = systemNow();
    int64_t base = reference;
    double ratePpb = 0;

private:
    void startFromNow()
    {
        const int64_t now = systemNow();
        base = at(now);
        reference = now;
    }
};

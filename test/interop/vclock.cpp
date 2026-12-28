// A clock of its own for a ptp4l that timestamps in software.
//
// With software timestamps ptp4l steers CLOCK_REALTIME, the clock of the whole
// machine. Loaded with LD_PRELOAD, this takes the two calls it does that with,
// clock_adjtime() and the timestamps recvmsg() returns, and answers them from a
// SimClock. ptp4l itself is the distribution's and is not changed.
//
//   VCLOCK_ERROR_PPB  how fast the clock runs by itself
//   VCLOCK_LOG        a line with the clock's state each time it changes:
//                     system time, what the clock shows then, rate in ppb

#include <ctime>  // before errqueue.h, which uses timespec

#include <dlfcn.h>
#include <linux/errqueue.h>
#include <sys/socket.h>
#include <sys/timex.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "sim_clock.h"

namespace
{

constexpr long NOMINAL_TICK = 10000;      // microseconds in a tick of 100 Hz
constexpr double PPB_PER_TICK_US = 1e5;

struct State
{
    SimClock clock;
    double crystalPpb = 0;
    long freq = 0;
    long tick = NOMINAL_TICK;
    FILE *log = nullptr;

    State()
    {
        if (const char *ppb = std::getenv("VCLOCK_ERROR_PPB"))
        {
            crystalPpb = std::atof(ppb);
        }
        if (const char *path = std::getenv("VCLOCK_LOG"))
        {
            log = std::fopen(path, "w");
        }
        steer();
    }

    void steer()
    {
        clock.setRate(crystalPpb + static_cast<double>(freq) * 1000 / 65536 +
                      static_cast<double>(tick - NOMINAL_TICK) * PPB_PER_TICK_US);
        write();
    }

    void write()
    {
        if (log != nullptr)
        {
            std::fprintf(log, "%lld %lld %.3f\n", static_cast<long long>(clock.reference),
                         static_cast<long long>(clock.base), clock.ratePpb);
            std::fflush(log);
        }
    }
};

State &state()
{
    static State s;
    return s;
}

}  // namespace

extern "C" int clock_adjtime(clockid_t id, struct timex *tx) noexcept
{
    if (id != CLOCK_REALTIME)
    {
        using Fn = int (*)(clockid_t, struct timex *);
        static const Fn real = reinterpret_cast<Fn>(dlsym(RTLD_NEXT, "clock_adjtime"));
        return real(id, tx);
    }
    State &s = state();
    if ((tx->modes & ADJ_SETOFFSET) != 0)
    {
        const int64_t fraction =
            (tx->modes & ADJ_NANO) != 0 ? tx->time.tv_usec : tx->time.tv_usec * 1000;
        s.clock.step(int64_t{tx->time.tv_sec} * 1000000000 + fraction);
        s.write();
    }
    if ((tx->modes & ADJ_TICK) != 0)
    {
        s.tick = tx->tick;
    }
    if ((tx->modes & ADJ_FREQUENCY) != 0)
    {
        s.freq = tx->freq;
    }
    if ((tx->modes & (ADJ_TICK | ADJ_FREQUENCY)) != 0)
    {
        s.steer();
    }
    tx->freq = s.freq;
    tx->tick = s.tick;
    tx->tolerance = 500L << 16;
    return TIME_OK;
}

extern "C" ssize_t recvmsg(int fd, struct msghdr *msg, int flags)
{
    using Fn = ssize_t (*)(int, struct msghdr *, int);
    static const Fn real = reinterpret_cast<Fn>(dlsym(RTLD_NEXT, "recvmsg"));
    const ssize_t n = real(fd, msg, flags);
    if (n < 0)
    {
        return n;
    }
    for (cmsghdr *c = CMSG_FIRSTHDR(msg); c != nullptr; c = CMSG_NXTHDR(msg, c))
    {
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPING)
        {
            scm_timestamping stamps;
            std::memcpy(&stamps, CMSG_DATA(c), sizeof(stamps));
            const int64_t system =
                int64_t{stamps.ts[0].tv_sec} * 1000000000 + stamps.ts[0].tv_nsec;
            if (system != 0)
            {
                const int64_t shown = state().clock.at(system);
                stamps.ts[0].tv_sec = shown / 1000000000;
                stamps.ts[0].tv_nsec = shown % 1000000000;
                std::memcpy(CMSG_DATA(c), &stamps, sizeof(stamps));
            }
        }
    }
    return n;
}

// This library as a program: the UDP transport over port/, the loop a sketch
// would have, and a line of state ten times a second.
//
//   t41-node if=eth0 mac=02:00:00:00:00:01 role=slave logAnnounceInterval=-2
//            logSyncInterval=-3 logMinDelayReqInterval=-3 [name=value ...]
//
// The names are those of ptp4l's configuration where it has one.

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <string>

#include <QNEthernet.h>

#include "ptp/l3ptp.h"

static volatile std::sig_atomic_t stopped = 0;

static const std::set<std::string> REQUIRED = {
    "if", "mac", "role", "logAnnounceInterval", "logSyncInterval", "logMinDelayReqInterval"};
static const std::set<std::string> OPTIONAL = {
    "ahead", "clockAccuracy", "clockClass", "crystal", "domainNumber", "offsetScaledLogVariance",
    "p2p", "priority1", "priority2", "timeSource"};

static std::map<std::string, std::string> options;

// Every option known, and every one that is needed there.
static bool readOptions(int argc, char **argv)
{
    for (int i = 1; i < argc; i++)
    {
        const std::string text = argv[i];
        const size_t equals = text.find('=');
        const std::string name = text.substr(0, equals);
        if (equals == std::string::npos || REQUIRED.count(name) + OPTIONAL.count(name) == 0)
        {
            std::fprintf(stderr, "unknown option: %s\n", argv[i]);
            return false;
        }
        options[name] = text.substr(equals + 1);
    }
    for (const std::string &name : REQUIRED)
    {
        if (options.count(name) == 0)
        {
            std::fprintf(stderr, "missing option: %s\n", name.c_str());
            return false;
        }
    }
    return true;
}

static long number(const char *name, long fallback = 0)
{
    const auto found = options.find(name);
    return found == options.end() ? fallback : std::strtol(found->second.c_str(), nullptr, 0);
}

static uint32_t milliseconds(int8_t logInterval)
{
    return logInterval < 0 ? 1000u >> -logInterval : 1000u << logInterval;
}

static std::string identity(const uint8_t *bytes)
{
    char text[17];
    for (int i = 0; i < 8; i++)
    {
        std::snprintf(text + 2 * i, 3, "%02x", bytes[i]);
    }
    return text;
}

static const char *nameOf(PortState state)
{
    switch (state)
    {
    case PortState::Initializing: return "INITIALIZING";
    case PortState::Listening: return "LISTENING";
    case PortState::Master: return "MASTER";
    case PortState::Passive: return "PASSIVE";
    case PortState::Slave: return "SLAVE";
    }
    return "?";
}

static void report(const char *kind, const PTPBase &ptp)
{
    const int64_t system = SimClock::systemNow();
    const MasterDataset &m = ptp.getSelectedMaster();
    std::printf("%s system=%lld clock=%lld state=%s chosen=%d gm=%s priority1=%u clockClass=%u "
                "clockAccuracy=%u offsetScaledLogVariance=%u priority2=%u steps=%u offset=%lld "
                "delay=%lld lock=%d sync=%d heard=%u failures=%u\n",
                kind, static_cast<long long>(system),
                static_cast<long long>(port::timer.at(system)), nameOf(ptp.getPortState()),
                ptp.hasSelectedMaster(), identity(m.grandmasterIdentity).c_str(), m.priority1,
                m.clockClass, m.clockAccuracy, m.offsetScaledLogVariance, m.priority2,
                m.stepsRemoved, static_cast<long long>(ptp.getOffset()),
                static_cast<long long>(ptp.getDelay()), ptp.getLockCount(),
                ptp.isSyncReceiptValid(), port::announcesHeard,
                ptp.getTxFailureCount() + ptp.getBindFailureCount());
    std::fflush(stdout);
}

int main(int argc, char **argv)
{
    if (!readOptions(argc, argv))
    {
        return 2;
    }
    std::signal(SIGTERM, [](int) { stopped = 1; });

    port::interfaceName = options["if"];
    unsigned m[6];
    if (std::sscanf(options["mac"].c_str(), "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4],
                    &m[5]) != 6)
    {
        std::fprintf(stderr, "not a MAC address: %s\n", options["mac"].c_str());
        return 2;
    }
    for (int i = 0; i < 6; i++)
    {
        port::mac[i] = static_cast<uint8_t>(m[i]);
    }
    port::timer.crystalPpb = static_cast<double>(number("crystal"));
    port::timer.steer(0);

    const std::string role = options["role"];
    const int8_t logSync = static_cast<int8_t>(number("logSyncInterval"));
    const int8_t logAnnounce = static_cast<int8_t>(number("logAnnounceInterval"));
    l3PTP ptp(role != "slave", role != "master", number("p2p") != 0);
    ptp.applyProfile({static_cast<uint8_t>(number("domainNumber")), 0, logSync, logAnnounce,
                      static_cast<int8_t>(number("logMinDelayReqInterval"))});
    ptp.setPriority1(static_cast<uint8_t>(number("priority1", 128)));
    ptp.setPriority2(static_cast<uint8_t>(number("priority2", 128)));
    ptp.setClockClass(static_cast<uint8_t>(number("clockClass", 248)));
    ptp.setClockAccuracy(static_cast<uint8_t>(number("clockAccuracy", 0xfe)));
    ptp.setOffsetScaledLogVariance(
        static_cast<uint16_t>(number("offsetScaledLogVariance", 0xffff)));
    ptp.setTimeSource(static_cast<uint8_t>(number("timeSource", 0xa0)));

    // The defaults compensate the board's PHY. There is none here.
    ptp.setTimestampOffset(0);
    ptp.setPeerOffsetCorrection(0);
    // The defaults are for timestamps good to nanoseconds at one Sync a second.
    // These are good to microseconds and come eight times a second, where the
    // difference of two is all noise: the rate is left to the integral term.
    ptp.setMaxDriftNsps(1e7);
    ptp.setFreqModeThresholdNsps(1e7);
    ptp.setCoarseModeThresholdNs(100000);
    ptp.setLockThresholdNs(50000);
    ptp.setKp(1.0);
    ptp.setKi(0.1);

    ptp.begin();
    // begin() leaves the clock at zero. A master is told the time, as a sketch
    // with a source of time would.
    if (options.count("ahead") != 0)
    {
        port::timer.set(SimClock::systemNow() + number("ahead") * NS_PER_S);
    }

    uint32_t nextSync = static_cast<uint32_t>(millis());
    uint32_t nextAnnounce = nextSync;
    uint32_t nextReport = nextSync;
    PortState state = PortState::Initializing;
    bool chosen = false;
    std::string grandmaster;
    while (stopped == 0)
    {
        port::waitForInput(1);
        ptp.update();
        const uint32_t now = static_cast<uint32_t>(millis());
        if (static_cast<int32_t>(now - nextSync) >= 0)
        {
            nextSync += milliseconds(logSync);
            ptp.syncMessage();
        }
        if (static_cast<int32_t>(now - nextAnnounce) >= 0)
        {
            nextAnnounce += milliseconds(logAnnounce);
            ptp.announceMessage();
        }
        const std::string heard = identity(ptp.getSelectedMaster().grandmasterIdentity);
        if (ptp.getPortState() != state || ptp.hasSelectedMaster() != chosen ||
            heard != grandmaster)
        {
            state = ptp.getPortState();
            chosen = ptp.hasSelectedMaster();
            grandmaster = heard;
            report("change", ptp);
        }
        if (static_cast<int32_t>(now - nextReport) >= 0)
        {
            nextReport += 100;
            report("state", ptp);
        }
    }
    return 0;
}

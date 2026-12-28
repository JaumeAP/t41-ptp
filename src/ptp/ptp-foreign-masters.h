#pragma once

#include <cstdint>

#include "ptp-bmca.h"

// The masters heard on the segment, and which of them is the best alive.
//
// One record per foreign port, holding its newest Announce (IEEE 1588-2008
// §9.3.2.4), each timed apart by the interval it announces. The port used to
// remember the chosen master and nothing else, which went wrong in two ways:
//
//   - one Announce was enough to be chosen. §9.3.2.5 asks for two within four
//     announce intervals. A single forged message with priority1 0 and an
//     interval of 128 s took the clock from the real master for six minutes;
//   - when the chosen one went quiet, or announced itself worse, the next best
//     was not known, although it had been announcing all along.
//
// Plain data and arithmetic, like ptp-bmca.h: no Arduino, no allocation. Times
// are millis() in 32 bits, and only their differences are looked at.

// The range 1588 allows for a logMessageInterval carrying a real
// interval. A message naming anything outside it is not describing a
// rate this implementation should follow.
constexpr int8_t MIN_LOG_INTERVAL = -7;
constexpr int8_t MAX_LOG_INTERVAL = 7;

// announceReceiptTimeout (§7.7.3.1): how many announce intervals may pass
// before a master counts as gone and the choice is made again.
//
// Also how many of its own intervals a port that may be master listens for
// after begin() before it takes the segment (§9.2.6.11).
//
// PTPBase::announceTimeoutMillis() adds a random part to both.
constexpr int ANNOUNCE_RECEIPT_TIMEOUT_INTERVALS = 3;

namespace t41ptp
{

// What an Announce is timed by, in milliseconds.
struct AnnounceTiming
{
    // The interval its port announces at.
    uint32_t intervalMs = 0;
    // How long that port may be silent from now on. The caller draws it anew
    // each time.
    uint32_t timeoutMs = 0;
    // The interval of the port that hears it.
    uint32_t ownIntervalMs = 0;
};

class ForeignMasterTable
{
public:
    // §9.3.2.4.5 asks for at least five. Bounded because the identities come
    // off the wire, where anybody can invent as many as they like.
    static constexpr int MAX_RECORDS = 8;

    // FOREIGN_MASTER_TIME_WINDOW, in announce intervals (§9.3.2.4.4).
    static constexpr uint32_t WINDOW_INTERVALS = 4;

    // The window of the longest interval taken off the wire. Past it no
    // record can matter any more, and keeping one until millis() wraps would
    // make it look fresh.
    static constexpr uint32_t MAX_RECORD_AGE_MS = WINDOW_INTERVALS * (1000U << MAX_LOG_INTERVAL);

    // Takes the newest Announce of a port, better or worse than its last one.
    // With no room left, that of a port not known yet is taken in place of one
    // heard once and not again in WINDOW_INTERVALS of the own interval,
    // whatever it announced; else in place of a worse one, or not at all. The
    // sequence ID tells a second Announce from the first delivered twice.
    void record(const MasterDataset &dataset, uint16_t sequenceID, uint32_t now,
                const AnnounceTiming &timing);

    // The best qualified master alive, or a null pointer.
    //
    // The best path to each grandmaster first, and the best grandmaster among
    // those after: a path that still relays what a grandmaster used to be must
    // not be compared with the other grandmasters, or three records can each
    // beat the next and the choice depends on who spoke last.
    const MasterDataset *best(uint32_t now) const;

    void dropOld(uint32_t now);
    void clear();

private:
    struct Record
    {
        MasterDataset dataset;
        uint32_t heardAt = 0;
        uint32_t intervalMs = 0;
        uint32_t timeoutMs = 0;
        uint16_t sequenceID = 0;
        bool used = false;
        bool qualified = false;
    };

    static bool isMaster(const Record &r, uint32_t now);
    static bool isCandidate(const Record &r, uint32_t now);
    static bool qualifies(const Record &previous, const Record &newest);
    static bool isFree(const Record &r, uint32_t now);
    static bool goesBefore(const Record &a, const Record &b, uint32_t now);
    static bool isWorse(const MasterDataset &a, const MasterDataset &b);
    const Record *findBest(uint32_t now) const;
    bool hasBetterPath(const Record &r, uint32_t now) const;
    Record *makeRoom(const MasterDataset &newcomer, uint32_t now, uint32_t ownIntervalMs);

    Record records[MAX_RECORDS];
};

}  // namespace t41ptp

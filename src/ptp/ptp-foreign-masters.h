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

namespace t41ptp
{

class ForeignMasterTable
{
public:
    // §9.3.2.4.5 asks for at least five. Bounded because the identities come
    // off the wire, where anybody can invent as many as they like.
    static constexpr int MAX_RECORDS = 8;

    // FOREIGN_MASTER_TIME_WINDOW, in announce intervals (§9.3.2.4.4).
    static constexpr uint32_t WINDOW_INTERVALS = 4;

    // announceReceiptTimeout (§7.7.3.1), in announce intervals.
    static constexpr uint32_t RECEIPT_TIMEOUT_INTERVALS = 3;

    // The window of the longest interval taken off the wire, 2^7 s. Past it no
    // record can matter any more, and keeping one until millis() wraps would
    // make it look fresh.
    static constexpr uint32_t MAX_RECORD_AGE_MS = WINDOW_INTERVALS * 128000U;

    // Takes the newest Announce of a port, better or worse than its last one.
    void record(const MasterDataset &dataset, uint32_t now, uint32_t intervalMs)
    {
        Record newest;
        newest.used = true;
        newest.dataset = dataset;
        newest.heardAt = now;
        newest.intervalMs = intervalMs;

        Record *slot = nullptr;
        for (Record &r : records)
        {
            if (r.used && sameSource(r.dataset, dataset))
            {
                newest.qualified = qualifies(r, newest);
                slot = &r;
                break;
            }
        }
        if (slot == nullptr)
        {
            slot = makeRoom(now);
        }
        *slot = newest;
    }

    // The best qualified master alive, or a null pointer.
    //
    // The best path to each grandmaster first, and the best grandmaster among
    // those after: a path that still relays what a grandmaster used to be must
    // not be compared with the other grandmasters, or three records can each
    // beat the next and the choice depends on who spoke last.
    const MasterDataset *best(uint32_t now) const
    {
        const Record *found = findBest(now);
        return found == nullptr ? nullptr : &found->dataset;
    }

    void dropOld(uint32_t now)
    {
        for (Record &r : records)
        {
            if (r.used && now - r.heardAt > MAX_RECORD_AGE_MS)
            {
                r = Record();
            }
        }
    }

    void clear()
    {
        for (Record &r : records)
        {
            r = Record();
        }
    }

private:
    struct Record
    {
        MasterDataset dataset;
        uint32_t heardAt = 0;
        uint32_t intervalMs = 0;
        bool used = false;
        bool qualified = false;
    };

    static bool isMaster(const Record &r, uint32_t now)
    {
        return r.used && r.qualified &&
               now - r.heardAt <= r.intervalMs * RECEIPT_TIMEOUT_INTERVALS;
    }

    // A path of 255 steps or more is never followed (§9.3.2.5).
    static bool isCandidate(const Record &r, uint32_t now)
    {
        return isMaster(r, now) && r.dataset.stepsRemoved < MAX_STEPS_REMOVED;
    }

    // The port was a master already and has not timed out, or this is the
    // second Announce within the window. The longer of the two intervals sets
    // the window: a port that has just changed its rate is no less regular.
    static bool qualifies(const Record &previous, const Record &newest)
    {
        const uint32_t interval = previous.intervalMs > newest.intervalMs ? previous.intervalMs
                                                                          : newest.intervalMs;
        return isMaster(previous, newest.heardAt) ||
               newest.heardAt - previous.heardAt <= interval * WINDOW_INTERVALS;
    }

    const Record *findBest(uint32_t now) const
    {
        const Record *found = nullptr;
        for (const Record &r : records)
        {
            if (isCandidate(r, now) && !hasBetterPath(r, now) &&
                (found == nullptr || isBetterMaster(r.dataset, found->dataset)))
            {
                found = &r;
            }
        }
        return found;
    }

    bool hasBetterPath(const Record &r, uint32_t now) const
    {
        for (const Record &other : records)
        {
            if (isCandidate(other, now) && sameGrandmaster(other.dataset, r.dataset) &&
                isBetterPath(other.dataset, r.dataset))
            {
                return true;
            }
        }
        return false;
    }

    // A free record, or the one that is missed least: those that are no
    // master, or no longer, go first, the one unheard for longest before the
    // others, and the best never. A flood of invented identities pushes out
    // neither the master in use nor the one waiting behind it.
    Record *makeRoom(uint32_t now)
    {
        const Record *keep = findBest(now);
        Record *victim = nullptr;
        for (Record &r : records)
        {
            if (!r.used)
            {
                return &r;
            }
            if (&r != keep && (victim == nullptr || goesBefore(r, *victim, now)))
            {
                victim = &r;
            }
        }
        return victim;
    }

    static bool goesBefore(const Record &a, const Record &b, uint32_t now)
    {
        const bool aIsMaster = isMaster(a, now);
        if (aIsMaster != isMaster(b, now))
        {
            return !aIsMaster;
        }
        return now - a.heardAt > now - b.heardAt;
    }

    Record records[MAX_RECORDS];
};

}  // namespace t41ptp

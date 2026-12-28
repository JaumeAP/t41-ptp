// The foreign master table. What it is for is in the header.

#include "ptp-foreign-masters.h"

namespace t41ptp
{

void ForeignMasterTable::record(const MasterDataset &dataset, uint16_t sequenceID, uint32_t now,
                                const AnnounceTiming &timing)
{
    Record newest;
    newest.used = true;
    newest.dataset = dataset;
    newest.sequenceID = sequenceID;
    newest.heardAt = now;
    newest.intervalMs = timing.intervalMs;
    newest.timeoutMs = timing.timeoutMs;

    Record *slot = nullptr;
    for (Record &r : records)
    {
        if (r.used && sameSource(r.dataset, dataset))
        {
            // The same message delivered twice, not a second one. The number
            // comes round, so an old record says nothing about it.
            if (r.sequenceID == sequenceID && !isFree(r, now))
            {
                return;
            }
            newest.qualified = qualifies(r, newest);
            slot = &r;
            break;
        }
    }
    if (slot == nullptr)
    {
        slot = makeRoom(dataset, now, timing.ownIntervalMs);
    }
    if (slot != nullptr)
    {
        *slot = newest;
    }
}

const MasterDataset *ForeignMasterTable::best(uint32_t now) const
{
    const Record *found = findBest(now);
    return found == nullptr ? nullptr : &found->dataset;
}

void ForeignMasterTable::dropOld(uint32_t now)
{
    for (Record &r : records)
    {
        if (r.used && now - r.heardAt > MAX_RECORD_AGE_MS)
        {
            r = Record();
        }
    }
}

void ForeignMasterTable::clear()
{
    for (Record &r : records)
    {
        r = Record();
    }
}

bool ForeignMasterTable::isMaster(const Record &r, uint32_t now)
{
    return r.used && r.qualified && now - r.heardAt <= r.timeoutMs;
}

// A path of 255 steps or more is never followed (§9.3.2.5).
bool ForeignMasterTable::isCandidate(const Record &r, uint32_t now)
{
    return isMaster(r, now) && r.dataset.stepsRemoved < MAX_STEPS_REMOVED;
}

// The port was a master already and has not timed out, or this is the
// second Announce within the window. The longer of the two intervals sets
// the window: a port that has just changed its rate is no less regular.
bool ForeignMasterTable::qualifies(const Record &previous, const Record &newest)
{
    const uint32_t interval =
        previous.intervalMs > newest.intervalMs ? previous.intervalMs : newest.intervalMs;
    return isMaster(previous, newest.heardAt) ||
           newest.heardAt - previous.heardAt <= interval * WINDOW_INTERVALS;
}

const ForeignMasterTable::Record *ForeignMasterTable::findBest(uint32_t now) const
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

bool ForeignMasterTable::hasBetterPath(const Record &r, uint32_t now) const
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

// A free record for the newcomer, or that of the one that is missed least, or
// a null pointer when it is the newcomer that is missed least.
//
// By what they announce and not by how long ago. It was the one unheard for
// longest, and with one master more than there are records, all announcing in
// turn, that is always the one about to be heard the second time: nobody was
// ever a master, and every port of the segment stayed on the air.
//
// Those that are no master yet go before those that are, so a flood of invented
// identities pushes out neither the master in use nor the one waiting behind
// it.
//
// Nor may they hold every record: one that has been heard once goes, whatever
// it announces, when the window has passed at the interval of this port, which
// a domain has in common. Eight single messages naming the longest interval
// there is kept a real master out for 512 s.
ForeignMasterTable::Record *ForeignMasterTable::makeRoom(const MasterDataset &newcomer,
                                                         uint32_t now, uint32_t ownIntervalMs)
{
    const Record *keep = findBest(now);
    Record *overdue = nullptr;
    Record *victim = nullptr;
    for (Record &r : records)
    {
        if (isFree(r, now))
        {
            return &r;
        }
        if (!r.qualified && now - r.heardAt > ownIntervalMs * WINDOW_INTERVALS)
        {
            overdue = &r;
        }
        if (&r != keep && (victim == nullptr || goesBefore(r, *victim, now)))
        {
            victim = &r;
        }
    }
    if (overdue != nullptr)
    {
        return overdue;
    }
    return victim != nullptr && isWorse(victim->dataset, newcomer) ? victim : nullptr;
}

// Not used, or too old for another Announce to be the second.
bool ForeignMasterTable::isFree(const Record &r, uint32_t now)
{
    return !r.used || now - r.heardAt > r.intervalMs * WINDOW_INTERVALS;
}

bool ForeignMasterTable::goesBefore(const Record &a, const Record &b, uint32_t now)
{
    const bool aIsCandidate = isCandidate(a, now);
    if (aIsCandidate != isCandidate(b, now))
    {
        return !aIsCandidate;
    }
    return isWorse(a.dataset, b.dataset);
}

// Out of reach is worse than any master that can be followed.
bool ForeignMasterTable::isWorse(const MasterDataset &a, const MasterDataset &b)
{
    const bool aInReach = a.stepsRemoved < MAX_STEPS_REMOVED;
    if (aInReach != (b.stepsRemoved < MAX_STEPS_REMOVED))
    {
        return !aInReach;
    }
    return isBetterMaster(b, a);
}

}  // namespace t41ptp

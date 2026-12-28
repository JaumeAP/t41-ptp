// The foreign master table. What it is for is in the header.

#include "ptp-foreign-masters.h"

namespace t41ptp
{

void ForeignMasterTable::record(const MasterDataset &dataset, uint32_t now, uint32_t intervalMs)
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
    return r.used && r.qualified &&
           now - r.heardAt <= r.intervalMs * ANNOUNCE_RECEIPT_TIMEOUT_INTERVALS;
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

// A free record, or the one that is missed least: those that are no
// master, or no longer, go first, the one unheard for longest before the
// others, and the best never. A flood of invented identities pushes out
// neither the master in use nor the one waiting behind it.
ForeignMasterTable::Record *ForeignMasterTable::makeRoom(uint32_t now)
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

bool ForeignMasterTable::goesBefore(const Record &a, const Record &b, uint32_t now)
{
    const bool aIsMaster = isMaster(a, now);
    if (aIsMaster != isMaster(b, now))
    {
        return !aIsMaster;
    }
    return now - a.heardAt > now - b.heardAt;
}

}  // namespace t41ptp

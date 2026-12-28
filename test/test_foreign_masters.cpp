// Host unit tests for the foreign master table on its own: IEEE 1588-2008
// §9.3.2.4 and §9.3.2.5. What a port does with its answer is in
// test_ptp_base.cpp.

#include <cstdint>

#include "ptp/ptp-foreign-masters.h"
#include "test_harness.h"

using t41ptp::ForeignMasterTable;

// A master named by one octet, which is also its grandmaster.
static MasterDataset masterNamed(uint8_t name, uint8_t priority1)
{
    MasterDataset d;
    d.priority1 = priority1;
    d.clockClass = 248;
    d.stepsRemoved = 0;
    d.grandmasterIdentity[7] = name;
    d.portIdentity[7] = name;
    d.portIdentity[9] = 1;
    return d;
}

// Timed by its interval, with no random part, and heard by a port that announces
// once a second.
static t41ptp::AnnounceTiming timedBy(uint32_t intervalMs)
{
    t41ptp::AnnounceTiming timing;
    timing.intervalMs = intervalMs;
    timing.timeoutMs = intervalMs * ANNOUNCE_RECEIPT_TIMEOUT_INTERVALS;
    timing.ownIntervalMs = 1000;
    return timing;
}

// One Announce of a master, each with a sequence ID of its own.
static void hear(ForeignMasterTable &table, const MasterDataset &dataset, uint32_t now,
                 uint32_t intervalMs)
{
    static uint16_t sequenceID = 0;
    table.record(dataset, sequenceID++, now, timedBy(intervalMs));
}

// The name of the best, or zero with none.
static int bestOf(const ForeignMasterTable &table, uint32_t now)
{
    const MasterDataset *best = table.best(now);
    return best == nullptr ? 0 : best->portIdentity[7];
}

// §9.3.2.4.4 and §9.3.2.5: a second Announce within four intervals.
static void testTheSecondWithinTheWindowQualifies()
{
    ForeignMasterTable late;
    hear(late, masterNamed(1, 100), 0, 1000);
    CHECK_EQ(bestOf(late, 0), 0);
    hear(late, masterNamed(1, 100), 4001, 1000);
    CHECK_EQ(bestOf(late, 4001), 0);
    hear(late, masterNamed(1, 100), 8001, 1000);
    CHECK_EQ(bestOf(late, 8001), 1);

    // A port that has just changed its rate: the longer interval counts.
    ForeignMasterTable faster;
    hear(faster, masterNamed(1, 100), 0, 8000);
    hear(faster, masterNamed(1, 100), 8000, 1000);
    CHECK_EQ(bestOf(faster, 8000), 1);
}

// announceReceiptTimeout, three intervals of the master's own. The times are
// those of millis(), which comes round to zero in between.
static void testAMasterIsGoneAfterThreeIntervals()
{
    ForeignMasterTable table;
    const uint32_t before = 0xFFFFFF00U;
    hear(table, masterNamed(1, 100), before, 1000);
    hear(table, masterNamed(1, 100), before, 1000);
    CHECK_EQ(bestOf(table, before + 3000), 1);
    CHECK_EQ(bestOf(table, before + 3001), 0);
}

// The one behind is known as soon as the best goes, or says it is worse.
static void testTheNextBestIsAlreadyKnown()
{
    ForeignMasterTable table;
    for (int i = 0; i < 2; i++)
    {
        hear(table, masterNamed(1, 100), 0, 1000);
        hear(table, masterNamed(2, 110), 0, 4000);
    }
    CHECK_EQ(bestOf(table, 3000), 1);
    CHECK_EQ(bestOf(table, 3001), 2);
    hear(table, masterNamed(1, 120), 0, 1000);
    CHECK_EQ(bestOf(table, 0), 2);
}

// §9.3.2.5: 255 steps away is not a master, and 254 is.
static void testAPathOf255StepsIsNoCandidate()
{
    ForeignMasterTable table;
    MasterDataset far = masterNamed(1, 100);
    far.stepsRemoved = 255;
    hear(table, far, 0, 1000);
    hear(table, far, 0, 1000);
    CHECK_EQ(bestOf(table, 0), 0);
    far.stepsRemoved = 254;
    hear(table, far, 0, 1000);
    CHECK_EQ(bestOf(table, 0), 1);
}

// A path that still relays the old class of a grandmaster, and another
// grandmaster between the old class and the new one: three datasets that each
// beat the next. The choice used to move with every Announce.
static void testAnOldPathDoesNotMakeTheChoiceGoRound()
{
    MasterDataset near = masterNamed(1, 128);
    near.stepsRemoved = 1;
    MasterDataset old = masterNamed(1, 128);
    old.portIdentity[7] = 3;
    old.clockClass = 6;
    old.stepsRemoved = 2;
    MasterDataset between = masterNamed(2, 128);
    between.clockClass = 7;

    ForeignMasterTable table;
    const MasterDataset *all[] = {&near, &old, &between};
    for (const MasterDataset *d : all)
    {
        hear(table, *d, 0, 1000);
        hear(table, *d, 0, 1000);
    }
    for (const MasterDataset *d : all)
    {
        hear(table, *d, 0, 1000);
        CHECK_EQ(bestOf(table, 0), 2);
    }
}

// More identities than there is room for push out neither the master in use nor
// the one behind it.
static void testInventedMastersPushNobodyOut()
{
    ForeignMasterTable table;
    for (int i = 0; i < 2; i++)
    {
        hear(table, masterNamed(1, 100), 0, 1000);
        hear(table, masterNamed(2, 110), 0, 4000);
    }
    for (int i = 0; i < 50; i++)
    {
        hear(table, masterNamed((uint8_t)(100 + i), 0), 10, 1000);
    }
    CHECK_EQ(bestOf(table, 10), 1);
    CHECK_EQ(bestOf(table, 3001), 2);
}

// With no room left the worst goes, whoever spoke last, and a newcomer worse
// than all of them is not recorded.
static void testTheWorstMakesRoom()
{
    ForeignMasterTable table;
    for (int i = 0; i < 2; i++)
    {
        for (uint8_t name = 1; name <= ForeignMasterTable::MAX_RECORDS; name++)
        {
            hear(table, masterNamed(name, (uint8_t)(100 + name)), name, 1000);
        }
    }
    const uint8_t worst = 100 + ForeignMasterTable::MAX_RECORDS;
    // Twice, as every one of these: a record of its own would make it a master.
    hear(table, masterNamed(50, worst + 1), 20, 1000);
    hear(table, masterNamed(50, worst + 1), 20, 1000);
    // This one takes the record of the worst, and the first seven stay.
    hear(table, masterNamed(51, 90), 20, 1000);
    hear(table, masterNamed(51, 90), 20, 1000);
    CHECK_EQ(bestOf(table, 20), 51);
    for (uint8_t name = 1; name < ForeignMasterTable::MAX_RECORDS; name++)
    {
        MasterDataset gone = masterNamed(name == 1 ? 51 : (uint8_t)(name - 1), 0);
        gone.stepsRemoved = 255;
        hear(table, gone, 20, 1000);
        CHECK_EQ(bestOf(table, 20), name);
    }
    MasterDataset last = masterNamed(ForeignMasterTable::MAX_RECORDS - 1, 0);
    last.stepsRemoved = 255;
    hear(table, last, 20, 1000);
    CHECK_EQ(bestOf(table, 20), 0);
}

// Heard once, a record holds its place for four intervals of the port that
// hears it, whatever interval and dataset it names; heard twice, for its own.
static void testARecordHeardOnceDoesNotHoldItsPlace()
{
    for (int times = 1; times <= 2; times++)
    {
        ForeignMasterTable table;
        for (int i = 0; i < times; i++)
        {
            for (uint8_t name = 1; name <= ForeignMasterTable::MAX_RECORDS; name++)
            {
                hear(table, masterNamed(name, 0), 0, 128000);
            }
        }
        const int best = times == 1 ? 0 : 1;
        hear(table, masterNamed(50, 100), 4000, 1000);
        hear(table, masterNamed(50, 100), 4000, 1000);
        CHECK_EQ(bestOf(table, 4000), best);
        hear(table, masterNamed(50, 100), 4001, 1000);
        hear(table, masterNamed(50, 100), 4001, 1000);
        CHECK_EQ(bestOf(table, 4001), times == 1 ? 50 : best);
    }
}

// The same message twice is one, until it is too old to be the same.
static void testARepeatedSequenceIdIsNotASecondAnnounce()
{
    ForeignMasterTable table;
    table.record(masterNamed(1, 100), 7, 0, timedBy(1000));
    table.record(masterNamed(1, 100), 7, 4000, timedBy(1000));
    CHECK_EQ(bestOf(table, 4000), 0);
    table.record(masterNamed(1, 100), 7, 4001, timedBy(1000));
    table.record(masterNamed(1, 100), 8, 4001, timedBy(1000));
    CHECK_EQ(bestOf(table, 4001), 1);
}

// A record is kept for four of the longest intervals there are, 128 s each.
// Kept for longer it would look fresh when millis() comes round, after 49.7
// days.
static void testAnOldRecordIsDropped()
{
    CHECK_EQ(ForeignMasterTable::MAX_RECORD_AGE_MS, 512000);

    ForeignMasterTable kept;
    hear(kept, masterNamed(1, 100), 0, 128000);
    kept.dropOld(512000);
    hear(kept, masterNamed(1, 100), 512000, 128000);
    CHECK_EQ(bestOf(kept, 512000), 1);

    ForeignMasterTable dropped;
    hear(dropped, masterNamed(1, 100), 1000, 128000);
    dropped.dropOld(1000 + 512001);
    hear(dropped, masterNamed(1, 100), 1000, 128000);
    CHECK_EQ(bestOf(dropped, 1000), 0);

    kept.clear();
    CHECK_EQ(bestOf(kept, 512000), 0);
}

void runForeignMasterTests()
{
    testTheSecondWithinTheWindowQualifies();
    testAMasterIsGoneAfterThreeIntervals();
    testTheNextBestIsAlreadyKnown();
    testAPathOf255StepsIsNoCandidate();
    testAnOldPathDoesNotMakeTheChoiceGoRound();
    testInventedMastersPushNobodyOut();
    testTheWorstMakesRoom();
    testARecordHeardOnceDoesNotHoldItsPlace();
    testARepeatedSequenceIdIsNotASecondAnnounce();
    testAnOldRecordIsDropped();
}

//
// test_lwip_t41.cpp
// The 1588 timestamps of the Ethernet driver, around the second.
//
// driver/ runs lwip_t41.c itself on fake registers. The timer wraps every
// second and an interrupt counts the seconds, so what can go wrong is a whole
// second: a reading or a stamp from one side of the wrap given the seconds of
// the other.
//
#include "../libraries/QNEthernet/src/internal/ieee1588_seconds.h"
#include "driver/lwip_t41_host.h"
#include "test_harness.h"

#include <cstdint>

namespace
{

constexpr int64_t SECOND = 1000000000;
constexpr int64_t WRAP = 7 * SECOND;

// The arithmetic alone, 1 ns before the second, at it and after it.
void testSecondsAroundTheWrap()
{
    // Serviced in the same second.
    CHECK_EQ(ieee1588_stamp_seconds(6, 999999999, 999999999), 6);
    CHECK_EQ(ieee1588_stamp_seconds(7, 0, 0), 7);
    CHECK_EQ(ieee1588_stamp_seconds(7, 1, 0), 7);
    CHECK_EQ(ieee1588_stamp_seconds(7, 5000000, 1), 7);
    // Serviced after the wrap.
    CHECK_EQ(ieee1588_stamp_seconds(7, 0, 999999999), 6);
    CHECK_EQ(ieee1588_stamp_seconds(7, 5000000, 999999999), 6);
    CHECK_EQ(ieee1588_stamp_seconds(7, 5000000, 995000000), 6);

    CHECK_EQ(ieee1588_reading_seconds(6, 999999999, false), 6);
    CHECK_EQ(ieee1588_reading_seconds(6, 999999999, true), 6);
    CHECK_EQ(ieee1588_reading_seconds(6, 0, true), 7);
    CHECK_EQ(ieee1588_reading_seconds(6, 5000000, true), 7);
    CHECK_EQ(ieee1588_reading_seconds(7, 0, false), 7);
}

// One Sync, leaving at a given time and serviced later.
int64_t stampOf(int64_t leavesAt, int64_t serviceDelay, bool wrapCountedFirst)
{
    hostReset(WRAP - 10000000, 0);
    hostQueueFrame(true);
    if (wrapCountedFirst && leavesAt >= WRAP)
    {
        // The wrap has its own interrupt, served before the frame leaves.
        hostAdvance(WRAP - hostNow());
        hostInterrupt();
    }
    hostAdvance(leavesAt - hostNow());
    hostFrameLeaves();
    if (wrapCountedFirst && leavesAt < WRAP)
    {
        // The frame's interrupt is served before the wrap comes.
        hostInterrupt();
    }
    hostAdvance(serviceDelay);
    hostInterrupt();
    return hostTakeTimestamp();
}

// A frame that left just before the second and was serviced just after it used
// to be stamped with the new second: a Follow_Up one second late.
void testTransmitTimestampKeepsItsSecond()
{
    const int64_t offsets[] = {-5000000, -1000, -1, 0, 1, 1000, 5000000};
    const int64_t delays[] = {0, 1, 2, 1000, 1000000, 5000000, 20000000};
    for (const int64_t offset : offsets)
    {
        for (const int64_t delay : delays)
        {
            CHECK_EQ(stampOf(WRAP + offset, delay, false) - WRAP, offset);
            CHECK_EQ(stampOf(WRAP + offset, delay, true) - WRAP, offset);
        }
    }
}

// The wrap at every point inside the interrupt handler, 10 ns an access: the
// timer event is looked at first, so a wrap after that is not counted yet.
void testTheWrapInsideTheInterrupt()
{
    for (int64_t offset = -300; offset <= 100; offset++)
    {
        hostReset(WRAP + offset, 10);
        hostQueueFrame(true);
        hostFrameLeaves();
        hostInterrupt();
        CHECK_EQ(hostTakeTimestamp() - WRAP, offset);
    }
}

// The same for a reading of the timer: it has to be a time between the call
// and the return. Captured just before the wrap and with the event seen just
// after, it used to come out a second late.
void testTimerReadingAcrossTheWrap()
{
    for (int64_t offset = -300; offset <= 100; offset++)
    {
        hostReset(WRAP + offset, 10);
        const int64_t reading = hostReadTimer();
        CHECK(reading >= WRAP + offset);
        CHECK(reading <= hostNow());
    }

    // A wrap still waiting for its interrupt, some time after it.
    const int64_t lateBy[] = {0, 1, 1000, 20000000};
    for (const int64_t late : lateBy)
    {
        hostReset(WRAP - 1, 0);
        hostAdvance(1 + late);
        CHECK_EQ(hostReadTimer() - WRAP, late);
        hostInterrupt();
        CHECK_EQ(hostReadTimer() - WRAP, late);
    }
}

// A frame with no timestamp of its own used to throw away the one waiting to
// be read, and the Sync before it was left with no Follow_Up.
void testAnotherFrameLeavesTheTimestampWaiting()
{
    hostReset(WRAP + 1000, 0);
    hostQueueFrame(true);
    hostFrameLeaves();
    hostInterrupt();
    hostAdvance(5000);
    hostQueueFrame(false);
    CHECK_EQ(hostTakeTimestamp(), WRAP + 1000);
    hostFrameLeaves();
    hostInterrupt();
    CHECK_EQ(hostTakeTimestamp(), -1);
}

// What the clearing is for: a timestamp nobody read is not the next one's.
void testAnUnreadTimestampIsNotTheNextFrames()
{
    hostReset(WRAP + 1000, 0);
    hostQueueFrame(true);
    hostFrameLeaves();
    hostInterrupt();
    hostAdvance(5000);
    hostQueueFrame(true);
    CHECK_EQ(hostTakeTimestamp(), -1);
    hostFrameLeaves();
    hostInterrupt();
    CHECK_EQ(hostTakeTimestamp(), WRAP + 6000);
}

}  // namespace

void runLwipT41Tests()
{
    testSecondsAroundTheWrap();
    testTransmitTimestampKeepsItsSecond();
    testTheWrapInsideTheInterrupt();
    testTimerReadingAcrossTheWrap();
    testAnotherFrameLeavesTheTimestampWaiting();
    testAnUnreadTimestampIsNotTheNextFrames();
}

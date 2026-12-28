#pragma once

// The board's Ethernet driver on fake registers. Time is nanoseconds since the
// 1588 timer started, and moves only when a test moves it, when the driver
// waits (delayNanoseconds) and, with accessNs set, by that much at every access
// to a register that behaves.

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// The driver as it stands at a given time, every second so far counted.
void hostReset(int64_t nowNs, int64_t accessNs);
int64_t hostNow(void);

// How the timer answers, until the next hostReset(), which has it do all at
// once. A write lands `landingNs` later, and one made while another is landing
// ends the program; the wrap event comes `eventLagNs` after the wrap. The
// manual says nothing of any of the three.
void hostTimerIs(int64_t landingNs, int64_t eventLagNs);

void hostAdvance(int64_t ns);

// Queues a frame, and lets the oldest one queued leave now.
void hostQueueFrame(bool timestamped);
void hostFrameLeaves(void);

// A frame comes in now, and the driver takes it: its timestamp.
void hostFrameArrives(void);
int64_t hostReceive(void);

void hostInterrupt(void);
void hostOffsetTimer(int64_t ns);
// When, in hostNow(), the timer takes the value.
int64_t hostWriteTimer(int64_t ns);
int64_t hostReadTimer(void);
// -1 when there is no timestamp to take.
int64_t hostTakeTimestamp(void);

#ifdef __cplusplus
}
#endif

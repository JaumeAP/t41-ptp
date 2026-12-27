// SPDX-License-Identifier: MIT

// ieee1588_seconds.h decides which second an IEEE 1588 time belongs to.
// This file is part of the QNEthernet library.
//
// The hardware timer holds nanoseconds only and wraps every second; an
// interrupt counts the seconds. Anything read on one side of the wrap and
// given the seconds of the other is wrong by exactly one second. Nothing here
// touches a register, so it can be tested away from the board.

#ifndef QNE_IEEE1588_SECONDS_H_
#define QNE_IEEE1588_SECONDS_H_

#include <stdbool.h>
#include <stdint.h>

// The seconds of a timer reading. `counted` is what the interrupt has counted
// and `wrapPending` whether a wrap was waiting for it, looked at after
// `timerNs` was read.
//
// The wrap may have come between the two, and then the nanoseconds are still
// those of the second before: only a reading from after the wrap, which is one
// low in its second, takes the extra one. Good while the interrupt is held off
// for less than half a second.
static inline uint32_t ieee1588_reading_seconds(uint32_t counted,
                                                uint32_t timerNs,
                                                bool wrapPending) {
  return (wrapPending && timerNs < 500000000U) ? counted + 1 : counted;
}

// The seconds of a frame timestamp, from a reading of the timer made after it.
// Good while the timestamp is less than a second old.
static inline uint32_t ieee1588_stamp_seconds(uint32_t timerSeconds,
                                              uint32_t timerNs,
                                              uint32_t stampNs) {
  // A timer behind the timestamp has wrapped since
  return (timerNs < stampNs) ? timerSeconds - 1 : timerSeconds;
}

#endif  // QNE_IEEE1588_SECONDS_H_

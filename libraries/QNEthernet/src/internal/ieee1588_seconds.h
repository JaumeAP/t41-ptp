// SPDX-License-Identifier: MIT

// ieee1588_seconds.h decides which second an IEEE 1588 timestamp belongs to.
// This file is part of the QNEthernet library.
//
// The hardware gives a timestamp in nanoseconds only, and the timer wraps every
// second. Given the seconds of a timer that has wrapped since, a timestamp is
// wrong by exactly one second. Nothing here touches a register, so it can be
// tested away from the board.

#ifndef QNE_IEEE1588_SECONDS_H_
#define QNE_IEEE1588_SECONDS_H_

#include <stdint.h>
#include <time.h>

// Returns the seconds of a timestamp of `stampNs`, from a reading of the timer
// made after it.
//
// A timestamp more than half a second ahead of the timer is taken to be from
// before a wrap, and belongs to the second before. One ahead by less is taken
// to be of the same second, and the clock to have been stepped back since.
//
// Wrong by one second when the timestamp is from before a wrap and half a
// second old or more, when the clock has been stepped back by more than half a
// second, and when the step back has crossed the start of a second.
static inline time_t seconds_of_stamp(time_t timerSeconds, uint32_t timerNs,
                                      uint32_t stampNs) {
  return (stampNs > timerNs + 500000000U) ? timerSeconds - 1 : timerSeconds;
}

#endif  // QNE_IEEE1588_SECONDS_H_

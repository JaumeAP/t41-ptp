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

#include <stdint.h>
#include <time.h>

// Returns the seconds that go with `ns`, nanoseconds the hardware took a little
// before the moment `nowSeconds` and `nowNs` describe.
//
// Nanoseconds more than half a second ahead of now are from before a wrap, and
// belong to the second before. Any less than that and the clock has been
// stepped back in between: there was no wrap, and the second is the same.
//
// `ns` has to be less than half a second old. Older than that, one from before
// the wrap is taken for a step.
static inline time_t ieee1588_seconds(time_t nowSeconds, uint32_t nowNs,
                                      uint32_t ns) {
  return (ns > nowNs + 500000000U) ? nowSeconds - 1 : nowSeconds;
}

#endif  // QNE_IEEE1588_SECONDS_H_

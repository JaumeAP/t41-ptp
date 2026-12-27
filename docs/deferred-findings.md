# Deferred findings

Low findings of a review, left for the next change of the same code.

1. `src/ptp/ptp-base.cpp`, `updatePortState`: no test for a master-only port that hears its own identity relayed as grandmaster with an older, better clockClass; it stays Master.
2. `src/ptp/ptp-bmca.h`, above `isBetterMaster`: an Announce of the followed port that changes only its quality ties with the older one and would be dropped, for the better as for the worse.
3. `src/ptp/ptp-bmca.h`: the last `return false` of `isBetterMaster` cannot be reached, and four loops compare bytes by hand; `memcmp` does both.
4. `src/ptp/ptp-bmca.h`: the marker `ponytail:` is explained nowhere here; write "Known limit:".
5. `libraries/QNEthernet/src/lwip_t41.c:467,561`: the timestamp of one frame can be read as another's. `syncMessage()` (`src/ptp/ptp-send.cpp:177-212`) gives up a Pdelay_Resp whose timestamp has not come yet and queues a stamped Sync; if the Pdelay_Resp leaves only after the Sync was queued, its timestamp is posted after the clearing and goes out in the Sync's Follow_Up. Nothing in the driver says which frame a timestamp belongs to.
6. `libraries/QNEthernet/src/lwip_t41.c:456-469`: the descriptor is marked ready before its timestamp bit is set. With another frame going out at that moment, the DMA can take the descriptor in between: the Sync leaves without a timestamp and has no Follow_Up.
7. `libraries/QNEthernet/src/lwip_t41.c:544,1022`: reading the timer takes TS_TIMER to be raised in the same cycle the timer wraps, which no host test can show. If it comes later, a reading in between is one second early; it needs the board. Writing the timer no longer depends on it: it waits 1 us for the event, and for the write itself to land.
8. `libraries/QNEthernet/src/lwip_t41.c:427`: a frame received just before the second and read half a second later or more, because `loop()` was held up, gets a timestamp one second late. Up to a second used to be right; it is the price of not taking a step of the clock for a wrap.
9. `libraries/QNEthernet/src/lwip_t41.c:384`: a frame timestamped just after the start of a second, with the clock then stepped back to before it and the timestamp read after that, comes out one second early, received or sent. The timer alone does not say that it was stepped.

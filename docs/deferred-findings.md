# Deferred findings

Low findings of a review, left for the next change of the same code.

1. `src/ptp/ptp-base.cpp`, `updatePortState`: no test for a master-only port that hears its own identity relayed as grandmaster with an older, better clockClass; it stays Master.
2. `src/ptp/ptp-bmca.h`, above `isBetterMaster`: an Announce of the followed port that changes only its quality ties with the older one and would be dropped, for the better as for the worse.
3. `src/ptp/ptp-bmca.h`: the last `return false` of `isBetterMaster` cannot be reached, and four loops compare bytes by hand; `memcmp` does both.
4. `src/ptp/ptp-bmca.h`: the marker `ponytail:` is explained nowhere here; write "Known limit:".
5. `libraries/QNEthernet/src/lwip_t41.c:466,559`: the timestamp of one frame can be read as another's. `syncMessage()` (`src/ptp/ptp-send.cpp:177-212`) gives up a Pdelay_Resp whose timestamp has not come yet and queues a stamped Sync; if the Pdelay_Resp leaves only after the Sync was queued, its timestamp is posted after the clearing and goes out in the Sync's Follow_Up. Nothing in the driver says which frame a timestamp belongs to.
6. `libraries/QNEthernet/src/lwip_t41.c:455-468`: the descriptor is marked ready before its timestamp bit is set. With another frame going out at that moment, the DMA can take the descriptor in between: the Sync leaves without a timestamp and has no Follow_Up.
7. `libraries/QNEthernet/src/lwip_t41.c:543,1010`: the code takes TS_TIMER to be raised in the same cycle the timer wraps, which no host test can show. If it comes later, a reading in between is one second early; it needs the board.

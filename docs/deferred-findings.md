# Deferred findings

Low findings of a review, left for the next change of the same code.

1. `src/ptp/ptp-base.cpp`, `updatePortState`: no test for a master-only port that hears its own identity relayed as grandmaster with an older, better clockClass; it stays Master.
2. `src/ptp/ptp-bmca.h`, above `isBetterMaster`: an Announce of the followed port that changes only its quality ties with the older one and would be dropped, for the better as for the worse.
3. `src/ptp/ptp-bmca.h`: the last `return false` of `isBetterMaster` cannot be reached, and four loops compare bytes by hand; `memcmp` does both.
4. `src/ptp/ptp-bmca.h`: the marker `ponytail:` is explained nowhere here; write "Known limit:".

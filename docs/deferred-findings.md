# Deferred findings

Low findings of a review, left for the next change of the same code.

1. `src/ptp/ptp-bmca.h`, above `isBetterMaster`: a port's newer Announce can compare as better than its older one. The reason to replace the dataset first is that an Announce that makes its own port worse would lose to the older one and be dropped.
2. `src/ptp/ptp-bmca.h`, the `ponytail:` note: three datasets that beat each other in a circle have no best one, so a scan over the set is not enough. Take the best path to each grandmaster, then the best grandmaster.
3. `src/ptp/ptp-bmca.h`, file header: it says one pure function; there are four.

#pragma once

#include <cstdint>

// The dataset comparison of IEEE 1588-2008 §9.3, and the dataset it compares.
//
// Split out of ptp-base.h so that it can be included on its own. It is plain
// data and pure functions: no Arduino, no QNEthernet, no Teensy register,
// nothing that assumes this is a microcontroller at all. That is deliberate --
// this header is also consumed off the board, by the AES67 macOS driver's
// platform-free core, which had its own copy of the same comparison written
// against the same clause. Two copies of a rule that decides which clock a
// segment follows can disagree, and a segment where the two ends disagree is
// one with two masters on it.
//
// Anything added here has to stay free of the board: an include of Arduino.h
// or a Teensy register in this file breaks the macOS build, which is exactly
// the check that keeps it honest.

// A clock further away than this is not one 1588 lets a port follow: the
// field is eight bits and 255 is what a message that has gone round a
// loop ends up carrying.
constexpr uint16_t MAX_STEPS_REMOVED = 255;

// What an Announce says about the clock behind it: the fields the
// dataset comparison of 1588 needs.
struct MasterDataset
{
    uint8_t priority1 = 255;
    uint8_t clockClass = 255;
    uint8_t clockAccuracy = 0xff;
    uint16_t offsetScaledLogVariance = 0xffff;
    uint8_t priority2 = 255;
    uint8_t grandmasterIdentity[8] = {0};
    uint16_t stepsRemoved = 0xffff;

    // Which port sent it: the sourcePortIdentity of the Announce, and the
    // only source whose Sync this clock will follow once it has chosen.
    uint8_t portIdentity[10] = {0};
};

// IEEE 1588 clockClass 255: "slave-only", per §7.6.2.4 -- a clock advertising
// this can never legally become a master. Anything at or above this in the
// comparison already loses on clockClass, but a port that builds its own
// Announce should refuse to transmit at all if its source reports this class,
// rather than rely on the comparison rejecting it.
constexpr uint8_t PTP_CLOCK_CLASS_SLAVE_ONLY = 255;

// Whether two datasets name the same grandmaster.
inline bool sameGrandmaster(const MasterDataset &a, const MasterDataset &b)
{
    for (int i = 0; i < 8; i++)
    {
        if (a.grandmasterIdentity[i] != b.grandmasterIdentity[i])
        {
            return false;
        }
    }
    return true;
}

// Which of two paths to one grandmaster is the better (IEEE 1588-2008
// §9.3.4, Figure 28): the shorter way through the network wins, and a tie
// there is broken by the port that spoke.
inline bool isBetterPath(const MasterDataset &candidate, const MasterDataset &current)
{
    if (candidate.stepsRemoved != current.stepsRemoved)
    {
        return candidate.stepsRemoved < current.stepsRemoved;
    }
    for (int i = 0; i < 10; i++)
    {
        if (candidate.portIdentity[i] != current.portIdentity[i])
        {
            return candidate.portIdentity[i] < current.portIdentity[i];
        }
    }
    return false;
}

// Whether the candidate is the better master of the two (IEEE 1588-2008
// §9.3.4, Figures 27 and 28). Lower wins at every step; a tie on every
// quality field falls through to comparing grandmasterIdentity -- arbitrary,
// but the same rule at both ends, so two clocks can never each conclude they
// are the better one.
//
// The grandmaster identities are compared for equality before anything else,
// which is where Figure 27 starts. The priorities and the quality belong to
// the grandmaster, so two datasets of one grandmaster that differ in them are
// two readings of the same clock at different moments: one path has relayed
// its change already and the other has not. Comparing them chose the path
// with the older news -- a grandmaster that lost its reference stayed
// followed at its old clockClass through whichever port was last to say so,
// however many steps further away.
//
// The caller has to have replaced the dataset of the port it already follows
// with that port's newest Announce (see sameSource below) rather than ask
// here: an Announce that makes its own port worse would lose to the older one
// and be dropped.
//
// ponytail: compares two at a time, against one remembered master. While a
// path still relays a grandmaster's old quality and a second grandmaster lies
// between the old and the new, three datasets can each beat the next and the
// choice moves with every Announce until the relay catches up. Keeping the
// newest dataset of every port, taking the best path to each grandmaster and
// then the best grandmaster, would end that.
inline bool isBetterMaster(const MasterDataset &candidate, const MasterDataset &current)
{
    if (sameGrandmaster(candidate, current))
    {
        return isBetterPath(candidate, current);
    }
    if (candidate.priority1 != current.priority1)
    {
        return candidate.priority1 < current.priority1;
    }
    if (candidate.clockClass != current.clockClass)
    {
        return candidate.clockClass < current.clockClass;
    }
    if (candidate.clockAccuracy != current.clockAccuracy)
    {
        return candidate.clockAccuracy < current.clockAccuracy;
    }
    if (candidate.offsetScaledLogVariance != current.offsetScaledLogVariance)
    {
        return candidate.offsetScaledLogVariance < current.offsetScaledLogVariance;
    }
    if (candidate.priority2 != current.priority2)
    {
        return candidate.priority2 < current.priority2;
    }
    for (int i = 0; i < 8; i++)
    {
        if (candidate.grandmasterIdentity[i] != current.grandmasterIdentity[i])
        {
            return candidate.grandmasterIdentity[i] < current.grandmasterIdentity[i];
        }
    }
    return false;
}

// Whether two datasets came from the same port.
inline bool sameSource(const MasterDataset &a, const MasterDataset &b)
{
    for (int i = 0; i < 10; i++)
    {
        if (a.portIdentity[i] != b.portIdentity[i])
        {
            return false;
        }
    }
    return true;
}

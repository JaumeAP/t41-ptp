// PTPBase, the parsers.
//
// Everything that reads bytes off the wire: the dispatch that checks the
// version, the profile, the domain and each message's own minimum length
// before a field of it is touched, the parser for each message type, and the
// four timestamp setters they feed.
//
// Nothing here transmits. The length guards are the reason this file is worth
// reading on its own: every one of them was added to close a defect, and each
// carries the comment saying which.
//
// Split out of ptp-base.cpp, which held the whole class in two thousand lines.

#include <Arduino.h>
#include <QNEthernet.h>
#include <TimeLib.h>

#include "ptp-base.h"
#include "ptp-internal.h"

// Whether the message came from this port: the whole sourcePortIdentity,
// clock and port number both.
static bool sentBy(const uint8_t *buf, const uint8_t *portIdentity)
{
    for (int i = 0; i < 10; i++)
    {
        if (buf[20 + i] != portIdentity[i])
        {
            return false;
        }
    }
    return true;
}

// The nanoseconds member of a Timestamp is always below 10^9 (IEEE 1588-2008
// §5.3.3). One that is not says nothing, and it used to be measured as the last
// nanosecond of its second.
static bool nanosecondsAreValid(const uint8_t *buf)
{
    const uint32_t ns = (uint32_t{buf[40]} << 24) | (uint32_t{buf[41]} << 16) |
                        (uint32_t{buf[42]} << 8) | uint32_t{buf[43]};
    return ns < static_cast<uint32_t>(NS_PER_S);
}

// Whether the timestamp is one a NanoTime can be measured with. See
// MAX_USABLE_SECONDS.
static bool canBeMeasured(const uint8_t *buf)
{
    return bufferToNanoTime(buf) < MAX_USABLE_SECONDS * NS_PER_S;
}

void PTPBase::parsePTPMessage(const uint8_t *buf, int size, const timespec &recv_ts)
{
    // Nothing is read before the common header is known to be there.
    if (size < PTP_HEADER_LEN)
    {
        return;
    }

    // The message ends where its messageLength says, and what the transport
    // carries after that is padding (IEEE 1588-2008 §13.3.2.4). It was never
    // looked at: a Delay_Resp cut off after 44 octets and padded to the
    // Ethernet minimum had its requestingPortIdentity read out of the padding.
    const int messageLength = (buf[2] << 8) | buf[3];
    if (messageLength > size)
    {
        return;
    }
    size = messageLength;

    const uint8_t messageType = buf[0] & 0x0f;
    const uint8_t sdoId = (buf[0] >> 4) & 0x0f;
    const uint8_t versionPTP = buf[1] & 0x0f;
    // Another profile's traffic, as much as another domain's.
    if (sdoId != majorSdoId)
    {
        return;
    }
    const uint8_t domainNumer = buf[4];
    // Another domain's traffic is not ours to act on, whatever it says.
    if (domainNumer != domainNumber)
    {
        return;
    }
    // Our own message, heard back over a segment that loops multicast. A port
    // that is master and slave at once must not choose itself (IEEE 1588-2008
    // §9.3.2.5), and only the Announce used to be looked at: a peer-delay port
    // answered its own Pdelay_Req and measured the link to itself.
    if (fromOurselves(buf))
    {
        return;
    }
    // Every message handled below carries a Timestamp in the same place.
    if (size >= PTP_SYNC_LEN && !nanosecondsAreValid(buf))
    {
        return;
    }
    if(versionPTP==2){
        if (logging >= 2)
        {
            Serial.printf("PTPMessage messageType:%d versionPTP:%d domainNumer:%d\n", messageType, versionPTP, domainNumer);
        }
        // Each type checks its own minimum before any field of it is
        // touched: the common header is not enough for the ones that
        // read as far as buf[51].
        if(messageType==11 && size >= PTP_ANNOUNCE_LEN){
            // Every role listens: a master decides whether to keep
            // sending from what it hears here.
            parseAnnounceMessage(buf);
        // The role flags say what this port was configured as; the state
        // says what it is doing. A port that is master and slave at once
        // must not discipline itself from another clock's Sync while it
        // is the one announcing.
        }else if(followingMaster() && messageType==0 && size >= PTP_SYNC_LEN && fromSelectedMaster(buf)){
            parseSyncMessage(buf,recv_ts);
        }else if(!p2p && portState == PortState::Master && messageType==1 && size >= PTP_SYNC_LEN){
            // Only the port that is actually the master answers. A port
            // that has stood aside for a better clock was still handing
            // out Delay_Resp, which pulls whoever asked towards a clock
            // that is no longer the reference.
            //
            // And only a port that measures the delay end to end. The two
            // mechanisms are exclusive in 1588 -- a port configured for
            // peer delay does not run the end-to-end exchange at all --
            // and this branch asked for neither, so a peer-delay master
            // answered Delay_Req with a Delay_Resp carrying its receipt
            // timestamp. Whoever asked measured a path against a clock
            // that had never agreed to be measured that way, and 802.1AS
            // requires the message to be dropped outright.
            parseDelayRequestMessage(buf,recv_ts);
        }
        else if(followingMaster() && messageType == 8 && size >= PTP_SYNC_LEN && fromSelectedMaster(buf)){
            parseFollowUpMessage(buf);
        // Two branches call the same parser on purpose: Pdelay_Resp (3) and
        // Delay_Resp (9) carry the same fields and differ in who may send
        // them, which is what the two guards say. Merging them would hide
        // that. NOLINTNEXTLINE(bugprone-branch-clone)
        }else if(p2p && messageType==3 && size >= PTP_DELAY_RESP_LEN){
            // Pdelay_Resp comes from the peer on the wire, which is not
            // the master and is not compared against it -- which is why
            // this branch is the one with no fromSelectedMaster() check,
            // and why it has to be shut on a port that measures the
            // delay end to end. It was open in both modes: a Pdelay_Resp
            // carrying the sequence ID of an outstanding Delay_Req and
            // this clock's requestingPortIdentity set T4 from anybody at
            // all, so relabelling message type 9 as 3 walked straight
            // past the check on the branch below.
            //
            // It is the answer to a request this port sent, so it is
            // accepted in whatever state the port is in -- as the
            // Pdelay_Req below is answered in whatever state it is in.
            // Asking for followingMaster() here left a peer-delay master
            // sending requests whose answers it then threw away, which
            // is the same mistake as pacing the request off a Sync: the
            // link this port sits on does not stop existing because
            // another clock is the better one.
            parseDelayResponseMessage(buf,recv_ts);
        }else if(!p2p && followingMaster() && messageType==9 && size >= PTP_DELAY_RESP_LEN && fromSelectedMaster(buf)){
            // The parentheses were missing, and && binds tighter than
            // ||: this read as (slave && type==3) || (type==9), so
            // message type 9 was parsed even when the device is not a
            // slave. It was the only one of the five branches that did
            // not check the role.
            //
            // `!p2p` is the other half of the guard on the branch above.
            // Without it a Delay_Resp was accepted on a port measuring
            // the delay peer to peer, and parseDelayResponseMessage()
            // treats every answer it accepts as the one the mechanism in
            // use expects: the Delay_Resp set T4 from its own
            // receiveTimestamp, T6 from its arrival, and delayResponseSeen
            // -- so a Pdelay_Resp_Follow_Up completed a peer-delay
            // measurement out of an end-to-end answer the peer never
            // sent, and the link delay came out of two unrelated
            // timestamps.
            parseDelayResponseMessage(buf,recv_ts);
        }else if(p2p && messageType==10 && size >= PTP_DELAY_RESP_LEN){
            // Peer delay only, for the same reason: T5 belongs to the
            // Pdelay_Resp_Follow_Up of a peer-delay exchange and to
            // nothing else. And in any state, like the Pdelay_Resp it
            // completes.
            parseDelayResponseFollowUpMessage(buf);
        }else if(p2p && messageType==2 && size >= PTP_DELAY_RESP_LEN){
            // Peer delay measures the link, not the hierarchy, so it is
            // answered whatever state this port is in -- which is what
            // this comment always claimed while the condition next to it
            // still asked for `master`. A slave-only port that never
            // answers leaves its peer unable to measure the link at all.
            // A peer-delay master had no answer to give: only the
            // end-to-end Delay_Req was handled, so a peer asking for the
            // path delay got nothing back and could never measure it.
            parsePeerDelayRequestMessage(buf,recv_ts);
        }
    }
}

// Takes in an Announce and chooses between its clock and the one being
// followed. The order of that comparison is isBetterMaster's, in ptp-bmca.h.
void PTPBase::parseAnnounceMessage(const uint8_t *buf)
{
    // A pinned identity is the only one worth listening to.
    if (masterIdentityPinned)
    {
        for (int i = 0; i < 8; i++)
        {
            if (buf[20 + i] != pinnedMasterIdentity[i])
            {
                return;
            }
        }
    }

    // Recorded whatever it says, and not chosen when it is 255 steps away or
    // has been heard once only. A master that announces itself out of reach
    // used to be followed at its old dataset until the receipt timeout.
    MasterDataset candidate;
    candidate.priority1 = buf[47];
    candidate.clockClass = buf[48];
    candidate.clockAccuracy = buf[49];
    candidate.offsetScaledLogVariance = (uint16_t)((buf[50] << 8) | buf[51]);
    candidate.priority2 = buf[52];
    for (int i = 0; i < 8; i++)
    {
        candidate.grandmasterIdentity[i] = buf[53 + i];
    }
    candidate.stepsRemoved = (uint16_t)((buf[61] << 8) | buf[62]);
    for (int i = 0; i < 10; i++)
    {
        candidate.portIdentity[i] = buf[20 + i];
    }

    // Each master is timed by the interval it announces itself. One that names
    // none a port can obey is timed by our own, which a domain has in common
    // (IEEE 1588-2008 §7.7.2.2); it used to inherit that of the master before.
    const int8_t announced = (int8_t)buf[33];
    const bool usable = announced >= MIN_LOG_INTERVAL && announced <= MAX_LOG_INTERVAL;
    const unsigned long interval = logIntervalToMillis(usable ? announced : logAnnounceInterval);
    foreignMasters.record(candidate, static_cast<uint32_t>(millis()),
                          static_cast<uint32_t>(interval));
    followBestMaster();
}

// Whether this clock sent the message itself.
bool PTPBase::fromOurselves(const uint8_t *buf) const
{
    for (int i = 0; i < 8; i++)
    {
        if (buf[20 + i] != clockID[i])
        {
            return false;
        }
    }
    return true;
}

// Whether a message came from the port this clock is following. Anything
// is accepted until a master has been chosen: a master that sends no Announce
// is still a master, and this is where the library stood before.
bool PTPBase::fromSelectedMaster(const uint8_t *buf) const
{
    if (!masterSelected)
    {
        // A pinned identity is the only one followed, with an Announce or
        // without: until the first one arrived, any Sync was.
        if (masterIdentityPinned)
        {
            for (int i = 0; i < 8; i++)
            {
                if (buf[20 + i] != pinnedMasterIdentity[i])
                {
                    return false;
                }
            }
        }
        // Once a master has been chosen on this port, one is chosen or
        // nothing is followed. Before that, anything goes.
        return !announceHeard;
    }
    return sentBy(buf, selectedMaster.portIdentity);
}

void PTPBase::setT2(NanoTime ts){
    syncExchange.t2new = ts;

    if (logging)
    {
        Serial.print("T2 Sync  receive timestamp=");
        printTime(ts);
    }
}

void PTPBase::parseSyncMessage(const uint8_t *buf, const timespec &recv_ts)
{
    const uint8_t twoStepFlag = buf[6] & 0x02;
    const uint16_t sequenceID = static_cast<uint16_t>((buf[30] << 8) | buf[31]);

    // Two-step, the originTimestamp of the Sync is at best an estimate and
    // nothing is measured with it.
    if (twoStepFlag == 0 && !canBeMeasured(buf))
    {
        return;
    }

    // Sequence ID zero is a sequence ID like any other: it is where a
    // master that has just started counts from, and it comes round again
    // every 65536 messages. Both were dropped before.
    setT2(timespecToNanoTime(recv_ts));
    syncExchange.sequenceID = sequenceID;
    for (int i = 0; i < 10; i++)
    {
        syncExchange.source[i] = buf[20 + i];
    }

    // The master is talking, and this is the rate it says it talks at.
    const int8_t announced = (int8_t)buf[33];
    if (announced >= MIN_LOG_INTERVAL && announced <= MAX_LOG_INTERVAL)
    {
        logSyncIntervalFromMaster = announced;
    }
    lastSyncMillis = millis();
    syncReceiptValid = true;

    if (twoStepFlag > 0)
    {
        // T1 arrives in the Follow_Up.
        syncExchange.followUpAwaited = true;
        syncExchange.correction = bufferToCorrection(buf);
    }
    else
    {
        // One-step: the Sync carries its own origin timestamp, and there
        // is no Follow_Up to wait for. A one-step master used to be
        // ignored outright -- no Sync of its was ever accepted.
        syncExchange.followUpAwaited = false;
        setT1(addSaturating(bufferToNanoTime(buf), bufferToCorrection(buf)));
    }
}

void PTPBase::setT1(NanoTime ts){
    SyncExchange &x = syncExchange;
    x.t1last = x.t1;
    x.t1 = ts;

    // Update T2 only if valid T1 data was received. Otherwise T2last and T1last might not be frrom the same sequenceID
    x.t2last = x.t2 + x.fineCorrection;
    x.t2 = x.t2new;
    x.fineCorrection = 0;

    x.lastValid = x.t1last > 0 && x.t2last > 0;
    x.pairUpdated = true;
    x.requestDue = true;

    if (logging)
    {
        Serial.print("T1 Sync  send    timestamp=");
        printTime(ts);
    }
}

void PTPBase::parseFollowUpMessage(const uint8_t *buf)
{
    const uint16_t sequenceID = static_cast<uint16_t>((buf[30] << 8) | buf[31]);
    // followUpAwaited keeps a repeated Follow_Up from arming a second
    // Delay_Req for a Sync that has already been answered, and keeps a
    // Follow_Up to a one-step Sync out. The port is compared as well as the
    // sequence ID: see SyncExchange.
    if(syncExchange.followUpAwaited && sequenceID == syncExchange.sequenceID &&
       sentBy(buf, syncExchange.source) && canBeMeasured(buf))
    {
        syncExchange.followUpAwaited = false;
        // The corrections of both halves: a transparent clock on the path may
        // write in either (IEEE 1588-2008 §11.2). Only the Follow_Up's used to
        // be taken.
        setT1(addSaturating(addSaturating(bufferToNanoTime(buf), syncExchange.correction),
                            bufferToCorrection(buf)));
        if (logging > 1)
        {
            Serial.printf("T1 corrected by %" PRId64 "\n", bufferToCorrection(buf));
        }
    }
}

void PTPBase::setT4(NanoTime ts){
    delayExchange.t4 = ts;
    delayExchange.t4updated = true;
    if (logging)
    {
        Serial.print("T4 Delay receive timestamp=");
        printTime(ts);
    }
}

// The full requestingPortIdentity, clock identity and port number both:
// the identity alone does not say which port of ours was asked.
bool PTPBase::requestingPortIdentityMatches(const uint8_t *buf) const
{
    for (int i = 0; i < 8; i++)
    {
        if (buf[44 + i] != clockID[i])
        {
            return false;
        }
    }
    return buf[52] == ((PORT_NUMBER >> 8) & 0xff) && buf[53] == (PORT_NUMBER & 0xff);
}

void PTPBase::parseDelayResponseMessage(const uint8_t *buf, const timespec &recv_ts)
{
    const uint16_t sequenceID = static_cast<uint16_t>((buf[30] << 8) | buf[31]);
    // End to end, from the port whose Sync the request is measured against:
    // every master on the segment hears a multicast Delay_Req, and with none
    // chosen the answer of any of them was taken.
    const bool answersOurRequest = delayExchange.answerAwaited &&
                                   sequenceID == delayExchange.sequenceID &&
                                   (p2p || sentBy(buf, delayExchange.master));
    if (answersOurRequest && requestingPortIdentityMatches(buf) && canBeMeasured(buf))
    {
        // One answer per request: a duplicate no longer overwrites T4.
        delayExchange.answerAwaited = false;
        // Only the peer-delay exchange has a Follow_Up to order, and it
        // has to come from the port that sent this answer. One-step there is
        // none: the time the peer held the request is in the correctionField
        // (IEEE 1588-2008 §11.4.3), so it left when it arrived. The Follow_Up
        // was waited for, and no delay was ever measured to such a peer.
        const bool twoStep = (buf[6] & 0x02) != 0;
        delayExchange.followUpAwaited = p2p && twoStep;
        if (p2p && !twoStep)
        {
            delayExchange.t5 = bufferToNanoTime(buf);
            delayExchange.t5updated = true;
        }
        for (int i = 0; i < 10; i++)
        {
            delayExchange.responder[i] = buf[20 + i];
        }
        // The rate this master wants its requests at.
        const int8_t announced = (int8_t)buf[33];
        if (announced >= MIN_LOG_INTERVAL && announced <= MAX_LOG_INTERVAL)
        {
            logMinDelayReqInterval = announced;
        }
        setT4(addSaturating(bufferToNanoTime(buf), -bufferToCorrection(buf)));
        delayExchange.t6 = timespecToNanoTime(recv_ts);
        delayExchange.t6updated = true;
        if (logging > 1)
        {
            Serial.printf("T4 corrected by -%" PRId64 "\n", bufferToCorrection(buf));
        }
        if (logging)
        {
            if(p2p){
                Serial.print("T6 Resp  receive timestamp=");
                printTime(delayExchange.t6);
            }else{
                Serial.println("");
            }
        }
    }
}

void PTPBase::parseDelayResponseFollowUpMessage(const uint8_t *buf)
{
    const uint16_t sequenceID = static_cast<uint16_t>((buf[30] << 8) | buf[31]);
    // Only after the Pdelay_Resp it belongs to, and for the same request.
    const bool followsOurResponse =
        delayExchange.followUpAwaited && sequenceID == delayExchange.sequenceID;
    // From the peer that sent the Pdelay_Resp, and not merely from
    // somebody who saw it go by. See DelayExchange::responder.
    if (followsOurResponse && sentBy(buf, delayExchange.responder) &&
        requestingPortIdentityMatches(buf) && canBeMeasured(buf))
    {
        delayExchange.followUpAwaited = false;
        // Added, not subtracted, and for the same reason T1 adds the
        // Sync's: this timestamp is on the far side of the subtraction in
        // updateDelay(), so adding here takes the correction OUT of the
        // measured delay, which is what 1588 asks for.
        delayExchange.t5 = addSaturating(bufferToNanoTime(buf), bufferToCorrection(buf));
        delayExchange.t5updated = true;
        if (logging)
        {
            Serial.print("T5 Resp  send    timestamp=");
            printTime(delayExchange.t5);
            Serial.println("");
        }
    }    
}

void PTPBase::parseDelayRequestMessage(const uint8_t *buf, const timespec &recv_ts)
{
    const uint16_t sequenceID = static_cast<uint16_t>((buf[30] << 8) | buf[31]);
    const NanoTime receipt = timespecToNanoTime(recv_ts) + timestampOffset;
    timespec ts;
    nanoTimeToTimespec(receipt,ts);
    if (logging)
    {
        Serial.print("T4s Delay receiv timestamp=");
        printTime(receipt);
    }
    delayResponseMessage(buf,sequenceID,ts);
}

void PTPBase::parsePeerDelayRequestMessage(const uint8_t *buf, const timespec &recv_ts)
{
    // One answer in flight at a time. A peer that floods requests gets
    // one response per exchange this port can actually finish, instead of
    // two frames and a millisecond of the loop for every request it sends.
    //
    // And not while a Sync is waiting for its own departure time either:
    // answering arms the register again, which would leave that Sync's
    // Follow_Up with the wrong timestamp or none at all.
    if (txTimestampOwed())
    {
        return;
    }

    const uint16_t sequenceID = static_cast<uint16_t>((buf[30] << 8) | buf[31]);
    const NanoTime receipt = timespecToNanoTime(recv_ts) + timestampOffset;
    timespec ts;
    nanoTimeToTimespec(receipt,ts);
    if (logging)
    {
        Serial.print("T4s Pdelay receiv timestamp=");
        printTime(receipt);
    }
    peerDelayResponseMessage(buf,sequenceID,ts);
}

void PTPBase::setT3(NanoTime ts){
    delayExchange.t3 = ts;
    delayExchange.t3updated = true;
    if (logging)
    {
        Serial.print("T3 Delay send    timestamp=");
        printTime(ts);
    }
}

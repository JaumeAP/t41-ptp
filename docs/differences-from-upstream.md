# Differences from upstream

What this copy corrects, one line each: the file and the function, what was wrong, what is right, and why. Clauses are those of IEEE 1588-2008 unless another edition is named. The standard decides; no other implementation does.

The first part compares with the `main` of [IMS-AS-LUH/t41-ptp](https://github.com/IMS-AS-LUH/t41-ptp) at `541d9f3`. The second is about faults of what this copy added to it, which upstream never had: it has no `Announce` taken in, no choice of a master, no `Pdelay_Req` of its own, no port states and no paced requests.

A line that names no commit is part of `439aca2`, where the commits of the first audits were joined into one; the reason for each is the comment beside the code.

## Wrong or missing upstream

### Messages taken in

1. `ptp-parse.cpp`, `parsePTPMessage()`: the length of the datagram was never looked at and the parsers read past the end of a short one. Each message type has a minimum length, checked before a field is read.
2. `ptp-parse.cpp`, `parsePTPMessage()`: `domainNumber` and `majorSdoId` were not compared, only `versionPTP` (13.3.2.3). A message of another domain or profile is ignored too (13.3.2.5, 13.3.2.1; `majorSdoId` is `transportSpecific` in the 2008 edition).
3. `ptp-parse.cpp`, `parsePTPMessage()`: a missing pair of parentheses let a port that is no slave take a `Delay_Resp`. Every branch asks for the role the message belongs to.
4. `ptp-parse.cpp`, `parsePTPMessage()`: the messages of one delay mechanism were taken by a port configured for the other. The end-to-end and the peer delay exchanges exclude each other (11.3, 11.4).
5. `ptp-parse.cpp`, `parseSyncMessage()`, `parseFollowUpMessage()`: sequence number 0 was dropped. It is a number like any other, and comes round every 65536 messages (7.3.7).
6. `ptp-parse.cpp`, `parseSyncMessage()`: a one-step `Sync` was ignored. Its `originTimestamp` is T1 (11.2).
7. `ptp-parse.cpp`, `parseDelayResponseMessage()`: any `Delay_Resp` with this clock's identity set T4. It has to answer the request under way: its sequence number, and the whole `requestingPortIdentity`, port number included (11.3.2).
8. `ptp-parse.cpp`, `parseDelayResponseFollowUpMessage()`: a `Pdelay_Resp_Follow_Up` was taken from anybody. It has to come from the port that sent the `Pdelay_Resp` (11.4.3).
9. `ptp-parse.cpp`, `parseDelayResponseFollowUpMessage()`: the `correctionField` of the `Pdelay_Resp_Follow_Up` was ignored, and the time a transparent clock kept the answer counted as path (11.4.3).
10. `ptp-parse.cpp`, `parseFollowUpMessage()`, `parseDelayResponseMessage()`: a `Follow_Up` was matched to a `Sync`, and a `Delay_Resp` to a request, whoever had sent them. They come from the port that sent the `Sync` (7.3.7, 9.5.4, 11.3.2; `9bd2c71`).
11. `ptp-parse.cpp`, `parseFollowUpMessage()`: the `correctionField` of a two-step `Sync` was ignored. It counts together with that of the `Follow_Up` (11.2; `4f481a5`).
12. `ptp-parse.cpp`, `parseDelayResponseMessage()`: a one-step `Pdelay_Resp` waited for a `Pdelay_Resp_Follow_Up` that never comes. It completes the exchange by itself (11.4.3; `4f481a5`).
13. `ptp-parse.cpp`, `parsePTPMessage()`; `l2ptp.cpp`, `readFrame()`; `l3ptp.cpp`, `drainSocket()`: `messageLength` was not read, and fields came out of the padding of a frame. A message ends where it says, and one longer than what arrived is dropped (13.3.2.4; `4f481a5`).
14. `ptp-base.cpp`, `bufferToCorrection()`: a negative `correctionField` was put together by overflowing a signed number. It is put together unsigned (13.3.2.7).
15. `ptp-base.cpp`, `readTimestamp()`: the 48 bits of the seconds overflowed 64 bits of nanoseconds. A time from 2^33 seconds on, the year 2242, is not measured with, and neither is one with 10^9 nanoseconds or more (5.3.3; `4f481a5`, `4f62839`).
16. `ptp-base.h`, `clampSeconds()`: the seconds of a time were cut to the 32 bits a `timespec` has on the board. They are held at the edge.
17. `l2ptp.cpp`, `readFrame()`; `l3ptp.cpp`, `drainSocket()`: a read that came back short, or a message with no receive timestamp, was measured with what the memory held. It is dropped (`4f481a5`).

### Choosing a master

18. `ptp-parse.cpp`, `parseAnnounceMessage()`; `ptp-bmca.h`, `isBetterMaster()`: `Announce` was never parsed, and every `Sync` on the segment moved the clock. The data set comparison chooses one master, and only that one is followed (9.3.4, 9.5.4).
19. `ptp-base.cpp`, `updatePortState()`: a port configured as master sent for ever. It stands aside, Passive, while a better master announces itself (9.2.5, 9.3.3).
20. `ptp-base.cpp`, `serviceAnnounceTimeout()`, `serviceSyncReceipt()`: a master that had gone was never missed. Three `Announce` intervals without one release the choice (9.2.6.11), and three `Sync` intervals without one end the lock.
21. `ptp-config.cpp`, `setMasterIdentity()`: PTP has no authentication, and naming the master is the only defence against an `Announce` that claims to be better. There was no way to.
22. `ptp-base.cpp`, `reset()`, `serviceAnnounceTimeout()`: a master sent from `begin()` on. It listens for three announce intervals first, or until a master is chosen (9.2.5, 9.2.6.11; `9bd2c71`).

### Messages sent

23. `ptp-send.cpp`, `delayResponseMessage()`: a `Delay_Resp` went out with no correction. It returns the one of the request (11.3.2).
24. `ptp-send.cpp`, `peerDelayResponseMessage()`: a `Pdelay_Req` got no answer. Every peer delay port answers, whatever its state (11.4).
25. `ptp-send.cpp`, `serviceTxTimestamps()`: waiting for a transmit timestamp held the loop, and without end when none came. It is collected later, from `update()`, with a limit, and only one message waits at a time.
26. `ptp-base.cpp`, `reset()`: `clockIdentity` was `FF FF` and the MAC address. It is the EUI-64 made from it.
27. `ptp-send.cpp`, `announceMessage()`, `initPTPMessage()`: the `Announce` carried fixed values. Its data set, flags and intervals can be set, and `logMessageInterval` follows Table 24 in every message.
28. `ptp-base.h`, `logAnnounceInterval`: an `Announce` every second by default. The default profile has one every two (Annex J.3; `56c0eca`).
29. `ptp-base.cpp`, `nanoTimeToTimespec()`: a time below zero went out with nanoseconds of four thousand million. They are always 0 to 999999999 (5.3.3).

### The path delay and the clock

30. `ptp-base.cpp`, `serviceSyncPair()`: a `Sync` corrected the clock only when a delay request had been answered. Every pair does, against the last delay measured (11.2).
31. `ptp-base.cpp`, `scheduleNextDelayRequest()`: a `Delay_Req` went out for every `Sync`. Requests are spread at random around the interval the master asks for (9.5.11.2).
32. `ptp-base.cpp`, `serviceDelayRequestPacing()`: a peer delay port asked only when a `Sync` had arrived. It asks on its own interval, master or slave (11.4).
33. `ptp-discipline.cpp`, `recordDelaySample()`, `filteredDelay()`: one exchange decided the delay. The smallest of the last eight does, since what a queue adds is never negative; a negative one is refused.
34. `ptp-discipline.cpp`, `recordDelaySample()`: a delay had no upper limit. One above a second is refused (`4f481a5`).
35. `ptp-servo.cpp`, `servoUpdate()`: two equal times gave a drift that is no number, and it went into the controller. That pair is skipped.
36. `ptp-servo.cpp`, `servoUpdate()`: the integral and the frequency terms grew without limit. Both are bounded by the largest correction the timer is given, 100 ppm.
37. `ptp-discipline.cpp`, `updatePPS()`: the reference input shared the times of the `Sync`, and a step of the clock was not applied to them. It has its own, moved with the clock, and holds the network off while it is there.
38. `ptp-discipline.cpp`, `updateController()`: a trace line divided by a correction of zero (`bd3beff`).
39. `ptp-base.cpp`, `begin()`, `end()`, `reset()`: `begin()` a second time did half of its work, and `reset()` set the clock to zero. The port starts whole, `end()` closes it, and the clock is zeroed once.

### The transports

40. `l2ptp.cpp`, `readFrame()`; `l3ptp.cpp`, `drainSocket()`: the sender decided how much went on the stack. The buffers have a fixed size and hold what the parser reads.
41. `l2ptp.cpp`, `sendPTPMessage()`: every message went to the peer delay address. Only peer delay messages do, except in 802.1AS (Annex F).
42. `l3ptp.cpp`, `sendPTPMessage()`: peer delay messages went to 224.0.1.129. They go to 224.0.0.107 (Annex D).
43. `l2ptp.cpp`, `readFrame()`: a frame with a VLAN tag was dropped, and one sent to this board alone was taken. The tag is skipped, and only the two PTP addresses count.
44. `l2ptp.cpp`, `l3ptp.cpp`, `initSockets()`, `updateSockets()`, `sendPTPMessage()`: a send, a join or an allocation that failed was not noticed, and one message was taken per call. The failures are counted, and up to four are taken.

## Corrected in what this copy added

### The choice of the master

45. `ptp-foreign-masters.cpp`, `qualifies()`: one `Announce` made a master, so one forged message took the clock. Two within four announce intervals do (9.3.2.4.4, 9.3.2.5; `9bd2c71`), and one that the network delivers twice is one (`32c2c29`).
46. `ptp-foreign-masters.cpp`, `best()`: only the chosen master was remembered. All of them are, each with its newest `Announce`, and when the best goes the next takes over at once (9.3.2.4, 9.3.2.5; `9bd2c71`).
47. `ptp-foreign-masters.cpp`, `makeRoom()`: with more masters than records, the one unheard for longest lost its own, which is always the one about to be heard again: none was ever chosen and all of them went on announcing. The worst data set goes, or the newcomer when it is worse still (`2985917`). Eight single `Announce` that named the longest interval still kept a real master out for 512 s: when room is needed, a master heard once is given up after four announce intervals of this port (`b60a7aa`).
48. `ptp-bmca.h`, `isBetterMaster()`: two paths to one grandmaster were compared by priority and quality, and the one with the older news won. The number of steps decides, then the port (9.3.4, Figures 27 and 28; `2f491a7`).
49. `ptp-foreign-masters.cpp`, `findBest()`: a path that still relayed the old quality of a grandmaster made the choice go round among three. The best path to each grandmaster is taken first, and then the best grandmaster (9.3.4; `9bd2c71`).
50. `ptp-foreign-masters.cpp`, `isCandidate()`: a master that moved to 255 steps or more was followed at its old data set until the timeout. It is left at once (9.3.2.5; `9bd2c71`).
51. `ptp-parse.cpp`, `parseAnnounceMessage()`: a master whose `Announce` names no usable interval was timed by that of the one before. It is timed by our own, which a domain has in common (7.7.2.2; `9bd2c71`).
52. `ptp-base.cpp`, `forgetParent()`: what was measured against one master stayed for the next: the difference between two clocks went into the rate as drift, the path delay was the old one, and the next `Delay_Req` waited as long as the old one had asked. All of it goes, and the rate of the clock stays (`9bd2c71`). The same when no master is chosen and the `Sync` of another port arrives (`parseSyncMessage()`, `32c2c29`), also after a silence (`serviceSyncReceipt()`, `b60a7aa`).
53. `ptp-parse.cpp`, `fromSelectedMaster()`: until the first `Announce`, a port told to follow one identity followed any `Sync`. It takes only that one (`9bd2c71`), and takes it also when another master had been chosen before (`startChoosingAgain()`, `32c2c29`). Setting or clearing the identity kept the lock on the clock followed until then; it is dropped (`b60a7aa`).
54. `ptp-parse.cpp`, `parsePTPMessage()`: a port heard its own `Pdelay_Req` and answered it. Whatever this clock has sent is ignored (9.3.2.5 names the `Announce`; `9bd2c71`).
55. `ptp-base.cpp`, `updatePortState()`: a port with `clockClass` 1 to 127 became a slave of a better clock. It is Passive and keeps its own time (9.3.3, Figure 26; `9bd2c71`).
56. `ptp-base.cpp`, `updatePortState()`: a port with `clockClass` 255 announced itself. That class can only be a slave (7.6.2.4; `9bd2c71`).
57. `ptp-parse.cpp`, `parsePTPMessage()`: a `Delay_Req` was answered whatever the port was doing. Only a port in the Master state answers.
58. `ptp-base.cpp`, `announceTimeoutMillis()`: every port that heard the same master stop took its place at the same moment. Both timeouts, that of the master and that of the first listening, have a random part of up to one interval (`67ddd95`).
59. `ptp-base.cpp`, `startChoosingAgain()`: after `reset()` the master of the segment went off the air for three announce intervals. It goes on; a port that had stood aside does listen, or it would take the segment beside the better one (`32c2c29`). Setting or clearing the identity to follow did put it on the air at once; it listens there too (`b60a7aa`).
60. `ptp-base.cpp`, `syncReceiptLost()`: a master chosen or lost ended the lock of a clock held by its own reference. That lock does not depend on the network (`f878910`).

### Messages and exchanges

61. `ptp-parse.cpp`, `ptp-config.cpp`: an interval was taken as it came, off the wire or from the sketch, and used to shift a number. Only -7 to 7 is.
62. `ptp-send.cpp`, `syncMessage()`: a `Sync` whose timestamp never came gave its sequence number to the next one. Every `Sync` sent uses one up (7.3.7).
63. `ptp-discipline.cpp`, `armTxTimestamp()`: a timestamp posted after its wait had ended was read as that of the next message. The register is emptied before it is armed.
64. `ptp-send.cpp`, `syncMessage()`: a flood of `Pdelay_Req` stopped the `Sync` of a master. The `Sync` goes first.
65. `ptp-send.cpp`, `delayRequestMessage()`; `ptp-discipline.cpp`, `updateDelay()`: the delay was worked out with whatever T1 and T2 were by the time the answer came. It uses those of its own request, and is drained before the next one goes out.
66. `ptp-send.cpp`, `delayRequestMessage()`: a request with no answer, or one given up, left one of its times to the next exchange, and the delay came out half an interval too long. A request starts with nothing of the one before (`4f481a5`).
67. `ptp-base.cpp`, `syncReceiptLost()`: losing the master gave up the peer delay exchange under way, which is with the neighbour and not with the master (11.4; `54b9758`).
68. `ptp-send.cpp`, `announceMessage()`: every `Announce` said its timescale was PTP, whatever the class. Classes 13, 14, 58 and 193 are of the ARB timescale (7.6.2.4, Table 5; `f52f033`).

### The clock

69. `ptp-base.cpp`, `serviceDelayRequestPacing()`; `ptp-discipline.cpp`, `stepClock()`: a step of the clock fell between the times of one delay measurement and half of it became path. The request goes out after the correction, and a step gives up the exchanges it cuts in two (`e97bc90`).
70. `ptp-discipline.cpp`, `stepClock()`: a step by the reference did not move the T2 of the last `Sync`, and the next one measured the step as drift. It moves the times of the `Sync` (`f3ed100`) and those of the reference, these with the interrupt held off: an edge that came during the step left the one before it unmoved (`b60a7aa`). The fine correction is not a step, and whoever asked for it adds it to its own time.
71. `ptp-base.cpp`, `serviceExternalReference()`: a reference that had gone counted as present again for three seconds after 49.7 days, when `millis()` comes round (`f52f033`).
72. `ptp-base.h`, `l2ptp.h`: the clock identity and the frame buffer began as whatever the memory held, and `getClockIdentity()` before `begin()` said so (`2771521`).

## Against ptp4l

`test/interop/run.py` runs this library against ptp4l of linuxptp 4.0. No difference between the two needed a correction here. What it does not cover: hardware timestamps; a one-step `Sync`, which ptp4l does not send with software timestamps; transparent clocks; and the multicast group of the peer delay messages, since ptp4l takes them on either. The host tests cover the last three on this side.

## The Ethernet driver

`libraries/QNEthernet` starts from [HedgeHawk's `ieee1588-2-fix`](https://github.com/HedgeHawk/QNEthernet/tree/ieee1588-2-fix), the branch upstream uses.

73. `lwip_t41.c`: `math.h` was not included and current GCC does not build it (`95d6e47`).
74. `QNEthernetUDP.h`: the destructor of a socket was not virtual, and deleting one through its base was undefined (`d598f03`).
75. `QNEthernetUDP.cpp`: the time to live and the DSCP of what a socket sends can be set. PTP over UDP is sent with a time to live of 1 here, and unmarked unless the sketch says otherwise (`8d95517`).
76. `lwip_t41.c`, `timestamp_from_ns()`: a frame that left just before the second and was attended to just after was stamped one second late, and its `Follow_Up` with it; so did a reading of the timer across the second (`64eedfd`).
77. `lwip_t41.c`: every frame sent threw away the timestamp waiting to be read, and a `Sync` was left with no `Follow_Up` (`5ee919e`).
78. `lwip_t41.c`, `timestamp_from_ns()`: a clock stepped back between a frame and the reading of its timestamp was taken for a second gone by (`70cd647`).
79. `lwip_t41.c`, `enet_ieee1588_write_timer()`: a second still waiting to be counted was added to the time just written, and the clock stayed one second ahead (`6123a3f`, `7ec4e69`).
80. `lwip_t41.c`: a transmit timestamp was read after its event had been cleared, when the manual no longer has it valid (`7ec4e69`).

# Differences from upstream

What this copy corrects in [IMS-AS-LUH/t41-ptp](https://github.com/IMS-AS-LUH/t41-ptp), one line each: the file, what was wrong, what is right, and why. Clauses are those of IEEE 1588-2008 unless another edition is named. The standard decides; no other implementation does.

Lines 1 to 40 come from the first audits. The commits of that time were joined into one, and the reason for each is the comment beside the code. Lines 41 and on have a commit of their own, or share one with others of the same topic.

## The first audits

### Messages taken in

1. `ptp-parse.cpp`: the length of the datagram was never looked at and the parsers read past the end of a short one. Each message type has a minimum length, checked before a field is read.
2. `ptp-parse.cpp`: `versionPTP`, `domainNumber` and `majorSdoId` were not compared. A message of another version, domain or profile is ignored (13.3.2.2, 13.3.2.5; `majorSdoId` is `transportSpecific` in the 2008 edition).
3. `ptp-parse.cpp`: a missing pair of parentheses let a port that is no slave take a `Delay_Resp`. Every branch asks for the role the message belongs to.
4. `ptp-parse.cpp`: a `Delay_Req` was answered whatever the port was doing. Only a port in the Master state answers.
5. `ptp-parse.cpp`: the messages of one delay mechanism were taken by a port configured for the other. The end-to-end and the peer delay exchanges exclude each other (11.3, 11.4).
6. `ptp-parse.cpp`: sequence number 0 was dropped, for the `Sync` and for its `Follow_Up`. It is a number like any other, and comes round every 65536 messages (7.3.7).
7. `ptp-parse.cpp`: a one-step `Sync` was ignored. Its `originTimestamp` is T1 (11.2).
8. `ptp-parse.cpp`: any `Delay_Resp` with this clock's identity set T4. It has to answer the request under way: its sequence number, and the whole `requestingPortIdentity`, port number included (11.3.2).
9. `ptp-parse.cpp`: a `Pdelay_Resp_Follow_Up` was taken from anybody. It has to come from the port that sent the `Pdelay_Resp` (11.4.3).
10. `ptp-parse.cpp`: the `correctionField` of the `Pdelay_Resp_Follow_Up` was ignored, and the time a transparent clock kept the answer counted as path (11.4.3).
11. `ptp-base.cpp`: a negative `correctionField`, and the 48 bits of the seconds, overflowed 64 bits. They are put together unsigned, bounded before the multiplication, and added without wrapping (5.3.3, 13.3.2.7).
12. `ptp-base.h`: the seconds of a time were cut to the 32 bits a `timespec` has on the board. They are held at the edge.
13. `ptp-parse.cpp`, `ptp-config.cpp`: an interval was taken as it came, off the wire or from the sketch, and used to shift a number. Only -7 to 7 is.

### Choosing a master

14. `ptp-parse.cpp`, `ptp-bmca.h`: `Announce` was never parsed, and every `Sync` on the segment moved the clock. The data set comparison chooses one master, and only that one is followed (9.3.4, 9.5.4).
15. `ptp-base.cpp`: a port configured as master sent for ever. It stands aside, Passive, while a better master announces itself (9.2.5, 9.3.3).
16. `ptp-base.cpp`: a master that had gone was never missed. Three `Announce` intervals without one release the choice (9.2.6.11), and three `Sync` intervals without one end the lock.
17. `ptp-config.cpp`: `setMasterIdentity()` is new. PTP has no authentication, and naming the master is the only defence against an `Announce` that claims to be better.

### Messages sent

18. `ptp-send.cpp`: a `Delay_Resp` and a `Pdelay_Resp` went out with no correction. They return the one of the request (11.3.2, 11.4.3).
19. `ptp-send.cpp`: a `Pdelay_Req` got no answer from a peer delay master. Every peer delay port answers, whatever its state (11.4).
20. `ptp-send.cpp`: waiting for a transmit timestamp held the loop up to a millisecond each time. It is collected later, from `update()`, and only one message waits at a time.
21. `ptp-send.cpp`: a `Sync` whose timestamp never came gave its sequence number to the next one. Every `Sync` sent uses one up (7.3.7).
22. `ptp-discipline.cpp`: a timestamp posted after its wait had ended was read as that of the next message. The register is emptied before it is armed.
23. `ptp-send.cpp`: a flood of `Pdelay_Req` stopped the `Sync` of a master. The `Sync` goes first.
24. `ptp-base.cpp`: `clockIdentity` was `FF FF` and the MAC address. It is the EUI-64 made from it (7.5.2.2.2).
25. `ptp-base.h`, `ptp-send.cpp`: the `Announce` carried fixed values. Its data set, flags and intervals can be set, and `logMessageInterval` follows Table 24 in every message.
26. `ptp-base.cpp`: a time below zero went out with nanoseconds of four thousand million. They are always 0 to 999999999 (5.3.3).

### The path delay and the clock

27. `ptp-base.cpp`: a `Sync` corrected the clock only when a delay request had been answered. Every pair does, against the last delay measured (11.2).
28. `ptp-base.cpp`: a `Delay_Req` went out for every `Sync`. Requests are spread at random around the interval the master asks for (9.5.11.2).
29. `ptp-base.cpp`: a peer delay port asked only when a `Sync` had arrived. It asks on its own interval, master or slave (11.4).
30. `ptp-base.cpp`, `ptp-discipline.cpp`: the delay was worked out with whatever T1 and T2 were by the time the answer came. It uses those of its own request, and is drained before the next one goes out.
31. `ptp-discipline.cpp`: one exchange decided the delay. The smallest of the last eight does, since what a queue adds is never negative; a negative one is refused.
32. `ptp-servo.cpp`: two equal times gave a drift that is no number, and it went into the controller. That pair is skipped.
33. `ptp-servo.cpp`: the integral and the frequency terms grew without limit. Both are bounded by the largest correction the timer is given, 100 ppm.
34. `ptp-discipline.cpp`: the reference input shared the times of the `Sync`, and a step of the clock was not applied to them. It has its own, moved with the clock, and holds the network off while it is there.
35. `ptp-base.cpp`: `begin()` a second time did half of its work, and `reset()` set the clock to zero. The port starts whole, `end()` closes it, and the clock is zeroed once.

### The transports

36. `l2ptp.cpp`, `l3ptp.cpp`: the sender decided how much went on the stack. The buffers have a fixed size and hold what the parser reads.
37. `l2ptp.cpp`: every message went to the peer delay address. Only peer delay messages do, except in 802.1AS (Annex F).
38. `l3ptp.cpp`: peer delay messages went to 224.0.1.129. They go to 224.0.0.107 (Annex D).
39. `l2ptp.cpp`: a frame with a VLAN tag was dropped, and one sent to this board alone was taken. The tag is skipped, and only the two PTP addresses count.
40. `l2ptp.cpp`, `l3ptp.cpp`: a send, a join or an allocation that failed was not noticed, and one message was taken per call. The failures are counted, and up to four are taken.

## Corrections with a commit

41. `ptp-base.h`, `l2ptp.h`: the clock identity and the frame buffer began as whatever the memory held, so an `Announce` before `begin()` sent any identity (`2771521`).
42. `ptp-base.h`: an `Announce` every second by default. The default profile has one every two (Annex J.3, `56c0eca`).
43. `ptp-discipline.cpp`: a trace line divided by a correction of zero (`bd3beff`).
44. `ptp-bmca.h`: two paths to one grandmaster were compared by priority and quality, and the one with the older news won. The number of steps decides, then the port (9.3.4, Figures 27 and 28; `2f491a7`).

### The choice of the master, by the whole of 9.3

45. `ptp-foreign-masters.h`: one `Announce` made a master, so one forged message took the clock. Two within four announce intervals do (9.3.2.4.4, 9.3.2.5).
46. `ptp-foreign-masters.h`: only the chosen master was remembered. All of them are, each with its newest `Announce`, and when the best goes the next takes over at once (9.3.2.4, 9.3.2.5).
47. `ptp-foreign-masters.h`: a path that still relayed the old quality of a grandmaster made the choice go round among three. The best path to each grandmaster is taken first, and then the best grandmaster (9.3.4).
48. `ptp-parse.cpp`: a master that moved to 255 steps or more was followed at its old data set until the timeout. It is left at once (9.3.2.5).
49. `ptp-parse.cpp`: a master whose `Announce` names no usable interval was timed by that of the one before. It is timed by our own, which a domain has in common (7.7.2.2).
50. `ptp-base.cpp`: what was measured against one master stayed for the next: the difference between two clocks went into the rate as drift, the path delay was the old one, and the next `Delay_Req` waited as long as the old one had asked. All of it goes, and the rate of the clock stays.
51. `ptp-parse.cpp`: with no master chosen, a `Follow_Up` was matched to a `Sync`, and a `Delay_Resp` to a request, by number alone. They come from the port that sent the `Sync` (7.3.7, 9.5.4, 11.3.2).
52. `ptp-parse.cpp`: a port heard its own `Pdelay_Req` and answered it. Whatever this clock has sent is ignored (9.3.2.5 names the `Announce`).
53. `ptp-parse.cpp`: until the first `Announce`, a port told to follow one identity followed any `Sync`. It takes only that one.
54. `ptp-base.cpp`: a port that may be master sent from `begin()` on. It listens for three announce intervals first, or until a master is chosen (9.2.5, 9.2.6.11).
55. `ptp-base.cpp`: a port with `clockClass` 1 to 127 became a slave of a better clock. It is Passive and keeps its own time (9.3.3, Figure 26).
56. `ptp-base.cpp`: a port with `clockClass` 255 announced itself. That class can only be a slave (7.6.2.4).

### Messages and exchanges

57. `ptp-parse.cpp`, `l2ptp.cpp`, `l3ptp.cpp`: `messageLength` was not read, and fields came out of the padding of a frame. A message ends where it says, and one longer than what arrived is dropped (13.3.2.4).
58. `ptp-parse.cpp`: nanoseconds of 10^9 or more were measured as the last of their second. The message is dropped (5.3.3).
59. `ptp-parse.cpp`: a time too large for 64 bits was held at the edge and measured, as a path of 146 years. From 2^33 seconds on, nothing is measured with it.
60. `ptp-parse.cpp`: the `correctionField` of a two-step `Sync` was ignored. It counts together with that of the `Follow_Up` (11.2).
61. `ptp-parse.cpp`: a one-step `Pdelay_Resp` waited for a `Pdelay_Resp_Follow_Up` that never comes. It completes the exchange by itself (11.4.3).
62. `ptp-send.cpp`: a request with no answer, or one given up, left one of its times to the next exchange, and the delay came out half an interval too long. A request starts with nothing of the one before.
63. `ptp-discipline.cpp`: a delay had no upper limit. One above a second is refused.
64. `l2ptp.cpp`, `l3ptp.cpp`: a read that came back short, or a message with no receive timestamp, was measured with what the memory held. It is dropped.
65. `ptp-base.cpp`, `ptp-discipline.cpp`: a step of the clock fell between the times of one delay measurement and half of it became path. The request goes out after the correction, and a step gives up the exchanges it cuts in two.
66. `ptp-send.cpp`: every `Announce` said its timescale was PTP. Classes 13, 14, 58 and 193 are of the ARB timescale (7.6.2.4, Table 5).
67. `ptp-base.cpp`: a reference that had gone counted as present again for three seconds after 49.7 days, when `millis()` comes round.

## The Ethernet driver

`libraries/QNEthernet` starts from [HedgeHawk's `ieee1588-2-fix`](https://github.com/HedgeHawk/QNEthernet/tree/ieee1588-2-fix), the branch upstream uses.

68. `lwip_t41.c`: `math.h` was not included and current GCC does not build it (`95d6e47`).
69. `QNEthernetUDP.h`: the destructor of a socket was not virtual, and deleting one through its base was undefined (`d598f03`).
70. `QNEthernetUDP.cpp`: the time to live and the DSCP of what a socket sends can be set. PTP over UDP is sent with a time to live of 1 here, and unmarked unless the sketch says otherwise (`8d95517`).
71. `lwip_t41.c`: a frame that left just before the second and was attended to just after was stamped one second late, and its `Follow_Up` with it; so did a reading of the timer across the second (`64eedfd`).
72. `lwip_t41.c`: every frame sent threw away the timestamp waiting to be read, and a `Sync` was left with no `Follow_Up` (`5ee919e`).
73. `lwip_t41.c`: a clock stepped back between a frame and the reading of its timestamp was taken for a second gone by (`70cd647`).
74. `lwip_t41.c`: a second still waiting to be counted was added to the time just written, and the clock stayed one second ahead (`6123a3f`, `7ec4e69`).
75. `lwip_t41.c`: a transmit timestamp was read after its event had been cleared, when the manual no longer has it valid (`7ec4e69`).

# Continuity notes

## State

**What this is.** An audited fork of `IMS-AS-LUH/t41-ptp`: IEEE 1588 for the Teensy 4.1 over
UDP multicast (`l3PTP`) or raw 802.3 frames (`l2PTP`). `CLAUDE.md` carries the architecture and
the commands; `.claude/rules/working-agreement.md` carries how work is delivered. Neither is
repeated here.

**History.** The corrections of the first audits are joined in one commit, `439aca2`, and those
since have a commit each or one per topic. For the first, the comment at the fix site is the only
record of why. [differences-from-upstream.md](differences-from-upstream.md) lists them all, with the
commit and the function of each.

**Verification.** `make -C test EXTRA_CXXFLAGS=-Werror`, and `scripts/gate.sh`, which adds the
analysers, the sanitizers and the parser fuzzer with `AES67_ANALYSE=1`. `make -C test board` builds
the example for the board through PlatformIO; run it locally on the Mac, never in a macOS CI job.

## Open

1. **The servo amplifies path delay variation at eight Sync a second.** Measured in a host
   loopback — master and slave in one process, the servo's own output fed back into a clock
   model — which has since been deleted along with the rest of that session's scratch work:
   with a clean path the error settled at 17 ns, but at 10 µs of one-way PDV the clock error was
   33 µs and at 50 µs it was 366 µs, while at one Sync a second the same jitter gave 3.2 µs and
   18 µs. `getLockCount()` never left zero above about 2 µs of PDV, because the lock window is
   100 ns. The feedforward drift term is a single unfiltered ratio of two consecutive Sync
   pairs, so its noise is PDV divided by the Sync interval, and the AES67 media profile
   raises the rate eightfold without touching `KP`, `KI` or `KF`. Not fixed: the candidates are
   scaling the gains with the interval, filtering the drift term, or requiring a persistent
   drift before entering frequency mode. Confirming any of it means writing the loopback again.
2. **One decision flips after ~49.7 days of silence**, when the 32-bit `millis()` wraps:
   `filteredDelay()` can take a sample that old as fresh if measuring resumes. A Delay_Req not
   due for 24.8 days is also taken as due later, up to as long again. Every other time comparison
   is a difference and survives the wrap; the reference input and the foreign masters are
   forgotten long before.
3. **Nothing has ever run on hardware.** No board execution, no PPS input, no measured
   synchronisation accuracy. The board build compiles and links; that is all it says. The
   library does synchronise with another implementation, ptp4l, on Linux with software
   timestamps: `test/interop/run.py`.

What the last reviews left for later is in [deferred-findings.md](deferred-findings.md).

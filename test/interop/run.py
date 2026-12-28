#!/usr/bin/env python3
"""This library against ptp4l (linuxptp), on Linux, without a board.

Each scenario has a segment of its own: network namespaces joined by veth pairs.
In them run this library's own code, built as a program (node.cpp), and the
distribution's ptp4l, a separate program that is not changed. Both have a clock
of their own over the system's, so nothing outside the namespaces moves and the
true error between the two is known apart from what either of them reports.

    sudo python3 test/interop/run.py              every scenario
    sudo python3 test/interop/run.py --broken     each again with the library
                                                  broken: every one has to fail
    sudo python3 test/interop/run.py --only NAME  one of them, both ways with
                                                  --broken

It needs root for the namespaces, g++ and the linuxptp package.
"""

import argparse
import concurrent.futures
import glob
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))

# What the timestamps can give. They are taken in software, in the kernel, on
# the way in and out of a veth pair. The path measured is of 2 to 7 us, and both
# slaves were 1 to 18 us from the truth with four scenarios running at a time,
# the noise of a shared processor. The bound leaves five times the worst of them.
# A fault of a millisecond, the scale of the time between the messages of an
# exchange, is far above it even when only half of it reaches the clock.
ERROR_BOUND_NS = 100_000

# The same with a path made longer by netem, which holds each message on a timer
# and lets it go late: the clocks were up to 1.2 ms apart. A path with the wrong sign puts
# the clocks 10 ms apart, and one that is not halved is measured as 10 ms.
LONG_PATH_MS = 5
LONG_PATH_BOUND_NS = 2_000_000

# The intervals of both programs, as logarithms of seconds: an Announce every
# 0.25 s, and a Sync and a delay request every 0.125 s.
LOG_ANNOUNCE = -2
LOG_SYNC = -3
LOG_DELAY = -3

# Seconds until the one that is left is followed. A timeout of three Announce
# intervals, a random part of up to one more and two Announces are 1.5 s, and the
# rest is for a busy machine. The library that never misses a master takes 75 s.
FAILOVER_S = 10


class Failed(Exception):
    """A check of a scenario did not hold."""


class TimedOut(Failed):
    """What was waited for did not come."""


class Died(Exception):
    """A program ended by itself. That is no answer to what was asked of it, and
    no negative control takes it for one."""


def check(holds, what):
    if not holds:
        raise Failed(what)


def eventually(seconds, what, test):
    """The value of test(), as soon as it has one."""
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        value = test()
        if value:
            return value
        time.sleep(0.05)
    raise TimedOut(f"not within {seconds} s: {what}")


# ------------------------------------------------------------------ building

def build_node(folder, change=None):
    """The library as a program, with one line of it changed or as it is."""
    source = os.path.join(folder, "src")
    shutil.copytree(os.path.join(ROOT, "src"), source)
    # The line that is changed may leave something unused.
    warnings = ["-Wall", "-Wextra", *(["-Werror"] if change is None else [])]
    if change is not None:
        name, old, new = change
        path = os.path.join(source, "ptp", name)
        with open(path, encoding="utf-8") as f:
            text = f.read()
        if text.count(old) != 1:
            raise ValueError(f"{name} has {text.count(old)} times, not once: {old}")
        with open(path, "w", encoding="utf-8") as f:
            f.write(text.replace(old, new))
    program = os.path.join(folder, "t41-node")
    # The Ethernet transport is the one part port/ has nothing for.
    files = [f for f in sorted(glob.glob(os.path.join(source, "ptp", "*.cpp")))
             if os.path.basename(f) != "l2ptp.cpp"]
    files += [os.path.join(HERE, "port", "port.cpp"), os.path.join(HERE, "node.cpp")]
    subprocess.run(
        ["g++", "-std=c++17", *warnings, "-O0", "-I", os.path.join(HERE, "port"),
         "-I", HERE, "-I", os.path.join(ROOT, "test", "stubs"), "-I", source, *files, "-o", program],
        check=True)
    return program


def build_clock(folder):
    library = os.path.join(folder, "vclock.so")
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O1", "-shared", "-fPIC",
                    os.path.join(HERE, "vclock.cpp"), "-o", library, "-ldl"], check=True)
    return library


# ------------------------------------------------------------------- running

def command(*words):
    done = subprocess.run(words, check=False, capture_output=True, text=True)
    if done.returncode != 0:
        raise RuntimeError(f"{' '.join(words)}: {done.stderr.strip()}")


class Lab:
    """A segment, and the programs on it. Everything it starts, it ends."""

    numbers = iter(range(1000))
    lock = threading.Lock()

    def __init__(self, node, clock, folder):
        self.node_program = node
        self.clock_library = clock
        self.folder = folder
        with Lab.lock:
            self.prefix = f"t41ip-{os.getpid()}-{next(Lab.numbers)}-"
        self.spaces = []
        self.programs = []
        self.ports = 0
        # Milliseconds added to what goes to each place, for those made later.
        self.path_ms = 0

    def __enter__(self):
        try:
            self.space("sw")
            command("ip", "-n", self.prefix + "sw", "link", "add", "br0", "type", "bridge",
                    "mcast_snooping", "0", "stp_state", "0", "forward_delay", "0")
            command("ip", "-n", self.prefix + "sw", "link", "set", "br0", "up")
        except BaseException:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        for program in self.programs:
            program.stop()
        for space in self.spaces:
            subprocess.run(["ip", "netns", "delete", space], check=False, capture_output=True)

    def space(self, name):
        command("ip", "netns", "add", self.prefix + name)
        self.spaces.append(self.prefix + name)

    def place(self, name):
        """A namespace on the segment, with eth0 in it. Its MAC address."""
        self.ports += 1
        n = self.ports
        mac = f"02:00:00:00:00:{n:02x}"
        switch, own = self.prefix + "sw", self.prefix + name
        self.space(name)
        command("ip", "-n", switch, "link", "add", f"p{n}", "type", "veth", "peer", "name", "eth0",
                "netns", own)
        command("ip", "-n", switch, "link", "set", f"p{n}", "master", "br0", "up")
        if self.path_ms:
            # On the side of the bridge: a departure is stamped as it leaves the
            # device, and a wait before that is none of the path.
            command("tc", "-n", switch, "qdisc", "add", "dev", f"p{n}", "root", "netem",
                    "delay", f"{self.path_ms}ms")
        command("ip", "-n", own, "link", "set", "eth0", "address", mac)
        command("ip", "-n", own, "address", "add", f"10.0.0.{n}/24", "dev", "eth0")
        command("ip", "-n", own, "link", "set", "lo", "up")
        command("ip", "-n", own, "link", "set", "eth0", "up")
        return mac

    def t41(self, name, **options):
        node = T41(self, name, self.place(name), options)
        self.programs.append(node)
        node.start()
        return node

    def ptp4l(self, name, crystal=0, **options):
        daemon = Ptp4l(self, name, self.place(name), crystal, options)
        self.programs.append(daemon)
        daemon.start()
        return daemon


class Program:
    def __init__(self, lab, name, mac):
        self.lab = lab
        self.name = name
        self.mac = mac
        self.identity = mac.replace(":", "")[:6] + "fffe" + mac.replace(":", "")[6:]
        self.process = None
        self.runs = 0
        self.log = None

    def launch(self, words, environment=None):
        self.runs += 1
        self.log = os.path.join(self.lab.folder, f"{self.name}-{self.runs}.log")
        with open(self.log, "w", encoding="utf-8") as out:
            self.process = subprocess.Popen(
                ["ip", "netns", "exec", self.lab.prefix + self.name,
                 "env", *(environment or []), *words],
                stdout=out, stderr=subprocess.STDOUT)

    def stop(self):
        if self.process is not None:
            self.process.terminate()
            try:
                self.process.wait(3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process = None

    def check_alive(self):
        if self.process is not None and self.process.poll() is not None:
            raise Died(f"{self.name} ended by itself with {self.process.returncode}")

    def lines(self):
        self.check_alive()
        with open(self.log, encoding="utf-8") as f:
            text = f.read()
        return text[:text.rfind("\n") + 1].splitlines()


class T41(Program):
    def __init__(self, lab, name, mac, options):
        super().__init__(lab, name, mac)
        self.options = {"logAnnounceInterval": LOG_ANNOUNCE, "logSyncInterval": LOG_SYNC,
                        "logMinDelayReqInterval": LOG_DELAY, **options}

    def start(self):
        self.launch([self.lab.node_program, "if=eth0", f"mac={self.mac}",
                     *(f"{k}={v}" for k, v in self.options.items())])

    def reports(self, kind=None):
        found = []
        for line in self.lines():
            first, *fields = line.split()
            if kind is None or first == kind:
                values = dict(f.split("=") for f in fields)
                found.append({k: int(v) if re.fullmatch(r"-?\d+", v) and k != "gm" else v
                              for k, v in values.items()})
        return found

    def now(self):
        reports = self.reports("state")
        return reports[-1] if reports else {}

    def master(self):
        """The grandmaster it follows, or None."""
        now = self.now()
        return now["gm"] if now.get("chosen") else None


class Ptp4l(Program):
    def __init__(self, lab, name, mac, crystal, options):
        super().__init__(lab, name, mac)
        self.crystal = crystal
        self.domain = options.get("domainNumber", 0)
        self.socket = os.path.join(lab.folder, f"{name}.sock")
        self.clock_log = os.path.join(lab.folder, f"{name}.clock")
        self.config = os.path.join(lab.folder, f"{name}.cfg")
        settings = {
            "time_stamping": "software", "network_transport": "UDPv4", "delay_mechanism": "E2E",
            "logAnnounceInterval": LOG_ANNOUNCE, "logSyncInterval": LOG_SYNC,
            "logMinDelayReqInterval": LOG_DELAY, "logMinPdelayReqInterval": LOG_DELAY,
            "summary_interval": LOG_SYNC, "tx_timestamp_timeout": 50,
            # Its clock starts near the time of day and may have to go far.
            "step_threshold": 0.0001,
            # The gains of node.cpp. Its own for software timestamps, ten and a
            # hundred times lower, look at the clock for 16 s before moving it.
            "pi_proportional_const": 1.0, "pi_integral_const": 0.1,
            "uds_address": self.socket, "uds_ro_address": self.socket + "-ro",
            **options}
        with open(self.config, "w", encoding="utf-8") as f:
            f.write("[global]\n" + "".join(f"{k} {v}\n" for k, v in settings.items()))

    def start(self):
        self.launch(["ptp4l", "-f", self.config, "-i", "eth0", "-m"],
                    [f"LD_PRELOAD={self.lab.clock_library}", f"VCLOCK_ERROR_PPB={self.crystal}",
                     f"VCLOCK_LOG={self.clock_log}"])

    def get(self, dataset):
        """A data set as pmc reads it. pmc waits a tenth of a second for the
        answer and gives up, so it is asked again."""
        def ask():
            self.check_alive()
            with tempfile.TemporaryDirectory(dir=self.lab.folder) as folder:
                answer = subprocess.run(
                    ["pmc", "-u", "-b", "0", "-d", str(self.domain), "-s", self.socket,
                     "-i", os.path.join(folder, "pmc"), f"GET {dataset}"],
                    capture_output=True, text=True, check=False, timeout=10).stdout
            pairs = [line.split() for line in answer.splitlines()[2:]]
            return dict(p for p in pairs if len(p) == 2)

        return eventually(5, f"{self.name} answers GET {dataset}", ask)

    def state(self):
        return self.get("PORT_DATA_SET").get("portState")

    def master(self):
        """The grandmaster it follows, or None."""
        if self.state() not in ("SLAVE", "UNCALIBRATED"):
            return None
        return self.get("PARENT_DATA_SET").get("grandmasterIdentity", "").replace(".", "")

    def clock_changes(self):
        """Each change of its clock: the system's time, what it showed then, and
        its rate in ppb from then on."""
        if not os.path.exists(self.clock_log):
            return []
        with open(self.clock_log, encoding="utf-8") as f:
            text = f.read()
        found = [line.split() for line in text[:text.rfind("\n") + 1].splitlines()]
        return [(int(reference), int(base), float(rate)) for reference, base, rate in found]


def shown_at(changes, system):
    """What a clock with these changes showed at a time of the system's, or None
    before the first of them."""
    before = [c for c in changes if c[0] <= system]
    if not before:
        return None
    reference, base, rate = before[-1]
    elapsed = system - reference
    return base + elapsed + round(elapsed * rate * 1e-9)


def errors_of(daemon, node, count, shift=0):
    """By how much the clock of the library is ahead of that of ptp4l, in its
    last reports. Those from before ptp4l had a clock say nothing."""
    changes = daemon.clock_changes()
    pairs = [(r["clock"], shown_at(changes, r["system"])) for r in node.reports("state")[-count:]]
    return [clock - shown + shift for clock, shown in pairs if shown is not None]


def settled(daemon, node, sign=1, shift=0, seconds=20, bound=ERROR_BOUND_NS):
    """Waits until two seconds of true errors are within the bound."""
    last = []

    def within():
        last[:] = errors_of(daemon, node, 20, shift)
        return len(last) == 20 and max(abs(e) for e in last) < bound

    try:
        eventually(seconds, "", within)
    except TimedOut:
        if len(last) < 20:
            raise RuntimeError(f"only {len(last)} errors of the clocks measured, not 20") from None
        worst = max(abs(e) for e in last)
        raise Failed(f"the clocks are {worst} ns apart, not {bound}") from None
    last = [sign * e for e in last]
    return (f"true error median {statistics.median(last) / 1000:+.1f} us, "
            f"worst {max(last, key=abs) / 1000:+.1f} us")


# ----------------------------------------------------------------- scenarios

def follows_ptp4l(lab, mechanism="E2E", path_ms=0):
    """ptp4l is the master and this library follows it."""
    p2p = mechanism == "P2P"
    lab.path_ms = path_ms
    master = lab.ptp4l("master", delay_mechanism=mechanism, priority1=90, priority2=91,
                       clockClass=52, clockAccuracy="0x23", offsetScaledLogVariance="0x1234")
    eventually(10, "ptp4l is MASTER", lambda: master.state() == "MASTER")
    slave = lab.t41("slave", role="slave", crystal=30000, p2p=int(p2p))

    first = eventually(5, "the library chooses a master",
                       lambda: [r for r in slave.reports("change") if r["chosen"]])[0]
    # IEEE 1588-2008 9.3.2.5: the second Announce, neither the first nor the third.
    check(first["heard"] == 2, f"chosen after {first['heard']} Announces, not 2")
    check(first["gm"] == master.identity, "another grandmaster")
    read = [first[k] for k in ("priority1", "clockClass", "clockAccuracy",
                               "offsetScaledLogVariance", "priority2", "steps")]
    check(read == [90, 52, 0x23, 0x1234, 91, 0], f"the data set read is {read}")

    if path_ms:
        # The lock asks for less than the noise of netem: it does not hold here.
        bound = LONG_PATH_BOUND_NS
        eventually(20, "a path measured", lambda: slave.now().get("delay"))
    else:
        bound = ERROR_BOUND_NS
        eventually(20, "locked", lambda: slave.now().get("lock", 0) >= 16)
    added = path_ms * 1_000_000
    try:
        # The first measurements may be of a message that was held up.
        eventually(5, "", lambda: max(0, added - bound) < slave.now()["delay"] < added + bound)
    except TimedOut:
        raise Failed(f"a path of {slave.now()['delay']} ns") from None
    result = settled(master, slave, bound=bound)
    now = slave.now()
    check(now["failures"] == 0, f"{now['failures']} sends failed")
    return f"{result}, path {now['delay'] / 1000:.1f} us, lock {now['lock']}"


def leads_ptp4l(lab, mechanism="E2E", clock_class=13):
    """This library is the master and ptp4l follows it."""
    p2p = mechanism == "P2P"
    # A thousand seconds ahead of the time of day, so that following it shows.
    master = lab.t41("master", role="master", p2p=int(p2p), crystal=-20000, ahead=1000,
                     priority1=80, priority2=81, clockClass=clock_class, clockAccuracy="0x21",
                     offsetScaledLogVariance="0x4321", timeSource="0x90")
    slave = lab.ptp4l("slave", crystal=10000, delay_mechanism=mechanism, slaveOnly=1)
    eventually(25, "ptp4l is SLAVE", lambda: slave.state() == "SLAVE")

    parent = slave.get("PARENT_DATA_SET")
    read = {k: parent.get(k) for k in
            ("grandmasterPriority1", "gm.ClockClass", "gm.ClockAccuracy",
             "gm.OffsetScaledLogVariance", "grandmasterPriority2")}
    check(list(read.values()) == ["80", str(clock_class), "0x21", "0x4321", "81"],
          f"the data set read is {read}")
    check(parent["grandmasterIdentity"].replace(".", "") == master.identity, "another grandmaster")
    check(slave.get("CURRENT_DATA_SET").get("stepsRemoved") == "1", "not one step away")
    times = slave.get("TIME_PROPERTIES_DATA_SET")
    # 7.6.2.4, Table 5: class 13 is of the ARB timescale and 248 of PTP's.
    arbitrary = clock_class == 13
    check([times.get("ptpTimescale"), times.get("currentUtcOffset"), times.get("timeSource")] ==
          ["0" if arbitrary else "1", "37", "0x90"], f"the time properties read are {times}")

    # With software timestamps ptp4l keeps UTC: from the PTP timescale it takes
    # the 37 s of the Announce off, and from an ARB one nothing.
    result = settled(slave, master, sign=-1, shift=0 if arbitrary else -37_000_000_000, seconds=25)

    def reports():
        """Two seconds of the offsets ptp4l reports, once they are within the bound."""
        found = [re.search(r"master offset\s+(-?\d+)", line) for line in slave.lines()]
        offsets = [int(m.group(1)) for m in found if m][-16:]
        return len(offsets) == 16 and max(abs(o) for o in offsets) < ERROR_BOUND_NS and offsets

    reported = eventually(10, "ptp4l reports offsets within the bound", reports)
    delay = float(slave.get("CURRENT_DATA_SET")["meanPathDelay"])
    if p2p:
        delay = float(slave.get("PORT_DATA_SET")["peerMeanPathDelay"])
    check(0 < delay < ERROR_BOUND_NS, f"ptp4l measures a path of {delay} ns")
    return (f"{result}, ptp4l reports median {statistics.median(reported) / 1000:+.1f} us, "
            f"path {delay / 1000:.1f} us")


def chooses_alike(lab, better, worse, better_is_t41, better_last=False):
    """Two masters, a slave of each kind: both slaves choose the same master."""
    def master(name, is_t41, wanted):
        if is_t41:
            return lab.t41(name, role="master", ahead=0, **wanted)
        return lab.ptp4l(name, **wanted)

    # The one started first has the lower identity.
    wanted = [("best", better_is_t41, better), ("other", not better_is_t41, worse)]
    if better_last:
        wanted.reverse()
    masters = {name: master(name, is_t41, dataset) for name, is_t41, dataset in wanted}
    best, other = masters["best"], masters["other"]
    slaves = [lab.t41("t41", role="slave"), lab.ptp4l("linux", slaveOnly=1)]

    def both_follow(who):
        return lambda: all(s.master() == who.identity for s in slaves)

    # A library that chooses wrongly may pass by the right one while the masters
    # start, and be found out at any of these: all of them name what it missed.
    eventually(10, "both slaves follow the better master", both_follow(best))
    if not better_is_t41:
        eventually(5, "the library stands aside for the better master",
                   lambda: other.now().get("state") == "PASSIVE")
    # And they stay: nothing the worse one says moves them.
    time.sleep(1)
    check(both_follow(best)(), "a slave has left the better master")

    best.stop()
    left = time.monotonic()
    eventually(FAILOVER_S, "both slaves follow the one that is left", both_follow(other))
    left = time.monotonic() - left

    best.start()
    back = time.monotonic()
    # ptp4l and this library listen for a timeout before they are master.
    eventually(10, "both slaves are back with the better master", both_follow(best))
    return f"left in {left:.1f} s, back in {time.monotonic() - back:.1f} s"


def another_domain(lab):
    """Masters of two other domains, and nobody of domain 0 follows them."""
    # The library's is the better one. Were the domain not looked at, it would
    # otherwise stand aside, at times before it had ever been master.
    foreign = [lab.ptp4l("linux5", domainNumber=5, priority1=2),
               lab.t41("t41six", role="master", domainNumber=6, priority1=1, ahead=0)]
    slaves = [lab.t41("t41", role="slave"), lab.ptp4l("linux", slaveOnly=1)]
    eventually(10, "both are masters of their domains",
               lambda: foreign[0].state() == "MASTER" and foreign[1].now().get("state") == "MASTER")
    before = eventually(5, "the library hears them", lambda: slaves[0].now().get("heard", 0))
    time.sleep(2)
    heard = slaves[0].now()["heard"] - before
    check(slaves[0].master() is None and not slaves[0].now()["sync"], "the library follows one")
    check(slaves[1].master() is None, "ptp4l follows one")
    check(heard >= 12, f"only {heard} Announces of the other domains arrived")

    # The same two slaves do follow a master of their own domain.
    own = lab.ptp4l("linux0")
    eventually(10, "both follow the master of domain 0",
               lambda: all(s.master() == own.identity for s in slaves))
    return f"{heard} Announces of other domains ignored"


# What is run, and what each is broken with: a file of the library, a line of it
# and what is put in its place. A scenario that still passes with its library
# broken sees nothing.
SCENARIOS = {
    "slave-e2e": (
        follows_ptp4l, {},
        [("one Announce is enough", ("ptp-foreign-masters.h",
          "bool qualified = false;", "bool qualified = true;"), "chosen after"),
         ("a millisecond in the offset", ("ptp-discipline.cpp",
          "currentOffset = (x.t2 - x.t1) - currentDelay +",
          "currentOffset = (x.t2 - x.t1) - currentDelay + 1000000 +"), "apart")]),
    "slave-p2p": (
        follows_ptp4l, {"mechanism": "P2P"},
        [("a Delay_Req in place of the Pdelay_Req", ("ptp-send.cpp", "type=2;", "type=1;"),
          "locked")]),
    # A path long enough for its sign and its half to show.
    "slave-e2e-path": (
        follows_ptp4l, {"path_ms": LONG_PATH_MS},
        [("the path added to the offset", ("ptp-discipline.cpp",
          "currentOffset = (x.t2 - x.t1) - currentDelay +",
          "currentOffset = (x.t2 - x.t1) + currentDelay +"), "apart"),
         ("the path there and back", ("ptp-discipline.cpp",
          "(((x.t4 - x.t1) - (x.t3 - x.t2)) / 2)",
          "((x.t4 - x.t1) - (x.t3 - x.t2))"), "a path of")]),
    "slave-p2p-path": (
        follows_ptp4l, {"mechanism": "P2P", "path_ms": LONG_PATH_MS},
        [("the path there and back", ("ptp-discipline.cpp",
          "(((x.t6 - x.t3) - (x.t5 - x.t4)) / 2)",
          "((x.t6 - x.t3) - (x.t5 - x.t4))"), "a path of")]),
    "master-e2e": (
        leads_ptp4l, {},
        [("clockAccuracy in priority2", ("ptp-send.cpp", "buf[52]=priority2;",
          "buf[52]=clockAccuracy;"), "data set read"),
         ("no Delay_Resp", ("ptp-send.cpp", "uint8_t type=9;", "uint8_t type=12;"), "SLAVE"),
         ("a millisecond in the Follow_Up", ("ptp-send.cpp",
          "timespecToBuffer(send_ts,buf);",
          "nanoTimeToTimespec(timespecToNanoTime(send_ts) + 1000000, "
          "const_cast<timespec &>(send_ts)); timespecToBuffer(send_ts,buf);"), "apart")]),
    "master-p2p": (
        leads_ptp4l, {"mechanism": "P2P", "clock_class": 248},
        [("no Pdelay_Resp_Follow_Up", ("ptp-send.cpp",
          "sendPTPMessage(followUp,size,true,true);", "(void)followUp;"), "SLAVE")]),
    "choice-priority1": (
        chooses_alike, {"better": {"priority1": 100, "clockClass": 248},
                        "worse": {"priority1": 110, "clockClass": 6}, "better_is_t41": False,
                        "better_last": True},
        [("priority1 the other way round", ("ptp-bmca.h",
          "return candidate.priority1 < current.priority1;",
          "return candidate.priority1 > current.priority1;"), "the better master"),
         ("a master is never missed", ("ptp-foreign-masters.h",
          "RECEIPT_TIMEOUT_INTERVALS = 3;", "RECEIPT_TIMEOUT_INTERVALS = 300;"),
          "the one that is left")]),
    "choice-class": (
        chooses_alike, {"better": {"clockClass": 13}, "worse": {"clockClass": 248},
                        "better_is_t41": True, "better_last": True},
        [("clockClass the other way round", ("ptp-bmca.h",
          "return candidate.clockClass < current.clockClass;",
          "return candidate.clockClass > current.clockClass;"), "the better master")]),
    "choice-identity": (
        chooses_alike, {"better": {}, "worse": {}, "better_is_t41": False},
        [("identity the other way round", ("ptp-bmca.h",
          "sizeof(candidate.grandmasterIdentity)) < 0;",
          "sizeof(candidate.grandmasterIdentity)) > 0;"), "the better master")]),
    "domain": (
        another_domain, {},
        [("the domain is not looked at", ("ptp-parse.cpp", "if (domainNumer != domainNumber)",
          "if (false)"), "the library follows one")]),
}


def run(name, node, clock, folder):
    """What a scenario said, how it ended and the seconds it took. It ended
    "well", "failed" when a check of its own did not hold, or in an "error" when
    anything else went wrong."""
    scenario, options, _ = SCENARIOS[name]
    os.makedirs(folder)
    begun = time.monotonic()
    try:
        with Lab(node, clock, folder) as lab:
            try:
                said, ended = scenario(lab, **options), "well"
            finally:
                # Whatever the scenario says, it says nothing with one of its
                # programs dead: Died takes the place of what was raised.
                for program in lab.programs:
                    program.check_alive()
    except Failed as reason:
        said, ended = str(reason), "failed"
    except Exception as reason:  # pylint: disable=broad-except
        said, ended = f"{type(reason).__name__}: {reason}", "error"
    return said, ended, time.monotonic() - begun


def last_lines(folder):
    """The end of what each program of a scenario wrote."""
    text = ""
    for path in sorted(glob.glob(os.path.join(folder, "*.log"))):
        with open(path, encoding="utf-8", errors="replace") as f:
            text += "".join(f"\n       {os.path.basename(path)}: {line.rstrip()}"
                            for line in f.readlines()[-4:])
    return text


def main():
    options = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    options.add_argument("--broken", action="store_true", help="run the negative controls too")
    options.add_argument("--only", choices=SCENARIOS, action="append")
    options.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2),
                         help="scenarios at a time, half of the processors by default")
    options.add_argument("--keep", metavar="FOLDER",
                         help="where to leave the logs, a new folder or an empty one")
    options = options.parse_args()
    if os.geteuid() != 0:
        sys.exit("needs root, for the network namespaces")
    if options.keep and os.path.exists(options.keep) and os.listdir(options.keep):
        sys.exit(f"{options.keep} is not empty")

    work = options.keep or tempfile.mkdtemp(prefix="t41ip-")
    names = options.only or list(SCENARIOS)
    wrong = 0
    try:
        with concurrent.futures.ThreadPoolExecutor(options.jobs) as pool:
            os.makedirs(os.path.join(work, "library"))
            clock = build_clock(work)
            node = build_node(os.path.join(work, "library"))

            def as_it_is(name):
                folder = os.path.join(work, name)
                said, ended, took = run(name, node, clock, folder)
                right = ended == "well"
                return right, (f"{'ok  ' if right else 'FAIL'} {name:17} {took:5.1f} s  {said}"
                               f"{'' if right else last_lines(folder)}")

            def broken(name, n, what, change, expected):
                folder = os.path.join(work, f"{name}-broken{n}")
                os.makedirs(folder)
                logs = os.path.join(folder, "run")
                said, ended, took = run(name, build_node(folder, change), clock, logs)
                right = ended == "failed" and expected in said
                return right, (f"{'ok  ' if right else 'FAIL'} {name:17} {took:5.1f} s  "
                               f"broken, {what}: "
                               f"{'nothing was noticed' if ended == 'well' else said}"
                               f"{'' if right else last_lines(logs)}")

            work_list = {pool.submit(as_it_is, n): n for n in names}
            if options.broken:
                work_list |= {pool.submit(broken, n, i, *b): f"{n} broken, {b[0]}" for n in names
                              for i, b in enumerate(SCENARIOS[n][2])}
            for done in concurrent.futures.as_completed(work_list):
                try:
                    right, line = done.result()
                except Exception as reason:  # pylint: disable=broad-except
                    right, line = False, f"FAIL {work_list[done]}: {type(reason).__name__}: {reason}"
                wrong += not right
                print(line, flush=True)
    finally:
        if options.keep is None:
            shutil.rmtree(work, ignore_errors=True)
    print(f"{len(work_list)} runs, {wrong} wrong")
    return 1 if wrong else 0


if __name__ == "__main__":
    sys.exit(main())

// lwip_t41.c, unmodified, with the hardware it talks to.
//
// Included and not linked, so that a test can start from a given second
// without going through the start-up of the PHY and the PLL. Its folder is a
// system one to the compiler: the warnings asked for here are not for it.

#include <lwip_t41.c>

#include "lwip_t41_host.h"

#define SECOND_NS 1000000000LL

// A reserved bit of EIR. It is set in what the driver reads and never in what
// it writes, which is how a write is told from a read.
#define EIR_NOT_WRITTEN 1U

// The same for ATVR, which holds less than a second: what it shows when there
// is no capture to read.
#define ATVR_NOT_WRITTEN 0xffffffffU

volatile uint32_t hostUnused;

static int64_t now;
static int64_t timerAhead;  // what writing the timer has moved it by
static int64_t landingNs;
static bool landingIgnores;
static int64_t eventLagNs;
static bool landing;  // a write on its way to the timer
static uint32_t landingValue;
static int64_t landsAt;
static int64_t eventsAt[4];  // wraps whose event is still to come
static int eventCount;
static uint32_t frameStamp;
static volatile uint32_t atstmpCell;
static int64_t accessCost;
static uint32_t pendingEvents;
static uint32_t captured;
static volatile uint32_t eirCell = EIR_NOT_WRITTEN;
static volatile uint32_t atcrCell;
static volatile uint32_t atvrCell = ATVR_NOT_WRITTEN;
static uint32_t atvrShown = ATVR_NOT_WRITTEN;
static int nextToLeave;

static uint32_t timerNs(void) {
  return (uint32_t)((now + timerAhead) % SECOND_NS);
}

// Carries out what the driver has written since the last access.
static void settle(void) {
  if ((eirCell & EIR_NOT_WRITTEN) == 0) {
    pendingEvents &= ~eirCell;
    eirCell = EIR_NOT_WRITTEN;
  }
  if (atvrCell != atvrShown && !(landing && landingIgnores)) {
    landing = true;
    landingValue = atvrCell;
    landsAt = now + landingNs;
  }
  atvrCell = atvrShown = ATVR_NOT_WRITTEN;
}

static void runTimer(int64_t ns) {
  const int64_t toWrap = SECOND_NS - timerNs();
  if (ns >= toWrap) {
    if (eventCount == 4) {
      abort();
    }
    eventsAt[eventCount++] = now + toWrap + eventLagNs;
  }
  now += ns;
}

void hostAdvance(int64_t ns) {
  settle();
  const int64_t end = now + ns;
  if (landing && landsAt <= end) {
    // The nanoseconds change and no event comes of it
    runTimer(landsAt - now);
    timerAhead += (int64_t)landingValue - timerNs();
    landing = false;
  }
  runTimer(end - now);
  int waiting = 0;
  for (int i = 0; i < eventCount; i++) {
    if (eventsAt[i] <= now) {
      pendingEvents |= ENET_EIR_TS_TIMER;
    } else {
      eventsAt[waiting++] = eventsAt[i];
    }
  }
  eventCount = waiting;
}

void hostTimerIs(int64_t landing_, bool ignores, int64_t eventLag) {
  landingNs = landing_;
  landingIgnores = ignores;
  eventLagNs = eventLag;
}

volatile uint32_t *hostEir(void) {
  hostAdvance(accessCost);
  eirCell = pendingEvents | EIR_NOT_WRITTEN;
  return &eirCell;
}

volatile uint32_t *hostAtcr(void) {
  hostAdvance(accessCost);
  if ((atcrCell & ENET_ATCR_CAPTURE) != 0) {
    captured = timerNs();
  }
  atcrCell &= ~(ENET_ATCR_CAPTURE | ENET_ATCR_RESTART);
  return &atcrCell;
}

volatile uint32_t *hostAtvr(void) {
  hostAdvance(accessCost);
  // One capture, one reading: after it, any access is a write
  atvrCell = atvrShown = captured;
  captured = ATVR_NOT_WRITTEN;
  return &atvrCell;
}

volatile uint32_t *hostAtstmp(void) {
  hostAdvance(accessCost);
  // The manual has it valid only while the event is set
  atstmpCell = (pendingEvents & ENET_EIR_TS_AVAIL) != 0 ? frameStamp : 0;
  return &atstmpCell;
}

void hostReset(int64_t nowNs, int64_t accessNs) {
  now = nowNs;
  hostTimerIs(0, false, 0);
  landing = false;
  eventCount = 0;
  timerAhead = 0;
  accessCost = accessNs;
  pendingEvents = 0;
  captured = ATVR_NOT_WRITTEN;
  eirCell = EIR_NOT_WRITTEN;
  atvrCell = atvrShown = ATVR_NOT_WRITTEN;
  ieee1588Seconds = (uint32_t)(nowNs / SECOND_NS);
  doTimestampNext = false;
  hasTxTimestamp = false;

  memset(tx_ring, 0, sizeof(tx_ring));
  for (int i = 0; i < TX_SIZE; i++) {
    tx_ring[i].buffer = &txbufs[i * BUF_SIZE];
  }
  tx_ring[TX_SIZE - 1].status = kEnetTxBdWrap;
  p_txbd = &tx_ring[0];
  nextToLeave = 0;
  isInitialized = true;
}

int64_t hostNow(void) {
  return now;
}

void hostQueueFrame(bool timestamped) {
  static const uint8_t frame[60];
  if (timestamped) {
    enet_ieee1588_timestamp_next_frame();
  }
  enet_output_frame(frame, sizeof(frame));
}

void hostFrameLeaves(void) {
  enetbufferdesc_t *bd = &tx_ring[nextToLeave];
  nextToLeave = (nextToLeave + 1) % TX_SIZE;
  bd->status &= (uint16_t)~kEnetTxBdReady;
  if ((bd->extend1 & kEnetTxBdTimestamp) != 0) {
    hostAdvance(0);
    frameStamp = timerNs();
    pendingEvents |= ENET_EIR_TS_AVAIL;
  }
}

// The one frame the receive path needs a buffer for.
static struct pbuf received;

struct pbuf *pbuf_alloc(pbuf_layer layer, u16_t length, pbuf_type type) {
  memset(&received, 0, sizeof(received));
  received.tot_len = length;
  return &received;
}

err_t pbuf_take(struct pbuf *buf, const void *data, u16_t len) {
  return ERR_OK;
}

void hostFrameArrives(void) {
  hostAdvance(0);
  rx_ring[0].status = kEnetRxBdLast;
  rx_ring[0].length = 60;
  rx_ring[0].timestamp = timerNs();
}

void hostInterrupt(void) {
  enet_isr();
}

static int64_t toNs(const struct timespec *t) {
  return (int64_t)t->tv_sec * SECOND_NS + t->tv_nsec;
}

int64_t hostReceive(void) {
  return toNs(&t41_low_level_input(&rx_ring[0])->timestamp);
}

int64_t hostWriteTimer(int64_t ns) {
  const struct timespec t = {ns / SECOND_NS, ns % SECOND_NS};
  enet_ieee1588_write_timer(&t);
  settle();
  return landsAt;
}

void hostOffsetTimer(int64_t ns) {
  enet_ieee1588_offset_timer(ns);
}

int64_t hostReadTimer(void) {
  struct timespec t = {0, 0};
  enet_ieee1588_read_timer(&t);
  return toNs(&t);
}

int64_t hostTakeTimestamp(void) {
  struct timespec t = {0, 0};
  return enet_ieee1588_read_and_clear_tx_timestamp(&t) ? toNs(&t) : -1;
}

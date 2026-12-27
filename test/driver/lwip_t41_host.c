// lwip_t41.c, unmodified, with the hardware it talks to.
//
// Included and not linked, so that a test can start from a given second
// without going through the start-up of the PHY and the PLL.

#include "../../libraries/QNEthernet/src/lwip_t41.c"

#include "lwip_t41_host.h"

#define SECOND_NS 1000000000LL

// A reserved bit of EIR. It is set in what the driver reads and never in what
// it writes, which is how a write is told from a read.
#define EIR_NOT_WRITTEN 1U

volatile uint32_t hostAtstmp;
volatile uint32_t hostUnused;

static int64_t now;
static int64_t accessCost;
static uint32_t pendingEvents;
static volatile uint32_t eirCell = EIR_NOT_WRITTEN;
static volatile uint32_t atcrCell;
static volatile uint32_t atvrCell;
static int nextToLeave;

static void settleEir(void) {
  if ((eirCell & EIR_NOT_WRITTEN) == 0) {
    pendingEvents &= ~eirCell;
    eirCell = EIR_NOT_WRITTEN;
  }
}

void hostAdvance(int64_t ns) {
  settleEir();
  if ((now + ns) / SECOND_NS != now / SECOND_NS) {
    pendingEvents |= ENET_EIR_TS_TIMER;
  }
  now += ns;
}

volatile uint32_t *hostEir(void) {
  hostAdvance(accessCost);
  eirCell = pendingEvents | EIR_NOT_WRITTEN;
  return &eirCell;
}

volatile uint32_t *hostAtcr(void) {
  hostAdvance(accessCost);
  if ((atcrCell & ENET_ATCR_CAPTURE) != 0) {
    atvrCell = (uint32_t)(now % SECOND_NS);
  }
  atcrCell &= ~(ENET_ATCR_CAPTURE | ENET_ATCR_RESTART);
  return &atcrCell;
}

volatile uint32_t *hostAtvr(void) {
  hostAdvance(accessCost);
  return &atvrCell;
}

void hostReset(int64_t nowNs, int64_t accessNs) {
  now = nowNs;
  accessCost = accessNs;
  pendingEvents = 0;
  eirCell = EIR_NOT_WRITTEN;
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
    settleEir();
    hostAtstmp = (uint32_t)(now % SECOND_NS);
    pendingEvents |= ENET_EIR_TS_AVAIL;
  }
}

void hostInterrupt(void) {
  enet_isr();
}

static int64_t toNs(const struct timespec *t) {
  return (int64_t)t->tv_sec * SECOND_NS + t->tv_nsec;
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

#pragma once

// The parts of QNEthernet the UDP transport calls, on Linux: real sockets, the
// kernel's software timestamps, and a SimClock where the board has its 1588
// timer. ../../stubs has the other half, Arduino.h and TimeLib.h.

#include <cstddef>
#include <cstdint>
#include <ctime>
#include <string>
#include <vector>

#include "Arduino.h"
#include "sim_clock.h"

namespace port
{

// Set before begin().
extern std::string interfaceName;
extern uint8_t mac[6];

extern SimClock timer;

// How many Announce messages have arrived.
extern unsigned announcesHeard;

// Waits until something arrives, up to the time given.
void waitForInput(int milliseconds);

}  // namespace port

namespace qindesign
{
namespace network
{

class EthernetClass
{
public:
    void macAddress(uint8_t *mac);
};

class EthernetIEEE1588Class
{
public:
    bool writeTimer(const timespec &tm) const;
    void timestampNextFrame() const;
    bool readAndClearTxTimestamp(timespec &tm) const;
    bool adjustFreq(double nsps) const;
    bool offsetTimer(int64_t ns) const;
};

class EthernetUDP
{
public:
    uint8_t beginMulticast(IPAddress ip, uint16_t port, bool reuse);
    void setMulticastTTL(uint8_t ttl);
    void setOutgoingDiffServ(uint8_t dscp);
    void stop();
    int parsePacket();
    int read(unsigned char *buf, size_t len);
    bool timestamp(timespec &tm) const;
    bool send(const IPAddress &ip, uint16_t port, const uint8_t *data, size_t len);

private:
    void applyOptions();

    int fd = -1;
    uint8_t ttl = 1;
    uint8_t dscp = 0;
    std::vector<uint8_t> packet;
    int64_t receivedAt = 0;  // system time, 0 for none
    bool announceTaken = false;
};

extern EthernetClass Ethernet;
extern EthernetIEEE1588Class EthernetIEEE1588;

}  // namespace network
}  // namespace qindesign

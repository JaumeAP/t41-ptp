#include "QNEthernet.h"
#include "TimeLib.h"

#include <arpa/inet.h>
#include <linux/errqueue.h>
#include <linux/net_tstamp.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <random>

SerialStub Serial;
int SerialStub::printf(const char *, ...) { return 0; }
uint32_t ENET_ATINC = 0;
uint32_t ENET_ATPER = 0;
uint32_t ENET_ATCOR = 0;

void breakTime(time_t, tmElements_t &tm) { tm = tmElements_t{}; }

unsigned long millis()
{
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    // 32 bits, as on the board.
    return static_cast<uint32_t>(int64_t{t.tv_sec} * 1000 + t.tv_nsec / 1000000);
}

uint32_t random(uint32_t howbig)
{
    static std::mt19937 generator{std::random_device{}()};
    return howbig == 0 ? 0 : static_cast<uint32_t>(generator() % howbig);
}

// Each program starts from a number of the system's already.
void randomSeed(uint32_t) {}

namespace port
{

std::string interfaceName;
uint8_t mac[6] = {0};
double crystalPpb = 0;
SimClock timer;
unsigned announcesHeard = 0;

static std::vector<int> sockets;
static bool stampNext = false;
static int stampedSocket = -1;  // where the timestamp asked for will come

void waitForInput(int milliseconds)
{
    std::vector<pollfd> fds;
    for (const int fd : sockets)
    {
        fds.push_back({fd, POLLIN, 0});
    }
    poll(fds.data(), fds.size(), milliseconds);
}

static int64_t stampIn(msghdr &msg)
{
    for (cmsghdr *c = CMSG_FIRSTHDR(&msg); c != nullptr; c = CMSG_NXTHDR(&msg, c))
    {
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPING)
        {
            scm_timestamping stamps;
            memcpy(&stamps, CMSG_DATA(c), sizeof(stamps));
            return int64_t{stamps.ts[0].tv_sec} * 1000000000 + stamps.ts[0].tv_nsec;
        }
    }
    return 0;
}

// One datagram, or one timestamp from the error queue. Its length, or -1.
static ssize_t receive(int fd, void *buf, size_t size, int flags, int64_t &stamp)
{
    iovec iov = {buf, size};
    alignas(cmsghdr) char control[512];
    msghdr msg = {};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = control;
    msg.msg_controllen = sizeof(control);
    const ssize_t n = recvmsg(fd, &msg, flags | MSG_DONTWAIT);
    stamp = n < 0 ? 0 : stampIn(msg);
    return n;
}

static timespec shownAt(int64_t system)
{
    const int64_t shown = timer.at(system);
    timespec t;
    t.tv_sec = shown / 1000000000;
    t.tv_nsec = shown % 1000000000;
    return t;
}

}  // namespace port

namespace qindesign
{
namespace network
{

EthernetClass Ethernet;
EthernetIEEE1588Class EthernetIEEE1588;

void EthernetClass::macAddress(uint8_t *mac)
{
    std::copy(port::mac, port::mac + 6, mac);
}

bool EthernetIEEE1588Class::writeTimer(const timespec &tm) const
{
    port::timer.set(int64_t{tm.tv_sec} * 1000000000 + tm.tv_nsec);
    return true;
}

bool EthernetIEEE1588Class::adjustFreq(double nsps) const
{
    port::timer.setRate(port::crystalPpb + nsps);
    return true;
}

bool EthernetIEEE1588Class::offsetTimer(int64_t ns) const
{
    port::timer.step(ns);
    return true;
}

void EthernetIEEE1588Class::timestampNextFrame() const
{
    port::stampNext = true;
}

bool EthernetIEEE1588Class::readAndClearTxTimestamp(timespec &tm) const
{
    if (port::stampedSocket < 0)
    {
        return false;
    }
    uint8_t unused[256];
    int64_t stamp = 0;
    if (port::receive(port::stampedSocket, unused, sizeof(unused), MSG_ERRQUEUE, stamp) < 0 ||
        stamp == 0)
    {
        return false;
    }
    port::stampedSocket = -1;
    tm = port::shownAt(stamp);
    return true;
}

uint8_t EthernetUDP::beginMulticast(IPAddress ip, uint16_t port, bool)
{
    fd = socket(AF_INET, SOCK_DGRAM, 0);
    const int on = 1;
    const int off = 0;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    setsockopt(fd, IPPROTO_IP, IP_MULTICAST_LOOP, &off, sizeof(off));
    setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, port::interfaceName.c_str(),
               static_cast<socklen_t>(port::interfaceName.size()));
    // Every arrival is stamped. A departure only when it is asked for.
    const int stamps = SOF_TIMESTAMPING_RX_SOFTWARE | SOF_TIMESTAMPING_SOFTWARE |
                       SOF_TIMESTAMPING_OPT_TSONLY;
    setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPING, &stamps, sizeof(stamps));

    ip_mreqn group = {};
    const uint8_t octets[4] = {ip[0], ip[1], ip[2], ip[3]};
    memcpy(&group.imr_multiaddr, octets, 4);
    group.imr_ifindex = static_cast<int>(if_nametoindex(port::interfaceName.c_str()));
    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    // The group and not any address: each of the two groups has its socket.
    address.sin_addr = group.imr_multiaddr;
    applyOptions();
    if (bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0 ||
        setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &group, sizeof(group)) != 0 ||
        setsockopt(fd, IPPROTO_IP, IP_MULTICAST_IF, &group, sizeof(group)) != 0)
    {
        perror("beginMulticast");
        return 0;
    }
    port::sockets.push_back(fd);
    return 1;
}

void EthernetUDP::applyOptions()
{
    const int hops = ttl;
    const int tos = dscp << 2;
    if (fd >= 0)
    {
        setsockopt(fd, IPPROTO_IP, IP_MULTICAST_TTL, &hops, sizeof(hops));
        setsockopt(fd, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
    }
}

void EthernetUDP::setMulticastTTL(uint8_t value)
{
    ttl = value;
    applyOptions();
}

void EthernetUDP::setOutgoingDiffServ(uint8_t value)
{
    dscp = value;
    applyOptions();
}

void EthernetUDP::stop()
{
    port::sockets.erase(std::remove(port::sockets.begin(), port::sockets.end(), fd),
                        port::sockets.end());
    close(fd);
    fd = -1;
}

int EthernetUDP::parsePacket()
{
    packet.resize(2048);
    const ssize_t n = port::receive(fd, packet.data(), packet.size(), 0, receivedAt);
    packet.resize(n > 0 ? static_cast<size_t>(n) : 0);
    if (!packet.empty() && (packet[0] & 0x0f) == 11)
    {
        port::announcesHeard++;
    }
    return static_cast<int>(packet.size());
}

int EthernetUDP::read(unsigned char *buf, size_t len)
{
    const size_t n = std::min(len, packet.size());
    std::copy(packet.begin(), packet.begin() + static_cast<std::ptrdiff_t>(n), buf);
    return static_cast<int>(n);
}

bool EthernetUDP::timestamp(timespec &tm) const
{
    if (receivedAt == 0)
    {
        return false;
    }
    tm = port::shownAt(receivedAt);
    return true;
}

bool EthernetUDP::send(const IPAddress &ip, uint16_t port, const uint8_t *data, size_t len)
{
    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    const uint8_t octets[4] = {ip[0], ip[1], ip[2], ip[3]};
    memcpy(&address.sin_addr, octets, 4);

    iovec iov = {const_cast<uint8_t *>(data), len};
    msghdr msg = {};
    msg.msg_name = &address;
    msg.msg_namelen = sizeof(address);
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    alignas(cmsghdr) char control[CMSG_SPACE(sizeof(uint32_t))] = {0};
    if (port::stampNext)
    {
        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);
        cmsghdr *c = CMSG_FIRSTHDR(&msg);
        c->cmsg_level = SOL_SOCKET;
        c->cmsg_type = SO_TIMESTAMPING;
        c->cmsg_len = CMSG_LEN(sizeof(uint32_t));
        const uint32_t flags = SOF_TIMESTAMPING_TX_SOFTWARE;
        memcpy(CMSG_DATA(c), &flags, sizeof(flags));
        port::stampNext = false;
        port::stampedSocket = fd;
    }
    return sendmsg(fd, &msg, 0) == static_cast<ssize_t>(len);
}

}  // namespace network
}  // namespace qindesign

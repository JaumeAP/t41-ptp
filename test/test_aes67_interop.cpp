// This library as a grandmaster, against the traffic the AES67 macOS driver's
// PTP slave actually sends.
//
// The other direction is covered in that driver's tree
// (Tests/TestPTPT41Interop.cpp, replaying fixtures/t41-master.txt). This is
// the return path: fixtures/aes67-delayreq.txt holds Delay_Req messages
// captured off the wire while aes67ptpd followed this library's grandmaster
// traffic, and the checks below are that a master here answers them the way
// that slave needs -- the sequence ID it asked with, its own port identity
// back, and the receive time in the field it reads.
//
// Captured rather than constructed: a hand-written Delay_Req would only prove
// this library agrees with whoever wrote it.

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "ptp/ptp-base.h"
#include "ptp_messages.h"
#include "stubs/stub_state.h"
#include "test_harness.h"

namespace {

struct CapturedMessage
{
    std::string name;
    std::vector<uint8_t> bytes;
};

class InteropMaster : public PTPBase
{
public:
    InteropMaster() : PTPBase(true, false, false) {}

    using PTPBase::parsePTPMessage;

    std::vector<std::vector<uint8_t>> sent;

    void feed(const std::vector<uint8_t> &message, NanoTime receivedAt)
    {
        timespec ts;
        nanoTimeToTimespec(receivedAt, ts);
        parsePTPMessage(message.data(), (int)message.size(), ts);
    }

private:
    void initSockets() override {}
    void closeSockets() override {}
    void updateSockets() override {}
    void sendPTPMessage(const uint8_t *buf, int size, bool, bool) override
    {
        sent.push_back(std::vector<uint8_t>(buf, buf + size));
    }
};

std::vector<CapturedMessage> readFixture(const char *path)
{
    std::vector<CapturedMessage> messages;
    std::ifstream file(path);
    if (!file.is_open())
    {
        std::printf("FAIL: fixture not found: %s\n", path);
        return messages;
    }

    std::string line;
    while (std::getline(file, line))
    {
        if (line.empty() || line[0] == '#')
        {
            continue;
        }
        std::istringstream fields(line);
        std::string name, socketName, hex;
        fields >> name >> socketName >> hex;
        if (hex.empty())
        {
            continue;
        }
        CapturedMessage message;
        message.name = name;
        for (size_t i = 0; i + 1 < hex.size(); i += 2)
        {
            message.bytes.push_back((uint8_t)std::stoul(hex.substr(i, 2), nullptr, 16));
        }
        messages.push_back(message);
    }
    return messages;
}

uint16_t sequenceOf(const std::vector<uint8_t> &message)
{
    return (uint16_t)((message[30] << 8) | message[31]);
}

NanoTime timestampOf(const std::vector<uint8_t> &message)
{
    int64_t seconds = 0;
    for (int i = 0; i < 6; i++)
    {
        seconds = (seconds << 8) | message[34 + (size_t)i];
    }
    int64_t nanos = 0;
    for (int i = 0; i < 4; i++)
    {
        nanos = (nanos << 8) | message[40 + (size_t)i];
    }
    return seconds * 1000000000LL + nanos;
}

} // namespace

void runAes67InteropTests()
{
    const std::vector<CapturedMessage> captured = readFixture(AES67_DELAY_REQ_FIXTURE);
    CHECK(!captured.empty());
    if (captured.empty())
    {
        return;
    }

    for (const CapturedMessage &message : captured)
    {
        CHECK(message.name == "Delay_Req");
        CHECK_EQ((int)(message.bytes[0] & 0x0F), 1);   // messageType Delay_Req
        CHECK_EQ((int)message.bytes[1], 2);            // versionPTP 2
        CHECK_EQ((int)message.bytes[4], 0);            // domain 0
        CHECK_EQ(message.bytes.size(), (size_t)44);
    }

    // Every captured request, answered.
    for (const CapturedMessage &request : captured)
    {
        ptptest::state().reset();
        InteropMaster master;
        beginOnAir(master);

        const NanoTime arrival = 5000000000LL;
        master.feed(request.bytes, arrival);

        CHECK_EQ(master.sent.size(), (size_t)1);
        if (master.sent.size() != 1)
        {
            continue;
        }

        const std::vector<uint8_t> &response = master.sent[0];
        CHECK_EQ((int)(response[0] & 0x0F), 9);                 // Delay_Resp
        CHECK_EQ(sequenceOf(response), sequenceOf(request.bytes));

        // The requesting port identity, bytes 44-53, is what the slave matches
        // its own answer on: sent back exactly as it arrived at bytes 20-29.
        for (size_t i = 0; i < 10; i++)
        {
            CHECK_EQ(response[44 + i], request.bytes[20 + i]);
        }

        // t4, the time the request arrived here, is the number the slave
        // completes the exchange with. HW_OFFSET is the constant correction
        // ptp-base.cpp applies to every timestamp it takes.
        CHECK_EQ(timestampOf(response), arrival + HW_OFFSET);
    }
}

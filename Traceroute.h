#ifndef TRACEROUTE_H
#define TRACEROUTE_H

#include "ns3/application.h"
#include "ns3/ipv4-address.h"
#include "ns3/socket.h"
#include "ns3/event-id.h"
#include <vector>
#include <fstream>
#include <sstream>

namespace ns3 {

class Traceroute : public Application {
public:
    static TypeId GetTypeId() {
        static TypeId tid = TypeId("ns3::Traceroute")
            .SetParent<Application>()
            .AddConstructor<Traceroute>();
        return tid;
    }

    Traceroute() : socket(nullptr), ttl(1), maxHops(16), timeout(Seconds(1.0)), pollInterval(Seconds(0.1)), maxPolls(10) {}

    void Setup(uint32_t dstNodeId, Ipv4Address dstAddress) {
        this->dstNodeId = dstNodeId;
        this->dstAddress = dstAddress;
    }

protected:
    void StartApplication() override {
        socket = Socket::CreateSocket(GetNode(), Ipv4RawSocketFactory::GetTypeId());
        socket->SetAttribute("Protocol", UintegerValue(1)); // ICMP
        socket->SetRecvCallback(MakeCallback(&Traceroute::Receive, this));
        socket->Bind();
        srcNodeId = GetNode()->GetId();
        outputFile.open("Traceroute-" + std::to_string(srcNodeId) + "-" + std::to_string(dstNodeId) + ".txt");
        SendProbe();
    }

    void StopApplication() override {
        if (socket) {
            socket->Close();
            socket = nullptr;
        }
        if (outputFile.is_open()) {
            outputFile.close();
        }
    }

private:
    void SendProbe() {
        if (ttl > maxHops) {
            LogPath();
            StopApplication();
            return;
        }

        Ptr<Packet> packet = Create<Packet>(64);
        Icmpv4Echo icmp;
        icmp.SetSequenceNumber(ttl);
        icmp.SetIdentifier(srcNodeId);
        packet->AddHeader(icmp);
        Icmpv4Header icmpHeader;
        icmpHeader.SetType(Icmpv4Header::ICMPV4_ECHO);
        icmpHeader.SetCode(0);
        packet->AddHeader(icmpHeader);

        socket->SetIpTtl(ttl);
        socket->SendTo(packet, 0, InetSocketAddress(dstAddress, 0));
        outputFile << "TTL=" << ttl << " ";

        pollCount = 0;
        SchedulePoll();
    }

    void SchedulePoll() {
        if (pollCount < maxPolls && !receivedResponse) {
            Simulator::Schedule(pollInterval, &Traceroute::CheckResponse, this);
            pollCount++;
        } else {
            if (!receivedResponse) {
                outputFile << "*.*.*.*\n";
                path.push_back(Ipv4Address("0.0.0.0"));
            }
            ttl++;
            receivedResponse = false;
            SendProbe();
        }
    }

    void CheckResponse() {
        SchedulePoll();
    }

    void Receive(Ptr<Socket> socket) {
        Ptr<Packet> packet;
        Address from;
        while ((packet = socket->RecvFrom(from))) {
            Ipv4Header ipHeader;
            if (!packet->RemoveHeader(ipHeader)) continue;

            Icmpv4Header icmpHeader;
            if (!packet->RemoveHeader(icmpHeader)) continue;

            Ipv4Address senderAddr = ipHeader.GetSource();
            uint8_t type = icmpHeader.GetType();

            if (type == Icmpv4Header::ICMPV4_TIME_EXCEEDED) {
                Icmpv4TimeExceeded timeExceeded;
                packet->RemoveHeader(timeExceeded);
                uint8_t payload[8];
                timeExceeded.GetData(payload);
                Ptr<Packet> origPacket = Create<Packet>(payload, 8);
                Ipv4Header origIpHeader;
                if (origPacket->RemoveHeader(origIpHeader)) {
                    Icmpv4Header origIcmpHeader;
                    if (origPacket->RemoveHeader(origIcmpHeader)) {
                        Icmpv4Echo origIcmp;
                        if (origPacket->RemoveHeader(origIcmp)) {
                            if (origIcmp.GetSequenceNumber() == ttl) {
                                path.push_back(senderAddr);
                                outputFile << senderAddr << "\n";
                                receivedResponse = true;
                            }
                        }
                    }
                }
            } else if (type == Icmpv4Header::ICMPV4_ECHO_REPLY && senderAddr == dstAddress) {
                Icmpv4Echo echoReply;
                if (packet->RemoveHeader(echoReply)) {
                    if (echoReply.GetSequenceNumber() == ttl) {
                        path.push_back(senderAddr);
                        outputFile << senderAddr << "\n";
                        receivedResponse = true;
                        ttl = maxHops + 1;
                    }
                }
            }
        }
    }

    void LogPath() {
        outputFile << "Traceroute from Node " << srcNodeId << " to Node " << dstNodeId << ":\n";
        for (size_t i = 0; i < path.size(); ++i) {
            std::ostringstream oss;
            oss << path[i];
            std::string addrStr = (path[i] == Ipv4Address("0.0.0.0") ? "*.*.*.*" : oss.str());
            outputFile << "Hop " << (i + 1) << ": " << addrStr << "\n";
        }
    }

private:
    Ptr<Socket> socket;
    uint32_t srcNodeId, dstNodeId;
    Ipv4Address dstAddress;
    uint32_t ttl, maxHops;
    Time timeout, pollInterval;
    uint32_t maxPolls, pollCount;
    bool receivedResponse = false;
    std::vector<Ipv4Address> path;
    std::ofstream outputFile;
};

} // namespace ns3

#endif // TRACEROUTE_H

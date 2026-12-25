// DroneMesh's ns-3 side: a Wi-Fi ad hoc network that runs in step with the coordinator.
// The message format is described in docs/ns3-protocol.md.
//
// This file links with ns-3 and is covered by the GNU GPL version 2.

#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/olsr-helper.h"
#include "ns3/packet-socket-address.h"
#include "ns3/packet-socket-helper.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/wifi-module.h"
#include "ns3/yans-wifi-helper.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <csignal>
#include <cstring>
#include <iostream>
#include <iterator>
#include <map>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>

using namespace ns3;

namespace
{
constexpr uint32_t MAGIC = 0x48534D44;
constexpr uint16_t VERSION = 1;
constexpr uint8_t HELLO = 0;
constexpr uint8_t STEP = 1;
constexpr uint8_t RESULT = 2;
constexpr uint16_t PORT = 9000;

struct Aim
{
    Vector antenna{0, 0, 1};
    bool on{true};
};

/// Distance loss, a tilting rod antenna at each end, and an on/off switch per radio.
class DroneLoss : public PropagationLossModel
{
  public:
    static TypeId GetTypeId()
    {
        static TypeId tid =
            TypeId("dronemesh::DroneLoss").SetParent<PropagationLossModel>().AddConstructor<DroneLoss>();
        return tid;
    }

    void Set(double frequencyHz, double exponent, bool dipole, double nullDb)
    {
        // Free-space loss over the first metre, then the chosen exponent.
        m_firstMetre = 20 * std::log10(4 * M_PI * frequencyHz / 299792458.0);
        m_exponent = exponent;
        m_dipole = dipole;
        m_floor = std::pow(10.0, -nullDb / 10.0);
    }

    std::map<const MobilityModel*, Aim> aims;

    double Loss(const MobilityModel* a, const MobilityModel* b) const
    {
        const Vector pa = a->GetPosition();
        const Vector pb = b->GetPosition();
        const double d = std::max(1.0, CalculateDistance(pa, pb));
        double loss = m_firstMetre + 10 * m_exponent * std::log10(d);
        if (m_dipole)
        {
            const Vector line((pb.x - pa.x) / d, (pb.y - pa.y) / d, (pb.z - pa.z) / d);
            loss += RodLoss(a, line) + RodLoss(b, line);
        }
        return loss;
    }

  private:
    double DoCalcRxPower(double txDbm, Ptr<MobilityModel> a, Ptr<MobilityModel> b) const override
    {
        for (const auto* m : {PeekPointer(a), PeekPointer(b)})
        {
            auto it = aims.find(m);
            if (it != aims.end() && !it->second.on)
            {
                return -1000.0;
            }
        }
        return txDbm - Loss(PeekPointer(a), PeekPointer(b));
    }

    int64_t DoAssignStreams(int64_t) override
    {
        return 0;
    }

    /// Strongest side-on, weakest along the rod: loss follows sin^2 of the angle, down to a floor.
    double RodLoss(const MobilityModel* m, const Vector& line) const
    {
        Vector rod(0, 0, 1);
        auto it = aims.find(m);
        if (it != aims.end())
        {
            rod = it->second.antenna;
        }
        const double c = rod.x * line.x + rod.y * line.y + rod.z * line.z;
        return -10 * std::log10(std::max(1 - c * c, m_floor));
    }

    double m_firstMetre{40};
    double m_exponent{2};
    double m_floor{0.01};
    bool m_dipole{false};
};

struct Arrival
{
    uint64_t id;
    uint64_t at;
    std::vector<uint16_t> relays;
};

std::vector<Arrival> g_arrivals;
std::map<uint64_t, std::vector<uint16_t>> g_relays;

bool
PeekId(Ptr<const Packet> p, uint64_t& id)
{
    uint8_t raw[8];
    if (p->CopyData(raw, 8) != 8)
    {
        return false;
    }
    std::memcpy(&id, raw, 8);
    return true;
}

void
OnReceive(Ptr<Socket> s)
{
    while (Ptr<Packet> p = s->Recv())
    {
        uint64_t id;
        if (PeekId(p, id))
        {
            Arrival a{id, static_cast<uint64_t>(Simulator::Now().GetNanoSeconds()), {}};
            auto it = g_relays.find(id);
            if (it != g_relays.end())
            {
                a.relays = std::move(it->second);
                g_relays.erase(it);
            }
            g_arrivals.push_back(std::move(a));
        }
    }
}

void
OnForward(uint16_t node, const Ipv4Header& h, Ptr<const Packet> p, uint32_t)
{
    if (h.GetProtocol() != 17)
    {
        return;
    }
    Ptr<Packet> copy = p->Copy();
    UdpHeader udp;
    copy->RemoveHeader(udp);
    uint64_t id;
    if (udp.GetDestinationPort() == PORT && PeekId(copy, id))
    {
        if (g_relays.size() > 100000)
        {
            // Relayed packets that were later lost. Ids grow, so the first are the oldest.
            g_relays.erase(g_relays.begin(), std::next(g_relays.begin(), 50000));
        }
        g_relays[id].push_back(node);
    }
}

void
Chatter(Ptr<Socket> s, uint32_t bytes, Ptr<ExponentialRandomVariable> gap)
{
    s->Send(Create<Packet>(bytes));
    Simulator::Schedule(Seconds(gap->GetValue()), &Chatter, s, bytes, gap);
}

/// Reads whole messages from the coordinator. All supported computers are little-endian.
class Link
{
  public:
    explicit Link(const std::string& path)
    {
        m_fd = socket(AF_UNIX, SOCK_STREAM, 0);
        sockaddr_un a{};
        a.sun_family = AF_UNIX;
        if (m_fd < 0 || path.size() >= sizeof(a.sun_path))
        {
            Fail("bad socket path");
        }
        std::strcpy(a.sun_path, path.c_str());
        if (connect(m_fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0)
        {
            Fail(std::strerror(errno));
        }
    }

    /// False when the coordinator has finished and closed the link.
    bool Receive(uint8_t& kind)
    {
        uint8_t head[5];
        if (!Fill(head, 5))
        {
            return false;
        }
        uint32_t len;
        std::memcpy(&len, head, 4);
        kind = head[4];
        m_in.resize(len);
        m_at = 0;
        return Fill(m_in.data(), len);
    }

    template <typename T>
    T Get()
    {
        T v;
        if (m_at + sizeof(T) > m_in.size())
        {
            Fail("short message");
        }
        std::memcpy(&v, m_in.data() + m_at, sizeof(T));
        m_at += sizeof(T);
        return v;
    }

    template <typename T>
    void Put(T v)
    {
        const auto* p = reinterpret_cast<const uint8_t*>(&v);
        m_out.insert(m_out.end(), p, p + sizeof(T));
    }

    void Send(uint8_t kind)
    {
        const uint32_t len = m_out.size();
        std::vector<uint8_t> all(5);
        std::memcpy(all.data(), &len, 4);
        all[4] = kind;
        all.insert(all.end(), m_out.begin(), m_out.end());
        m_out.clear();
        for (size_t done = 0; done < all.size();)
        {
            const ssize_t n = write(m_fd, all.data() + done, all.size() - done);
            if (n < 0 && errno == EINTR)
            {
                continue;
            }
            if (n <= 0)
            {
                std::exit(0); // the coordinator has gone
            }
            done += n;
        }
    }

  private:
    bool Fill(uint8_t* to, size_t len)
    {
        for (size_t done = 0; done < len;)
        {
            const ssize_t n = read(m_fd, to + done, len - done);
            if (n < 0 && errno == EINTR)
            {
                continue;
            }
            if (n <= 0)
            {
                return false;
            }
            done += n;
        }
        return true;
    }

    [[noreturn]] static void Fail(const std::string& why)
    {
        std::cerr << "dronemesh-ns3: " << why << std::endl;
        std::exit(1);
    }

    int m_fd;
    std::vector<uint8_t> m_in;
    std::vector<uint8_t> m_out;
    size_t m_at{0};
};
} // namespace

int
main(int argc, char* argv[])
{
    std::signal(SIGPIPE, SIG_IGN);

    std::string socketPath;
    std::string rate = "ErpOfdmRate6Mbps";
    uint32_t nodes = 2;
    uint32_t seed = 1;
    uint32_t interferers = 0;
    uint32_t interfererBytes = 1000;
    bool olsr = true;
    bool dipole = true;
    double hello = 1;
    double tc = 2;
    double frequency = 2437;
    double power = 16;
    double exponent = 2.2;
    double nakagami = 3;
    double nullDb = 20;
    double interfererKbps = 500;
    double interfererRadius = 150;
    double lossAt = 0;
    CommandLine cmd(__FILE__);
    cmd.AddValue("socket", "Coordinator's socket", socketPath);
    cmd.AddValue("nodes", "Ground station plus drones", nodes);
    cmd.AddValue("seed", "Random seed", seed);
    cmd.AddValue("olsr", "Relay packets using OLSR", olsr);
    cmd.AddValue("hello", "OLSR hello interval in seconds", hello);
    cmd.AddValue("tc", "OLSR topology interval in seconds", tc);
    cmd.AddValue("rate", "Wi-Fi rate", rate);
    cmd.AddValue("frequency", "MHz", frequency);
    cmd.AddValue("power", "Transmit power in dBm", power);
    cmd.AddValue("exponent", "Distance loss exponent", exponent);
    cmd.AddValue("nakagami", "Fading steadiness, 0 for no fading", nakagami);
    cmd.AddValue("dipole", "Use rod antennas", dipole);
    cmd.AddValue("null", "Deepest antenna loss in dB", nullDb);
    cmd.AddValue("interferers", "Other transmitters", interferers);
    cmd.AddValue("interfererKbps", "Traffic from each", interfererKbps);
    cmd.AddValue("interfererBytes", "Packet size of each", interfererBytes);
    cmd.AddValue("interfererRadius", "Spread in metres", interfererRadius);
    cmd.AddValue("lossAt", "Print the loss in dB at this distance and stop", lossAt);
    cmd.Parse(argc, argv);

    RngSeedManager::SetSeed(seed);

    Ptr<DroneLoss> loss = CreateObject<DroneLoss>();
    loss->Set(frequency * 1e6, exponent, dipole, nullDb);

    if (lossAt > 0)
    {
        Ptr<MobilityModel> a = CreateObject<ConstantPositionMobilityModel>();
        Ptr<MobilityModel> b = CreateObject<ConstantPositionMobilityModel>();
        b->SetPosition(Vector(lossAt, 0, 0));
        std::cout << loss->Loss(PeekPointer(a), PeekPointer(b)) << std::endl;
        return 0;
    }

    NodeContainer mesh(nodes);
    NodeContainer others(interferers);
    NodeContainer all(mesh, others);

    std::vector<Ptr<ConstantVelocityMobilityModel>> where(nodes);
    for (uint32_t i = 0; i < nodes; ++i)
    {
        where[i] = CreateObject<ConstantVelocityMobilityModel>();
        mesh.Get(i)->AggregateObject(where[i]);
        loss->aims[PeekPointer(where[i])] = Aim{};
    }
    Ptr<UniformRandomVariable> uniform = CreateObject<UniformRandomVariable>();
    for (uint32_t i = 0; i < interferers; ++i)
    {
        Ptr<MobilityModel> m = CreateObject<ConstantPositionMobilityModel>();
        const double r = interfererRadius * std::sqrt(uniform->GetValue(0, 1));
        const double a = uniform->GetValue(0, 2 * M_PI);
        m->SetPosition(Vector(r * std::cos(a), r * std::sin(a), 2));
        others.Get(i)->AggregateObject(m);
    }

    Ptr<YansWifiChannel> channel = CreateObject<YansWifiChannel>();
    if (nakagami > 0)
    {
        Ptr<NakagamiPropagationLossModel> fading = CreateObject<NakagamiPropagationLossModel>();
        for (const auto* name : {"m0", "m1", "m2"})
        {
            fading->SetAttribute(name, DoubleValue(nakagami));
        }
        loss->SetNext(fading);
    }
    channel->SetPropagationLossModel(loss);
    channel->SetPropagationDelayModel(CreateObject<ConstantSpeedPropagationDelayModel>());

    YansWifiPhyHelper phy;
    phy.SetChannel(channel);
    phy.Set("TxPowerStart", DoubleValue(power));
    phy.Set("TxPowerEnd", DoubleValue(power));
    const auto number = static_cast<uint32_t>(std::lround((frequency - 2407) / 5));
    phy.Set("ChannelSettings", StringValue("{" + std::to_string(number) + ", 20, BAND_2_4GHZ, 0}"));

    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211g);
    wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                 "DataMode",
                                 StringValue(rate),
                                 "ControlMode",
                                 StringValue("ErpOfdmRate6Mbps"),
                                 "NonUnicastMode",
                                 StringValue("ErpOfdmRate6Mbps"));
    WifiMacHelper mac;
    mac.SetType("ns3::AdhocWifiMac");
    NetDeviceContainer meshDevices = wifi.Install(phy, mac, mesh);
    NetDeviceContainer otherDevices = wifi.Install(phy, mac, others);

    InternetStackHelper internet;
    internet.SetIpv6StackInstall(false);
    if (olsr)
    {
        OlsrHelper helper;
        helper.Set("HelloInterval", TimeValue(Seconds(hello)));
        helper.Set("TcInterval", TimeValue(Seconds(tc)));
        internet.SetRoutingHelper(helper);
    }
    internet.Install(mesh);
    Ipv4AddressHelper address("10.1.0.0", "255.255.0.0");
    Ipv4InterfaceContainer ip = address.Assign(meshDevices);
    // Address lookups are settled in advance, as in a planned fleet.
    NeighborCacheHelper neighbours;
    neighbours.PopulateNeighborCache();

    std::vector<Ptr<Socket>> sockets(nodes);
    for (uint32_t i = 0; i < nodes; ++i)
    {
        sockets[i] = Socket::CreateSocket(mesh.Get(i), UdpSocketFactory::GetTypeId());
        sockets[i]->Bind(InetSocketAddress(Ipv4Address::GetAny(), PORT));
        sockets[i]->SetRecvCallback(MakeCallback(&OnReceive));
        mesh.Get(i)->GetObject<Ipv4L3Protocol>()->TraceConnectWithoutContext(
            "UnicastForward",
            MakeBoundCallback(&OnForward, static_cast<uint16_t>(i)));
    }

    PacketSocketHelper packetSocket;
    packetSocket.Install(others);
    for (uint32_t i = 0; i < interferers; ++i)
    {
        Ptr<Socket> s = Socket::CreateSocket(others.Get(i), PacketSocketFactory::GetTypeId());
        PacketSocketAddress to;
        to.SetSingleDevice(otherDevices.Get(i)->GetIfIndex());
        to.SetPhysicalAddress(Mac48Address::GetBroadcast());
        to.SetProtocol(0x88B5); // reserved for experiments, ignored by the drones
        s->Bind(to);
        s->Connect(to);
        Ptr<ExponentialRandomVariable> gap = CreateObject<ExponentialRandomVariable>();
        gap->SetAttribute("Mean", DoubleValue(interfererBytes * 8.0 / (interfererKbps * 1000)));
        Simulator::Schedule(Seconds(gap->GetValue()), &Chatter, s, interfererBytes, gap);
    }

    Link link(socketPath);
    link.Put(MAGIC);
    link.Put(VERSION);
    link.Send(HELLO);

    uint8_t kind;
    while (link.Receive(kind))
    {
        if (kind != STEP)
        {
            std::cerr << "dronemesh-ns3: unexpected message " << int(kind) << std::endl;
            return 1;
        }
        const auto until = link.Get<uint64_t>();
        const auto count = link.Get<uint16_t>();
        for (uint16_t k = 0; k < count; ++k)
        {
            const auto id = link.Get<uint16_t>();
            const bool on = link.Get<uint8_t>() != 0;
            double v[9];
            for (double& x : v)
            {
                x = link.Get<double>();
            }
            if (id < nodes)
            {
                where[id]->SetPosition(Vector(v[0], v[1], v[2]));
                where[id]->SetVelocity(Vector(v[3], v[4], v[5]));
                loss->aims[PeekPointer(where[id])] = Aim{Vector(v[6], v[7], v[8]), on};
            }
        }
        const auto packets = link.Get<uint32_t>();
        for (uint32_t k = 0; k < packets; ++k)
        {
            const auto id = link.Get<uint64_t>();
            const auto src = link.Get<uint16_t>();
            const auto dst = link.Get<uint16_t>();
            const auto bytes = link.Get<uint16_t>();
            const auto sent = std::max<int64_t>(link.Get<uint64_t>(), Simulator::Now().GetNanoSeconds());
            if (src >= nodes || dst >= nodes)
            {
                continue;
            }
            std::vector<uint8_t> body(std::max<uint16_t>(bytes, 8));
            std::memcpy(body.data(), &id, 8);
            // Run inside the sender, so that ns-3 records the right node.
            Ptr<Packet> p = Create<Packet>(body.data(), body.size());
            const Ipv4Address to = ip.GetAddress(dst);
            Ptr<Socket> s = sockets[src];
            Simulator::ScheduleWithContext(src, NanoSeconds(sent) - Simulator::Now(), [s, p, to] {
                s->SendTo(p, 0, InetSocketAddress(to, PORT));
            });
        }

        const Time target = NanoSeconds(until);
        if (target > Simulator::Now())
        {
            Simulator::Stop(target - Simulator::Now());
            Simulator::Run();
        }

        link.Put(until);
        link.Put(static_cast<uint32_t>(g_arrivals.size()));
        for (const auto& a : g_arrivals)
        {
            link.Put(a.id);
            link.Put(a.at);
            link.Put(static_cast<uint16_t>(a.relays.size()));
            for (uint16_t r : a.relays)
            {
                link.Put(r);
            }
        }
        g_arrivals.clear();
        link.Send(RESULT);
    }
    // Leave without tearing down: nothing here outlives the process.
    std::_Exit(0);
}

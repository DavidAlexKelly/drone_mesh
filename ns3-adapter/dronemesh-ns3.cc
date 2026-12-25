// DroneMesh's ns-3 side: a Wi-Fi ad hoc network that runs in step with the coordinator.
// The message format is described in docs/ns3-protocol.md.
//
// This file links with ns-3 and is covered by the GNU GPL version 2.

#include "lq-olsr-routing-protocol.h"

#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/olsr-helper.h"
#include "ns3/packet-socket-address.h"
#include "ns3/packet-socket-helper.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/queue-disc.h"
#include "ns3/traffic-control-layer.h"
#include "ns3/wifi-module.h"
#include "ns3/yans-wifi-helper.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <csignal>
#include <cstring>
#include <fstream>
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
constexpr uint16_t VERSION = 3;
constexpr uint8_t HELLO = 0;
constexpr uint8_t STEP = 1;
constexpr uint8_t RESULT = 2;
constexpr uint16_t PORT = 9000;
constexpr uint16_t EVERYONE = 0xFFFF;

/// Heat over a 20 MHz channel at 290 K, and what a typical receiver adds.
constexpr double HEAT_DBM = -100.97;
constexpr double RECEIVER_DB = 7;
/// Wi-Fi holds back while it hears this much power.
constexpr double WIFI_WAITS_DBM = -62;

double
AddDb(double a, double b)
{
    return 10 * std::log10(std::pow(10, a / 10) + std::pow(10, b / 10));
}

/// Why a packet was lost. The coordinator has the same list.
enum Reason : uint8_t
{
    NO_ROUTE = 1,
    LOOPED = 2,
    NO_REPLY = 3, // the next radio never confirmed it
    QUEUE_FULL = 4,
    TOO_OLD = 5, // waited too long to be sent
    RADIO_OFF = 6,
    JAMMED = 7, // the sender's radio never finds a quiet moment
};

struct Aim
{
    Vector antenna{0, 0, 1};
    bool on{true};
    double jam{-200};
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
        m_wave = 2 * M_PI * frequencyHz / 299792458.0;
        m_exponent = exponent;
        m_dipole = dipole;
        m_floor = std::pow(10.0, -nullDb / 10.0);
    }

    void SetGround(double strength)
    {
        m_ground = strength;
    }

    std::map<const MobilityModel*, Aim> aims;
    /// Extra loss between pairs of nodes from terrain and buildings, by position in `aims`.
    std::map<std::pair<const MobilityModel*, const MobilityModel*>, double> blocked;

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
        if (m_ground > 0)
        {
            // A second copy arrives after bouncing off flat ground, upside down.
            const double flat = std::hypot(pb.x - pa.x, pb.y - pa.y);
            const double extra = std::hypot(flat, pa.z + pb.z) - std::hypot(flat, pa.z - pb.z);
            const double turn = m_wave * extra;
            const double power = 1 + m_ground * m_ground - 2 * m_ground * std::cos(turn);
            loss -= 10 * std::log10(std::max(power, 0.01));
        }
        if (!blocked.empty())
        {
            auto it = blocked.find(std::minmax(a, b));
            if (it != blocked.end())
            {
                loss += it->second;
            }
        }
        return loss;
    }

  private:
    double DoCalcRxPower(double txDbm, Ptr<MobilityModel> a, Ptr<MobilityModel> b) const override
    {
        for (const auto* m : {PeekPointer(a), PeekPointer(b)})
        {
            auto it = aims.find(m);
            if (it != aims.end() && (!it->second.on || it->second.jam >= WIFI_WAITS_DBM))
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
    double m_wave{51};
    double m_ground{0};
    double m_exponent{2};
    double m_floor{0.01};
    bool m_dipole{false};
};

struct Arrival
{
    uint64_t id;
    uint64_t at;
    uint16_t node;
    std::vector<uint16_t> relays;
};

struct Lost
{
    uint64_t id;
    uint8_t reason;
    uint16_t node;
};

std::vector<Arrival> g_arrivals;
std::vector<Lost> g_lost;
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

/// Reads the id from a packet that starts with its UDP header.
bool
PeekUdpId(Ptr<const Packet> p, uint64_t& id)
{
    if (p->GetSize() < 16)
    {
        return false;
    }
    Ptr<Packet> copy = p->Copy();
    UdpHeader udp;
    copy->RemoveHeader(udp);
    return udp.GetDestinationPort() == PORT && PeekId(copy, id);
}

void
OnReceive(Ptr<Socket> s)
{
    while (Ptr<Packet> p = s->Recv())
    {
        uint64_t id;
        if (PeekId(p, id))
        {
            Arrival a{id,
                      static_cast<uint64_t>(Simulator::Now().GetNanoSeconds()),
                      static_cast<uint16_t>(s->GetNode()->GetId()),
                      {}};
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
    uint64_t id;
    if (h.GetProtocol() == 17 && PeekUdpId(p, id))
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
OnIpDrop(uint16_t node, const Ipv4Header& h, Ptr<const Packet> p, Ipv4L3Protocol::DropReason why, Ptr<Ipv4>, uint32_t)
{
    uint64_t id;
    if (h.GetProtocol() != 17 || !PeekUdpId(p, id))
    {
        return;
    }
    if (why == Ipv4L3Protocol::DROP_TTL_EXPIRED)
    {
        g_lost.push_back({id, LOOPED, node});
    }
    else if (why == Ipv4L3Protocol::DROP_NO_ROUTE || why == Ipv4L3Protocol::DROP_ROUTE_ERROR)
    {
        g_lost.push_back({id, NO_ROUTE, node});
    }
}

void
OnQueueDrop(uint16_t node, Ptr<const QueueDiscItem> item)
{
    uint64_t id;
    if (PeekUdpId(item->GetPacket(), id))
    {
        g_lost.push_back({id, QUEUE_FULL, node});
    }
}

std::map<Mac48Address, Ipv4Address> g_addresses;
std::vector<Ptr<lqolsr::RoutingProtocol>> g_quality;

void
OnWifiDrop(uint16_t node, WifiMacDropReason why, Ptr<const WifiMpdu> frame)
{
    const auto to = frame->GetHeader().GetAddr1();
    if (to.IsGroup())
    {
        return;
    }
    if (why == WIFI_MAC_DROP_REACHED_RETRY_LIMIT && !g_quality.empty())
    {
        auto it = g_addresses.find(to);
        if (it != g_addresses.end())
        {
            // Told a moment later, because the radio is still busy with this frame.
            Simulator::ScheduleNow(&lqolsr::RoutingProtocol::LinkFailed, g_quality[node], it->second);
        }
    }
    Ptr<Packet> copy = frame->GetPacket()->Copy();
    LlcSnapHeader llc;
    if (copy->GetSize() < 36 || copy->RemoveHeader(llc) == 0 || llc.GetType() != 0x0800)
    {
        return;
    }
    Ipv4Header h;
    copy->RemoveHeader(h);
    uint64_t id;
    if (h.GetProtocol() == 17 && PeekUdpId(copy, id))
    {
        const Reason r = why == WIFI_MAC_DROP_REACHED_RETRY_LIMIT ? NO_REPLY
                         : why == WIFI_MAC_DROP_EXPIRED_LIFETIME  ? TOO_OLD
                                                                  : QUEUE_FULL;
        g_lost.push_back({id, r, node});
    }
}

/// The best any routing could do: true link quality, known everywhere at once, for free.
class PerfectRouting : public Ipv4RoutingProtocol
{
  public:
    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("dronemesh::PerfectRouting")
                                .SetParent<Ipv4RoutingProtocol>()
                                .AddConstructor<PerfectRouting>();
        return tid;
    }

    /// next[a][b] is the node that a should send to in order to reach b, or -1.
    static inline std::vector<std::vector<int>> next;
    static inline std::vector<Ipv4Address> address;
    static inline std::map<Ipv4Address, int> index;

    static void Update(const std::vector<std::vector<double>>& cost)
    {
        const int n = cost.size();
        next.assign(n, std::vector<int>(n, -1));
        for (int from = 0; from < n; ++from)
        {
            std::vector<double> best(n, 1e18);
            std::vector<bool> done(n);
            best[from] = 0;
            for (;;)
            {
                int at = -1;
                for (int i = 0; i < n; ++i)
                {
                    if (!done[i] && best[i] < 1e17 && (at < 0 || best[i] < best[at]))
                    {
                        at = i;
                    }
                }
                if (at < 0)
                {
                    break;
                }
                done[at] = true;
                for (int to = 0; to < n; ++to)
                {
                    if (cost[at][to] > 0 && best[at] + cost[at][to] < best[to])
                    {
                        best[to] = best[at] + cost[at][to];
                        next[from][to] = at == from ? to : next[from][at];
                    }
                }
            }
        }
    }

    Ptr<Ipv4Route> RouteOutput(Ptr<Packet>, const Ipv4Header& h, Ptr<NetDevice>, Socket::SocketErrno& e) override
    {
        Ptr<Ipv4Route> r = Find(h.GetDestination());
        e = r ? Socket::ERROR_NOTERROR : Socket::ERROR_NOROUTETOHOST;
        return r;
    }

    bool RouteInput(Ptr<const Packet> p,
                    const Ipv4Header& h,
                    Ptr<const NetDevice> device,
                    const UnicastForwardCallback& forward,
                    const MulticastForwardCallback&,
                    const LocalDeliverCallback& deliver,
                    const ErrorCallback& error) override
    {
        const uint32_t i = m_ipv4->GetInterfaceForDevice(device);
        if (m_ipv4->IsDestinationAddress(h.GetDestination(), i))
        {
            deliver(p, h, i);
        }
        else if (Ptr<Ipv4Route> r = Find(h.GetDestination()))
        {
            forward(r, p, h);
        }
        else
        {
            error(p, h, Socket::ERROR_NOROUTETOHOST);
        }
        return true;
    }

    void NotifyInterfaceUp(uint32_t) override
    {
    }

    void NotifyInterfaceDown(uint32_t) override
    {
    }

    void NotifyAddAddress(uint32_t, Ipv4InterfaceAddress) override
    {
    }

    void NotifyRemoveAddress(uint32_t, Ipv4InterfaceAddress) override
    {
    }

    void SetIpv4(Ptr<Ipv4> ipv4) override
    {
        m_ipv4 = ipv4;
    }

    void PrintRoutingTable(Ptr<OutputStreamWrapper>, Time::Unit) const override
    {
    }

  private:
    Ptr<Ipv4Route> Find(Ipv4Address to)
    {
        auto it = index.find(to);
        const uint32_t me = m_ipv4->GetObject<Node>()->GetId();
        if (it == index.end() || me >= next.size() || next[me][it->second] < 0)
        {
            return nullptr;
        }
        Ptr<Ipv4Route> r = Create<Ipv4Route>();
        r->SetDestination(to);
        r->SetSource(address[me]);
        r->SetGateway(address[next[me][it->second]]);
        r->SetOutputDevice(m_ipv4->GetNetDevice(1));
        return r;
    }

    Ptr<Ipv4> m_ipv4;
};

/// Lets the standard helper install a routing type that has no settings.
template <typename T>
class RoutingFactory : public Ipv4RoutingHelper
{
  public:
    ObjectFactory factory;

    RoutingFactory()
    {
        factory.SetTypeId(T::GetTypeId());
    }

    RoutingFactory* Copy() const override
    {
        return new RoutingFactory(*this);
    }

    Ptr<Ipv4RoutingProtocol> Create(Ptr<Node> node) const override
    {
        Ptr<T> r = factory.Create<T>();
        node->AggregateObject(r);
        return r;
    }
};

/// Chance that one frame gets through, from its average strength and the fading model.
double
Success(double dbm, double steadiness, double jam)
{
    // ns-3's radios notice nothing weaker than this, and need about 5 dB more than the noise.
    const double NEEDED = std::max(-82.0, AddDb(HEAT_DBM + RECEIVER_DB, jam) + 5);
    if (steadiness <= 0)
    {
        return dbm >= NEEDED ? 1 : 0;
    }
    // Nakagami power is gamma distributed. This sum is exact for whole numbers.
    const int m = std::max(1, static_cast<int>(std::lround(steadiness)));
    const double x = m * std::pow(10, (NEEDED - dbm) / 10);
    double term = 1;
    double sum = 1;
    for (int k = 1; k < m; ++k)
    {
        term *= x / k;
        sum += term;
    }
    return std::exp(-x) * sum;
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
    std::string routing = "olsr";
    uint32_t maxHops = 64;
    double ground = 0;
    double speedWeight = 0.2;
    std::string losses;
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
    cmd.AddValue("routing", "olsr, hops, etx, etx_speed, best_possible or direct", routing);
    cmd.AddValue("maxHops", "Relays allowed before a packet is dropped", maxHops);
    cmd.AddValue("speedWeight", "Effect of moving apart, for etx_speed", speedWeight);
    cmd.AddValue("ground", "Strength of ground reflection, 0 to 1", ground);
    cmd.AddValue("losses", "Work out the loss for each line of this file, print them and stop", losses);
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
    loss->SetGround(ground);

    if (lossAt > 0)
    {
        Ptr<MobilityModel> a = CreateObject<ConstantPositionMobilityModel>();
        Ptr<MobilityModel> b = CreateObject<ConstantPositionMobilityModel>();
        b->SetPosition(Vector(lossAt, 0, 0));
        std::cout << loss->Loss(PeekPointer(a), PeekPointer(b)) << std::endl;
        return 0;
    }

    if (!losses.empty())
    {
        // Each line: position and antenna direction of one end, then of the other.
        std::ifstream in(losses);
        Ptr<MobilityModel> end[2];
        for (auto& e : end)
        {
            e = CreateObject<ConstantPositionMobilityModel>();
        }
        double v[12];
        while (in >> v[0])
        {
            for (int i = 1; i < 12; ++i)
            {
                in >> v[i];
            }
            for (int k = 0; k < 2; ++k)
            {
                const double* x = v + 6 * k;
                end[k]->SetPosition(Vector(x[0], x[1], x[2]));
                loss->aims[PeekPointer(end[k])] = Aim{Vector(x[3], x[4], x[5]), true};
            }
            std::cout << loss->Loss(PeekPointer(end[0]), PeekPointer(end[1])) << "\n";
        }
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
    const bool quality = routing == "etx" || routing == "etx_speed" || routing == "hops";
    if (routing == "olsr")
    {
        OlsrHelper helper;
        helper.Set("HelloInterval", TimeValue(Seconds(hello)));
        helper.Set("TcInterval", TimeValue(Seconds(tc)));
        internet.SetRoutingHelper(helper);
    }
    else if (quality)
    {
        RoutingFactory<lqolsr::RoutingProtocol> helper;
        helper.factory.Set("HelloInterval", TimeValue(Seconds(hello)));
        helper.factory.Set("TcInterval", TimeValue(Seconds(tc)));
        helper.factory.Set("SpeedWeight", DoubleValue(speedWeight));
        helper.factory.Set("Metric",
                           StringValue(routing == "etx"         ? "Etx"
                                       : routing == "etx_speed" ? "EtxSpeed"
                                                                : "Hops"));
        internet.SetRoutingHelper(helper);
    }
    else if (routing == "best_possible")
    {
        internet.SetRoutingHelper(RoutingFactory<PerfectRouting>());
    }
    else if (routing != "direct")
    {
        std::cerr << "dronemesh-ns3: unknown routing " << routing << std::endl;
        return 1;
    }
    internet.Install(mesh);
    Ipv4AddressHelper address("10.1.0.0", "255.255.0.0");
    Ipv4InterfaceContainer ip = address.Assign(meshDevices);
    lqolsr::RoutingProtocol::cameBack = [](Ptr<const Packet> p, const Ipv4Header&, uint32_t node) {
        uint64_t id;
        if (PeekUdpId(p, id))
        {
            g_lost.push_back({id, LOOPED, static_cast<uint16_t>(node)});
        }
    };

    // Address lookups are settled in advance, as in a planned fleet.
    NeighborCacheHelper neighbours;
    neighbours.PopulateNeighborCache();

    std::vector<Ptr<Socket>> sockets(nodes);
    for (uint32_t i = 0; i < nodes; ++i)
    {
        sockets[i] = Socket::CreateSocket(mesh.Get(i), UdpSocketFactory::GetTypeId());
        sockets[i]->Bind(InetSocketAddress(Ipv4Address::GetAny(), PORT));
        sockets[i]->SetAllowBroadcast(true);
        sockets[i]->SetIpTtl(maxHops);
        sockets[i]->SetRecvCallback(MakeCallback(&OnReceive));
        const auto id = static_cast<uint16_t>(i);
        Ptr<Ipv4L3Protocol> l3 = mesh.Get(i)->GetObject<Ipv4L3Protocol>();
        l3->TraceConnectWithoutContext("UnicastForward", MakeBoundCallback(&OnForward, id));
        l3->TraceConnectWithoutContext("Drop", MakeBoundCallback(&OnIpDrop, id));
        Ptr<WifiNetDevice> device = DynamicCast<WifiNetDevice>(meshDevices.Get(i));
        device->GetMac()->TraceConnectWithoutContext("DroppedMpdu", MakeBoundCallback(&OnWifiDrop, id));
        g_addresses[device->GetMac()->GetAddress()] = ip.GetAddress(i);
        if (quality)
        {
            g_quality.push_back(mesh.Get(i)->GetObject<lqolsr::RoutingProtocol>());
        }
        if (Ptr<TrafficControlLayer> tcl = mesh.Get(i)->GetObject<TrafficControlLayer>())
        {
            if (Ptr<QueueDisc> q = tcl->GetRootQueueDiscOnDevice(device))
            {
                q->TraceConnectWithoutContext("Drop", MakeBoundCallback(&OnQueueDrop, id));
            }
        }
        PerfectRouting::address.push_back(ip.GetAddress(i));
        PerfectRouting::index[ip.GetAddress(i)] = i;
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
    uint64_t nextPlan = 0;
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
            const auto jam = link.Get<double>();
            double v[9];
            for (double& x : v)
            {
                x = link.Get<double>();
            }
            if (id < nodes)
            {
                where[id]->SetPosition(Vector(v[0], v[1], v[2]));
                where[id]->SetVelocity(Vector(v[3], v[4], v[5]));
                Aim& aim = loss->aims[PeekPointer(where[id])];
                if (jam != aim.jam)
                {
                    // Jamming is noise that this receiver cannot tell from its own.
                    const double figure = AddDb(HEAT_DBM + RECEIVER_DB, jam) - HEAT_DBM;
                    DynamicCast<WifiNetDevice>(meshDevices.Get(id))->GetPhy()->SetAttribute("RxNoiseFigure", DoubleValue(figure));
                }
                aim = Aim{Vector(v[6], v[7], v[8]), on, jam};
            }
        }
        const auto pairs = link.Get<uint32_t>();
        for (uint32_t k = 0; k < pairs; ++k)
        {
            const auto a = link.Get<uint16_t>();
            const auto b = link.Get<uint16_t>();
            const auto db = link.Get<float>();
            if (a < nodes && b < nodes)
            {
                const std::pair<const MobilityModel*, const MobilityModel*> key =
                    std::minmax<const MobilityModel*>(PeekPointer(where[a]), PeekPointer(where[b]));
                if (db > 0)
                {
                    loss->blocked[key] = db;
                }
                else
                {
                    loss->blocked.erase(key);
                }
            }
        }
        if (routing == "best_possible" && until >= nextPlan)
        {
            nextPlan = until + 100000000;
            std::vector<std::vector<double>> cost(nodes, std::vector<double>(nodes, 0));
            for (uint32_t a = 0; a < nodes; ++a)
            {
                for (uint32_t b = 0; b < a; ++b)
                {
                    const auto* pa = PeekPointer(where[a]);
                    const auto* pb = PeekPointer(where[b]);
                    if (loss->aims[pa].on && loss->aims[pb].on)
                    {
                        const double p = Success(power - loss->Loss(pa, pb), nakagami, std::max(loss->aims[pa].jam, loss->aims[pb].jam));
                        cost[a][b] = cost[b][a] = p > 0.1 ? 1 / (p * p) : 0;
                    }
                }
            }
            PerfectRouting::Update(cost);
        }
        const auto packets = link.Get<uint32_t>();
        for (uint32_t k = 0; k < packets; ++k)
        {
            const auto id = link.Get<uint64_t>();
            const auto src = link.Get<uint16_t>();
            const auto dst = link.Get<uint16_t>();
            const auto bytes = link.Get<uint16_t>();
            const auto sent = std::max<int64_t>(link.Get<uint64_t>(), Simulator::Now().GetNanoSeconds());
            if (src >= nodes || (dst >= nodes && dst != EVERYONE))
            {
                continue;
            }
            std::vector<uint8_t> body(std::max<uint16_t>(bytes, 8));
            std::memcpy(body.data(), &id, 8);
            // Run inside the sender, so that ns-3 records the right node.
            Ptr<Packet> p = Create<Packet>(body.data(), body.size());
            if (!loss->aims[PeekPointer(where[src])].on)
            {
                g_lost.push_back({id, RADIO_OFF, src});
                continue;
            }
            if (loss->aims[PeekPointer(where[src])].jam >= WIFI_WAITS_DBM)
            {
                g_lost.push_back({id, JAMMED, src});
                continue;
            }
            const Ipv4Address to =
                dst == EVERYONE ? Ipv4Address("255.255.255.255") : ip.GetAddress(dst);
            Ptr<Socket> s = sockets[src];
            Simulator::ScheduleWithContext(src, NanoSeconds(sent) - Simulator::Now(), [s, p, to, id, src] {
                if (s->SendTo(p, 0, InetSocketAddress(to, PORT)) < 0)
                {
                    g_lost.push_back({id, NO_ROUTE, src});
                }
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
            link.Put(a.node);
            link.Put(static_cast<uint16_t>(a.relays.size()));
            for (uint16_t r : a.relays)
            {
                link.Put(r);
            }
        }
        g_arrivals.clear();
        link.Put(static_cast<uint32_t>(g_lost.size()));
        for (const auto& l : g_lost)
        {
            link.Put(l.id);
            link.Put(l.reason);
            link.Put(l.node);
        }
        g_lost.clear();
        link.Send(RESULT);
    }
    // Leave without tearing down: nothing here outlives the process.
    std::_Exit(0);
}

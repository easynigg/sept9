#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/applications-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/netanim-module.h"
#include "ns3/mobility-module.h"

#include <fstream>
#include <vector>
#include <cmath>

using namespace ns3;
using namespace std;

NS_LOG_COMPONENT_DEFINE("StarTopologyBatchExample");

// Function that runs the simulation for given nLeafNodes, returns pair of throughput and packet loss
pair<double, double> RunSimulation(uint32_t nLeafNodes, double simTime, const string &animFileName)
{
    // Create nodes: 1 central + nLeafNodes leaf nodes
    NodeContainer starNodes;
    starNodes.Create(nLeafNodes + 1); // node 0 is central

    InternetStackHelper stack;
    stack.Install(starNodes);

    PointToPointHelper p2p;
    p2p.SetDeviceAttribute("DataRate", StringValue("500Kbps"));
    p2p.SetChannelAttribute("Delay", StringValue("2ms"));

    vector<NetDeviceContainer> deviceContainers;
    vector<Ipv4InterfaceContainer> interfaceContainers;

    Ipv4AddressHelper address;
    address.SetBase("10.1.1.0", "255.255.255.252");

    for (uint32_t i = 1; i <= nLeafNodes; ++i)
    {
        NodeContainer pair;
        pair.Add(starNodes.Get(0));
        pair.Add(starNodes.Get(i));

        NetDeviceContainer devices = p2p.Install(pair);
        deviceContainers.push_back(devices);

        Ipv4InterfaceContainer interfaces = address.Assign(devices);
        interfaceContainers.push_back(interfaces);

        address.NewNetwork();
    }

    uint16_t port = 9;

    // Install UDP servers on ALL nodes (central and leaves)
    vector<ApplicationContainer> serverApps;
    for (uint32_t i = 0; i <= nLeafNodes; ++i)
    {
        UdpServerHelper udpServer(port + i); // Different port for each node
        ApplicationContainer app = udpServer.Install(starNodes.Get(i));
        app.Start(Seconds(1.0));
        app.Stop(Seconds(simTime));
        serverApps.push_back(app);
    }

    // Install UDP clients for bidirectional communication
    ApplicationContainer clientApps;

    // Leaf nodes send to central node
    for (uint32_t i = 0; i < nLeafNodes; ++i)
    {
        UdpClientHelper udpClient(interfaceContainers[i].GetAddress(0), port); // Central node's address
        udpClient.SetAttribute("MaxPackets", UintegerValue(10000));
        udpClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        udpClient.SetAttribute("PacketSize", UintegerValue(1024));
        clientApps.Add(udpClient.Install(starNodes.Get(i + 1)));
    }

    // Central node sends back to each leaf node
    for (uint32_t i = 0; i < nLeafNodes; ++i)
    {
        UdpClientHelper udpClient(interfaceContainers[i].GetAddress(1), port + (i + 1)); // Leaf node's address and port
        udpClient.SetAttribute("MaxPackets", UintegerValue(10000));
        udpClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
        udpClient.SetAttribute("PacketSize", UintegerValue(1024));
        clientApps.Add(udpClient.Install(starNodes.Get(0)));
    }

    clientApps.Start(Seconds(2.0));
    clientApps.Stop(Seconds(simTime));

    // Mobility for animation
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(starNodes);

    Ptr<MobilityModel> centralMobility = starNodes.Get(0)->GetObject<MobilityModel>();
    centralMobility->SetPosition(Vector(50, 50, 0));

    double radius = 30.0;
    for (uint32_t i = 1; i <= nLeafNodes; ++i)
    {
        Ptr<MobilityModel> mob = starNodes.Get(i)->GetObject<MobilityModel>();
        double angle = (2 * M_PI * (i - 1)) / nLeafNodes;
        double x = 50 + radius * cos(angle);
        double y = 50 + radius * sin(angle);
        mob->SetPosition(Vector(x, y, 0));
    }

    // Only create animation for first run or for all runs with different files
    AnimationInterface anim(animFileName.c_str());

    FlowMonitorHelper flowmonHelper;
    Ptr<FlowMonitor> monitor = flowmonHelper.InstallAll();

    Simulator::Stop(Seconds(simTime));
    Simulator::Run();

    monitor->CheckForLostPackets();

    double totalThroughput = 0.0; // Mbps
    uint32_t totalTxPackets = 0;
    uint32_t totalRxPackets = 0;
    uint32_t totalLostPackets = 0;

    Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowmonHelper.GetClassifier());

    for (auto iter = monitor->GetFlowStats().begin(); iter != monitor->GetFlowStats().end(); ++iter)
    {
        Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(iter->first);

        if (t.sourceAddress != Ipv4Address::GetLoopback())
        {
            double throughput = iter->second.rxBytes * 8.0 /
                ((iter->second.timeLastRxPacket.GetSeconds() - iter->second.timeFirstTxPacket.GetSeconds()) * 1e6);
            totalThroughput += throughput;
            totalTxPackets += iter->second.txPackets;
            totalRxPackets += iter->second.rxPackets;
            totalLostPackets += iter->second.lostPackets;
        }
    }

    double packetLossRate = 0.0;
    if (totalTxPackets > 0)
    {
        packetLossRate = ((double)totalLostPackets / totalTxPackets) * 100.0;
    }

    Simulator::Destroy();

    return make_pair(totalThroughput, packetLossRate);
}

int main()
{
    vector<uint32_t> nodeCounts = {2, 4, 6, 8, 10, 12, 14, 16, 18, 20};
    double simTime = 10.0;

    ofstream outFile("star_topology_stats.txt");
    outFile << "LeafNodes\tThroughput(Mbps)\tPacketLoss(%)\n";

    for (auto n : nodeCounts)
    {
        string animFile = "star_topology_" + to_string(n) + ".xml";
        cout << "Running simulation with " << n << " leaf nodes..." << endl;

        auto result = RunSimulation(n, simTime, animFile);

        cout << "Throughput: " << result.first << " Mbps, Packet Loss: " << result.second << " %" << endl;
        outFile << n << "\t" << result.first << "\t" << result.second << "\n";
    }

    outFile.close();

    return 0;
}

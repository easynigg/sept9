#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/csma-module.h"
#include "ns3/internet-apps-module.h"
#include "ns3/applications-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/netanim-module.h"
#include "ns3/mobility-module.h"

#include <fstream>
#include <vector>
#include <cmath>

using namespace ns3;
using namespace std;

NS_LOG_COMPONENT_DEFINE("BusTopologyBatchExample");

// Run bus topology simulation with nNodes
pair<double, double> RunSimulation(uint32_t nNodes, double simTime, const string &animFileName)
{
    // 1. Create nodes
    NodeContainer busNodes;
    busNodes.Create(nNodes);

    InternetStackHelper stack;
    stack.Install(busNodes);

    // 2. Setup CSMA channel (shared medium = bus)
    CsmaHelper csma;
    csma.SetChannelAttribute("DataRate", StringValue("5Mbps"));
    csma.SetChannelAttribute("Delay", TimeValue(NanoSeconds(6560)));

    NetDeviceContainer devices = csma.Install(busNodes);

    // 3. Assign IP addresses
    Ipv4AddressHelper address;
    address.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer interfaces = address.Assign(devices);

    // 4. Setup UDP servers on ALL nodes
    uint16_t basePort = 9000;
    vector<ApplicationContainer> serverApps;

    for (uint32_t i = 0; i < nNodes; ++i)
    {
        UdpServerHelper udpServer(basePort + i);
        ApplicationContainer app = udpServer.Install(busNodes.Get(i));
        app.Start(Seconds(1.0));
        app.Stop(Seconds(simTime));
        serverApps.push_back(app);
    }

    // 5. Setup bidirectional UDP clients
    // Each node communicates with every other node
    ApplicationContainer clientApps;

    for (uint32_t srcNode = 0; srcNode < nNodes; ++srcNode)
    {
        for (uint32_t dstNode = 0; dstNode < nNodes; ++dstNode)
        {
            if (srcNode != dstNode) // Don't send to self
            {
                UdpClientHelper udpClient(interfaces.GetAddress(dstNode), basePort + dstNode);
                udpClient.SetAttribute("MaxPackets", UintegerValue(1000)); // Reduced for scalability
                udpClient.SetAttribute("Interval", TimeValue(MilliSeconds(20)));
                udpClient.SetAttribute("PacketSize", UintegerValue(512)); // Smaller packets
                clientApps.Add(udpClient.Install(busNodes.Get(srcNode)));
            }
        }
    }

    clientApps.Start(Seconds(2.0));
    clientApps.Stop(Seconds(simTime));

    // 6. Mobility for visualization
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(busNodes);

    double startX = 50.0;   // starting x position
    double startY = 50.0;   // y position for the bus line
    double spacing = 30.0;  // horizontal distance between nodes

    for (uint32_t i = 0; i < nNodes; ++i)
    {
        Ptr<MobilityModel> mob = busNodes.Get(i)->GetObject<MobilityModel>();
        double x = startX + i * spacing;  // place nodes evenly along x-axis
        double y = startY;                // same y-axis → straight line
        mob->SetPosition(Vector(x, y, 0));
    }

    // 7. NetAnim output
    AnimationInterface anim(animFileName.c_str());

    // Reduce node size for clean straight line visualization
    for (uint32_t i = 0; i < nNodes; ++i)
    {
        anim.UpdateNodeSize(busNodes.Get(i), 5, 5);           // width=5, height=5
        anim.UpdateNodeColor(busNodes.Get(i), 0, 255, 0);    // green color
        anim.UpdateNodeDescription(busNodes.Get(i), "Node " + to_string(i));
    }

    // 8. FlowMonitor for stats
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
        packetLossRate = (static_cast<double>(totalLostPackets) / totalTxPackets) * 100.0;
    }

    Simulator::Destroy();

    return make_pair(totalThroughput, packetLossRate);
}

int main()
{
    vector<uint32_t> nodeCounts = {3, 5, 7, 9, 11, 13, 15}; // bus requires at least 2
    double simTime = 10.0;

    ofstream outFile("bus_topology_stats.txt");
    outFile << "Nodes\tThroughput(Mbps)\tPacketLoss(%)\n";

    for (auto n : nodeCounts)
    {
        string animFile = "bus_topology_" + to_string(n) + ".xml";
        cout << "Running simulation with " << n << " bus nodes..." << endl;

        auto result = RunSimulation(n, simTime, animFile);

        cout << "Throughput: " << result.first << " Mbps, Packet Loss: " << result.second << " %" << endl;
        outFile << n << "\t" << result.first << "\t" << result.second << "\n";
    }

    outFile.close();

    return 0;
}

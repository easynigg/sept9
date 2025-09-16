#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/csma-module.h"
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

NS_LOG_COMPONENT_DEFINE("HybridTopologyBatchExample");

// Function to run hybrid topology simulation
pair<double, double> RunSimulation(uint32_t nNodes, double simTime, const string &animFileName)
{
    // Validate node count
    if (nNodes < 3) {
        NS_LOG_ERROR("Hybrid topology requires at least 3 nodes");
        return make_pair(0.0, 100.0);
    }

    // Create nodes
    NodeContainer allNodes;
    allNodes.Create(nNodes);

    InternetStackHelper stack;
    stack.Install(allNodes);

    // Create a star topology with the first 3 nodes as the center
    // Node 0 will be the hub, nodes 1 and 2 will be spokes
    NodeContainer starHub;
    starHub.Add(allNodes.Get(0));

    NodeContainer starSpokes;
    starSpokes.Add(allNodes.Get(1));
    starSpokes.Add(allNodes.Get(2));

    // Create a bus topology with the remaining nodes
    NodeContainer busNodes;
    for (uint32_t i = 3; i < nNodes; ++i) {
        busNodes.Add(allNodes.Get(i));
    }

    // Setup point-to-point connections for star topology
    PointToPointHelper p2p;
    p2p.SetDeviceAttribute("DataRate", StringValue("5Mbps"));
    p2p.SetChannelAttribute("Delay", StringValue("2ms"));

    vector<NetDeviceContainer> starDevices;
    vector<Ipv4InterfaceContainer> starInterfaces;

    Ipv4AddressHelper starAddress;
    starAddress.SetBase("10.1.1.0", "255.255.255.252");

    for (uint32_t i = 0; i < starSpokes.GetN(); ++i) {
        NodeContainer pair;
        pair.Add(starHub.Get(0));
        pair.Add(starSpokes.Get(i));

        NetDeviceContainer devices = p2p.Install(pair);
        starDevices.push_back(devices);

        Ipv4InterfaceContainer interfaces = starAddress.Assign(devices);
        starInterfaces.push_back(interfaces);

        starAddress.NewNetwork();
    }

    // Setup CSMA bus for the remaining nodes
    CsmaHelper csma;
    csma.SetChannelAttribute("DataRate", StringValue("5Mbps"));
    csma.SetChannelAttribute("Delay", TimeValue(NanoSeconds(6560)));

    // Connect the bus to the star hub (node 0)
    if (busNodes.GetN() > 0) {
        busNodes.Add(starHub.Get(0)); // Connect bus to star hub

        NetDeviceContainer busDevices = csma.Install(busNodes);

        Ipv4AddressHelper busAddress;
        busAddress.SetBase("10.1.2.0", "255.255.255.0");
        busAddress.Assign(busDevices);
    }

    // Setup UDP servers on all even-numbered nodes (destinations)
    uint16_t basePort = 9000;
    vector<ApplicationContainer> serverApps;

    for (uint32_t i = 0; i < nNodes; ++i) {
        // Even-numbered nodes are destinations (node index starts at 0, but nodes are numbered from 1)
        if ((i + 1) % 2 == 0) {
            UdpServerHelper udpServer(basePort + i);
            ApplicationContainer app = udpServer.Install(allNodes.Get(i));
            app.Start(Seconds(0.0));
            app.Stop(Seconds(simTime));
            serverApps.push_back(app);
        }
    }

    // Setup UDP clients on all odd-numbered nodes (sources)
    ApplicationContainer clientApps;

    for (uint32_t srcNode = 0; srcNode < nNodes; ++srcNode) {
        // Odd-numbered nodes are sources (node index starts at 0, but nodes are numbered from 1)
        if ((srcNode + 1) % 2 == 1) {
            // Send to all even-numbered nodes
            for (uint32_t dstNode = 0; dstNode < nNodes; ++dstNode) {
                if ((dstNode + 1) % 2 == 0 && srcNode != dstNode) {
                    UdpClientHelper udpClient(Ipv4Address::ConvertFrom(allNodes.Get(dstNode)->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal()),
                                             basePort + dstNode);
                    udpClient.SetAttribute("MaxPackets", UintegerValue(UINT32_MAX));
                    udpClient.SetAttribute("Interval", TimeValue(MilliSeconds(10)));
                    udpClient.SetAttribute("PacketSize", UintegerValue(1024));
                    clientApps.Add(udpClient.Install(allNodes.Get(srcNode)));
                }
            }
        }
    }

    clientApps.Start(Seconds(1.0));
    clientApps.Stop(Seconds(simTime));

    // Setup mobility for visualization
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(allNodes);

    // Position nodes for visualization
    // Star hub at center
    Ptr<MobilityModel> hubMobility = allNodes.Get(0)->GetObject<MobilityModel>();
    hubMobility->SetPosition(Vector(50, 50, 0));

    // Star spokes around the hub
    double starRadius = 20.0;
    for (uint32_t i = 1; i <= 2 && i < nNodes; ++i) {
        Ptr<MobilityModel> mob = allNodes.Get(i)->GetObject<MobilityModel>();
        double angle = (2 * M_PI * (i - 1)) / 2;
        double x = 50 + starRadius * cos(angle);
        double y = 50 + starRadius * sin(angle);
        mob->SetPosition(Vector(x, y, 0));
    }

    // Bus nodes in a line to the right of the star
    double startX = 80.0;
    double startY = 50.0;
    double spacing = 20.0;

    for (uint32_t i = 3; i < nNodes; ++i) {
        Ptr<MobilityModel> mob = allNodes.Get(i)->GetObject<MobilityModel>();
        double x = startX + (i - 3) * spacing;
        mob->SetPosition(Vector(x, startY, 0));
    }

    // NetAnim output
    AnimationInterface anim(animFileName.c_str());

    // Set node colors and sizes
    for (uint32_t i = 0; i < nNodes; ++i) {
        if ((i + 1) % 2 == 1) { // Odd-numbered nodes (sources)
            anim.UpdateNodeColor(allNodes.Get(i), 255, 0, 0); // Red
        } else { // Even-numbered nodes (destinations)
            anim.UpdateNodeColor(allNodes.Get(i), 0, 0, 255); // Blue
        }
        anim.UpdateNodeSize(allNodes.Get(i), 10, 10);
        anim.UpdateNodeDescription(allNodes.Get(i), "Node " + to_string(i + 1));
    }

    // FlowMonitor for statistics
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
    vector<uint32_t> nodeCounts = {5, 10, 15, 20, 25};
    double simTime = 100.0;

    ofstream outFile("hybrid_topology_stats.txt");
    outFile << "Nodes\tThroughput(Mbps)\tPacketLoss(%)\n";

    for (auto n : nodeCounts)
    {
        string animFile = "hybrid_topology_" + to_string(n) + ".xml";
        cout << "Running simulation with " << n << " nodes..." << endl;

        auto result = RunSimulation(n, simTime, animFile);

        cout << "Throughput: " << result.first << " Mbps, Packet Loss: " << result.second << " %" << endl;
        outFile << n << "\t" << result.first << "\t" << result.second << "\n";
    }

    outFile.close();

    return 0;
}

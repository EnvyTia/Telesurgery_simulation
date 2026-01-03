/* Telesurgery Simulation - FINAL VERSION
 * Features: 
 * - Dynamic traffic scheduling (HNNS, PF, RR)
 * - Configurable burst mode for testing URLLC priority
 * - Comprehensive metrics tracking
 */

#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/lte-module.h"
#include "ns3/applications-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/config-store-module.h"
#include "ns3/flow-monitor-module.h"
#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <iomanip>
#include <cfloat>
#include <ctime>
#include <limits>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("TelesurgerySimulation");

Ptr<UniformRandomVariable> g_uniformRv;
bool g_burstMode = false;  // Global flag for burst mode

struct SimulationStats {
    double avgLatency;
    double maxLatency;
    double minLatency;
    double avgThroughput;
    double packetLossRatio;
    double jitter;
    uint64_t txPackets;
    uint64_t rxPackets;
    uint64_t lostPackets;
    std::string schedulerType;
    uint32_t distance;
    uint32_t runNumber;
    
    // Burst-specific metrics
    double avgLatencyDuringBurst;
    double maxLatencyDuringBurst;
    uint64_t lostPacketsDuringBurst;
};

std::vector<SimulationStats> g_allResults;

void RunSimulation(std::string schedulerType, uint32_t distance, uint32_t runNumber, bool isTestRun, bool burstMode)
{
    NS_LOG_INFO("Running: Scheduler=" << schedulerType << ", Distance=" << distance << "km, Run=" << runNumber 
                << ", Burst=" << (burstMode ? "ON" : "OFF"));
    
    // Add variation per run
    double channelVariation = g_uniformRv->GetValue(-5.0, 5.0);
    double mobilityJitter = g_uniformRv->GetValue(0.0, 2.0);
    double loadVariation = g_uniformRv->GetValue(0.85, 1.15);
    
    std::string schedulerTypeString;
    if (schedulerType == "Hnns") {
        schedulerTypeString = "ns3::HnnsFfMacScheduler";
    } else if (schedulerType == "Pf") {
        schedulerTypeString = "ns3::PfFfMacScheduler";
    } else if (schedulerType == "RoundRobin") {
        schedulerTypeString = "ns3::RrFfMacScheduler";
    }

    Config::SetDefault("ns3::LteEnbRrc::DefaultTransmissionMode", UintegerValue(2));

    // Add packet error rate untuk realism
    if (burstMode) {
        Config::SetDefault("ns3::LteSpectrumPhy::CtrlErrorModelEnabled", BooleanValue(true));
        Config::SetDefault("ns3::LteSpectrumPhy::DataErrorModelEnabled", BooleanValue(true));
    }
        
    Ptr<LteHelper> lteHelper = CreateObject<LteHelper>();
    lteHelper->SetSchedulerType(schedulerTypeString);
    
    Ptr<PointToPointEpcHelper> epcHelper = CreateObject<PointToPointEpcHelper>();
    lteHelper->SetEpcHelper(epcHelper);
    
    // Variable power settings
    double ueTxPower = 23.0 + channelVariation;
    double enbTxPower = 46.0 + channelVariation;
    Config::SetDefault("ns3::LteUePhy::TxPower", DoubleValue(ueTxPower));
    Config::SetDefault("ns3::LteEnbPhy::TxPower", DoubleValue(enbTxPower));
    
    double noiseFigure = 5.0 + g_uniformRv->GetValue(-1.0, 1.0);
    Config::SetDefault("ns3::LteEnbPhy::NoiseFigure", DoubleValue(noiseFigure));
    Config::SetDefault("ns3::LteUePhy::NoiseFigure", DoubleValue(noiseFigure));
    
    lteHelper->SetAttribute("PathlossModel", StringValue("ns3::FriisPropagationLossModel"));
    
    Ptr<Node> pgw = epcHelper->GetPgwNode();
    
    // Create remote host
    NodeContainer remoteHostContainer;
    remoteHostContainer.Create(1);
    Ptr<Node> remoteHost = remoteHostContainer.Get(0);
    InternetStackHelper internet;
    internet.Install(remoteHostContainer);
    
    // Connect remote host to PGW
    PointToPointHelper p2ph;
    p2ph.SetDeviceAttribute("DataRate", DataRateValue(DataRate("100Gb/s")));
    p2ph.SetDeviceAttribute("Mtu", UintegerValue(1500));
    p2ph.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));
    NetDeviceContainer internetDevices = p2ph.Install(pgw, remoteHost);
    
    Ipv4AddressHelper ipv4h;
    ipv4h.SetBase("1.0.0.0", "255.0.0.0");
    Ipv4InterfaceContainer internetIpIfaces = ipv4h.Assign(internetDevices);
    Ipv4Address remoteHostAddr = internetIpIfaces.GetAddress(1);
    
    Ipv4StaticRoutingHelper ipv4RoutingHelper;
    Ptr<Ipv4StaticRouting> remoteHostStaticRouting = ipv4RoutingHelper.GetStaticRouting(remoteHost->GetObject<Ipv4>());
    remoteHostStaticRouting->AddNetworkRouteTo(Ipv4Address("7.0.0.0"), Ipv4Mask("255.0.0.0"), 1);
    
    NodeContainer ueNodes;
    ueNodes.Create(2);
    
    NodeContainer enbNodes;
    enbNodes.Create(1);
    
    MobilityHelper mobility;
    
    Ptr<ListPositionAllocator> enbPositionAlloc = CreateObject<ListPositionAllocator>();
    enbPositionAlloc->Add(Vector(0.0, 0.0, 30.0));
    mobility.SetPositionAllocator(enbPositionAlloc);
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(enbNodes);
    
    double distanceMeters = distance * 1000.0;
    
    Ptr<ListPositionAllocator> uePositionAlloc = CreateObject<ListPositionAllocator>();
    uePositionAlloc->Add(Vector(distanceMeters / 2.0 + mobilityJitter, 
                                mobilityJitter * 0.5, 
                                1.5 + g_uniformRv->GetValue(-0.2, 0.2)));
    uePositionAlloc->Add(Vector(-distanceMeters / 2.0 - mobilityJitter, 
                                -mobilityJitter * 0.5, 
                                1.5 + g_uniformRv->GetValue(-0.2, 0.2)));
    
    mobility.SetPositionAllocator(uePositionAlloc);
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(ueNodes);
    
    NetDeviceContainer enbLteDevs = lteHelper->InstallEnbDevice(enbNodes);
    NetDeviceContainer ueLteDevs = lteHelper->InstallUeDevice(ueNodes);
    
    internet.Install(ueNodes);
    
    Ipv4InterfaceContainer ueIpIface;
    ueIpIface = epcHelper->AssignUeIpv4Address(NetDeviceContainer(ueLteDevs));
    
    for (uint32_t u = 0; u < ueNodes.GetN(); ++u) {
        Ptr<Node> ueNode = ueNodes.Get(u);
        Ptr<Ipv4StaticRouting> ueStaticRouting = ipv4RoutingHelper.GetStaticRouting(ueNode->GetObject<Ipv4>());
        ueStaticRouting->SetDefaultRoute(epcHelper->GetUeDefaultGatewayAddress(), 1);
    }
    
    lteHelper->Attach(ueLteDevs, enbLteDevs.Get(0));
    
    // Activate bearers with proper QoS
    uint16_t dlPort = 1234;
    
    for (uint32_t u = 0; u < ueNodes.GetN(); ++u)
    {
        Ptr<NetDevice> ueDevice = ueLteDevs.Get(u);
        
        Ptr<EpcTft> tft = Create<EpcTft>();
        EpcTft::PacketFilter dlpf;
        dlpf.localPortStart = dlPort;
        dlpf.localPortEnd = dlPort + 15;
        tft->Add(dlpf);
        
        GbrQosInformation qos;
        if (burstMode) {
            qos.gbrDl = 6e6;   // 6 Mbps guaranteed (lebih longgar dari 3 Mbps)
            qos.gbrUl = 6e6;
            qos.mbrDl = 12e6;  // 12 Mbps max (lebih longgar dari 5 Mbps)
            qos.mbrUl = 12e6;
        } else {
            qos.gbrDl = 8e6;   // Normal mode: 8 Mbps
            qos.gbrUl = 8e6;
            qos.mbrDl = 15e6;  // 15 Mbps max
            qos.mbrUl = 15e6;
        }
        
        EpsBearer bearer(EpsBearer::GBR_CONV_VOICE, qos);
        lteHelper->ActivateDedicatedEpsBearer(ueDevice, bearer, tft);
    }
    
    NS_LOG_INFO("Dedicated bearers activated");
    
    // ==================== APPLICATIONS ====================
    ApplicationContainer serverApps;
    ApplicationContainer clientApps;
    uint16_t basePort = 1234;

    // Flow 1: Video (Optimized for 2K @ 8 Mbps)
    uint32_t videoPacketSize = 1400;  // Naik dari 1200
    double videoInterval = (videoPacketSize * 8.0 / (8e6 * loadVariation)) * 1e6; // 8 Mbps

    UdpServerHelper videoServer(basePort);
    serverApps.Add(videoServer.Install(ueNodes.Get(0)));

    UdpClientHelper videoClient(ueIpIface.GetAddress(0), basePort);
    videoClient.SetAttribute("MaxPackets", UintegerValue(1000000));
    videoClient.SetAttribute("Interval", TimeValue(MicroSeconds(videoInterval)));
    videoClient.SetAttribute("PacketSize", UintegerValue(videoPacketSize));
    clientApps.Add(videoClient.Install(remoteHost));
    basePort++;

    // Flow 2: Sensor (Remote Host -> UE Patient)
    double sensorInterval = 30.0 + g_uniformRv->GetValue(-5.0, 5.0);

    UdpServerHelper sensorServer(basePort);
    serverApps.Add(sensorServer.Install(ueNodes.Get(0)));

    UdpClientHelper sensorClient(ueIpIface.GetAddress(0), basePort);
    sensorClient.SetAttribute("MaxPackets", UintegerValue(1000000));
    sensorClient.SetAttribute("Interval", TimeValue(MilliSeconds(sensorInterval)));
    sensorClient.SetAttribute("PacketSize", UintegerValue(500));
    clientApps.Add(sensorClient.Install(remoteHost));
    basePort++;

    // Flow 3: Vital Signs (Remote Host -> UE Patient)
    double vitalInterval = 50.0 + g_uniformRv->GetValue(-5.0, 5.0);

    UdpServerHelper vitalServer(basePort);
    serverApps.Add(vitalServer.Install(ueNodes.Get(0)));

    UdpClientHelper vitalClient(ueIpIface.GetAddress(0), basePort);
    vitalClient.SetAttribute("MaxPackets", UintegerValue(1000000));
    vitalClient.SetAttribute("Interval", TimeValue(MilliSeconds(vitalInterval)));
    vitalClient.SetAttribute("PacketSize", UintegerValue(300));
    clientApps.Add(vitalClient.Install(remoteHost));
    basePort++;

    // Flow 4: Control Commands (Remote Host -> UE Surgeon)
    double controlInterval = 10.0 + g_uniformRv->GetValue(-1.0, 1.0);

    UdpServerHelper controlServer(basePort);
    serverApps.Add(controlServer.Install(ueNodes.Get(1)));

    UdpClientHelper controlClient(ueIpIface.GetAddress(1), basePort);
    controlClient.SetAttribute("MaxPackets", UintegerValue(1000000));
    controlClient.SetAttribute("Interval", TimeValue(MilliSeconds(controlInterval)));
    controlClient.SetAttribute("PacketSize", UintegerValue(200));
    clientApps.Add(controlClient.Install(remoteHost));
    basePort++;

    // ==================== CONDITIONAL BURST TRAFFIC ====================
    if (burstMode) {
        NS_LOG_INFO("BURST MODE ENABLED - HEAVY LOAD");
        
        // Flow 5: Heavy Burst URLLC (Emergency Control) - LEBIH AGRESIF
        UdpServerHelper burst1Server(basePort);
        serverApps.Add(burst1Server.Install(ueNodes.Get(1)));
        
        UdpClientHelper burst1Client(ueIpIface.GetAddress(1), basePort);
        burst1Client.SetAttribute("MaxPackets", UintegerValue(2000));  // 2x lebih banyak
        burst1Client.SetAttribute("Interval", TimeValue(MilliSeconds(2))); // 1ms = sangat agresif!
        burst1Client.SetAttribute("PacketSize", UintegerValue(800));  // Paket lebih besar
        
        ApplicationContainer burst1App = burst1Client.Install(remoteHost);
        burst1App.Start(Seconds(7.0));  // Mulai lebih awal
        burst1App.Stop(Seconds(13.0));   // Lebih lama
        clientApps.Add(burst1App);
        basePort++;
        
        // Flow 6: Critical Sensor Burst - LEBIH AGRESIF
        UdpServerHelper burst2Server(basePort);
        serverApps.Add(burst2Server.Install(ueNodes.Get(0)));
        
        UdpClientHelper burst2Client(ueIpIface.GetAddress(0), basePort);
        burst2Client.SetAttribute("MaxPackets", UintegerValue(1500));  // 2x lebih banyak
        burst2Client.SetAttribute("Interval", TimeValue(MilliSeconds(3))); // 2ms
        burst2Client.SetAttribute("PacketSize", UintegerValue(800));
        
        ApplicationContainer burst2App = burst2Client.Install(remoteHost);
        burst2App.Start(Seconds(7.5));
        burst2App.Stop(Seconds(12.5));
        clientApps.Add(burst2App);
        basePort++;
        
        // Flow 7: Background competing traffic (simulasi traffic lain di jaringan)
        UdpServerHelper bgServer(basePort);
        serverApps.Add(bgServer.Install(ueNodes.Get(0)));
        
        UdpClientHelper bgClient(ueIpIface.GetAddress(0), basePort);
        bgClient.SetAttribute("MaxPackets", UintegerValue(1000));
        bgClient.SetAttribute("Interval", TimeValue(MilliSeconds(5)));
        bgClient.SetAttribute("PacketSize", UintegerValue(1000));
        
        ApplicationContainer bgApp = bgClient.Install(remoteHost);
        bgApp.Start(Seconds(6.0));
        bgApp.Stop(Seconds(14.0));
        clientApps.Add(bgApp);
        basePort++;
        
        NS_LOG_INFO("Heavy burst: 3 flows, 7000+ packets total");
    } else {
        NS_LOG_INFO("Normal mode (no burst traffic)");
    }

    serverApps.Start(Seconds(1.0));
    serverApps.Stop(Seconds(15.0));
    clientApps.Start(Seconds(2.0));
    clientApps.Stop(Seconds(15.0));
    
    FlowMonitorHelper flowHelper;
    Ptr<FlowMonitor> monitor = flowHelper.InstallAll();
    
    Simulator::Stop(Seconds(20.0));
    Simulator::Run();
    
    // ==================== STATISTICS COLLECTION ====================
    monitor->CheckForLostPackets();
    Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier());
    std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats();
    
    SimulationStats result;
    result.schedulerType = schedulerType;
    result.distance = distance;
    result.runNumber = runNumber;
    result.avgLatency = 0;
    result.maxLatency = 0;
    result.minLatency = std::numeric_limits<double>::max();
    result.avgThroughput = 0;
    result.txPackets = 0;
    result.rxPackets = 0;
    result.lostPackets = 0;
    result.jitter = 0;
    result.avgLatencyDuringBurst = 0;
    result.maxLatencyDuringBurst = 0;
    result.lostPacketsDuringBurst = 0;

    uint32_t flowCount = 0;
    uint32_t burstFlowCount = 0;
    double totalThroughput = 0.0;

    std::cout << "\n=== Flow Details ===" << std::endl;
    
    uint16_t maxPort = burstMode ? 1246 : 1240;  // 3 burst flows
    
    for (auto i = stats.begin(); i != stats.end(); ++i) {
        Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(i->first);
        
        std::cout << "Flow " << i->first 
                  << ": " << t.sourceAddress << ":" << t.sourcePort 
                  << " -> " << t.destinationAddress << ":" << t.destinationPort
                  << " | TX=" << i->second.txPackets 
                  << " RX=" << i->second.rxPackets 
                  << " Lost=" << i->second.lostPackets << std::endl;
        
        if (i->second.rxPackets > 0 && t.destinationPort >= 1234 && t.destinationPort <= maxPort) {
            double latency = i->second.delaySum.GetMilliSeconds() / i->second.rxPackets;
            double throughput = (i->second.rxBytes * 8.0) / 13.0 / 1e6;
            double jitter = (i->second.rxPackets > 1) ? 
                            i->second.jitterSum.GetMilliSeconds() / (i->second.rxPackets - 1) : 0.0;
            
            // Detect burst flows
            // Detect burst flows (port 1238, 1239, 1240 untuk burst mode)
            bool isBurstFlow = false;
            if (burstMode) {
                isBurstFlow = (t.destinationPort >= 1238 && t.destinationPort <= 1240);
            }
            
            if (isBurstFlow) {
                result.avgLatencyDuringBurst += latency;
                if (latency > result.maxLatencyDuringBurst) {
                    result.maxLatencyDuringBurst = latency;
                }
                result.lostPacketsDuringBurst += i->second.lostPackets;
                burstFlowCount++;
                
                std::cout << "  -> BURST FLOW: Latency=" << latency 
                          << "ms, Lost=" << i->second.lostPackets << std::endl;
            }
            
            std::cout << "  -> Counted: Latency=" << latency << "ms, Throughput=" << throughput 
                      << "Mbps, Jitter=" << jitter << "ms" << std::endl;
            
            result.avgLatency += latency;
            totalThroughput += throughput;
            result.jitter += jitter;
            
            if (latency > result.maxLatency) result.maxLatency = latency;
            if (latency < result.minLatency) result.minLatency = latency;
            
            flowCount++;
        }
        
        result.txPackets += i->second.txPackets;
        result.rxPackets += i->second.rxPackets;
        result.lostPackets += i->second.lostPackets;
    }

    std::cout << "Total flows counted: " << flowCount << std::endl;
    std::cout << "===================\n" << std::endl;
    
    if (flowCount > 0) {
        result.avgLatency /= flowCount;
        result.avgThroughput = totalThroughput;
        result.jitter /= flowCount;
    }

    if (burstFlowCount > 0) {
        result.avgLatencyDuringBurst /= burstFlowCount;
    }
    
    if (result.minLatency == std::numeric_limits<double>::max()) {
        result.minLatency = 0;
    }
    
    result.packetLossRatio = (result.txPackets > 0) ? 
                             (double)result.lostPackets / result.txPackets * 100.0 : 0.0;
    
    if (!isTestRun) {
        g_allResults.push_back(result);
    }
    
    std::cout << "Run " << runNumber << " completed: "
              << "Latency=" << std::fixed << std::setprecision(2) << result.avgLatency << "ms, "
              << "Throughput=" << result.avgThroughput << "Mbps, "
              << "Loss=" << result.packetLossRatio << "%";
    
    if (burstMode) {
        std::cout << " | BURST: Lat=" << result.avgLatencyDuringBurst << "ms, "
                  << "MaxLat=" << result.maxLatencyDuringBurst << "ms, "
                  << "Lost=" << result.lostPacketsDuringBurst;
    }
    
    std::cout << std::endl;
    
    Simulator::Destroy();
}

void SaveResultsToCSV(std::string filename)
{
    std::ofstream outFile(filename);
    outFile << "Scheduler,Distance_km,Run,Avg_Latency_ms,Max_Latency_ms,Min_Latency_ms,"
            << "Avg_Throughput_Mbps,Packet_Loss_Ratio_%,Jitter_ms,"
            << "Burst_Avg_Latency_ms,Burst_Max_Latency_ms,Burst_Lost_Packets,"
            << "TX_Packets,RX_Packets,Lost_Packets\n";
    
    for (const auto& result : g_allResults) {
        outFile << result.schedulerType << "," << result.distance << "," << result.runNumber << ","
                << std::fixed << std::setprecision(4)
                << result.avgLatency << "," << result.maxLatency << "," << result.minLatency << ","
                << result.avgThroughput << "," << result.packetLossRatio << "," << result.jitter << ","
                << result.avgLatencyDuringBurst << "," << result.maxLatencyDuringBurst << ","
                << result.lostPacketsDuringBurst << ","
                << result.txPackets << "," << result.rxPackets << "," << result.lostPackets << "\n";
    }
    outFile.close();
    std::cout << "\nResults saved to: " << filename << std::endl;
}

void CalculateAndPrintAverages()
{
    std::map<std::string, std::map<uint32_t, std::vector<SimulationStats>>> groupedResults;
    for (const auto& result : g_allResults) {
        groupedResults[result.schedulerType][result.distance].push_back(result);
    }
    
    std::cout << "\n========== AVERAGE RESULTS ==========\n";
    for (const auto& schedulerGroup : groupedResults) {
        std::string scheduler = schedulerGroup.first;
        for (const auto& distanceGroup : schedulerGroup.second) {
            uint32_t distance = distanceGroup.first;
            const auto& results = distanceGroup.second;
            if (results.empty()) continue;
            
            double avgLatency = 0, avgThroughput = 0, avgLoss = 0, avgJitter = 0;
            double avgBurstLat = 0, avgBurstMaxLat = 0, avgBurstLost = 0;
            double maxLatency = 0, minLatency = std::numeric_limits<double>::max();
            
            for (const auto& r : results) {
                avgLatency += r.avgLatency;
                avgThroughput += r.avgThroughput;
                avgLoss += r.packetLossRatio;
                avgJitter += r.jitter;
                avgBurstLat += r.avgLatencyDuringBurst;
                avgBurstMaxLat += r.maxLatencyDuringBurst;
                avgBurstLost += r.lostPacketsDuringBurst;
                if (r.maxLatency > maxLatency) maxLatency = r.maxLatency;
                if (r.minLatency < minLatency) minLatency = r.minLatency;
            }
            if (minLatency == std::numeric_limits<double>::max()) minLatency = 0;
            
            size_t count = results.size();
            avgLatency /= count;
            avgThroughput /= count;
            avgLoss /= count;
            avgJitter /= count;
            avgBurstLat /= count;
            avgBurstMaxLat /= count;
            avgBurstLost /= count;
            
            std::cout << "\n" << scheduler << " - " << distance << " km:"
                      << "\n  Avg Latency: " << std::fixed << std::setprecision(2) << avgLatency << " ms"
                      << "\n  Max Latency: " << maxLatency << " ms"
                      << "\n  Min Latency: " << minLatency << " ms"
                      << "\n  Avg Throughput: " << avgThroughput << " Mbps"
                      << "\n  Avg Packet Loss: " << avgLoss << " %"
                      << "\n  Avg Jitter: " << avgJitter << " ms";
            
            if (g_burstMode) {
                std::cout << "\n  Burst Avg Latency: " << avgBurstLat << " ms"
                          << "\n  Burst Max Latency: " << avgBurstMaxLat << " ms"
                          << "\n  Burst Avg Lost Packets: " << avgBurstLost;
            }
            
            std::cout << std::endl;
        }
    }
}

int main(int argc, char *argv[])
{
    std::string mode = "test";
    uint32_t distance = 30;
    bool burstMode = false;
    
    CommandLine cmd;
    cmd.AddValue("mode", "Simulation mode: 'test' or 'full'", mode);
    cmd.AddValue("distance", "Distance in km (30, 60, or 120)", distance);
    cmd.AddValue("burst", "Enable burst traffic (0=off, 1=on)", burstMode);
    cmd.Parse(argc, argv);
    
    if (distance != 30 && distance != 60 && distance != 120) {
        std::cerr << "Error: Distance must be 30, 60, or 120 km" << std::endl;
        return 1;
    }
    
    g_uniformRv = CreateObject<UniformRandomVariable>();
    g_burstMode = burstMode;
    uint32_t seed = static_cast<uint32_t>(std::time(nullptr));
    RngSeedManager::SetSeed(seed);
    
    LogComponentEnable("TelesurgerySimulation", LOG_LEVEL_INFO);
    
    std::vector<std::string> schedulers = {"Hnns", "Pf", "RoundRobin"};
    
    if (mode == "test") {
        std::cout << "========== TEST RUN MODE ==========\n";
        std::cout << "Burst Mode: " << (burstMode ? "ENABLED" : "DISABLED") << "\n";
        std::cout << "Running 2 test simulations per scheduler...\n\n";
        
        for (const auto& scheduler : schedulers) {
            std::cout << "\nTesting " << scheduler << " scheduler...\n";
            for (uint32_t run = 1; run <= 2; run++) {
                RngSeedManager::SetRun(run);
                RunSimulation(scheduler, distance, run, true, burstMode);
            }
        }
        std::cout << "\n========== TEST RUN COMPLETED ==========\n";
        
    } else if (mode == "full") {
        std::cout << "========== FULL RUN MODE ==========\n";
        std::cout << "Burst Mode: " << (burstMode ? "ENABLED" : "DISABLED") << "\n";
        std::cout << "Running 50 simulations per scheduler at " << distance << " km...\n\n";
        
        std::time_t now = std::time(nullptr);
        char timestamp[100];
        std::strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", std::localtime(&now));
        
        std::string burstStr = burstMode ? "_burst" : "";
        std::string csvFilename = "telesurgery_results_" + std::to_string(distance) + "km" 
                                  + burstStr + "_" + std::string(timestamp) + ".csv";
        
        uint32_t totalRuns = schedulers.size() * 50;
        uint32_t currentRun = 0;
        
        for (const auto& scheduler : schedulers) {
            std::cout << "\n--- Running " << scheduler << " scheduler ---\n";
            for (uint32_t run = 1; run <= 50; run++) {
                currentRun++;
                RngSeedManager::SetRun(run);
                std::cout << "Progress: " << currentRun << "/" << totalRuns << " ";
                RunSimulation(scheduler, distance, run, false, burstMode);
            }
        }
        
        SaveResultsToCSV(csvFilename);
        CalculateAndPrintAverages();
        
        std::cout << "\n========== FULL RUN COMPLETED ==========\n";
        std::cout << "Total simulations: " << totalRuns << "\n";
        std::cout << "Results saved to: " << csvFilename << "\n";
    }
    
    return 0;
}
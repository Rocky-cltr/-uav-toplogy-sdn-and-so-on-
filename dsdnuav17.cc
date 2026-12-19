#include <ns3/network-module.h>
#include <ns3/wifi-module.h>
#include <ns3/mobility-module.h>
#include <ns3/ofswitch13-module.h>
#include <ns3/internet-module.h>
#include <ns3/applications-module.h>
#include <ns3/csma-module.h>
#include <ns3/flow-monitor-module.h>
#include <ns3/animation-interface.h>
#include <ns3/aodv-module.h>
#include <limits>
#include "ns3/ipv4-address.h"
#include <random>
#include <unordered_set>
#include <ns3/core-module.h> 

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("UavSdnNetwork");
void ModifyFlowRules(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode);
void ApplyTrafficShaping(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, uint32_t rateLimit);
void ProvisionQoS(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, uint32_t priorityLevel);
void ApplySecurityPolicies(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, std::string action);
bool isCongested(Ipv4Address srcNode, Ipv4Address dstNode);
void UpdateNetworkTopology(Ptr<OFSwitch13InternalHelper> of13Helper, FlowMonitorHelper &flowHelper);
void ApplyEnhancedQoS(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, std::string protocol, uint32_t priorityLevel);
void MonitorAndAdjustFlow(Ptr<FlowMonitor> monitor, Ptr<OFSwitch13InternalHelper> of13Helper, FlowMonitorHelper &flowHelper);
void PeriodicNetworkUpdate(Ptr<OFSwitch13InternalHelper> of13Helper, Ptr<FlowMonitor> monitor, FlowMonitorHelper* flowHelper);
// Drone class for service handling and mobility enhancements
class Drone {
public:
    Drone(uint32_t id, const std::vector<std::string>& services, double workload = 0.0)
        : m_id(id), m_services(services), m_workload(workload), m_available(true) {}

    bool CanProvideService(const std::string& requestedService) const {
        return m_available && (std::find(m_services.begin(), m_services.end(), requestedService) != m_services.end());
    }

    void AssignService(uint32_t groundDeviceId, const std::string& service, double load = 1.0) {
        m_servicesBeingProvided[service].insert(groundDeviceId); // Add the ground device to the set of clients for this service
        m_workload += load;
    }

    void ReleaseService(uint32_t groundDeviceId, const std::string& service) {
        m_servicesBeingProvided[service].erase(groundDeviceId); // Remove the ground device
        if (m_servicesBeingProvided[service].empty()) {
            m_workload = 0.0;
        } else {
            m_workload -= 1.0;
        }
    }

    bool IsProvidingService(uint32_t groundDeviceId, const std::string& service) const {
        return m_servicesBeingProvided.count(service) && m_servicesBeingProvided.at(service).count(groundDeviceId);
    }

    const std::map<std::string, std::set<uint32_t>>& GetServicesBeingProvided() const {
        return m_servicesBeingProvided;
    }

    uint32_t GetGroundDeviceId(const std::string& service) const {
        if (m_servicesBeingProvided.count(service) && !m_servicesBeingProvided.at(service).empty()) {
            return *m_servicesBeingProvided.at(service).begin(); // Return the first ground device ID for the service
        }
        return std::numeric_limits<uint32_t>::max(); // Indicate that no ground device ID is available
    }

    uint32_t GetId() const { return m_id; }
    double GetWorkload() const { return m_workload; }
    bool IsAvailable() const { return m_available; }
    const std::vector<std::string>& GetServices() const { return m_services; }
    const std::string& GetCurrentService() const { return m_currentService; }

private:
    uint32_t m_id;
    std::vector<std::string> m_services;    // List of services supported by the drone
    double m_workload;
    bool m_available;
    std::string m_currentService;
    std::map<std::string, std::set<uint32_t>> m_servicesBeingProvided;
};
uint32_t FindOptimalDrone(std::vector<Drone>& drones, const std::string& requestedService) {
    uint32_t optimalDrone = std::numeric_limits<uint32_t>::max();
    double minWorkload = std::numeric_limits<double>::max();
    for (const auto& drone : drones) {
        if (drone.CanProvideService(requestedService) && drone.IsAvailable()) {
            if (drone.GetWorkload() < minWorkload) {
                minWorkload = drone.GetWorkload();
                optimalDrone = drone.GetId();
           }  } }
    return optimalDrone;}
std::vector<uint32_t> FindMultiHopPath(
    const std::vector<Drone>& drones,
    uint32_t srcDroneId,
    uint32_t dstDroneId) {
    std::vector<uint32_t> path; 
    std::map<uint32_t, bool> visited; 
    for (const auto& drone : drones) {
        visited[drone.GetId()] = false;
    }
    std::queue<uint32_t> queue;
    std::map<uint32_t, uint32_t> parent; 
    queue.push(srcDroneId);
    visited[srcDroneId] = true;

    while (!queue.empty()) {
        uint32_t current = queue.front();
        queue.pop();

        if (current == dstDroneId) {
            // Destination found! Trace back the path
            uint32_t temp = dstDroneId;
            while (temp != srcDroneId) {
                path.insert(path.begin(), temp); // Add to the start of the path
                temp = parent[temp]; // Move backward along the path
            }
            path.insert(path.begin(), srcDroneId);
            return path; // Return the complete path
        }
        for (const auto& drone : drones) {
            if (!visited[drone.GetId()] && drone.IsAvailable()) {
                parent[drone.GetId()] = current; 
                queue.push(drone.GetId()); 
                visited[drone.GetId()] = true; 
           }   } }

    return {}; 
}
void MonitorAndRedistributeWorkload(std::vector<Drone>& drones) {
    for (auto& drone : drones) {
        if (!drone.IsAvailable() && drone.GetWorkload() > 5.0) { // Example overload threshold
            NS_LOG_UNCOND("Drone " << drone.GetId() << " is overloaded. Redistributing service: " << drone.GetCurrentService());
            std::string serviceToReassign = drone.GetCurrentService(); // Store the service to reassign
            uint32_t groundDeviceId = drone.GetGroundDeviceId(serviceToReassign); // Get the ground device ID associated with the service
            if (groundDeviceId != std::numeric_limits<uint32_t>::max()) {
                drone.ReleaseService(groundDeviceId, serviceToReassign); // Release current service with the correct arguments
                bool reassigned = false;
                for (auto& otherDrone : drones) {
                    if (otherDrone.CanProvideService(serviceToReassign) && otherDrone.IsAvailable()) {
                        otherDrone.AssignService(groundDeviceId, serviceToReassign); // Reassign service to another drone
                        NS_LOG_UNCOND("Service " << serviceToReassign << " reassigned to Drone " << otherDrone.GetId());
                        reassigned = true;
                        break;
                    }
                }
                if (!reassigned) {
                    NS_LOG_UNCOND("Failed to reassign service " << serviceToReassign << " from Drone " << drone.GetId());
                }
            } else {
                NS_LOG_UNCOND("No ground device ID available for service " << serviceToReassign << " on Drone " << drone.GetId());
            }
        }
    }
    Simulator::Schedule(Seconds(5.0), &MonitorAndRedistributeWorkload, drones); // Schedule the next check
}
class ServiceRequestApp : public Application {
public:
    ServiceRequestApp() : m_requestSent(false), m_requestProbability(0.0) {}
    virtual ~ServiceRequestApp() {}

    // Set the request probability (used to control request likelihood)
    void SetRequestProbability(double probability) {
        m_requestProbability = probability;
    }

    void Setup(uint32_t deviceId, const std::string& requestedService, std::vector<Drone>& drones) {
        m_deviceId = deviceId;
        m_requestedService = requestedService;
        m_drones = &drones;
    }

    std::string GetRequestedService() const {
        return m_requestedService;
    }

protected:
    virtual void StartApplication() override {
        if (!m_requestSent) {
            // Randomly determine if the request should be sent based on probability
            double randValue = (rand() % 100) / 100.0; // Random value between 0 and 1
            if (randValue < m_requestProbability) {
                NS_LOG_UNCOND("Ground Device " << m_deviceId << " requesting service: " << m_requestedService);
                ForwardServiceRequestToDrone(m_deviceId, m_requestedService);
                m_requestSent = true;
            } else {
                NS_LOG_UNCOND("Ground Device " << m_deviceId << " not requesting service (probability check failed).");
            }
        }
    }

private:
    uint32_t m_deviceId;
    std::string m_requestedService;
    bool m_requestSent;
    double m_requestProbability;  // Probability of sending a request
    std::vector<Drone>* m_drones;
   void ForwardServiceRequestToDrone(uint32_t groundDeviceId, const std::string& requestedService) {
    uint32_t srcDrone = 0;
    uint32_t dstDrone = FindOptimalDrone(*m_drones, requestedService);

    if (dstDrone != std::numeric_limits<uint32_t>::max()) {
        std::vector<uint32_t> path = FindMultiHopPath(*m_drones, srcDrone, dstDrone);
        if (!path.empty()) {
            NS_LOG_UNCOND("Multi-hop path found: ");
            for (const auto& droneId : path) {
                NS_LOG_UNCOND(" -> Drone " << droneId);
            }

            for (auto& drone : *m_drones) {
                if (drone.GetId() == dstDrone) {
                    drone.AssignService(groundDeviceId, requestedService); // Always assign the service
                    NS_LOG_UNCOND("Drone " << dstDrone << " assigned to handle service " << requestedService << " for Ground Device " << groundDeviceId);
                    break;
                }
            }
        } else {
            NS_LOG_UNCOND("No multi-hop path found for the requested service.");
        }
    } else {
        NS_LOG_UNCOND("No drones available for the requested service.");
    }
}};
// Determines optimal positions for drones based on load and traffic patterns
Vector DetermineOptimalPosition(uint32_t droneId) {
    return Vector(droneId * 100, 0, 100);  // Position based on drone ID
}
void AssignStrategicPositions(NodeContainer& uavNodes, std::vector<Drone>& drones) {
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<Node> uav = uavNodes.Get(i);
        Ptr<ConstantPositionMobilityModel> mobility = uav->GetObject<ConstantPositionMobilityModel>();
        if (mobility) {
            Vector position = DetermineOptimalPosition(drones[i].GetId());
            mobility->SetPosition(position);
        } else {
            NS_LOG_UNCOND("Failed to set position for UAV " << i << " (mobility model not set).");
        }  }}

// Functions for network flow adjustment and QoS provision
void DynamicRoutingPolicy(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode) {
    if (isCongested(srcNode, dstNode)) {
        NS_LOG_UNCOND("Network congestion detected. Adjusting flow rules for optimal path...");
        ModifyFlowRules(of13Helper, srcNode, dstNode);
    }
}

void ModifyFlowRules(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode) {
    if (isCongested(srcNode, dstNode)) {
        NS_LOG_UNCOND("Modifying flow rules due to congestion between nodes " << srcNode << " and " << dstNode);
    }
}

void ApplyTrafficShaping(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, uint32_t rateLimit) {
    NS_LOG_UNCOND("Applying traffic shaping (rate limit " << rateLimit << " kbps) for node " << nodeId);
}

void ProvisionQoS(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, uint32_t priorityLevel) {
    NS_LOG_UNCOND("Provisioning QoS (priority " << priorityLevel << ") for node " << nodeId);
}

void MonitorAndAdjustFlow(Ptr<FlowMonitor> monitor, Ptr<OFSwitch13InternalHelper> of13Helper, FlowMonitorHelper &flowHelper) {
    if (monitor) {
        monitor->CheckForLostPackets();
        NS_LOG_UNCOND("Adjusting flow based on monitor data...");
        
        // Apply traffic shaping and QoS
        ApplyTrafficShaping(of13Helper, 1, 1000);  // Limit traffic to 1000 kbps
        ProvisionQoS(of13Helper, 1, 1);            // Set high priority for node 1
    }
}

// Updates network topology periodically
void PeriodicNetworkUpdate(Ptr<OFSwitch13InternalHelper> of13Helper, Ptr<FlowMonitor> monitor, FlowMonitorHelper* flowHelper) {
    MonitorAndAdjustFlow(monitor, of13Helper, *flowHelper);
    UpdateNetworkTopology(of13Helper, *flowHelper);
}

// Checks traffic load between nodes
double getTrafficLoad(ns3::Ipv4Address srcNode, ns3::Ipv4Address dstNode) {
    return 0.5;  // Placeholder value for traffic load
}

// Detects network congestion
bool isCongested(ns3::Ipv4Address srcNode, ns3::Ipv4Address dstNode) {
    double trafficLoad = getTrafficLoad(srcNode, dstNode);
    double congestionThreshold = 1000.0;
    return trafficLoad > congestionThreshold;
}

// Updates network topology in case of congestion or network issues
void UpdateNetworkTopology(Ptr<OFSwitch13InternalHelper> of13Helper, FlowMonitorHelper &flowHelper) {
    NS_LOG_UNCOND("Updating network topology...");

    Ipv4Address srcNode = Ipv4Address("10.1.1.1");
    Ipv4Address dstNode = Ipv4Address("10.1.1.2");
    
    if (isCongested(srcNode, dstNode)) {
        NS_LOG_UNCOND("Congestion detected between " << srcNode << " and " << dstNode);
        ModifyFlowRules(of13Helper, srcNode, dstNode);
    }

    uint32_t nodeId = 1;
    uint32_t rateLimit = 1000;
    ApplyTrafficShaping(of13Helper, nodeId, rateLimit);

    uint32_t priorityLevel = 10;
    ProvisionQoS(of13Helper, nodeId, priorityLevel);

    ApplySecurityPolicies(of13Helper, nodeId, "block");

    Ptr<FlowMonitor> monitor = flowHelper.InstallAll();
    if (monitor) {
        NS_LOG_UNCOND("Monitoring flow data and adjusting topology...");
        MonitorAndAdjustFlow(monitor, of13Helper, flowHelper);
    }

    NS_LOG_UNCOND("Network topology updated successfully.");
}
int main(int argc, char *argv[]) {
    LogComponentEnable("UavSdnNetwork", LOG_LEVEL_ALL);
    CommandLine cmd;
    cmd.Parse(argc, argv);

    // Setting up nodes
    NodeContainer uavNodes, controllerNode, groundDeviceNodes;
    uavNodes.Create(20);
    controllerNode.Create(1);
    groundDeviceNodes.Create(1000);
    std::vector<Drone> drones;
std::unordered_set<uint32_t> highLoadDrones;  
for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
     std::vector<std::string> services = {"Service0", "Service1", "Service2"};
    bool isHighLoad = (rand() % 100 < 20);  
    if (isHighLoad) {
        highLoadDrones.insert(i);
    }
     drones.emplace_back(i, services); 
}
    // Wireless setup
    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211a);
    WifiMacHelper wifiMac;
    wifiMac.SetType("ns3::AdhocWifiMac");
    YansWifiPhyHelper wifiPhy;
    YansWifiChannelHelper wifiChannel;
    wifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    wifiChannel.AddPropagationLoss("ns3::FriisPropagationLossModel");
    wifiPhy.SetChannel(wifiChannel.Create());
    NetDeviceContainer wifiDevices = wifi.Install(wifiPhy, wifiMac, uavNodes);
     NetDeviceContainer groundDevices = wifi.Install(wifiPhy, wifiMac, groundDeviceNodes);

    // UAV Mobility setup with RandomWalk2dMobilityModel
    MobilityHelper mobilityUAV;
    mobilityUAV.SetMobilityModel("ns3::RandomWalk2dMobilityModel",
        "Mode", StringValue("Time"),
        "Time", TimeValue(Seconds(1.0)),
        "Speed", StringValue("ns3::ConstantRandomVariable[Constant=5.0]"),
        "Bounds", RectangleValue(Rectangle(-500, 500, -500, 500)));
    mobilityUAV.Install(uavNodes);

    // Adding applications to ground devices
    std::unordered_map<uint32_t, std::vector<uint32_t>> droneToDeviceMap;

for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
    uint32_t assignedDrone = i % uavNodes.GetN();  // Assign devices cyclically
    if (highLoadDrones.count(assignedDrone)) {
        // Add more devices to high-load drones
        for (int j = 0; j < 10; ++j) {
            droneToDeviceMap[assignedDrone].push_back(i);
        }
    } else {
        droneToDeviceMap[assignedDrone].push_back(i);
    }
}
    // Ground Devices and Applications
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        Ptr<Node> groundDevice = groundDeviceNodes.Get(i);
        Ptr<ServiceRequestApp> serviceApp = CreateObject<ServiceRequestApp>();
        if (!serviceApp) {
            NS_LOG_UNCOND("Failed to create ServiceRequestApp for ground device " << i);
            return 1;
        }
        std::string serviceName = "Service" + std::to_string(i % 3);
        serviceApp->Setup(i, serviceName, drones);
         
          if (highLoadDrones.count(i % uavNodes.GetN())) {
        serviceApp->SetRequestProbability(0.5);  
    } else {
        serviceApp->SetRequestProbability(0.05);  
    }
        groundDevice->AddApplication(serviceApp);
        serviceApp->SetStartTime(Seconds(1.0));
        serviceApp->SetStopTime(Seconds(99.0)); 
    }
    // Ground device mobility (fixed positions)
    MobilityHelper mobilityGround;
    mobilityGround.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobilityGround.Install(groundDeviceNodes);
    // AODV setup
    AodvHelper aodv;
    InternetStackHelper internet;
    internet.SetRoutingHelper(aodv); 
    internet.Install(uavNodes);
    internet.Install(controllerNode);
    internet.Install(groundDeviceNodes);
    // IP configuration
    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.0.0.0", "255.255.0.0");
    Ipv4InterfaceContainer uavInterfaces = ipv4.Assign(wifiDevices);
    Ipv4InterfaceContainer groundDeviceInterfaces = ipv4.Assign(groundDevices);

    // OpenFlow Switch setup
    NodeContainer switchNodes;
    switchNodes.Create(1);

    Ptr<OFSwitch13InternalHelper> of13Helper = CreateObject<OFSwitch13InternalHelper>();
    if (!of13Helper) {
        NS_LOG_UNCOND("Failed to create OFSwitch13InternalHelper.");
        return 1;
    }
    of13Helper->InstallController(controllerNode.Get(0));

    CsmaHelper csma;
    csma.SetChannelAttribute("DataRate", DataRateValue(DataRate("100Mbps")));
    csma.SetChannelAttribute("Delay", TimeValue(MilliSeconds(2)));
    NetDeviceContainer switchDevices1 = csma.Install(switchNodes.Get(0));
    of13Helper->InstallSwitch(switchNodes.Get(0), switchDevices1);

    // Setup Echo Server and Client
    UdpEchoServerHelper echoServer(9); // Use the same port as in the client
ApplicationContainer serverApps;
for(uint32_t i = 0; i < uavNodes.GetN(); ++i){
    serverApps.Add(echoServer.Install(uavNodes.Get(i)));
}
serverApps.Start(Seconds(1.0));
serverApps.Stop(Seconds(10.0));

    UdpEchoClientHelper echoClient(uavInterfaces.GetAddress(1), 9);
    echoClient.SetAttribute("MaxPackets", UintegerValue(5));
    echoClient.SetAttribute("Interval", TimeValue(Seconds(1.0)));
    echoClient.SetAttribute("PacketSize", UintegerValue(1024));
    ApplicationContainer clientApps = echoClient.Install(uavNodes.Get(2));
    clientApps.Start(Seconds(2.0));
    clientApps.Stop(Seconds(90.0));

    // FlowMonitor setup
   FlowMonitorHelper flowHelper;
    Ptr<FlowMonitor> monitor = flowHelper.InstallAll();
    
    if (!monitor) {
        NS_LOG_UNCOND("Failed to create FlowMonitor.");
        return 1;
    }
    // Animation setup
    AnimationInterface anim("uav_sdn_network4.xml");
    anim.SetMaxPktsPerTraceFile(1000000);
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        anim.UpdateNodeColor(groundDeviceNodes.Get(i), 255, 255, 0);
        anim.UpdateNodeDescription(groundDeviceNodes.Get(i), "Ground Device");
    }
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        anim.UpdateNodeColor(uavNodes.Get(i), 0, 0, 255);
        anim.UpdateNodeDescription(uavNodes.Get(i), "UAV");
    }
    anim.UpdateNodeColor(controllerNode.Get(0), 255, 0, 0);
    anim.UpdateNodeDescription(controllerNode.Get(0), "Controller");
    for (uint32_t i = 0; i < switchNodes.GetN(); ++i) {
        anim.UpdateNodeColor(switchNodes.Get(i), 0, 255, 0);
        anim.UpdateNodeDescription(switchNodes.Get(i), "Switch");
    }
    // Schedule periodic updates for network flow and monitoring
    Simulator::Schedule(Seconds(20.0), &PeriodicNetworkUpdate, of13Helper, monitor, &flowHelper);
    // Run the simulation
    Simulator::Stop(Seconds(100.0));
    Simulator::Run();
    monitor->SerializeToXmlFile("flow-monitor-results.xml", true, true);
    // Flow statistics output
Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier());
if (classifier) {
    std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats();
    for (const auto& flow : stats) {
        Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(flow.first);
        NS_LOG_UNCOND("Flow ID: " << flow.first);
        NS_LOG_UNCOND("  Source Address: " << t.sourceAddress << " Destination Address: " << t.destinationAddress);
        NS_LOG_UNCOND("  Total Packets Sent: " << flow.second.txPackets);
        NS_LOG_UNCOND("  Total Packets Received: " << flow.second.rxPackets);
        NS_LOG_UNCOND("  Lost Packets: " << flow.second.lostPackets);
        double duration = flow.second.timeLastRxPacket.GetSeconds() - flow.second.timeFirstTxPacket.GetSeconds();
        if (duration > 0 && flow.second.rxBytes > 0) {
            NS_LOG_UNCOND("  Throughput (Kbps): " << (flow.second.rxBytes * 8.0) / duration / 1000);
        } else {
            NS_LOG_UNCOND("  Throughput (Kbps): 0"); // Handle cases where no data was received or time is zero.
        }
        if (flow.second.rxPackets > 0) {
            NS_LOG_UNCOND("  Mean Packet Delay (ms): " << (flow.second.delaySum.GetMilliSeconds() / flow.second.rxPackets));
        } else {
            NS_LOG_UNCOND("  Mean Packet Delay (ms): 0");
        }
        if (flow.second.rxPackets > 0) {
            NS_LOG_UNCOND("  Jitter (ms): " << (flow.second.jitterSum.GetMilliSeconds() / flow.second.rxPackets));
        } else {
            NS_LOG_UNCOND("  Jitter (ms): 0");
        }
        if(flow.second.txPackets + flow.second.lostPackets > 0){
            NS_LOG_UNCOND("  Packet Loss Ratio: " << (flow.second.lostPackets / (double)(flow.second.txPackets + flow.second.lostPackets)) * 100 << "%");
        }
        else{
            NS_LOG_UNCOND("  Packet Loss Ratio: 0%");
        }}}
    // Destroy the simulator
    Simulator::Destroy();
    return 0;
}
// Function definition at the end of the file
void ApplySecurityPolicies(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, std::string action) {
    NS_LOG_UNCOND("Applying security policies for node " << nodeId << " with action: " << action);
    // Implement your security policy logic here
    if (action == "block") {
        NS_LOG_UNCOND("Blocking traffic for node " << nodeId);
        // Implement blocking logic here
    } else if (action == "allow") {
        NS_LOG_UNCOND("Allowing traffic for node " << nodeId);
        // Implement allowing logic here
    }
}  

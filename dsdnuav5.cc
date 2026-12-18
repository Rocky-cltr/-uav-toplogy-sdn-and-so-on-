#include <ns3/core-module.h>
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
#include <iostream>
#include <vector>
#include <map>
using namespace ns3;

NS_LOG_COMPONENT_DEFINE("RobustDecentralizedSdUavNetwork");

// --- Data Structures ---
struct Service {
    std::string name;
    uint32_t id;
};

class Drone {
public:
    Drone(uint32_t id, const std::vector<Service>& services)
        : m_id(id), m_services(services), m_available(true) {}

    uint32_t GetId() const { return m_id; }

    bool CanProvideService(const std::string& serviceName) const {
        for (const auto& service : m_services) {
            if (service.name == serviceName) {
                return true;
            }
        }
        return false;
    }

    void AssignService() { m_available = false; }
    void ReleaseService() { m_available = true; }

    bool IsAvailable() const { return m_available; }

private:
    uint32_t m_id;
    std::vector<Service> m_services;
    bool m_available;
};

struct Domain {
    Ptr<Node> controller;
    std::vector<Ptr<Node>> managedNodes; // UAVs and switches
    std::vector<Drone> drones;
    std::vector<Ptr<Node>> groundDevices;
};

std::vector<Domain> domains;

// --- Function Declarations ---
uint32_t FindOptimalDrone(const std::vector<Drone>& drones, const std::string& requestedService);
void ForwardRequestToAnotherDomain(int srcDomain, int dstDomain, const std::string& serviceName);
void HandleServiceRequest(int domainIndex, uint32_t requestingDeviceId, const std::string& requestedService);
Ptr<Node> FindNextHop(Ptr<Node> sourceNode, Ptr<Node> targetNode, const std::vector<Ptr<Node>>& uavNodes);
void ForwardRequest(Ptr<Node> sourceNode, Ptr<Node> targetNode, const std::string& serviceName,
                    const std::vector<Ptr<Node>>& uavNodes);
void AssignNodesToDomains(NodeContainer uavNodes, NodeContainer switchNodes, NodeContainer groundDeviceNodes,
                          NodeContainer controllerNodes, std::vector<std::vector<Service>> services);

// --- Function Definitions ---

uint32_t FindOptimalDrone(const std::vector<Drone>& drones, const std::string& requestedService) {
    for (const auto& drone : drones) {
        if (drone.CanProvideService(requestedService) && drone.IsAvailable()) {
            return drone.GetId();
        }
    }
    return std::numeric_limits<uint32_t>::max(); // No suitable drone found
}

void ForwardRequestToAnotherDomain(int srcDomain, int dstDomain, const std::string& serviceName) {
    if (srcDomain >= 0 && dstDomain >= 0 && srcDomain != dstDomain) {
        NS_LOG_UNCOND("Domain " << srcDomain << " forwarding service request to Domain " << dstDomain
                                << " for service: " << serviceName);
    }
}

void HandleServiceRequest(int domainIndex, uint32_t requestingDeviceId, const std::string& requestedService) {
    auto& domain = domains[domainIndex];

    NS_LOG_UNCOND("Ground Device " << requestingDeviceId << " requesting service: " << requestedService
                                   << " in Domain " << domainIndex);

    uint32_t targetDroneId = FindOptimalDrone(domain.drones, requestedService);
    if (targetDroneId != std::numeric_limits<uint32_t>::max()) {
        NS_LOG_UNCOND("Service " << requestedService << " provided by Drone " << targetDroneId
                                  << " in Domain " << domainIndex);
        for (auto& drone : domain.drones) {
            if (drone.GetId() == targetDroneId) {
                drone.AssignService();
                break;
            }
        }
    } else {
        NS_LOG_UNCOND("Service " << requestedService << " not available in Domain " << domainIndex
                                  << ". Searching other domains...");
        for (size_t i = 0; i < domains.size(); ++i) {
            if (i != (size_t)domainIndex) {
                ForwardRequestToAnotherDomain(domainIndex, i, requestedService);
                return;
            }
        }
        NS_LOG_UNCOND("Service " << requestedService << " cannot be provided by any domain.");
    }
}

Ptr<Node> FindNextHop(Ptr<Node> sourceNode, Ptr<Node> targetNode, const std::vector<Ptr<Node>>& uavNodes) {
    Ptr<Node> nextHop = nullptr;
    double minDistance = std::numeric_limits<double>::max();

    Ptr<ConstantPositionMobilityModel> targetMobility = targetNode->GetObject<ConstantPositionMobilityModel>();
    Vector targetPosition = targetMobility->GetPosition();

    for (auto& uav : uavNodes) {
        if (uav == sourceNode) continue;

        Ptr<ConstantPositionMobilityModel> mobility = uav->GetObject<ConstantPositionMobilityModel>();
        Vector position = mobility->GetPosition();

        double distance = CalculateDistance(position, targetPosition);
        if (distance < minDistance) {
            minDistance = distance;
            nextHop = uav;
        }
    }

    return nextHop;
}

void ForwardRequest(Ptr<Node> sourceNode, Ptr<Node> targetNode, const std::string& serviceName,
                    const std::vector<Ptr<Node>>& uavNodes) {
    if (sourceNode == targetNode) {
        NS_LOG_UNCOND("Service request for " << serviceName << " delivered to target drone " << targetNode->GetId());
        return;
    }

    Ptr<Node> nextHop = FindNextHop(sourceNode, targetNode, uavNodes);
    if (!nextHop) {
        NS_LOG_UNCOND("No valid next hop found for service request. Request dropped.");
        return;
    }

    NS_LOG_UNCOND("Forwarding service request from " << sourceNode->GetId() << " to next hop " << nextHop->GetId());
    Simulator::Schedule(Seconds(0.5), &ForwardRequest, nextHop, targetNode, serviceName, uavNodes);
}

void AssignNodesToDomains(NodeContainer uavNodes, NodeContainer switchNodes, NodeContainer groundDeviceNodes,
                          NodeContainer controllerNodes, std::vector<std::vector<Service>> services) {
    for (size_t i = 0; i < controllerNodes.GetN(); ++i) {
        Domain domain;
        domain.controller = controllerNodes.Get(i);

        for (size_t j = i * 10; j < (i + 1) * 10 && j < uavNodes.GetN(); ++j) {
            domain.managedNodes.push_back(uavNodes.Get(j));
            domain.drones.emplace_back(uavNodes.Get(j)->GetId(), services[j % services.size()]);
        }

        for (size_t j = i * 2; j < (i + 1) * 2 && j < switchNodes.GetN(); ++j) {
            domain.managedNodes.push_back(switchNodes.Get(j));
        }

        for (size_t j = i * 5; j < (i + 1) * 5 && j < groundDeviceNodes.GetN(); ++j) {
            domain.groundDevices.push_back(groundDeviceNodes.Get(j));
        }

        domains.push_back(domain);
    }
}


std::map<uint32_t, std::vector<Vector>> globalNetworkView; 
void UpdateGlobalView(uint32_t domainId, const std::vector<Vector>& positions) {
    globalNetworkView[domainId] = positions;
    NS_LOG_UNCOND("Updated global view for Domain " << domainId);
}

void SynchronizeGlobalView() {
    for (const auto& domain : domains) {
        std::vector<Vector> positions;
        for (const auto& uav : domain.drones) {
            Ptr<ConstantPositionMobilityModel> mobility = 
                NodeList::GetNode(uav.GetId())->GetObject<ConstantPositionMobilityModel>();
            positions.push_back(mobility->GetPosition());
        }
        UpdateGlobalView(domain.controller->GetId(), positions);
    }
    Simulator::Schedule(Seconds(5.0), &SynchronizeGlobalView); // Periodic updates
}
void MonitorControllerHealth(Ptr<Node> primaryController, Ptr<Node> backupController, uint32_t primaryDomainId, uint32_t backupDomainId) {
    static bool primaryActive = true;
    if (!primaryActive) {
        NS_LOG_UNCOND("Primary controller failed! Backup controller assuming responsibility...");
        auto& backupDomain = domains[backupDomainId];
        auto& primaryDomain = domains[primaryDomainId];
        backupDomain.managedNodes.insert(
            backupDomain.managedNodes.end(),
            primaryDomain.managedNodes.begin(),
            primaryDomain.managedNodes.end()
        );

        backupDomain.drones.insert(
            backupDomain.drones.end(),
            primaryDomain.drones.begin(),
            primaryDomain.drones.end()
        );

        primaryDomain.managedNodes.clear();
        primaryDomain.drones.clear();

        NS_LOG_UNCOND("Backup controller successfully took over the failed domain.");
    } else {
        NS_LOG_UNCOND("Primary controller is operational.");
    }
    primaryActive = !primaryActive; // Toggle state to simulate failure
    Simulator::Schedule(Seconds(10.0), &MonitorControllerHealth, primaryController, backupController, primaryDomainId, backupDomainId);
}
// --- Main Function ---
int main(int argc, char* argv[]) {
    LogComponentEnable("RobustDecentralizedSdUavNetwork", LOG_LEVEL_ALL);
    CommandLine cmd;
    cmd.Parse(argc, argv);
    NodeContainer uavNodes, controllerNodes, switchNodes, groundDeviceNodes;
    uavNodes.Create(30);         // 30 UAVs
    controllerNodes.Create(3);   // 3 controllers
    switchNodes.Create(6);       // 6 switches
    groundDeviceNodes.Create(15); // 15 ground devices

    // Define services for drones
    std::vector<Service> services = {{"SearchAndRescue", 1}, {"Surveillance", 2}, {"Delivery", 3}};
    std::vector<std::vector<Service>> serviceGroups = {
        {services[0]}, {services[1]}, {services[2]}, {services[0], services[1]}};

    // Assign nodes to domains
    AssignNodesToDomains(uavNodes, switchNodes, groundDeviceNodes, controllerNodes, serviceGroups);

    // Install WiFi on UAVs and ground devices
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
    wifi.Install(wifiPhy, wifiMac, groundDeviceNodes);

    // Install mobility on UAVs and ground devices
    MobilityHelper mobilityUAV, mobilityGround;
    mobilityUAV.SetMobilityModel("ns3::RandomWalk2dMobilityModel",
                                 "Mode", StringValue("Time"),
                                 "Time", TimeValue(Seconds(1.0)),
                                 "Speed", StringValue("ns3::ConstantRandomVariable[Constant=5.0]"),
                                 "Bounds", RectangleValue(Rectangle(-500, 500, -500, 500)));
    mobilityUAV.Install(uavNodes);
    mobilityGround.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobilityGround.Install(groundDeviceNodes);
    // Internet and AODV installation
    AodvHelper aodv;
    InternetStackHelper internet;
    internet.SetRoutingHelper(aodv);
    internet.Install(uavNodes);
    internet.Install(controllerNodes);
    internet.Install(groundDeviceNodes);
    // Assign IP addresses
    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.1.1.0", "255.255.255.0");
    ipv4.Assign(wifiDevices);
    // Animation setup
    AnimationInterface anim("sd_uav_network.xml");
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        anim.UpdateNodeColor(groundDeviceNodes.Get(i), 255, 255, 0); // Yellow for ground devices
        anim.UpdateNodeDescription(groundDeviceNodes.Get(i), "Ground Device");
    }
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        anim.UpdateNodeColor(uavNodes.Get(i), 0, 0, 255); // Blue for UAVs
        anim.UpdateNodeDescription(uavNodes.Get(i), "UAV");
    }
    for (uint32_t i = 0; i < switchNodes.GetN(); ++i) {
        anim.UpdateNodeColor(switchNodes.Get(i), 0, 255, 0); // Green for switches
        anim.UpdateNodeDescription(switchNodes.Get(i), "Switch");
    }
    for (uint32_t i = 0; i < controllerNodes.GetN(); ++i) {
        anim.UpdateNodeColor(controllerNodes.Get(i), 255, 0, 0); // Red for controllers
        anim.UpdateNodeDescription(controllerNodes.Get(i), "Controller");}
    // Simulate service requests
    Simulator::Schedule(Seconds(10.0), &HandleServiceRequest, 0, 0, "SearchAndRescue");
    Simulator::Schedule(Seconds(15.0), &HandleServiceRequest, 1, 5, "Delivery");
    Simulator::Schedule(Seconds(20.0), &HandleServiceRequest, 2, 10, "Surveillance");
    Simulator::Schedule(Seconds(1.0), &SynchronizeGlobalView);

    Simulator::Stop(Seconds(100.0));
    Simulator::Run();
    Simulator::Destroy();
    return 0;}


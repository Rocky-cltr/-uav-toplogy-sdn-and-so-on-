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
#include "ns3/ipv4-address.h"
#include <iostream>
#include <vector>
#include <queue>  
#include <map>    
#include "/home/rocky/ns-allinone-3.40/ns-3.40/src/internet-apps/model/v4traceroute.h"
#include <fstream>
#include <ns3/node-container.h>
#include <stack>
#include <unordered_set>
#include <random>
#include "ns3/rectangle.h"

using namespace ns3;
uint32_t numDronesRemoved = 0;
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
void SynchronizeControllers(Ptr<OFSwitch13Helper> of13Helper, Ptr<Node> controller1, Ptr<Node> controller2);
void ModifyFlowRules(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode);
double GetNetworkCongestionLevel(ns3::Ipv4Address srcNode, ns3::Ipv4Address dstNode);
bool WithinCommunicationRange(Ptr<Node> nodeA, Ptr<Node> nodeB, double range = 600.0);
void LogRemovedDronesPeriodically();
 std::map<uint32_t, std::vector<uint32_t>> adjacencyList;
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
uint32_t FindOptimalDrone(const std::vector<Drone>& drones, const std::string& requestedService, const std::unordered_set<uint32_t>& highLoadDrones) {
    uint32_t optimalDrone = std::numeric_limits<uint32_t>::max();
    double bestScore = std::numeric_limits<double>::max();
    for (const auto& drone : drones) {
        if (drone.CanProvideService(requestedService) && drone.IsAvailable()) {
            double workload = drone.GetWorkload();
            double selectionProbability = 1.0;
            if (highLoadDrones.count(drone.GetId())) {
                selectionProbability = 5.0; // Higher probability for high-load drones
            }
            double score = workload / selectionProbability; // Lower score is better
            if (score < bestScore) {
                bestScore = score;
                optimalDrone = drone.GetId();}}}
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
     for (const auto& node : adjacencyList) {
        visited[node.first] = false;
    }
    std::queue<uint32_t> queue;
    std::map<uint32_t, uint32_t> parent; 
    queue.push(srcDroneId);
    visited[srcDroneId] = true;
    while (!queue.empty()) {
        uint32_t current = queue.front();
        queue.pop();
        if (current == dstDroneId) {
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
        if (!drone.IsAvailable() && drone.GetWorkload() > 10.0) { // Example overload threshold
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
     void Setup(uint32_t deviceId, const std::string& requestedService,
               std::vector<Drone>& drones,
               const std::unordered_set<uint32_t>& highLoadDrones,
               const std::unordered_set<uint32_t>& highRequestProbabilityDrones) { // Corrected line
        m_deviceId = deviceId;
        m_requestedService = requestedService;
        m_drones = &drones;
        m_highLoadDrones = &highLoadDrones;
        m_highRequestProbabilityDrones = &highRequestProbabilityDrones;} // Added this line
    std::string GetRequestedService() const {
        return m_requestedService;
    }
void StartApplication() override {
    if (!m_requestSent) {
        double randValue = (rand() % 100) / 100.0;
        double requestProbability = 0.05; // Fixed probability for request generation
        if (randValue < requestProbability) {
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
     const std::unordered_set<uint32_t>* m_highLoadDrones;
      const std::unordered_set<uint32_t>* m_highRequestProbabilityDrones; 
       void ForwardServiceRequestToDrone(uint32_t groundDeviceId, const std::string& requestedService) {
    Ptr<Node> groundDevice = NodeList::GetNode(groundDeviceId);
    Ptr<MobilityModel> groundMobility = groundDevice->GetObject<MobilityModel>();
    Vector groundPosition = groundMobility->GetPosition();
    // 2. Find the closest drone
    uint32_t closestDroneId = std::numeric_limits<uint32_t>::max();
    double minDistance = std::numeric_limits<double>::max();
    for (const auto& drone : *m_drones) {
        Ptr<Node> droneNode = NodeList::GetNode(drone.GetId());
        Ptr<MobilityModel> droneMobility = droneNode->GetObject<MobilityModel>();
        if(droneMobility){
            Vector dronePosition = droneMobility->GetPosition();
            double distance;
distance = ns3::CalculateDistance(groundPosition, dronePosition);
            if (distance < minDistance) {
                minDistance = distance;
                closestDroneId = drone.GetId();
            }
        } else {
            NS_LOG_UNCOND("Drone " << drone.GetId() << " has no mobility model.");
        }
    }

    if (closestDroneId == std::numeric_limits<uint32_t>::max()) {
        NS_LOG_UNCOND("No suitable drone found for service request.");
        return; // Exit if no drone found
    }

    uint32_t dstDrone = FindOptimalDrone(*m_drones, requestedService, *m_highLoadDrones);

    if (dstDrone != std::numeric_limits<uint32_t>::max()) {
        std::vector<uint32_t> path = FindMultiHopPath(*m_drones, closestDroneId, dstDrone); // Use closestDroneId
        if (!path.empty()) {
            NS_LOG_UNCOND("Multi-hop path found: ");
            for (const auto& droneId : path) {
                NS_LOG_UNCOND(" -> Drone " << droneId);
            }

            for (auto& drone : *m_drones) {
                if (drone.GetId() == dstDrone) {
                    drone.AssignService(groundDeviceId, requestedService);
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
} };
// Determines optimal positions for drones based on load and traffic patterns
Vector DetermineOptimalPosition(const Rectangle& bounds) {
    static std::random_device rd;
    static std::mt19937 gen(rd());

    double xMin = bounds.xMin;  // Use correct member functions (likely xMin, xMax, yMin, yMax)
    double xMax = bounds.xMax;
    double yMin = bounds.yMin;
    double yMax = bounds.yMax;

    std::uniform_real_distribution<> distribX(xMin, xMax);
    std::uniform_real_distribution<> distribY(yMin, yMax);
    double x = distribX(gen);
    double y = distribY(gen);
    return Vector(x, y, 100);
}
void AssignStrategicPositions(NodeContainer& uavNodes, std::vector<Drone>& drones, const Rectangle& bounds) {
  for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
    Ptr<Node> uav = uavNodes.Get(i);
    Vector position = DetermineOptimalPosition(bounds);
    Ptr<MobilityModel> mobility = uav->GetObject<MobilityModel>();
    if (mobility) {
      mobility->SetPosition(position);
    } else {
      NS_LOG_ERROR("No mobility model found for UAV " << i);
    }
  }
}

void DynamicRoutingPolicy(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode) {
    if (isCongested(srcNode, dstNode)) {
        NS_LOG_UNCOND("Network congestion detected. Adjusting flow rules for optimal path...");
        ModifyFlowRules(of13Helper, srcNode, dstNode);}}
void ApplyTrafficShaping(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, uint32_t rateLimit) {
    NS_LOG_UNCOND("Applying traffic shaping (rate limit " << rateLimit << " kbps) for node " << nodeId);
}
void ProvisionQoS(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, uint32_t priorityLevel) {
    NS_LOG_UNCOND("Provisioning QoS (priority " << priorityLevel << ") for node " << nodeId);
    Ptr<Node> targetNode = NodeList::GetNode(nodeId);
    if (targetNode == nullptr) {
        NS_LOG_UNCOND("Error: Node " << nodeId << " not found.");
        return;
    }
    Ptr<Ipv4> ipv4 = targetNode->GetObject<Ipv4>();
    if (!ipv4) {
        NS_LOG_UNCOND("Error: Node " << nodeId << " does not have an IPv4 object.");
        return;
    }
    Ipv4Address srcAddress = ipv4->GetAddress(1, 0).GetLocal();
    uint32_t rateLimit = 1000; // Default rate limit in kbps
    if (priorityLevel == 1) {
        rateLimit = 5000; // High-priority traffic gets 5000 kbps
    } else if (priorityLevel == 2) {
        rateLimit = 2000; // Medium-priority traffic gets 2000 kbps
    } else {
        rateLimit = 1000; // Low-priority traffic gets 1000 kbps
    }
    ApplyTrafficShaping(of13Helper, nodeId, rateLimit);
    for (uint32_t i = 0; i < NodeList::GetNNodes(); i++) {
        Ptr<Node> dstNode = NodeList::GetNode(i);
        if (dstNode != nullptr && dstNode != targetNode) {
            Ptr<Ipv4> dstIpv4 = dstNode->GetObject<Ipv4>();
            if (!dstIpv4) {
                NS_LOG_UNCOND("Error: Node " << dstNode->GetId() << " does not have an IPv4 object.");
                continue;
            }
            Ipv4Address dstAddress = dstIpv4->GetAddress(1, 0).GetLocal();
            ModifyFlowRules(of13Helper, srcAddress, dstAddress);
            NS_LOG_UNCOND("Provisioned QoS for flow from " << srcAddress << " to " << dstAddress
                            << " with priority " << priorityLevel << " and rate limit " << rateLimit << " kbps.");
        }
    }
}
void MonitorAndAdjustFlow(Ptr<FlowMonitor> monitor, Ptr<OFSwitch13InternalHelper> of13Helper, FlowMonitorHelper &flowHelper) {
    if (monitor) {
        monitor->CheckForLostPackets();
        NS_LOG_UNCOND("Adjusting flow based on monitor data...");
        
        std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats();
        for (auto const &flow : stats) {
            Ipv4FlowClassifier::FiveTuple t = DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier())->FindFlow(flow.first);
            if (flow.second.lostPackets > flow.second.txPackets * 0.1) {
                NS_LOG_UNCOND("High packet loss detected. Adjusting flow...");
                ModifyFlowRules(of13Helper, t.sourceAddress, t.destinationAddress);
                ApplyTrafficShaping(of13Helper, 1, 500);  // Reduce bandwidth to 500 kbps
                ProvisionQoS(of13Helper, 1, 2);           // Lower priority to 2
            }     } }}   
void PeriodicNetworkUpdate(Ptr<OFSwitch13InternalHelper> of13Helper, Ptr<FlowMonitor> monitor, FlowMonitorHelper* flowHelper) {
    MonitorAndAdjustFlow(monitor, of13Helper, *flowHelper);
    UpdateNetworkTopology(of13Helper, *flowHelper);
}

double getTrafficLoad(ns3::Ipv4Address srcNode, ns3::Ipv4Address dstNode) {
    return 0.5;  // Placeholder value for traffic load
}

bool isCongested(ns3::Ipv4Address srcNode, ns3::Ipv4Address dstNode) {
    double trafficLoad = getTrafficLoad(srcNode, dstNode);
    double congestionThreshold = 1000.0;
    return trafficLoad > congestionThreshold;
}
void UpdateNetworkTopology(Ptr<OFSwitch13InternalHelper> of13Helper, FlowMonitorHelper &flowHelper) {
    NS_LOG_UNCOND("Updating network topology...");
    
    NS_LOG_UNCOND("Network topology update completed.");
}

// *** ADDITIONAL LOGIC FOR MONITORING AND ADJUSTING CONTROLLER STATUS ***
void MonitorControllerStatus() {
    NS_LOG_UNCOND("Monitoring controller status...");
    // Logic for monitoring the status
    Simulator::Schedule(Seconds(2.0), &MonitorControllerStatus);
}  
void SynchronizeControllers (Ptr<OFSwitch13Helper> of13Helper, Ptr<Node> controller1, Ptr<Node> controller2) {
    NS_LOG_UNCOND("Synchronizing SDN controllers: " << controller1->GetId() << " and " << controller2->GetId());

    // Log the controllers' synchronization attempt
    // Add any other synchronization logic that fits your design here.
    NS_LOG_UNCOND("Controller " << controller1->GetId() << " and " << controller2->GetId() << " have been synchronized.");
}

void CommunicateWithControllers(Ptr<OFSwitch13InternalHelper> of13Helper, Ptr<Node> controller1, Ptr<Node> controller2) {
    NS_LOG_UNCOND("Simulating REST/gRPC communication between controllers...");
    SynchronizeControllers(of13Helper, controller1, controller2);
    
    NS_LOG_UNCOND("Controller communication completed.");
}
void ElectLeaderController(Ptr<Node> controller1, Ptr<Node> controller2) {
    static bool isPrimaryControllerActive = true;
    if (!isPrimaryControllerActive) {
        NS_LOG_UNCOND("Primary controller is down. Electing backup controller as the new primary.");
        isPrimaryControllerActive = true;
    } else {
        NS_LOG_UNCOND("Primary controller is active. Backup remains in standby.");
    }}
void EnableLocalRoutingDecision(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode) {
    if (isCongested(srcNode, dstNode)) {
        NS_LOG_UNCOND("Local routing decision made due to congestion between " << srcNode << " and " << dstNode);
        ModifyFlowRules(of13Helper, srcNode, dstNode); // Modify flow to reroute locally
    }}
bool primaryControllerActive = true;  // Track the status of the primary controller
Time heartbeatInterval = Seconds(5.0);  // Interval between heartbeat checks
void ReceiveHeartbeat(Ptr<Node> receiver);
void HandleFailover(Ptr<Node> backupController);
// Send a heartbeat signal from primary to backup and vice versa
void SendHeartbeat(Ptr<Node> sender, Ptr<Node> receiver) {
    NS_LOG_UNCOND("Sending heartbeat from " << sender->GetId() << " to " << receiver->GetId());
    Simulator::Schedule(heartbeatInterval, &ReceiveHeartbeat, receiver);
}
void ReceiveHeartbeat(Ptr<Node> receiver) {
    NS_LOG_UNCOND("Heartbeat received by " << receiver->GetId());
    if (receiver->GetId() == 1) {
        primaryControllerActive = true;
    }}
void CheckControllerStatus(Ptr<Node> primaryController, Ptr<Node> backupController) {
    static bool failoverTriggered = false; // Tracks if failover is already initiated

    if (!primaryControllerActive && !failoverTriggered) {
        NS_LOG_UNCOND("Primary controller down, initiating failover...");
        failoverTriggered = true; // Avoid re-triggering failover
        Simulator::Schedule(Seconds(0.1), &HandleFailover, backupController);
    } else if (primaryControllerActive) {
        // Reset failover flag if the primary controller is active again
        failoverTriggered = false;

        // Send heartbeats
        SendHeartbeat(primaryController, backupController);
        SendHeartbeat(backupController, primaryController);

        // Schedule the next check
        Simulator::Schedule(heartbeatInterval, &CheckControllerStatus, primaryController, backupController);
    } else {
        NS_LOG_UNCOND("Primary controller still inactive, no action taken.");
    }
}

void HandleFailover(Ptr<Node> backupController) {
    NS_LOG_UNCOND("Backup controller " << backupController->GetId() << " taking over as primary controller");
    primaryControllerActive = true;
    Ptr<OFSwitch13InternalHelper> of13Helper = CreateObject<OFSwitch13InternalHelper>();
    Ipv4Address srcNode = Ipv4Address("10.1.1.1");  // Placeholder IP
    Ipv4Address dstNode = Ipv4Address("10.1.1.2");  // Placeholder IP
    ModifyFlowRules(of13Helper, srcNode, dstNode);
}
void ModifyFlowRules(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode) {
    if (!of13Helper) {
        NS_LOG_UNCOND("Error: of13Helper is null");
        return;
    }
    Ptr<Node> controllerNode = CreateObject<Node>();
    if (!controllerNode) {
        NS_LOG_UNCOND("Error: controllerNode is null");
        return;
    }
    Ptr<OFSwitch13Controller> controller = CreateObject<OFSwitch13Controller>();
    if (!controller) {
        NS_LOG_UNCOND("Error: controller is null");
        return;
    }
    if (primaryControllerActive) {
        NS_LOG_UNCOND("Primary controller modifying flow rules between nodes " << srcNode << " and " << dstNode);
        Ptr<OFSwitch13Controller> primaryController = of13Helper->InstallController(controllerNode, controller);
        if (!primaryController) {
            NS_LOG_UNCOND("Error: primaryController is null");
            return;
        }
        NS_LOG_UNCOND("Primary controller: Flow rules updated for nodes " << srcNode << " -> " << dstNode);
    } else {
        NS_LOG_UNCOND("Backup controller modifying flow rules between nodes " << srcNode << " and " << dstNode);
        Ptr<Node> backupControllerNode = CreateObject<Node>();
        if (!backupControllerNode) {
            NS_LOG_UNCOND("Error: backupControllerNode is null");
            return;
        }
        Ptr<OFSwitch13Controller> backupController = CreateObject<OFSwitch13Controller>();
        if (!backupController) {
            NS_LOG_UNCOND("Error: backupController is null");
            return;
        }
        of13Helper->InstallController(backupControllerNode, backupController);
        NS_LOG_UNCOND("Backup controller: Flow rules updated for nodes " << srcNode << " -> " << dstNode);
    }
}

void PerformTopologyProbing(Ptr<Node> probingNode, Ipv4Address targetAddress) {
    // Create the traceroute application and configure it
    Ptr<V4TraceRoute> traceroute = CreateObject<V4TraceRoute>();
    traceroute->SetAttribute("Remote", Ipv4AddressValue(targetAddress));
    traceroute->SetAttribute("Verbose", BooleanValue(true));

    // Install the traceroute application on the probing node
    probingNode->AddApplication(traceroute);
    traceroute->SetStartTime(Seconds(1.0));
    traceroute->SetStopTime(Seconds(10.0));
}
std::ofstream clLogFile; 
void LogConnectivityLoss(Ptr<FlowMonitor> monitor, FlowMonitorHelper &flowHelper, double currentTime) {
    std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats();
    double totalPackets = 0, lostPackets = 0;

    for (const auto &flow : stats) {
        totalPackets += flow.second.txPackets;
        lostPackets += (flow.second.txPackets - flow.second.rxPackets);
    }

    double connectivityLoss = 0.0;
    if (totalPackets > 0) {
        connectivityLoss = (lostPackets / totalPackets) * 100;
    }

    clLogFile << currentTime << "," << connectivityLoss << "\n";
    NS_LOG_UNCOND("Time: " << currentTime << "s, Connectivity Loss: " << connectivityLoss << "%");

    Simulator::Schedule(Seconds(1.0), &LogConnectivityLoss, monitor, std::ref(flowHelper), currentTime + 1.0);
}


void GenerateVirtualTopology(NodeContainer& drones, Ptr<OFSwitch13InternalHelper> of13Helper) {
    NS_LOG_INFO("Generating Basic Virtual Topology...");

    // Connect each drone sequentially to form a simple chain (spanning tree)
    for (uint32_t i = 0; i < drones.GetN(); ++i) {
        Ptr<Node> drone = drones.Get(i);
        if (i < drones.GetN() - 1) {
            Ptr<Node> nextDrone = drones.Get(i + 1);

            // Get IP addresses of current and next drone
            Ipv4Address src = drone->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();
            Ipv4Address dst = nextDrone->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();

            // Modify SDN flow rules to connect drones in the virtual topology
            ModifyFlowRules(of13Helper, src, dst);
        }
    }
    NS_LOG_INFO("Basic Virtual Topology Generated.");
}
double CalculateDistance(const Ptr<MobilityModel>& model1, const Ptr<MobilityModel>& model2) {
    Vector pos1 = model1->GetPosition();
    Vector pos2 = model2->GetPosition();
    double dx = pos2.x - pos1.x;
    double dy = pos2.y - pos1.y;
    double dz = pos2.z - pos1.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}
bool WithinCommunicationRange(Ptr<Node> nodeA, Ptr<Node> nodeB, double range) {
    Ptr<MobilityModel> mobilityA = nodeA->GetObject<MobilityModel>();
    Ptr<MobilityModel> mobilityB = nodeB->GetObject<MobilityModel>();

    if (!mobilityA || !mobilityB) {
        NS_LOG_UNCOND("Error: Mobility model not set for nodes.");
        return false;
    }

    double distance = CalculateDistance(mobilityA, mobilityB);
    return distance <= range;  
}
void UpdateAdjacencyList(std::map<uint32_t, std::vector<uint32_t>>& adjacencyList, 
                         const NodeContainer& uavNodes, 
                         double communicationRange, 
                         const std::set<uint32_t>& removedDrones) {
    adjacencyList.clear();
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        if (removedDrones.find(i) != removedDrones.end()) {
            continue; // Skip removed drones
        }
        Ptr<MobilityModel> model1 = uavNodes.Get(i)->GetObject<MobilityModel>();
        for (uint32_t j = i + 1; j < uavNodes.GetN(); ++j) {
            if (removedDrones.find(j) != removedDrones.end()) {
                continue; // Skip removed drones
            }
            Ptr<MobilityModel> model2 = uavNodes.Get(j)->GetObject<MobilityModel>();
            double distance = CalculateDistance(model1, model2);
            if (distance <= communicationRange) {
                adjacencyList[i].push_back(j);
                adjacencyList[j].push_back(i);
            }
        }
    }
}
std::map<uint32_t, int> ComputeDegree(const std::map<uint32_t, std::vector<uint32_t>>& adjacencyList) {
    std::map<uint32_t, int> degrees;
    for (const auto& entry : adjacencyList) {
        degrees[entry.first] = entry.second.size();  
    }
    return degrees;
}
std::vector<uint32_t> removedDrones;
void HighDegreeAdaptiveSelection(std::map<uint32_t, std::vector<uint32_t>>& adjacencyList, 
                                  double alpha, std::vector<uint32_t>& selectedDrones) {
    std::vector<std::pair<uint32_t, int>> degreeList;
    for (const auto& node : adjacencyList) {
        degreeList.push_back({node.first, node.second.size()});
    }
    std::sort(degreeList.begin(), degreeList.end(), [](const auto& a, const auto& b) {
        return a.second > b.second;
    });

    int selectedCount = 0;
    int targetCount = static_cast<int>(alpha * adjacencyList.size()); // α · N
    while (selectedCount < targetCount && !degreeList.empty()) {
        uint32_t selectedNode = degreeList.front().first;
        selectedDrones.push_back(selectedNode);
        selectedCount++;
        NS_LOG_UNCOND("Selected HDA Drone: " << selectedNode << " with The Number of drones: " << degreeList.front().second);
        NS_LOG_UNCOND("Neighbors: ");
        for (const auto& neighbor : adjacencyList[selectedNode]) {
            NS_LOG_UNCOND("  -> " << neighbor);
        }
        removedDrones.push_back(selectedNode);
        adjacencyList.erase(selectedNode);
        for (auto& entry : adjacencyList) {
            entry.second.erase(std::remove(entry.second.begin(), entry.second.end(), selectedNode), entry.second.end());
        }
        NS_LOG_UNCOND("Updated Adjacency List after removal of drone " << selectedNode << ":");
        for (const auto& entry : adjacencyList) {
            NS_LOG_UNCOND("Node " << entry.first << " has neighbors: ");
            for (const auto& neighbor : entry.second) {
                NS_LOG_UNCOND("  -> " << neighbor);
                NS_LOG_UNCOND("Total removed drones: " << removedDrones.size());
            }
        }
        degreeList.clear();
        for (const auto& node : adjacencyList) {
            degreeList.push_back({node.first, node.second.size()});
        }
        std::sort(degreeList.begin(), degreeList.end(), [](const auto& a, const auto& b) {
            return a.second > b.second;
        });
       
    }
}
double CalculateBetweenness(const std::map<uint32_t, std::vector<uint32_t>>& adjacencyList, uint32_t droneId) {
    std::map<uint32_t, double> centrality;  
    std::map<uint32_t, std::vector<uint32_t>> pred; 
    std::map<uint32_t, double> sigma; 
    std::map<uint32_t, double> dist;  
    std::map<uint32_t, double> delta; 
    for (const auto& sourcePair : adjacencyList) {
        uint32_t source = sourcePair.first;
        for (const auto& nodePair : adjacencyList) {
            uint32_t node = nodePair.first;
            sigma[node] = 0.0;
            dist[node] = std::numeric_limits<double>::infinity();
            pred[node].clear();
        }
        sigma[source] = 1.0;
        dist[source] = 0.0;
        std::queue<uint32_t> Q;
        Q.push(source);
        std::vector<uint32_t> order;  

        while (!Q.empty()) {
            uint32_t v = Q.front();
            Q.pop();
            order.push_back(v);
            
            for (uint32_t w : adjacencyList.at(v)) {
                if (dist[w] == std::numeric_limits<double>::infinity()) {
                    dist[w] = dist[v] + 1;
                    Q.push(w);
                }
                if (dist[w] == dist[v] + 1) {
                    sigma[w] += sigma[v];
                    pred[w].push_back(v);
                }
            }
        }
        std::map<uint32_t, double> deltaAccumulated;
        for (auto it = order.rbegin(); it != order.rend(); ++it) {
            uint32_t w = *it;
            for (uint32_t v : pred[w]) {
                deltaAccumulated[v] += sigma[v] / sigma[w] * (1.0 + deltaAccumulated[w]);
            }
            if (w != source) {
                delta[w] += deltaAccumulated[w];
            }
        }
    }
    double totalBetweenness = 0.0;
    for (const auto& node : adjacencyList) {
        uint32_t nodeId = node.first;
        totalBetweenness += delta[nodeId];
    }
    totalBetweenness /= 2.0; 
    return delta[droneId];
}
void HighBetweennessAdaptiveSelection(std::map<uint32_t, std::vector<uint32_t>>& adjacencyList,
                                      double alpha, std::vector<uint32_t>& selectedDrones) {
    std::vector<std::pair<uint32_t, double>> centralityList;
    for (const auto& node : adjacencyList) {
        double betweenness = CalculateBetweenness(adjacencyList, node.first);
        centralityList.push_back({node.first, betweenness});
    }
    std::sort(centralityList.begin(), centralityList.end(), [](const auto& a, const auto& b) {
        return a.second > b.second;
    });
    int selectedCount = 0;
    int targetCount = static_cast<int>(alpha * adjacencyList.size()); // α · N
    while (selectedCount < targetCount && !centralityList.empty()) {
        uint32_t selectedNode = centralityList.front().first;
        selectedDrones.push_back(selectedNode);
        selectedCount++;
        NS_LOG_UNCOND("Selected HBA Drone: " << selectedNode << " with Betweenness Centrality: " << centralityList.front().second);
        
        adjacencyList.erase(selectedNode);
        for (auto& entry : adjacencyList) {
            entry.second.erase(std::remove(entry.second.begin(), entry.second.end(), selectedNode), entry.second.end());
        }
        NS_LOG_UNCOND("Removed Drone: " << selectedNode << " from the adjacency list");
        centralityList.clear();
        for (const auto& node : adjacencyList) {
            double betweenness = CalculateBetweenness(adjacencyList, node.first);
            centralityList.push_back({node.first, betweenness});
        }
        std::sort(centralityList.begin(), centralityList.end(), [](const auto& a, const auto& b) {
            return a.second > b.second;
        });
    }
    NS_LOG_UNCOND("Final Selected HBA Drones: ");
    for (uint32_t drone : selectedDrones) {
        NS_LOG_UNCOND("  " << drone);
    }
}
double CalculateCloseness(const std::map<uint32_t, std::vector<uint32_t>>& adjacencyList, uint32_t droneId) {
    std::map<uint32_t, double> distances;
    for (const auto& node : adjacencyList) {
        distances[node.first] = std::numeric_limits<double>::infinity();
    }
    distances[droneId] = 0; 
    std::queue<uint32_t> q;
    q.push(droneId);
    while (!q.empty()) {
        uint32_t currentNode = q.front();
        q.pop();
        for (const auto& neighbor : adjacencyList.at(currentNode)) {
            if (distances[neighbor] == std::numeric_limits<double>::infinity()) {
                distances[neighbor] = distances[currentNode] + 1;
                q.push(neighbor);
            }
        }
    }
    double sumOfDistances = 0.0;
    for (const auto& distance : distances) {
        if (distance.second != std::numeric_limits<double>::infinity()) {
            sumOfDistances += distance.second;
        }
    }
    return (sumOfDistances > 0) ? (adjacencyList.size() - 1) / sumOfDistances : 0;
}
void HighClosenessAdaptiveSelection(std::map<uint32_t, std::vector<uint32_t>>& adjacencyList,
    double alpha, std::vector<uint32_t>& selectedDrones) {
    std::vector<std::pair<uint32_t, double>> centralityList;
    for (const auto& node : adjacencyList) {
        double closeness = CalculateCloseness(adjacencyList, node.first);
        centralityList.push_back({node.first, closeness});
    }
    std::sort(centralityList.begin(), centralityList.end(), [](const auto& a, const auto& b) {
        return a.second > b.second;
    });
    int selectedCount = 0;
    int targetCount = static_cast<int>(alpha * adjacencyList.size()); // α · N
    while (selectedCount < targetCount && !centralityList.empty()) {
        uint32_t selectedNode = centralityList.front().first;
        selectedDrones.push_back(selectedNode);
        selectedCount++;

        NS_LOG_UNCOND("Selected HCA Drone: " << selectedNode << " with Closeness Centrality: " << centralityList.front().second);
        adjacencyList.erase(selectedNode);
        for (auto& entry : adjacencyList) {
            entry.second.erase(std::remove(entry.second.begin(), entry.second.end(), selectedNode), entry.second.end());
        }
        centralityList.clear();
        for (const auto& node : adjacencyList) {
            double closeness = CalculateCloseness(adjacencyList, node.first);
            centralityList.push_back({node.first, closeness});
        }
        std::sort(centralityList.begin(), centralityList.end(), [](const auto& a, const auto& b) {
            return a.second > b.second;
        });
         NS_LOG_UNCOND("Final Selected HCA Drones: ");
    for (uint32_t drone : selectedDrones) {
        NS_LOG_UNCOND("  " << drone);
    }}}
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

int main(int argc, char *argv[]) {
    LogComponentEnable("UavSdnNetwork", LOG_LEVEL_ALL);
    CommandLine cmd;
    cmd.Parse(argc, argv);
    NodeContainer uavNodes, controllerNodes, groundDeviceNodes;
    uavNodes.Create(20);                // UAV Nodes
    controllerNodes.Create(2);          // SDN Controllers
    groundDeviceNodes.Create(1000);        // Ground Device Nodes
   std::vector<Drone> drones;
    std::unordered_set<uint32_t> highLoadDrones;
    std::unordered_set<uint32_t> highRequestProbabilityDrones;
    std::random_device rd;
    std::mt19937 gen(rd()); 
    std::uniform_real_distribution<> distrib(0.0, 1.0);
    int numHighLoad = static_cast<int>(0.2 * uavNodes.GetN());
    int numHighRequestProbability = static_cast<int>(0.2 * uavNodes.GetN());
    std::vector<uint32_t> allDroneIndices(uavNodes.GetN());
    std::iota(allDroneIndices.begin(), allDroneIndices.end(), 0); // Fill with 0, 1, 2, ...
    std::shuffle(allDroneIndices.begin(), allDroneIndices.end(), gen); // Shuffle the indices
    for (int i = 0; i < numHighLoad; ++i) {
        highLoadDrones.insert(allDroneIndices[i]);}
    std::shuffle(allDroneIndices.begin(), allDroneIndices.end(), gen); // Reshuffle for independent selection
    for (int i = 0; i < numHighRequestProbability; ++i) {
        highRequestProbabilityDrones.insert(allDroneIndices[i]);}
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        std::vector<std::string> services = {"Service0", "Service1", "Service2"};
        drones.emplace_back(i, services);}
    // WiFi Setup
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

    // UAV Mobility Model
    Rectangle bounds(-500.0, 500.0, -500.0, 500.0);
    MobilityHelper mobilityUAV;
    mobilityUAV.SetMobilityModel("ns3::RandomWalk2dMobilityModel",
                                 "Mode", StringValue("Time"),
                                 "Time", TimeValue(Seconds(1.0)),
                                 "Speed", StringValue("ns3::ConstantRandomVariable[Constant=5.0]"),
                                  "Bounds", RectangleValue(bounds));
    mobilityUAV.Install(uavNodes);
    AssignStrategicPositions(uavNodes, drones,bounds); 

    
    // Adding applications to ground devices
    std::unordered_map<uint32_t, std::vector<uint32_t>> droneToDeviceMap;
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        uint32_t assignedDrone = i % uavNodes.GetN();
        int deviceMultiplier = 1;
        if (highLoadDrones.count(assignedDrone)) {
            deviceMultiplier = 10;
        }
        for (int j = 0; j < deviceMultiplier; ++j) {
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
        serviceApp->Setup(i, serviceName, drones,highLoadDrones,highRequestProbabilityDrones);
        groundDevice->AddApplication(serviceApp);
        serviceApp->SetStartTime(Seconds(1.0));
        serviceApp->SetStopTime(Seconds(10.0)); 
    }
    // Ground device mobility (fixed positions)
    MobilityHelper mobilityGround;
    mobilityGround.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobilityGround.Install(groundDeviceNodes);
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
    Ptr<Node> groundDevice = groundDeviceNodes.Get(i);
    Ptr<MobilityModel> mobility = groundDevice->GetObject<MobilityModel>();
    if (mobility) {
        int x = (i % 10) * 50;  
        int y = (i / 10) * 50;  
        mobility->SetPosition(Vector(x, y, 0)); }}

    AodvHelper aodv;
    InternetStackHelper internet;
    internet.SetRoutingHelper(aodv);
    internet.Install(uavNodes);
    internet.Install(controllerNodes);
    internet.Install(groundDeviceNodes);
    // IP Address Assignment
    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.0.0.0", "255.255.0.0");
    Ipv4InterfaceContainer uavInterfaces = ipv4.Assign(wifiDevices);
    Ipv4InterfaceContainer groundDeviceInterfaces = ipv4.Assign(groundDevices);
    // OpenFlow and SDN Controller Setup
    NodeContainer switchNodes;
    switchNodes.Create(2);  
    Ptr<OFSwitch13InternalHelper> of13Helper = CreateObject<OFSwitch13InternalHelper>();
    if (!of13Helper) {
        NS_LOG_UNCOND("Failed to create OFSwitch13InternalHelper.");
        return 1;
    }
    CsmaHelper csma;
    csma.SetChannelAttribute("DataRate", DataRateValue(DataRate("100Mbps")));
    csma.SetChannelAttribute("Delay", TimeValue(MilliSeconds(2)));
    of13Helper->InstallController(controllerNodes.Get(0));
    of13Helper->InstallController(controllerNodes.Get(1));

    for (uint32_t i = 0; i < switchNodes.GetN(); ++i) {
        NetDeviceContainer switchDevices = csma.Install(switchNodes.Get(i));
        of13Helper->InstallSwitch(switchNodes.Get(i), switchDevices);
    }
    std::map<uint32_t, std::vector<uint32_t>> adjacencyList = {};
std::set<uint32_t> removedDrones = {};

double communicationRange = 600.0;  
Simulator::Schedule(Seconds(1.0), &UpdateAdjacencyList, std::ref(adjacencyList), std::ref(uavNodes), communicationRange,removedDrones);
Simulator::Schedule(Seconds(1.0), [&]() {
    for (const auto& node : adjacencyList) {
        NS_LOG_UNCOND("Node " << node.first << " neighbors: ");
        for (const auto& neighbor : node.second) {
            NS_LOG_UNCOND("  -> " << neighbor);
        }
    }
});
Simulator::Schedule(Seconds(5.0), [&]() {
    std::vector<uint32_t> selectedDrones;
    double alpha = 0.3; // for example, select 30% of the drones
    HighDegreeAdaptiveSelection(adjacencyList, alpha, selectedDrones);
    NS_LOG_UNCOND("Selected HDA Drones: ");
    for (const auto& drone : selectedDrones) {
        NS_LOG_UNCOND("  -> " << drone);
    }
NS_LOG_UNCOND("Updated Adjacency List after selection: ");
    for (const auto& node : adjacencyList) {
        NS_LOG_UNCOND("Drone " << node.first << " has neighbors: ");
        for (const auto& neighbor : node.second) {
            NS_LOG_UNCOND("  -> " << neighbor);
        }
    }
    
});
Simulator::Schedule(Seconds(7.0), [&]() {
    std::vector<uint32_t> selectedDrones;
    double alpha = 0.3; 
    HighBetweennessAdaptiveSelection(adjacencyList, alpha, selectedDrones);
    NS_LOG_UNCOND("Selected HBA Drones: ");
    for (const auto& drone : selectedDrones) {
        NS_LOG_UNCOND("  -> Drone " << drone);
    }
    NS_LOG_UNCOND("Updated Adjacency List after selection: ");
    for (const auto& node : adjacencyList) {
        NS_LOG_UNCOND("Drone " << node.first << " has neighbors: ");
        for (const auto& neighbor : node.second) {
            NS_LOG_UNCOND("  -> Drone " << neighbor);
        }
    }
});
Simulator::Schedule(Seconds(8.0), [&]() {
    std::vector<uint32_t> selectedDrones;
    double alpha = 0.3;  // For example, select 30% of the drones
    HighClosenessAdaptiveSelection(adjacencyList, alpha, selectedDrones);
    NS_LOG_UNCOND("Selected HCA Drones: ");
    for (const auto& drone : selectedDrones) {
        NS_LOG_UNCOND("  -> Drone " << drone);
    }
    NS_LOG_UNCOND("Updated Adjacency List after selection: ");
    for (const auto& node : adjacencyList) {
        NS_LOG_UNCOND("Drone " << node.first << " has neighbors: ");
        for (const auto& neighbor : node.second) {
            NS_LOG_UNCOND("  -> Drone " << neighbor);
        }   }});
    Simulator::Schedule(Seconds(2.0), &MonitorControllerStatus); 
    UdpEchoServerHelper echoServer(9);
    ApplicationContainer serverApps = echoServer.Install(uavNodes.Get(1));
    serverApps.Start(Seconds(1.0));
    serverApps.Stop(Seconds(10.0));

    UdpEchoClientHelper echoClient(uavInterfaces.GetAddress(1), 9);
    echoClient.SetAttribute("MaxPackets", UintegerValue(5));
    echoClient.SetAttribute("Interval", TimeValue(Seconds(1.0)));
    echoClient.SetAttribute("PacketSize", UintegerValue(1024));
    ApplicationContainer clientApps = echoClient.Install(uavNodes.Get(2));
    clientApps.Start(Seconds(2.0));
    clientApps.Stop(Seconds(11.0));
    FlowMonitorHelper flowHelper;
    Ptr<FlowMonitor> monitor = flowHelper.InstallAll();
    if (!monitor) {
        NS_LOG_UNCOND("Failed to create FlowMonitor.");
        return 1;
    }
    clLogFile.open("connectivity_loss.csv");
    clLogFile << "Time,CL" << std::endl;
    // Animation Setup
    AnimationInterface anim("dsdnuav21.xml");
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        anim.UpdateNodeColor(groundDeviceNodes.Get(i), 255, 255, 0);  // Ground devices are yellow
        anim.UpdateNodeDescription(groundDeviceNodes.Get(i), "Ground Device");
    }
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        anim.UpdateNodeColor(uavNodes.Get(i), 0, 0, 255);  // UAVs are blue
        anim.UpdateNodeDescription(uavNodes.Get(i), "UAV");
    }
    for (uint32_t i = 0; i < controllerNodes.GetN(); ++i) {
        anim.UpdateNodeColor(controllerNodes.Get(i), 255, 0, 0);  // Controllers are red
        anim.UpdateNodeDescription(controllerNodes.Get(i), "Controller");
    }
    for (uint32_t i = 0; i < switchNodes.GetN(); ++i) {
        anim.UpdateNodeColor(switchNodes.Get(i), 0, 255, 0);  // Switches are green
        anim.UpdateNodeDescription(switchNodes.Get(i), "Switch");
    }
Simulator::Schedule(Seconds(5.0), &PeriodicNetworkUpdate, of13Helper, monitor, &flowHelper);
   
    Simulator::Schedule(Seconds(5.0), &SynchronizeControllers, of13Helper, controllerNodes.Get(0), controllerNodes.Get(1));
    Simulator::Schedule(Seconds(6.0), &MonitorControllerStatus);
    Simulator::Schedule(Seconds(5.0), &CommunicateWithControllers, of13Helper, controllerNodes.Get(0), controllerNodes.Get(1));
    Simulator::Schedule(Seconds(3.0), &ElectLeaderController, controllerNodes.Get(0), controllerNodes.Get(1));
    Simulator::Schedule(Seconds(2.0), &EnableLocalRoutingDecision, of13Helper, Ipv4Address("10.1.1.1"), Ipv4Address("10.1.1.2"));
   Simulator::Schedule(heartbeatInterval, &CheckControllerStatus, controllerNodes.Get(0), controllerNodes.Get(1));
   Simulator::Schedule(Seconds(5.0), &MonitorAndRedistributeWorkload, drones);
 
    Simulator::Schedule(Seconds(5.0), &LogConnectivityLoss, monitor, std::ref(flowHelper), 5.0);


PerformTopologyProbing(uavNodes.Get(0), Ipv4Address("10.1.1.2"));
    
Simulator::Stop(Seconds(20.0)); 
    Simulator::Run();
    monitor->SerializeToXmlFile("flow-monitor-results.xml", true, true);
    Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier());
    if (classifier) {
        std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats();
        for (const auto &flow : stats) {
    if (flow.second.txPackets == 0 || flow.second.rxPackets == 0) {
        NS_LOG_UNCOND("  Flow ID " << flow.first << " has no valid packets. Skipping...");
        continue; // Skip to the next flow
    }
    
    NS_LOG_UNCOND("Flow ID: " << flow.first);
                          double throughput = 0.0;
if (flow.second.timeLastRxPacket.GetSeconds() > flow.second.timeFirstTxPacket.GetSeconds()) {
    throughput = flow.second.rxBytes * 8.0 /
                 (flow.second.timeLastRxPacket.GetSeconds() - flow.second.timeFirstTxPacket.GetSeconds()) / 1000;
} else {
    NS_LOG_UNCOND("  Throughput cannot be calculated due to insufficient data.");
}
NS_LOG_UNCOND("  Throughput (Kbps): " << throughput);

double meanDelay = (flow.second.rxPackets > 0) ? 
                   flow.second.delaySum.GetMilliSeconds() / flow.second.rxPackets : 0.0;
NS_LOG_UNCOND("  Mean Packet Delay (ms): " << meanDelay);

double jitter = (flow.second.rxPackets > 0) ? 
                flow.second.jitterSum.GetMilliSeconds() / flow.second.rxPackets : 0.0;
NS_LOG_UNCOND("  Jitter (ms): " << jitter);}}
    Simulator::Stop(Seconds(100.0)); 
    
    Simulator::Destroy();

    clLogFile.close();
    return 0;
} 


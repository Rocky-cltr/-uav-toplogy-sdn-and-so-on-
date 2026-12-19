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
#include <bofuss/flow_entry.h>
#include <ns3/point-to-point-net-device.h>
#include <memory>
#include <iomanip>
#include <utility>
#include <iterator>
#include <set>
#include <cmath>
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
void ModifyFlowRules(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode);
double GetNetworkCongestionLevel(ns3::Ipv4Address srcNode, ns3::Ipv4Address dstNode);
bool WithinCommunicationRange(Ptr<Node> nodeA, Ptr<Node> nodeB, double range = 600.0);
 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> adjacencyList;
 std::unordered_map<uint32_t, std::vector<uint32_t>> droneToDeviceMap;
NodeContainer groundDeviceNodes;
std::unordered_map<uint32_t, double> Ctotal;
double T = 20.0;  
std::map<uint32_t, std::map<uint32_t, std::vector<bool>>> serviceRequests; 
std::map<uint32_t, std::map<uint32_t, std::vector<bool>>> serviceFailures; 
std::map<uint32_t, std::map<uint32_t, std::map<std::string, std::string>>> droneServiceAssignments;
std::set<uint32_t> removedDrones;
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
    const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList,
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
  ServiceRequestApp() : m_deviceId(0), m_requestProbability(0.5) {} // Default probability 0.5
  virtual ~ServiceRequestApp() {}

  void SetRequestProbability(double probability) {
    m_requestProbability = probability;
  }
const std::map<double, std::vector<std::pair<uint32_t, bool>>>& GetServiceEvents() const;
  void Setup(uint32_t deviceId, const std::string& requestedService,
             std::vector<Drone>& drones,
             const std::unordered_set<uint32_t>& highLoadDrones,
             const std::unordered_set<uint32_t>& highRequestProbabilityDrones) {
    m_deviceId = deviceId;
    m_requestedService = requestedService;
    m_drones = &drones;
    m_highLoadDrones = &highLoadDrones;
    m_highRequestProbabilityDrones = &highRequestProbabilityDrones;
    m_requestTimes.clear(); // Initialize request times
  }

  bool CheckRequestAtTime(uint32_t deviceId, uint32_t timeStep) const {
    // Your existing implementation for checking request times is correct, no changes needed.
    if (m_requestTimes.count(deviceId) > 0) {
      for (uint32_t time : m_requestTimes.at(deviceId)) {
        if (time == timeStep)
          return true;
      }
    }
    return false;
  }
void SetServiceDuration(uint32_t duration) { m_serviceDuration = duration; }

    bool IsServiceActiveAtTime(uint32_t deviceId, uint32_t timeStep) const {
        if (m_activeServices.count(deviceId)) {
            for (const auto& serviceTime : m_activeServices.at(deviceId)) {
                if (timeStep >= serviceTime.first && timeStep < serviceTime.second) { //Check if timeStep is within the service duration
                    return true; // Service is active
                }
            }
        }
        return false; // No active service for this device at this time step
    }
 void StartApplication() override {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<> distrib(0.0, 1.0);

    double requestProbability = 0.5; // Default service request probability

    // Check if the current drone has a higher request probability
    if (m_highRequestProbabilityDrones->count(m_deviceId % m_drones->size())) {
        requestProbability *= 10.0; // 20% of drones have 10 times higher probability
    }

    // Generate a service request based on the probability
    if (distrib(gen) < requestProbability) {
        // Schedule the service request with a random delay
        Ptr<UniformRandomVariable> randomDelay = CreateObject<UniformRandomVariable>();
        double delay = randomDelay->GetValue(0.0, 20.0); // Random delay between 0 and 20 seconds
        Simulator::Schedule(Seconds(delay), &ServiceRequestApp::MakeServiceRequest, this);
    } else {
        // Log if no service request is generated
        NS_LOG_UNCOND("Ground Device " << m_deviceId << " not requesting service at time " 
                      << Simulator::Now().GetSeconds() << " (probability check failed).");
    }
}

private:
  uint32_t m_deviceId;
  std::string m_requestedService;
  double m_requestProbability;
  std::vector<Drone>* m_drones;
  const std::unordered_set<uint32_t>* m_highLoadDrones;
  const std::unordered_set<uint32_t>* m_highRequestProbabilityDrones;
  std::map<uint32_t, std::vector<uint32_t>> m_requestTimes;
  std::map<double, std::vector<std::pair<uint32_t, bool>>> m_serviceEvents;
std::map<uint32_t, std::vector<std::pair<uint32_t, uint32_t>>> m_activeServices; // Store start and end times
    uint32_t m_serviceDuration = 1;
static std::random_device rd;
    static std::mt19937 gen;
    static std::uniform_real_distribution<> distrib;
 void MakeServiceRequest() {
    NS_LOG_UNCOND("Ground Device " << m_deviceId << " requesting service: " << m_requestedService << " at time " << Simulator::Now().GetSeconds());
    uint32_t requestStartTime = static_cast<uint32_t>(Simulator::Now().GetSeconds());
    m_activeServices[m_deviceId].push_back(std::make_pair(requestStartTime, requestStartTime + m_serviceDuration));
    ForwardServiceRequestToDrone(m_deviceId, m_requestedService);
    Simulator::Schedule(Seconds(m_serviceDuration), &ServiceRequestApp::EndServiceRequest, this, m_deviceId, requestStartTime);
}
void EndServiceRequest(uint32_t deviceId, uint32_t requestStartTime) {
    if (m_activeServices.count(deviceId)) {
        for (auto it = m_activeServices.at(deviceId).begin(); it != m_activeServices.at(deviceId).end(); ++it) {
            if (it->first == requestStartTime) {
                m_activeServices.at(deviceId).erase(it);
                break;
            }
        }
    }
}
void ForwardServiceRequestToDrone(uint32_t groundDeviceId, const std::string& requestedService) {
    Ptr<Node> groundDevice = NodeList::GetNode(groundDeviceId);
    Ptr<MobilityModel> groundMobility = groundDevice->GetObject<MobilityModel>();
    Vector groundPosition = groundMobility->GetPosition();

    uint32_t closestDroneId = std::numeric_limits<uint32_t>::max();
    double minDistance = std::numeric_limits<double>::max();

    for (const auto& drone : *m_drones) {
        // Skip removed drones
        if (removedDrones.find(drone.GetId()) != removedDrones.end()) {
            continue;
        }

        Ptr<Node> droneNode = NodeList::GetNode(drone.GetId());
        Ptr<MobilityModel> droneMobility = droneNode->GetObject<MobilityModel>();
        if (droneMobility) {
            Vector dronePosition = droneMobility->GetPosition();
            double distance = CalculateDistance(groundPosition, dronePosition);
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
    if (dstDrone == std::numeric_limits<uint32_t>::max()) {
        NS_LOG_UNCOND("No drones available for the requested service.");
        return; // Exit if no drone found. Do not record failure here.
    }

    std::vector<uint32_t> path = FindMultiHopPath(adjacencyList, *m_drones, closestDroneId, dstDrone);
    bool pathValid = true;
    for (const auto& droneId : path) {
        // Check if any drone in the path is removed
        if (removedDrones.find(droneId) != removedDrones.end()) {
            pathValid = false;
            break;
        }
    }

    if (!pathValid || path.empty()) {
        NS_LOG_UNCOND("No multi-hop path found for the requested service.");
        return; // Exit if no path found. Do not record failure here.
    }

    NS_LOG_UNCOND("Multi-hop path found: ");
    for (const auto& droneId : path) {
        NS_LOG_UNCOND(" -> Drone " << droneId);
    }

    // Assign the service to the drone and update the droneServiceAssignments map
    for (auto& drone : *m_drones) {
        if (drone.GetId() == dstDrone) {
            drone.AssignService(groundDeviceId, requestedService);
            droneServiceAssignments[dstDrone][groundDeviceId][requestedService] = requestedService;
            NS_LOG_UNCOND("Drone " << dstDrone << " assigned to handle service " << requestedService << " for Ground Device " << groundDeviceId);
            break;
        }
    }
}


     };
void UpdateServiceRequestsAndFailures(uint32_t timeStep, const NodeContainer& groundDeviceNodes, const std::unordered_map<uint32_t, std::vector<uint32_t>>& droneToDeviceMap) {
    for (const auto& deviceDronePair : droneToDeviceMap) {
        uint32_t droneId = deviceDronePair.first;
        if (removedDrones.find(droneId) != removedDrones.end()) {
            // If the drone is removed, mark all its services as failed
            for (uint32_t deviceId : deviceDronePair.second) {
                serviceFailures[deviceId][droneId][timeStep] = true;
            }
        } else {
            // Otherwise, check for service requests and failures
            for (uint32_t deviceId : deviceDronePair.second) {
                bool requestExists = false;
                Ptr<Node> groundDevice = groundDeviceNodes.Get(deviceId);
                for (uint32_t i = 0; i < groundDevice->GetNApplications(); ++i) {
                    Ptr<Application> app = groundDevice->GetApplication(i);
                    Ptr<ServiceRequestApp> serviceApp = DynamicCast<ServiceRequestApp>(app);
                    if (serviceApp) {
                        if (serviceApp->CheckRequestAtTime(deviceId, timeStep)) {
                            requestExists = true;
                        }
                        Ctotal[timeStep] += 1.0; // Count potential requests
                    }
                }
                serviceRequests[deviceId][droneId].push_back(requestExists);
                serviceFailures[deviceId][droneId].push_back(false); // Assume no failure unless the drone is removed
            }
        }
    }
}

// Determines optimal positions for drones based on load and traffic patterns
Vector DetermineOptimalPosition(const Rectangle& bounds) {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<> distribX(bounds.xMin, bounds.xMax);
    std::uniform_real_distribution<> distribY(bounds.yMin, bounds.yMax);
    std::uniform_real_distribution<> distribZ(50.0, 150.0); // Altitude between 50 and 150
    double x = distribX(gen);
    double y = distribY(gen);
    double z = distribZ(gen);

    // Return the position as a Vector
    return Vector(x, y, z);
}
void AssignStrategicPositions(NodeContainer& uavNodes, std::vector<Drone>& drones, const Rectangle& bounds) {
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<Node> uav = uavNodes.Get(i);
        Vector position = DetermineOptimalPosition(bounds);
        Ptr<MobilityModel> mobility = uav->GetObject<MobilityModel>();
        if (mobility) {
            mobility->SetPosition(position);
            NS_LOG_INFO("Assigned UAV " << i << " to position: " << position);
        } else {
            NS_LOG_ERROR("No mobility model found for UAV " << i);
        }
    }
}
Ipv4InterfaceContainer uavInterfaces;
Ipv4InterfaceContainer groundDeviceInterfaces;
void DynamicRoutingPolicy(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode) {
    if (isCongested(srcNode, dstNode)) {
        NS_LOG_UNCOND("Network congestion detected. Adjusting flow rules for optimal path...");
        ModifyFlowRules(of13Helper, srcNode, dstNode);}}
void ApplyTrafficShaping(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, uint32_t rateLimit) {
    NS_LOG_UNCOND("Applying traffic shaping (rate limit " << rateLimit << " kbps) for node " << nodeId);
    Ptr<Node> targetNode = NodeList::GetNode(nodeId);
    // Example logic to set rate limit on target node
    Ptr<NetDevice> device = targetNode->GetDevice(0); // Assuming single device per node
    Ptr<PointToPointNetDevice> p2pDevice = DynamicCast<PointToPointNetDevice>(device);
    if (p2pDevice) {
        p2pDevice->SetDataRate(DataRate(rateLimit * 1000)); // Convert kbps to bps
    }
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
void CommunicateWithControllers(Ptr<OFSwitch13InternalHelper> of13Helper, Ptr<Node> controller1, Ptr<Node> controller2) {
    NS_LOG_UNCOND("Simulating REST/gRPC communication between controllers...");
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
    }
}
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

        // Send heartbeats only if before stop time
        if (Simulator::Now().GetSeconds() + heartbeatInterval.GetSeconds() < 20.0) {
            SendHeartbeat(primaryController, backupController);
            SendHeartbeat(backupController, primaryController);
            Simulator::Schedule(heartbeatInterval, &CheckControllerStatus, primaryController, backupController);
        }
    } else {
        NS_LOG_UNCOND("Primary controller still inactive, no action taken.");
    }
}

void HandleFailover(Ptr<Node> backupController) {
    NS_LOG_UNCOND("Backup controller " << backupController->GetId() << " taking over as primary controller");
    primaryControllerActive = true;
    Ptr<OFSwitch13InternalHelper> of13Helper = CreateObject<OFSwitch13InternalHelper>();
    Ipv4Address srcNode = uavInterfaces.GetAddress(0);
Ipv4Address dstNode = uavInterfaces.GetAddress(1);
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
double calculateTotalRequests() {
    double Ctotal = 0.0;
    for (const auto& devicePair : serviceRequests) {
        for (const auto& dronePair : devicePair.second) {
            for (bool request : dronePair.second) {
                if (request) {
                    Ctotal++;
                }
            }
        }
    }
    return Ctotal;
}
void MarkServiceFailuresForDrone(uint32_t droneId) {
    for (auto& devicePair : serviceRequests) {
        if (devicePair.second.count(droneId)) {
            for (size_t t = 0; t < devicePair.second[droneId].size(); ++t) {
                if (devicePair.second[droneId][t]) {
                    serviceFailures[devicePair.first][droneId][t] = true;
                }
            }
        }
    }
}
double calculateConnectivityLoss(double Ctotal) {
    double numerator = 0.0;
    for (const auto& devicePair : serviceRequests) {
        for (const auto& dronePair : devicePair.second) {
            for (size_t t = 0; t < dronePair.second.size(); ++t) {
                if (serviceRequests[devicePair.first][dronePair.first][t] && serviceFailures[devicePair.first][dronePair.first][t]) {
                    numerator += 1.0;
                }
            }
        }
    }
    return (Ctotal > 0) ? (numerator / Ctotal) : 0.0;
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
    if (mobilityA && mobilityB) {
        double distance = CalculateDistance(mobilityA, mobilityB);
        return distance <= range;
    }
    return false;
}

void UpdateAdjacencyList(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, NodeContainer& uavNodes, double communicationRange, const std::set<uint32_t>& removedDrones) {
    adjacencyList.clear();
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        if (removedDrones.count(i)) continue; // More efficient check for presence in set
        for (uint32_t j = i + 1; j < uavNodes.GetN(); ++j) {
            if (removedDrones.count(j)) continue; // More efficient check for presence in set
            if (WithinCommunicationRange(uavNodes.Get(i), uavNodes.Get(j), communicationRange)) {
                double distance = CalculateDistance(uavNodes.Get(i)->GetObject<MobilityModel>(), uavNodes.Get(j)->GetObject<MobilityModel>());
                adjacencyList[i].emplace_back(j, distance);
                adjacencyList[j].emplace_back(i, distance);
            }
        }
    }
}
void RemoveDrone(uint32_t droneId, NodeContainer& uavNodes, std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList) {
    if (adjacencyList.find(droneId) != adjacencyList.end()) {
        adjacencyList.erase(droneId);
    }
    for (auto& entry : adjacencyList) {
        entry.second.erase(std::remove_if(entry.second.begin(), entry.second.end(),
                                         [droneId](const std::pair<uint32_t, double>& p) { return p.first == droneId; }),
                           entry.second.end());
    }
    removedDrones.insert(droneId); // Add to removed drones set
    MarkServiceFailuresForDrone(droneId); // Mark service failures for this drone
}

std::map<uint32_t, int> ComputeDegree(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList) {
    std::map<uint32_t, int> degrees;
    for (const auto& entry : adjacencyList) {
        degrees[entry.first] = entry.second.size();    
    }
    return degrees;
}
void HighDegreeAdaptiveSelection(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, double alpha, std::vector<uint32_t>& selectedDrones, NodeContainer& uavNodes) {
    int numDronesToSelect =  std::ceil(alpha * adjacencyList.size());
    for (int i = 0; i < numDronesToSelect; ++i) {
        if (adjacencyList.empty()) break;
        uint32_t maxDegreeNode = 0;
        size_t maxDegree = 0;
        for (const auto& node : adjacencyList) {
            if (node.second.size() > maxDegree) {
                maxDegree = node.second.size();
                maxDegreeNode = node.first;
            }
        }
        selectedDrones.push_back(maxDegreeNode);
        RemoveDrone(maxDegreeNode, uavNodes, adjacencyList); // Fixed call
    }
}

double CalculateBetweenness(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, uint32_t droneId) {
    std::map<uint32_t, std::vector<uint32_t>> predecessors;
    std::map<uint32_t, double> sigma;
    std::map<uint32_t, double> dist;
    std::map<uint32_t, double> delta;

    for (const auto& sourcePair : adjacencyList) {
        uint32_t source = sourcePair.first;
        for (const auto& nodePair : adjacencyList) {
            uint32_t node = nodePair.first;
            sigma[node] = 0.0;
            dist[node] = std::numeric_limits<double>::infinity();
            predecessors[node].clear();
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

            if (adjacencyList.find(v) == adjacencyList.end()) continue; // Check if node exists

            for (const auto& neighbor : adjacencyList.at(v)) {
                uint32_t w = neighbor.first;
                if (dist[w] == std::numeric_limits<double>::infinity()) {
                    dist[w] = dist[v] + 1;
                    Q.push(w);
                }
                if (dist[w] == dist[v] + 1) {
                    sigma[w] += sigma[v];
                    predecessors[w].push_back(v);
                }
            }
        }
        std::map<uint32_t, double> deltaAccumulated;
        for (auto it = order.rbegin(); it != order.rend(); ++it) {
            uint32_t w = *it;
            if (predecessors.find(w) == predecessors.end()) continue;
            for (uint32_t v : predecessors[w]) {
                deltaAccumulated[v] += sigma[v] / sigma[w] * (1.0 + deltaAccumulated[w]);
            }
            if (w != source) {
                delta[w] += deltaAccumulated[w];
            }
        }
    }
    if(delta.find(droneId)!=delta.end()){
        return delta[droneId];
    }
    return 0;
}
void HighBetweennessAdaptiveSelection(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, double alpha, std::vector<uint32_t>& selectedDrones, NodeContainer& uavNodes) {
    int numDronesToSelect =  std::ceil(alpha * adjacencyList.size());
    for (int i = 0; i < numDronesToSelect; ++i) {
        if (adjacencyList.empty()) break;
        double maxBetweenness = -1.0;
        uint32_t maxBetweennessNode = 0;
        for (const auto& nodePair : adjacencyList) {
            double betweennessValue = CalculateBetweenness(adjacencyList, nodePair.first);
            if (betweennessValue > maxBetweenness) {
                maxBetweenness = betweennessValue;
                maxBetweennessNode = nodePair.first;
            }
        }
        selectedDrones.push_back(maxBetweennessNode);
        RemoveDrone(maxBetweennessNode, uavNodes, adjacencyList); // Fixed call
    }
}
double CalculateCloseness(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, uint32_t startNodeId) {
    int numNodes = adjacencyList.size();

    if (adjacencyList.find(startNodeId) == adjacencyList.end() || numNodes <= 1) {
        return 0.0; // Handle cases where the node doesn't exist or only one node
    }
    std::map<uint32_t, double> distances;
    std::queue<uint32_t> q;
    std::set<uint32_t> visited;
    for (const auto& node : adjacencyList) {
        distances[node.first] = std::numeric_limits<double>::infinity();
    }
    distances[startNodeId] = 0;
    q.push(startNodeId);
    visited.insert(startNodeId);

    while (!q.empty()) {
        uint32_t u = q.front();
        q.pop();

        if (adjacencyList.find(u) == adjacencyList.end()) continue; // Check if node is still in the graph

        for (const auto& neighborPair : adjacencyList.at(u)) {
            uint32_t v = neighborPair.first;
            if (visited.find(v) == visited.end()) {
                distances[v] = distances[u] + 1;
                q.push(v);
                visited.insert(v);
            }
        }
    }
    double sumDistances = 0;
    int reachableNodes = 0;
    for (const auto& dist : distances) {
        if (dist.second != std::numeric_limits<double>::infinity()) {
            sumDistances += dist.second;
            reachableNodes++;
        }
    }
    if (reachableNodes > 1) { // Avoid division by zero and handle disconnected nodes correctly
        return (double)(reachableNodes - 1) / sumDistances;
    } else {
        return 0.0;
    }
}
void HighClosenessAdaptiveSelection(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, double alpha, std::vector<uint32_t>& selectedDrones, NodeContainer& uavNodes) {
    int numDronesToSelect =  std::ceil(alpha * adjacencyList.size());
    for (int i = 0; i < numDronesToSelect; ++i) {
        if (adjacencyList.empty()) break;
        double maxCloseness = -1.0;
        uint32_t maxClosenessNode = 0;
        for (const auto& nodePair : adjacencyList) {
            double closenessValue = CalculateCloseness(adjacencyList, nodePair.first);
            if (closenessValue > maxCloseness) {
                maxCloseness = closenessValue;
                maxClosenessNode = nodePair.first;
            }
        }
        selectedDrones.push_back(maxClosenessNode);
        RemoveDrone(maxClosenessNode, uavNodes, adjacencyList); // Fixed call
    }
}
void RandomSelection(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, double alpha, std::vector<uint32_t>& selectedDrones, NodeContainer& uavNodes) {
    size_t numDronesToSelect =  std::ceil(alpha * adjacencyList.size());
    std::vector<uint32_t> availableDrones;
    for (const auto& nodePair : adjacencyList) {
        if (removedDrones.find(nodePair.first) == removedDrones.end()) { // Only consider active drones
            availableDrones.push_back(nodePair.first);
        }
    }
    std::random_device rd;
    std::mt19937 gen(rd());
    std::shuffle(availableDrones.begin(), availableDrones.end(), gen);
    for (size_t i = 0; i < numDronesToSelect && i < availableDrones.size(); ++i) { // Use size_t
        uint32_t selectedDrone = availableDrones[i];
        selectedDrones.push_back(selectedDrone);
        RemoveDrone(selectedDrone, uavNodes, adjacencyList); // Remove the selected drone
    }
}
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
void CheckConnectivity(NodeContainer& uavNodes, double communicationRange) {
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<Node> nodeA = uavNodes.Get(i);
        Ptr<MobilityModel> mobilityA = nodeA->GetObject<MobilityModel>();
        for (uint32_t j = i + 1; j < uavNodes.GetN(); ++j) {
            Ptr<Node> nodeB = uavNodes.Get(j);
            Ptr<MobilityModel> mobilityB = nodeB->GetObject<MobilityModel>();
            if (mobilityA && mobilityB) {
                double distance = CalculateDistance(mobilityA, mobilityB);
                if (distance <= communicationRange) {
                    NS_LOG_UNCOND("Node " << i << " can communicate with Node " << j << " (Distance: " << distance << ")");
                } else {
                    NS_LOG_UNCOND("Node " << i << " cannot communicate with Node " << j << " (Distance: " << distance << ")");
                }
            }
        }
    }
 Simulator::Schedule(Seconds(10.0), &CheckConnectivity, std::ref(uavNodes), 800.0);    
}
void SeverDroneConnections(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, uint32_t droneId) {
    // Remove all edges connected to the attacked drone
    adjacencyList.erase(droneId);
    for (auto& [node, neighbors] : adjacencyList) {
        neighbors.erase(std::remove_if(neighbors.begin(), neighbors.end(),
                                       [droneId](const std::pair<uint32_t, double>& neighbor) {
                                           return neighbor.first == droneId;
                                       }),
                        neighbors.end());
    }
}
double RunRandomSelectionTest(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> originalAdjacencyList, double alpha, NodeContainer& uavNodes, double communicationRange) {
    std::vector<uint32_t> selectedDrones;
    std::set<uint32_t> removedDrones;
    std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> tempAdjList = originalAdjacencyList;
    RandomSelection(tempAdjList, alpha, selectedDrones, uavNodes); // Fixed call
    for (const auto& droneId : selectedDrones) {
        removedDrones.insert(droneId);
    }
    UpdateAdjacencyList(tempAdjList, uavNodes, communicationRange, removedDrones);
    double Ctotal = calculateTotalRequests();
    return calculateConnectivityLoss(Ctotal);
}
double RunMultipleRandomSelectionTests(int numTests, std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> originalAdjacencyList, double alpha, NodeContainer& uavNodes, double communicationRange) {
    double avgCl = 0.0;
    for (int test = 0; test < numTests; ++test) {
        auto tempAdjacencyList = originalAdjacencyList;
        auto tempRemovedDrones = removedDrones;
        std::vector<uint32_t> selectedDrones;
        RandomSelection(tempAdjacencyList, alpha, selectedDrones, uavNodes); // Fixed call
        for (uint32_t droneId : selectedDrones) {
            tempRemovedDrones.insert(droneId);
            RemoveDrone(droneId, uavNodes, tempAdjacencyList); // Fixed call
            MarkServiceFailuresForDrone(droneId);
        }
        double cl = calculateConnectivityLoss(calculateTotalRequests());
        avgCl += cl;
    }
    avgCl /= numTests;
    return avgCl;
}
// Function to count the total number of service failures
int countServiceFailures() {
    int totalFailures = 0;
    for (const auto& devicePair : serviceFailures) {
        for (const auto& dronePair : devicePair.second) {
            for (bool failure : dronePair.second) {
                if (failure) {
                    totalFailures++;
                }
            }
        }
    }
    return totalFailures;
}
    int main(int argc, char *argv[]) {
    LogComponentEnable("UavSdnNetwork", LOG_LEVEL_ALL);

    CommandLine cmd;
    cmd.Parse(argc, argv);
    NodeContainer uavNodes, controllerNodes, groundDeviceNodes, switchNodes,apNodes;
    uavNodes.Create(20);                
    controllerNodes.Create(2);          
    groundDeviceNodes.Create(1000);  
    switchNodes.Create(2); 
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
        std::shuffle(services.begin(), services.end(), gen);
       drones.emplace_back(i, std::vector<std::string>(services.begin(), services.begin() + 2));}
       
    // WiFi Setup
     WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211a);
    WifiMacHelper apMac;
    apMac.SetType("ns3::ApWifiMac");
    Ssid ssid = Ssid("uav-network"); // Set an SSID
    apMac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(ssid));
    YansWifiPhyHelper wifiPhy;
    wifiPhy.Set("TxPowerStart", DoubleValue(20.0));
    wifiPhy.Set("TxPowerEnd", DoubleValue(20.0));
    wifiPhy.Set("RxGain", DoubleValue(0.0));
    YansWifiChannelHelper wifiChannel;
    wifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    wifiChannel.AddPropagationLoss("ns3::FriisPropagationLossModel");
    wifiPhy.SetChannel(wifiChannel.Create());
    NetDeviceContainer apDevices = wifi.Install(wifiPhy, apMac, apNodes);
    WifiMacHelper staMac;
    staMac.SetType("ns3::StaWifiMac");
    staMac.SetType("ns3::StaWifiMac", "Ssid", SsidValue(ssid)); // Use the same SSID
    NetDeviceContainer uavDevices = wifi.Install(wifiPhy, staMac, uavNodes);
    WifiMacHelper wifiMacAdhoc;
    wifiMacAdhoc.SetType("ns3::AdhocWifiMac");
    NetDeviceContainer groundDevices = wifi.Install(wifiPhy, wifiMacAdhoc, groundDeviceNodes);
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
    MobilityHelper mobilityStatic;
    mobilityStatic.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobilityStatic.Install(controllerNodes);
    mobilityStatic.Install(switchNodes);
    mobilityStatic.Install(apNodes); // Static mobility for APs

    for (uint32_t i = 0; i < controllerNodes.GetN(); ++i) {
        Ptr<Node> controller = controllerNodes.Get(i);
        Ptr<MobilityModel> mobility = controller->GetObject<MobilityModel>();
        if (mobility) {
            mobility->SetPosition(Vector(i * 10.0, 0.0, 0.0)); // Example positions
        }
    }
    for (uint32_t i = 0; i < switchNodes.GetN(); ++i) {
        Ptr<Node> sw = switchNodes.Get(i);
        Ptr<MobilityModel> mobility = sw->GetObject<MobilityModel>();
        if (mobility) {
            mobility->SetPosition(Vector(i * 10.0, 10.0, 0.0)); // Example positions
        }
    }
     for (uint32_t i = 0; i < apNodes.GetN(); ++i) {
        Ptr<Node> ap = apNodes.Get(i);
        Ptr<MobilityModel> mobility = ap->GetObject<MobilityModel>();
        if (mobility) {
            mobility->SetPosition(Vector(i * 50.0, 50.0, 0.0)); // Example AP positions
        }
    }
    // Adding applications to ground devices
     std::unordered_map<uint32_t, std::vector<uint32_t>> droneToDeviceMap;
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        uint32_t assignedDrone = i % uavNodes.GetN();
        int deviceMultiplier = 1;
        if (highLoadDrones.count(assignedDrone)) {
            deviceMultiplier = 10; // 20% of drones serve 10 times more devices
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
        serviceApp->SetServiceDuration(5);
        groundDevice->AddApplication(serviceApp);
          Ptr<UniformRandomVariable> randomStartTime = CreateObject<UniformRandomVariable>();
    double startTime = randomStartTime->GetValue(0.0, 20.0); // Random start time between 0 and 20 seconds
    serviceApp->SetStartTime(Seconds(startTime));
  serviceApp->SetStopTime(Seconds(20.0));
}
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
    Ipv4ListRoutingHelper routing = Ipv4ListRoutingHelper();
    routing.Add(aodv, 10); // Set priority of AODV to 10
    internet.SetRoutingHelper(routing);
    internet.Install(uavNodes);
    internet.Install(controllerNodes);
    internet.Install(groundDeviceNodes);
    internet.Install(switchNodes);
    internet.Install(apNodes);
    // IP Address Assignment
    Ipv4AddressHelper ipv4_uav;
    ipv4_uav.SetBase("10.0.1.0", "255.255.255.0"); // UAV Network (/24)
    Ipv4InterfaceContainer uavInterfaces = ipv4_uav.Assign(uavDevices);
    Ipv4AddressHelper ipv4_ap;
    ipv4_ap.SetBase("192.168.1.0", "255.255.255.0"); // AP Network (/24)
    Ipv4InterfaceContainer apInterfaces = ipv4_ap.Assign(apDevices);
    Ipv4AddressHelper ipv4_ground;
    ipv4_ground.SetBase("10.0.4.0", "255.255.252.0"); // Ground Device Network (/22)
    Ipv4InterfaceContainer groundDeviceInterfaces = ipv4_ground.Assign(groundDevices);
    
    PointToPointHelper p2p;
    p2p.SetDeviceAttribute("DataRate", StringValue("100Mbps"));
    p2p.SetChannelAttribute("Delay", StringValue("2ms"));
    NetDeviceContainer apSwitchLinks;
    Ipv4InterfaceContainer apSwitchInterfaces;
    for (uint32_t i = 0; i < apNodes.GetN(); ++i) {
        NetDeviceContainer link = p2p.Install(apNodes.Get(i), switchNodes.Get(i % switchNodes.GetN()));
        apSwitchLinks.Add(link);
    }
    Ipv4AddressHelper ipv4_ap_switch; // Declare the helper
    ipv4_ap_switch.SetBase("192.168.2.0", "255.255.255.0"); // Set the base address
    apSwitchInterfaces = ipv4_ap_switch.Assign(apSwitchLinks);
    
    // Create and configure CSMA devices for switches and controllers
    CsmaHelper csma;
    csma.SetChannelAttribute("DataRate", DataRateValue(DataRate("100Mbps")));
    csma.SetChannelAttribute("Delay", TimeValue(MilliSeconds(2)));
    Ptr<OFSwitch13InternalHelper> of13Helper = CreateObject<OFSwitch13InternalHelper>();
    NetDeviceContainer controllerDevices = csma.Install(controllerNodes);
    Ipv4InterfaceContainer controllerInterfaces = ipv4_ground.Assign(controllerDevices);
    Ipv4AddressHelper ipv4_switch_controller;
    ipv4_switch_controller.SetBase("192.168.3.0", "255.255.255.0"); // Switch-Controller Network (/24)
    of13Helper->InstallController(controllerNodes.Get(0));
    of13Helper->InstallController(controllerNodes.Get(1));
    for (uint32_t i = 0; i < switchNodes.GetN(); ++i) {
        NodeContainer switchNodeContainer(switchNodes.Get(i)); // Create a container with *one* switch
        NetDeviceContainer switchDevices = csma.Install(switchNodeContainer); // Install devices for THIS switch ONLY
        Ipv4InterfaceContainer switchInterfaces = ipv4_ground.Assign(switchDevices);
        of13Helper->InstallSwitch(switchNodes.Get(i), switchDevices);
    } 
uint32_t T = 20;
std::set<uint32_t> removedDrones;
std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> adjacencyList;
double communicationRange = 800.0;
std::vector<std::string> attackStrategies = {"HDA", "HBA", "HCA", "Random"};
std::map<std::string, int> strategyToIndex = {
    {"HDA", 0},
    {"HBA", 1},
    {"HCA", 2},
    {"Random", 3}
};

// Initialize serviceRequests and serviceFailures (if not already done)
for (uint32_t deviceId = 0; deviceId < groundDeviceNodes.GetN(); ++deviceId) {
    for (uint32_t droneId = 0; droneId < uavNodes.GetN(); ++droneId) {
        serviceRequests[deviceId][droneId] = std::vector<bool>(T, false);
        serviceFailures[deviceId][droneId] = std::vector<bool>(T, false);
    }
}

// Initialize the adjacency list (if not already done)
for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
    for (uint32_t j = i + 1; j < uavNodes.GetN(); ++j) {
        if (WithinCommunicationRange(uavNodes.Get(i), uavNodes.Get(j), communicationRange)) {
            double distance = CalculateDistance(uavNodes.Get(i)->GetObject<MobilityModel>(), uavNodes.Get(j)->GetObject<MobilityModel>());
            adjacencyList[i].emplace_back(j, distance);
            adjacencyList[j].emplace_back(i, distance);
        }
    }
}

double Ctotal = calculateTotalRequests();
std::vector<std::vector<double>> clResults(4, std::vector<double>(uavNodes.GetN() + 1, 0.0));

for (uint32_t numToRemove = 1; numToRemove <= uavNodes.GetN(); ++numToRemove) {
    for (const auto& strategy : attackStrategies) {
        Simulator::Schedule(Seconds(numToRemove * 5.0 + strategyToIndex[strategy] * 0.5), [&, strategy, numToRemove]() mutable {
            double dynamicAlpha = (double)numToRemove / uavNodes.GetN();
            std::vector<uint32_t> selectedDrones;

            // Create copies of the CURRENT state
            auto tempAdjacencyList = adjacencyList;
            auto tempRemovedDrones = removedDrones;

            // Remove already removed drones from the temporary adjacency list
            for (uint32_t droneId : removedDrones) {
                RemoveDrone(droneId, uavNodes, tempAdjacencyList);
            }

            if (strategy == "HDA") {
                HighDegreeAdaptiveSelection(tempAdjacencyList, dynamicAlpha, selectedDrones, uavNodes);
            } else if (strategy == "HBA") {
                HighBetweennessAdaptiveSelection(tempAdjacencyList, dynamicAlpha, selectedDrones, uavNodes);
            } else if (strategy == "HCA") {
                HighClosenessAdaptiveSelection(tempAdjacencyList, dynamicAlpha, selectedDrones, uavNodes);
            } else if (strategy == "Random") {
                double avgCl = 0;
                for (int test = 0; test < 50; ++test) { // Perform multiple random tests
                    std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> randomTempAdjacencyList = adjacencyList;
                    std::set<uint32_t> randomTempRemovedDrones = removedDrones;
                    std::vector<uint32_t> randomSelectedDrones;
                   for (uint32_t droneId : removedDrones) {
                        RemoveDrone(droneId, uavNodes, randomTempAdjacencyList);
                    }
                    RandomSelection(randomTempAdjacencyList, dynamicAlpha, randomSelectedDrones, uavNodes);
                    for (uint32_t droneId : randomSelectedDrones) {
                        randomTempRemovedDrones.insert(droneId);
                        RemoveDrone(droneId, uavNodes, randomTempAdjacencyList);
                    }
                    double CfailedRandom = 0;
                    for (uint32_t deviceId = 0; deviceId < groundDeviceNodes.GetN(); ++deviceId) {
                        for (uint32_t droneId = 0; droneId < uavNodes.GetN(); ++droneId) {
                            for (size_t t = 0; t < T; ++t) {
                                bool serviceRequested = serviceRequests.at(deviceId).at(droneId).at(t);
                                bool communicationFailed = randomTempRemovedDrones.count(droneId);
                                if (serviceRequested && communicationFailed) {
                                    CfailedRandom++;
                                }
                            }
                        }
                    }
                    avgCl += (Ctotal != 0) ? static_cast<double>(CfailedRandom) / Ctotal : 0.0;
                }
                avgCl /= 50;
                clResults[strategyToIndex[strategy]][numToRemove] = avgCl;
                NS_LOG_UNCOND("Random Strategy CL for " << numToRemove << " drones removed: " << avgCl);
                return; // Important: Exit the lambda after the random strategy is handled
            }

            // Update the REAL adjacencyList and removedDrones
            for (uint32_t droneId : selectedDrones) {
                removedDrones.insert(droneId);
                SeverDroneConnections(adjacencyList, droneId);
            }
            UpdateAdjacencyList(adjacencyList, uavNodes, communicationRange, removedDrones);

            // Calculate connectivity loss (for non-Random strategies)
            double Cfailed = 0;
            for (uint32_t deviceId = 0; deviceId < groundDeviceNodes.GetN(); ++deviceId) {
                for (uint32_t droneId = 0; droneId < uavNodes.GetN(); ++droneId) {
                    for (size_t t = 0; t < T; ++t) {
                        bool serviceRequested = serviceRequests.at(deviceId).at(droneId).at(t);
                        bool communicationFailed = removedDrones.count(droneId); // Correct check
                        if (serviceRequested && communicationFailed) {
                            Cfailed++;
                        }
                    }
                }
            }
            double cl = (Ctotal != 0) ? static_cast<double>(Cfailed) / Ctotal : 0.0;
            clResults[strategyToIndex[strategy]][numToRemove] = cl;
            NS_LOG_UNCOND(strategy << " Strategy CL for " << numToRemove << " drones removed: " << cl);
        });
    }
}
    



// Final simulation setup
Simulator::Schedule(Seconds(20.0), &CheckConnectivity, std::ref(uavNodes), communicationRange);
// UDP Echo Server and Client setup
UdpEchoServerHelper echoServer(9);
ApplicationContainer serverApps = echoServer.Install(uavNodes.Get(1));
serverApps.Start(Seconds(1.0));
serverApps.Stop(Seconds(19.0));

UdpEchoClientHelper echoClient(uavInterfaces.GetAddress(1), 9);
echoClient.SetAttribute("MaxPackets", UintegerValue(5));
echoClient.SetAttribute("Interval", TimeValue(Seconds(1.0)));
echoClient.SetAttribute("PacketSize", UintegerValue(1024));
ApplicationContainer clientApps = echoClient.Install(uavNodes.Get(2));
clientApps.Start(Seconds(2.0));
clientApps.Stop(Seconds(20.0));

// Flow Monitor setup
FlowMonitorHelper flowHelper;
Ptr<FlowMonitor> monitor = flowHelper.InstallAll();
if (!monitor) {
    NS_LOG_UNCOND("Failed to create FlowMonitor.");
    return 1;
}

// Schedule periodic network updates and other tasks
Simulator::Schedule(Seconds(1.0), &PeriodicNetworkUpdate, of13Helper, monitor, &flowHelper);
Simulator::Schedule(Seconds(9.0), &CommunicateWithControllers, of13Helper, controllerNodes.Get(0), controllerNodes.Get(1));
Simulator::Schedule(Seconds(3.0), &ElectLeaderController, controllerNodes.Get(0), controllerNodes.Get(1));
Simulator::Schedule(Seconds(2.0), &EnableLocalRoutingDecision, of13Helper, uavInterfaces.GetAddress(0), uavInterfaces.GetAddress(1));
Simulator::Schedule(heartbeatInterval, &CheckControllerStatus, controllerNodes.Get(0), controllerNodes.Get(1));
Simulator::Schedule(Seconds(6.0), &MonitorAndRedistributeWorkload, std::ref(drones));
PerformTopologyProbing(uavNodes.Get(0), Ipv4Address("10.0.1.0"));

// Animation setup
AnimationInterface anim("dsdnuavnew.xml");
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
for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
    anim.SetConstantPosition(groundDeviceNodes.Get(i), -1000, -1000);
}

// Write flow monitor results to file
monitor->SerializeToXmlFile("flow-monitor-results.xml", true, true);

// Log flow statistics
Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier());
if (classifier) {
    std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats();
    for (const auto& flow : stats) {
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
        NS_LOG_UNCOND("  Jitter (ms): " << jitter);
    }
}
std::ofstream outputFile("cl_results.csv");
outputFile << ","; // Empty cell for strategy names
for (uint32_t i = 0; i <= uavNodes.GetN(); ++i) {
    outputFile << i << ",";
}
outputFile << std::endl;

for (const auto& strategy : attackStrategies) {
    outputFile << strategy << ",";
    // *** Corrected inner loop: start from index 1 ***
    for (uint32_t i = 1; i <= uavNodes.GetN(); ++i) {
        outputFile << std::fixed << std::setprecision(2) << clResults[strategyToIndex[strategy]][i] << ",";
    }
    outputFile << std::endl;
}
outputFile.close();
Simulator::Stop(Seconds(20.0));
Simulator::Run();
Simulator::Destroy();

return 0;
}

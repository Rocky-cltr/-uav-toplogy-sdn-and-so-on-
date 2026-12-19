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
#include <mlpack/core.hpp>
#include <mlpack/methods/random_forest/random_forest.hpp>

        
using namespace ns3;
using namespace mlpack; 

uint32_t numDronesRemoved = 0;
NS_LOG_COMPONENT_DEFINE("UavSdnNetwork");
void ModifyFlowRules(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode, bool isDecoy, NodeContainer& switchNodes);
void AddFlowEntry(Ptr<OFSwitch13InternalHelper> of13Helper, Ptr<Node> switchNode, Ipv4Address srcNode, Ipv4Address dstNode, bool isDecoy);
void ApplyTrafficShaping(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, uint32_t rateLimit);
void ProvisionQoS(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, uint32_t priorityLevel);
void ApplySecurityPolicies(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, std::string action);
bool isCongested(Ipv4Address srcNode, Ipv4Address dstNode);
void UpdateNetworkTopology(Ptr<OFSwitch13InternalHelper> of13Helper, FlowMonitorHelper &flowHelper);
void ApplyEnhancedQoS(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, std::string protocol, uint32_t priorityLevel);
void MonitorAndAdjustFlow(Ptr<FlowMonitor> monitor, Ptr<OFSwitch13InternalHelper> of13Helper, FlowMonitorHelper &flowHelper);
void PeriodicNetworkUpdate(Ptr<OFSwitch13InternalHelper> of13Helper, Ptr<FlowMonitor> monitor, FlowMonitorHelper* flowHelper);
double GetNetworkCongestionLevel(ns3::Ipv4Address srcNode, ns3::Ipv4Address dstNode);
bool WithinCommunicationRange(Ptr<Node> nodeA, Ptr<Node> nodeB, double range = 600.0);
 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> adjacencyList;
 std::unordered_map<uint32_t, std::vector<uint32_t>> droneToDeviceMap;
NodeContainer groundDeviceNodes;
double Ctotal = 0.0; 
uint32_t T = 20;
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
        m_servicesBeingProvided[service].insert(groundDeviceId); 
        m_workload += load;
    }
    void ReleaseService(uint32_t groundDeviceId, const std::string& service) {
        m_servicesBeingProvided[service].erase(groundDeviceId); 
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
            return *m_servicesBeingProvided.at(service).begin(); 
        }
        return std::numeric_limits<uint32_t>::max(); 
    }
    uint32_t GetId() const { return m_id; }
    double GetWorkload() const { return m_workload; }
    bool IsAvailable() const { return m_available; }
    const std::vector<std::string>& GetServices() const { return m_services; }
    const std::string& GetCurrentService() const { return m_currentService; }
private:
    uint32_t m_id;
    std::vector<std::string> m_services;    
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
                selectionProbability = 5.0; 
            }
            double score = workload / selectionProbability; 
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
                path.insert(path.begin(), temp); 
                temp = parent[temp]; 
            }
            path.insert(path.begin(), srcDroneId);
            return path; 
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
        if (!drone.IsAvailable() && drone.GetWorkload() > 10.0) { 
            NS_LOG_UNCOND("Drone " << drone.GetId() << " is overloaded. Redistributing service: " << drone.GetCurrentService());
            std::string serviceToReassign = drone.GetCurrentService();
            uint32_t groundDeviceId = drone.GetGroundDeviceId(serviceToReassign); 
            if (groundDeviceId != std::numeric_limits<uint32_t>::max()) {
                drone.ReleaseService(groundDeviceId, serviceToReassign); 
                bool reassigned = false;
                for (auto& otherDrone : drones) {
                    if (otherDrone.CanProvideService(serviceToReassign) && otherDrone.IsAvailable()) {
                        otherDrone.AssignService(groundDeviceId, serviceToReassign); 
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
    Simulator::Schedule(Seconds(5.0), &MonitorAndRedistributeWorkload, drones); 
}
class ServiceRequestApp : public Application {
public:
  ServiceRequestApp() : m_deviceId(0), m_requestProbability(0.5) {} 
  virtual ~ServiceRequestApp() {}
  void UpdateServiceRequestsAndFailures(uint32_t deviceId, uint32_t droneId, uint32_t timeStep, bool requestExists, bool communicationFailed);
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
    m_requestTimes.clear(); 
    m_assignedDroneId = deviceId % drones.size(); 
  }

  bool CheckRequestAtTime(uint32_t deviceId, uint32_t timeStep) const {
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
                if (timeStep >= serviceTime.first && timeStep < serviceTime.second) { 
                    return true; 
                }
            }
        }
        return false; 
    }
 void StartApplication() override {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<> distrib(0.0, 1.0);
    double requestProbability = 0.5; 
    if (m_highRequestProbabilityDrones->count(m_deviceId % m_drones->size())) {
        requestProbability *= 10.0; 
    }
    if (distrib(gen) < requestProbability) {
      
        Ptr<UniformRandomVariable> randomDelay = CreateObject<UniformRandomVariable>();
        double delay = randomDelay->GetValue(0.0, 20.0); // Random delay between 0 and 20 seconds
        Simulator::Schedule(Seconds(delay), &ServiceRequestApp::MakeServiceRequest, this);
    } else {
      
        NS_LOG_UNCOND("Ground Device " << m_deviceId << " not requesting service at time " 
                      << Simulator::Now().GetSeconds() << " (probability check failed).");
    }
}
private:
  uint32_t m_deviceId;
  std::string m_requestedService;
  double m_requestProbability;
  std::vector<Drone>* m_drones;
   uint32_t m_assignedDroneId;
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
    uint32_t timeStep = static_cast<uint32_t>(Simulator::Now().GetSeconds()); // Calculate current time step
    if (timeStep >= T) {
        NS_LOG_WARN("Time step " << timeStep << " exceeds simulation duration T = " << T);
        return;
    }

    NS_LOG_UNCOND("Ground Device " << m_deviceId << " requesting service: " << m_requestedService << " at time " << timeStep);
    m_activeServices[m_deviceId].push_back(std::make_pair(timeStep, timeStep + m_serviceDuration));
    ForwardServiceRequestToDrone(m_deviceId, m_requestedService);
    this->UpdateServiceRequestsAndFailures(m_deviceId, m_assignedDroneId, timeStep, true, false);
    Simulator::Schedule(Seconds(m_serviceDuration), &ServiceRequestApp::EndServiceRequest, this, m_deviceId, timeStep);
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
        return; 
    }
    uint32_t dstDrone = FindOptimalDrone(*m_drones, requestedService, *m_highLoadDrones);
    if (dstDrone == std::numeric_limits<uint32_t>::max()) {
        NS_LOG_UNCOND("No drones available for the requested service.");
        return; 
    }

    std::vector<uint32_t> path = FindMultiHopPath(adjacencyList, *m_drones, closestDroneId, dstDrone);
    bool pathValid = true;
    for (const auto& droneId : path) {
        if (removedDrones.find(droneId) != removedDrones.end()) {
            pathValid = false;
            break;
        }
    }

    if (!pathValid || path.empty()) {
        NS_LOG_UNCOND("No multi-hop path found for the requested service.");
        return; 
    }

    NS_LOG_UNCOND("Multi-hop path found: ");
    for (const auto& droneId : path) {
        NS_LOG_UNCOND(" -> Drone " << droneId);
    }
    for (auto& drone : *m_drones) {
        if (drone.GetId() == closestDroneId) {
            drone.AssignService(groundDeviceId, requestedService);
            droneServiceAssignments[closestDroneId][groundDeviceId][requestedService] = requestedService;
            uint32_t timeStep = static_cast<uint32_t>(Simulator::Now().GetSeconds());
            this->UpdateServiceRequestsAndFailures(groundDeviceId, closestDroneId, timeStep, true, false);

            NS_LOG_UNCOND("Drone " << closestDroneId << " assigned to handle service " << requestedService
                                  << " for Ground Device " << groundDeviceId);
            break;
        }
    }
}   };
Vector DetermineOptimalPosition(const Rectangle& bounds) {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<> distribX(bounds.xMin, bounds.xMax);
    std::uniform_real_distribution<> distribY(bounds.yMin, bounds.yMax);
    std::uniform_real_distribution<> distribZ(50.0, 150.0); 
    double x = distribX(gen);
    double y = distribY(gen);
    double z = distribZ(gen);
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
void DynamicRoutingPolicy(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode, NodeContainer& switchNodes) {
    if (isCongested(srcNode, dstNode)) {
        NS_LOG_UNCOND("Network congestion detected. Adjusting flow rules for optimal path...");
        ModifyFlowRules(of13Helper, srcNode, dstNode, false, switchNodes); // Add isDecoy and switchNodes
    }
}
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
void ProvisionQoS(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, uint32_t priorityLevel, NodeContainer& switchNodes) {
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
            ModifyFlowRules(of13Helper, srcAddress, dstAddress, false, switchNodes); // Add isDecoy and switchNodes
            NS_LOG_UNCOND("Provisioned QoS for flow from " << srcAddress << " to " << dstAddress
                            << " with priority " << priorityLevel << " and rate limit " << rateLimit << " kbps.");
        }
    }
}
void MonitorAndAdjustFlow(Ptr<FlowMonitor> monitor, Ptr<OFSwitch13InternalHelper> of13Helper, FlowMonitorHelper &flowHelper) {
    
    monitor->CheckForLostPackets();
    Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier());
    FlowMonitor::FlowStatsContainer stats = monitor->GetFlowStats();
    for (auto it = stats.begin(); it != stats.end(); ++it) {
        Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(it->first);
        if (it->second.rxPackets > 100) { // Example condition
            NS_LOG_UNCOND("Adjusting flow: SRC=" << t.sourceAddress << ", DST=" << t.destinationAddress);
            AddFlowEntry(of13Helper, NodeList::GetNode(0), t.sourceAddress, t.destinationAddress, false);
        }
    }
}
void PeriodicNetworkUpdate(Ptr<OFSwitch13InternalHelper> of13Helper, Ptr<FlowMonitor> monitor, FlowMonitorHelper* flowHelper) {
    MonitorAndAdjustFlow(monitor, of13Helper, *flowHelper);
    UpdateNetworkTopology(of13Helper, *flowHelper);
}

double getTrafficLoad(ns3::Ipv4Address srcNode, ns3::Ipv4Address dstNode) {
    return 0.5; 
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
void EnableLocalRoutingDecision(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode, NodeContainer& switchNodes) {
    if (isCongested(srcNode, dstNode)) {
        NS_LOG_UNCOND("Local routing decision made due to congestion between " << srcNode << " and " << dstNode);
        ModifyFlowRules(of13Helper, srcNode, dstNode, false, switchNodes); 
    }
}

bool primaryControllerActive = true;  
Time heartbeatInterval = Seconds(5.0);  
void ReceiveHeartbeat(Ptr<Node> receiver);
void HandleFailover(Ptr<Node> backupController, NodeContainer& switchNodes);
// Send a heartbeat signal from primary to backup and vice versa
void SendHeartbeat(Ptr<Node> sender, Ptr<Node> receiver) {
    NS_LOG_UNCOND("Sending heartbeat from " << sender->GetId() << " to " << receiver->GetId());
    
    Simulator::Schedule(heartbeatInterval, [receiver]() {
        NS_LOG_UNCOND("Heartbeat received by " << receiver->GetId());
        if (receiver->GetId() == 1) {
            primaryControllerActive = true;
        }
    });
}
void ReceiveHeartbeat(Ptr<Node> receiver) {
    NS_LOG_UNCOND("Heartbeat received by " << receiver->GetId());
    if (receiver->GetId() == 1) {
        primaryControllerActive = true;
    }
}

void CheckControllerStatus(Ptr<Node> primaryController, Ptr<Node> backupController, NodeContainer& switchNodes) {
    static bool failoverTriggered = false; // Tracks if failover is already initiated

    if (!primaryControllerActive && !failoverTriggered) {
        NS_LOG_UNCOND("Primary controller down, initiating failover...");
        failoverTriggered = true; // Avoid re-triggering failover
        Simulator::Schedule(Seconds(0.1), [backupController, &switchNodes]() {
            HandleFailover(backupController, switchNodes);
        });
    } else if (primaryControllerActive) {
        // Reset failover flag if the primary controller is active again
        failoverTriggered = false;

        if (Simulator::Now().GetSeconds() + heartbeatInterval.GetSeconds() < 20.0) {
            Simulator::Schedule(heartbeatInterval, [primaryController, backupController]() {
                SendHeartbeat(primaryController, backupController);
            });
            Simulator::Schedule(heartbeatInterval, [backupController, primaryController]() {
                SendHeartbeat(backupController, primaryController);
            });
            Simulator::Schedule(heartbeatInterval, [primaryController, backupController, &switchNodes]() {
                CheckControllerStatus(primaryController, backupController, switchNodes);
            });
        }
    } else {
        NS_LOG_UNCOND("Primary controller still inactive, no action taken.");
    }
}
void HandleFailover(Ptr<Node> backupController, NodeContainer& switchNodes) {
    NS_LOG_UNCOND("Backup controller " << backupController->GetId() << " taking over as primary controller");
    primaryControllerActive = true;
    Ptr<OFSwitch13InternalHelper> of13Helper = CreateObject<OFSwitch13InternalHelper>();
    Ipv4Address srcNode = uavInterfaces.GetAddress(0);
    Ipv4Address dstNode = uavInterfaces.GetAddress(1);
    ModifyFlowRules(of13Helper, srcNode, dstNode, false, switchNodes);
}
void PerformTopologyProbing(Ptr<Node> probingNode, Ipv4Address targetAddress) {
    Ptr<V4TraceRoute> traceroute = CreateObject<V4TraceRoute>();
    traceroute->SetAttribute("Remote", Ipv4AddressValue(targetAddress));
    traceroute->SetAttribute("Verbose", BooleanValue(true));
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
double CalculateConnectivityLoss(double Ctotal) {
    if (Ctotal == 0) {
        NS_LOG_WARN("Ctotal is zero. Connectivity Loss cannot be calculated.");
        return 0.0;
    }

    double numerator = 0.0;
     for (const auto& devicePair : serviceRequests) {
        uint32_t deviceId = devicePair.first;
        for (const auto& dronePair : devicePair.second) {
            uint32_t droneId = dronePair.first;
            for (size_t t = 0; t < dronePair.second.size(); ++t) {
                bool requestExists = serviceRequests[deviceId][droneId][t];
                bool communicationFailed = serviceFailures[deviceId][droneId][t];
                if (requestExists) {
                    Ctotal += 1.0;
                }
                if (requestExists && communicationFailed) {
                    numerator += 1.0;
                }
            }
        }
    }
    double cl = numerator / Ctotal;
    NS_LOG_DEBUG("Calculated Connectivity Loss: " << cl);
    return cl;
}
void TrainRandomForestModel(mlpack::RandomForest<>& rfModel) {
    // Step 1: Generate synthetic training data
    arma::mat trainingData(3, 100); // 3 features, 100 samples
    arma::Row<size_t> labels(100);  // Labels for each sample

    for (size_t i = 0; i < 100; ++i) {
        // Example features: random values for testing
        trainingData(0, i) = (double)(i % 3); // Feature 1: Role indicator
        trainingData(1, i) = (double)(i % 2); // Feature 2: Workload indicator
        trainingData(2, i) = (double)(i % 4); // Feature 3: Connectivity indicator
        labels(i) = (i % 2 == 0) ? 0 : 1;
    }
    rfModel = mlpack::RandomForest<>(trainingData, labels, 2, 10); // 2 classes, 10 trees
    NS_LOG_INFO("Random Forest model trained successfully.");
}
void GenerateDualRoleVirtualTopology(NodeContainer& drones, Ptr<OFSwitch13InternalHelper> of13Helper, arma::mat& featureMatrix, mlpack::RandomForest<>& rfModel, NodeContainer& switchNodes) {
    NS_LOG_INFO("Generating Virtual Topology with Dual Roles...");

    arma::Row<size_t> predictions;
    rfModel.Classify(featureMatrix, predictions);
    for (uint32_t i = 0; i < drones.GetN(); ++i) {
        Ptr<Node> drone = drones.Get(i);
        Ipv4Address src = drone->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();

        if (predictions[i] == 1) { 
            NS_LOG_INFO("Drone " << i << " assigned as Decoy-Heavy UAV.");
            for (uint32_t j = 0; j < drones.GetN(); ++j) {
                if (i != j) { 
                    Ptr<Node> otherDrone = drones.Get(j);
                    Ipv4Address dst = otherDrone->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();
                    Ptr<Node> switchNode = switchNodes.Get(0); 
                    AddFlowEntry(of13Helper, switchNode, src, dst, true); 
                }
            }
        } else { 
            NS_LOG_INFO("Drone " << i << " assigned as Functional-Heavy UAV.");
            if (i < drones.GetN() - 1) {
                Ptr<Node> nextDrone = drones.Get(i + 1);
                Ipv4Address dst = nextDrone->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();
                Ptr<Node> switchNode = switchNodes.Get(0); // Use the first switch node
                AddFlowEntry(of13Helper, switchNode, src, dst, false); // Normal routing
            }
        }
    }

    NS_LOG_INFO("Virtual Topology with Dual Roles Generated.");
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
void UpdateAdjacencyList(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& localAdjacencyList, 
                         NodeContainer& uavNodes, double communicationRange, 
                         const std::set<uint32_t>& localRemovedDrones) {
    localAdjacencyList.clear();
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        if (localRemovedDrones.count(i)) continue; 
        for (uint32_t j = i + 1; j < uavNodes.GetN(); ++j) {
            if (localRemovedDrones.count(j)) continue; 
            if (WithinCommunicationRange(uavNodes.Get(i), uavNodes.Get(j), communicationRange)) {
                double distance = CalculateDistance(uavNodes.Get(i)->GetObject<MobilityModel>(), 
                                                   uavNodes.Get(j)->GetObject<MobilityModel>());
                localAdjacencyList[i].emplace_back(j, distance);
                localAdjacencyList[j].emplace_back(i, distance);
            }
        }
    }
}
void RemoveDrone(uint32_t droneId, NodeContainer& uavNodes, 
                 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& localAdjacencyList) {
    if (localAdjacencyList.empty()) {
        NS_LOG_WARN("Adjacency list is empty. No drones to remove.");
        return;
    }
    if (localAdjacencyList.find(droneId) == localAdjacencyList.end()) {
        NS_LOG_WARN("Drone " << droneId << " not found in the adjacency list.");
        return;
    }
    localAdjacencyList.erase(droneId);
    for (auto& entry : localAdjacencyList) {
        entry.second.erase(std::remove_if(entry.second.begin(), entry.second.end(),
                                         [droneId](const std::pair<uint32_t, double>& p) { return p.first == droneId; }),
                           entry.second.end());
    }
    removedDrones.insert(droneId); 
    MarkServiceFailuresForDrone(droneId);

    NS_LOG_INFO("Drone " << droneId << " removed from the network.");
}
void ServiceRequestApp::UpdateServiceRequestsAndFailures(uint32_t deviceId, uint32_t droneId, uint32_t timeStep, bool requestExists, bool communicationFailed) {
     if (timeStep >= T) {
        NS_LOG_WARN("Time step " << timeStep << " exceeds simulation duration T = " << T);
        return;
    }
    if (serviceRequests[deviceId][droneId].size() <= timeStep) {
        serviceRequests[deviceId][droneId].resize(timeStep + 1, false);
    }
    if (serviceFailures[deviceId][droneId].size() <= timeStep) {
        serviceFailures[deviceId][droneId].resize(timeStep + 1, false);
    }
    serviceRequests[deviceId][droneId][timeStep] = requestExists;
    serviceFailures[deviceId][droneId][timeStep] = communicationFailed;
    if (requestExists) {
        Ctotal += 1.0;
    }
}

std::map<uint32_t, int> ComputeDegree(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList) {
    std::map<uint32_t, int> degrees;
    for (const auto& entry : adjacencyList) {
        degrees[entry.first] = entry.second.size();    
    }
    return degrees;
}
void HighDegreeAdaptiveSelection(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& localAdjacencyList, 
                                 double alpha, std::vector<uint32_t>& selectedDrones, NodeContainer& uavNodes) {
    int numDronesToSelect = std::ceil(alpha * localAdjacencyList.size());
    for (int i = 0; i < numDronesToSelect; ++i) {
        if (localAdjacencyList.empty()) break;
        std::map<uint32_t, int> degrees = ComputeDegree(localAdjacencyList);
        uint32_t maxDegreeNode = 0;
        int maxDegree = 0;
        for (const auto& [node, degree] : degrees) {
            if (degree > maxDegree) {
                maxDegree = degree;
                maxDegreeNode = node;
            }
        }
        selectedDrones.push_back(maxDegreeNode);
        RemoveDrone(maxDegreeNode, uavNodes, localAdjacencyList);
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

            if (adjacencyList.find(v) == adjacencyList.end()) continue; 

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
void HighBetweennessAdaptiveSelection(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& localAdjacencyList, 
                                      double alpha, std::vector<uint32_t>& selectedDrones, NodeContainer& uavNodes) {
    int numDronesToSelect = std::ceil(alpha * localAdjacencyList.size());
    for (int i = 0; i < numDronesToSelect; ++i) {
        if (localAdjacencyList.empty()) break;
        std::map<uint32_t, double> betweennessValues;
        for (const auto& [node, _] : localAdjacencyList) {
            betweennessValues[node] = CalculateBetweenness(localAdjacencyList, node);
        }
        uint32_t maxBetweennessNode = 0;
        double maxBetweenness = -1.0;
        for (const auto& [node, betweenness] : betweennessValues) {
            if (betweenness > maxBetweenness) {
                maxBetweenness = betweenness;
                maxBetweennessNode = node;
            }
        }
        selectedDrones.push_back(maxBetweennessNode);
        RemoveDrone(maxBetweennessNode, uavNodes, localAdjacencyList);
    }
}
double CalculateCloseness(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, uint32_t startNodeId) {
    int numNodes = adjacencyList.size();
    if (adjacencyList.find(startNodeId) == adjacencyList.end() || numNodes <= 1) {
        return 0.0; 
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
        if (adjacencyList.find(u) == adjacencyList.end()) continue; 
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
    if (reachableNodes > 1) { 
        return (double)(reachableNodes - 1) / sumDistances;
    } else {
        return 0.0;
    }
}
void HighClosenessAdaptiveSelection(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& localAdjacencyList, 
                                    double alpha, std::vector<uint32_t>& selectedDrones, NodeContainer& uavNodes) {
    int numDronesToSelect = std::ceil(alpha * localAdjacencyList.size());
    for (int i = 0; i < numDronesToSelect; ++i) {
        if (localAdjacencyList.empty()) break;
        std::map<uint32_t, double> closenessValues;
        for (const auto& [node, _] : localAdjacencyList) {
            closenessValues[node] = CalculateCloseness(localAdjacencyList, node);
        }
        uint32_t maxClosenessNode = 0;
        double maxCloseness = -1.0;
        for (const auto& [node, closeness] : closenessValues) {
            if (closeness > maxCloseness) {
                maxCloseness = closeness;
                maxClosenessNode = node;
            }
        }
        selectedDrones.push_back(maxClosenessNode);
        RemoveDrone(maxClosenessNode, uavNodes, localAdjacencyList);
    }
}
void RandomSelection(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& localAdjacencyList, 
                     double alpha, std::vector<uint32_t>& selectedDrones, NodeContainer& uavNodes) {
    size_t numDronesToSelect = std::ceil(alpha * localAdjacencyList.size());
    std::vector<uint32_t> availableDrones;
    for (const auto& nodePair : localAdjacencyList) {
        if (removedDrones.find(nodePair.first) == removedDrones.end()) { // Only consider active drones
            availableDrones.push_back(nodePair.first);
        }
    }
    std::random_device rd;
    std::mt19937 gen(rd());
    std::shuffle(availableDrones.begin(), availableDrones.end(), gen);
    for (size_t i = 0; i < numDronesToSelect && i < availableDrones.size(); ++i) {
        uint32_t selectedDrone = availableDrones[i];
        selectedDrones.push_back(selectedDrone);
        RemoveDrone(selectedDrone, uavNodes, localAdjacencyList); // Remove the selected drone
    }
}
  void ApplySecurityPolicies(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, std::string action) {
    NS_LOG_UNCOND("Applying security policies for node " << nodeId << " with action: " << action);
    if (action == "block") {
        NS_LOG_UNCOND("Blocking traffic for node " << nodeId);
    } else if (action == "allow") {
        NS_LOG_UNCOND("Allowing traffic for node " << nodeId);
    }
}  
int FindMinNodeCut(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList,
                   uint32_t src, uint32_t dst) {
    std::map<uint32_t, bool> visited;
    std::queue<uint32_t> queue;
    queue.push(src);
    visited[src] = true;

    int minCut = 0;
    while (!queue.empty()) {
        uint32_t current = queue.front();
        queue.pop();

        if (current == dst) {
            minCut++;
            continue;
        }

        for (const auto& [neighbor, _] : adjacencyList.at(current)) {
            if (!visited[neighbor]) {
                visited[neighbor] = true;
                queue.push(neighbor);
            }
        }
    }

    return minCut;
}
double CalculateLocalNodeConnectivity(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList,
                                      uint32_t dr_s, uint32_t dr_d) {
    if (dr_s == dr_d) {
        return 0.0; 
    }
    int minNodeCut = FindMinNodeCut(adjacencyList, dr_s, dr_d);

    return static_cast<double>(minNodeCut);
}
double CalculateCommunicationConnectivity(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList,
                                          const std::map<uint32_t, double>& wa,
                                          const std::map<uint32_t, double>& ws) {
    double R_G = 0.0;
    for (const auto& [dr_s, neighbors] : adjacencyList) {
        for (const auto& [dr_d, _] : neighbors) {
            double csd = CalculateLocalNodeConnectivity(adjacencyList, dr_s, dr_d);
            R_G += wa.at(dr_s) * ws.at(dr_d) * csd;
        }
    }

    return R_G;
}
double CalculateImportanceMetric(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList,
                                 const std::map<uint32_t, double>& wa,
                                 const std::map<uint32_t, double>& ws,
                                 uint32_t droneId) {
    double R_G = CalculateCommunicationConnectivity(adjacencyList, wa, ws);
    auto tempAdjacencyList = adjacencyList;
    tempAdjacencyList.erase(droneId);
    for (auto& [node, neighbors] : tempAdjacencyList) {
        neighbors.erase(std::remove_if(neighbors.begin(), neighbors.end(),
                                      [droneId](const std::pair<uint32_t, double>& p) { return p.first == droneId; }),
                        neighbors.end());
    }
    double R_G_minus_dr_i = CalculateCommunicationConnectivity(tempAdjacencyList, wa, ws);

    if (R_G == 0) {
        return 0.0; // Avoid division by zero
    }
    return (R_G - R_G_minus_dr_i) / R_G;
}
std::vector<uint32_t> KeyDronesDecider(
    const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList,
    const std::map<uint32_t, double>& wa,
    const std::map<uint32_t, double>& ws) {
    std::vector<uint32_t> keyDrones;
    std::map<uint32_t, double> RValues;
    for (const auto& [droneId, _] : adjacencyList) {
        double R = CalculateImportanceMetric(adjacencyList, wa, ws, droneId);
        RValues[droneId] = R;
    }
    std::vector<std::pair<uint32_t, double>> sortedDrones(RValues.begin(), RValues.end());
    std::sort(sortedDrones.begin(), sortedDrones.end(),
              [](const std::pair<uint32_t, double>& a, const std::pair<uint32_t, double>& b) {
                  return a.second > b.second; 
              });
    size_t numKeyDrones = sortedDrones.size() * 0.2; 
    for (size_t i = 0; i < numKeyDrones; ++i) {
        keyDrones.push_back(sortedDrones[i].first);
    }
    return keyDrones;
}
std::vector<uint32_t> HRA(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& localAdjacencyList,
                          const std::map<uint32_t, double>& wa,
                          const std::map<uint32_t, double>& ws) {
    std::vector<uint32_t> keyDrones;
    std::map<uint32_t, double> RValues;
    for (const auto& [droneId, _] : localAdjacencyList) {
        double R = CalculateImportanceMetric(localAdjacencyList, wa, ws, droneId);
        RValues[droneId] = R;
    }
    std::vector<std::pair<uint32_t, double>> sortedDrones(RValues.begin(), RValues.end());
    std::sort(sortedDrones.begin(), sortedDrones.end(),
              [](const std::pair<uint32_t, double>& a, const std::pair<uint32_t, double>& b) {
                  return a.second > b.second; 
              });
    for (const auto& [droneId, _] : sortedDrones) {
        keyDrones.push_back(droneId);
    }

    return keyDrones;
}
void SeverDroneConnections(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, uint32_t droneId) {
    adjacencyList.erase(droneId);
    for (auto& [node, neighbors] : adjacencyList) {
        neighbors.erase(std::remove_if(neighbors.begin(), neighbors.end(),
                                       [droneId](const std::pair<uint32_t, double>& neighbor) {
                                           return neighbor.first == droneId;
                                       }),
                        neighbors.end());
    }
}
double CalculateGeneralizedConnectivityDecrement(
    const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList,
    const std::map<uint32_t, double>& wa,
    const std::map<uint32_t, double>& ws,
    const std::vector<uint32_t>& dronesToRemove) {
    auto tempAdjacencyList = adjacencyList;
    for (uint32_t droneId : dronesToRemove) {
        SeverDroneConnections(tempAdjacencyList, droneId);
    }
    double R_G = CalculateCommunicationConnectivity(adjacencyList, wa, ws);
    double R_G_minus_drones = CalculateCommunicationConnectivity(tempAdjacencyList, wa, ws);
    return (R_G - R_G_minus_drones) / R_G;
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
    return CalculateConnectivityLoss(Ctotal);
}
double RunMultipleRandomSelectionTests(int numTests, std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList, double alpha, NodeContainer& uavNodes, double communicationRange) {
    double avgCl = 0.0;
    for (int test = 0; test < numTests; ++test) {
        auto tempAdjacencyList = adjacencyList;
        auto tempRemovedDrones = removedDrones;
        std::vector<uint32_t> selectedDrones;
        RandomSelection(tempAdjacencyList, alpha, selectedDrones, uavNodes);
        for (uint32_t droneId : selectedDrones) {
            tempRemovedDrones.insert(droneId);
            RemoveDrone(droneId, uavNodes, tempAdjacencyList);
            MarkServiceFailuresForDrone(droneId);
        }
        double cl = CalculateConnectivityLoss(calculateTotalRequests());
        avgCl += cl;
    }
    avgCl /= numTests;
    return avgCl;
} 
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
void UpdateWeights(const std::unordered_map<uint32_t, std::vector<uint32_t>>& droneToDeviceMap,
                   const std::map<uint32_t, double>& serviceImportanceScore,
                   std::map<uint32_t, double>& wa,
                   std::map<uint32_t, double>& ws) {
    // Calculate total number of devices
    uint32_t totalDevices = 0;
    for (const auto& [droneId, devices] : droneToDeviceMap) {
        totalDevices += devices.size();
    }
    double totalServiceImportance = 0.0;
    for (const auto& [droneId, importance] : serviceImportanceScore) {
        totalServiceImportance += importance;
    }
    for (const auto& [droneId, devices] : droneToDeviceMap) {
        wa[droneId] = (double)devices.size() / totalDevices;
        if (serviceImportanceScore.count(droneId)) {
            ws[droneId] = serviceImportanceScore.at(droneId) / totalServiceImportance;
        } else {
            ws[droneId] = 0.0; 
        }
    }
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
    
    CsmaHelper csma;
    csma.SetChannelAttribute("DataRate", DataRateValue(DataRate("100Mbps")));
    csma.SetChannelAttribute("Delay", TimeValue(MilliSeconds(2)));
    Ptr<OFSwitch13InternalHelper> of13Helper = CreateObject<OFSwitch13InternalHelper>();
NetDeviceContainer controllerDevices = csma.Install(controllerNodes);
Ipv4InterfaceContainer controllerInterfaces = ipv4_ground.Assign(controllerDevices);
of13Helper->InstallController(controllerNodes.Get(0)); // Primary controller
of13Helper->InstallController(controllerNodes.Get(1)); // Backup controller
Ipv4AddressHelper ipv4_switch_controller;
ipv4_switch_controller.SetBase("192.168.3.0", "255.255.255.0"); 
for (uint32_t i = 0; i < switchNodes.GetN(); ++i) {
    NetDeviceContainer switchDevices = csma.Install(switchNodes.Get(i));
    Ipv4InterfaceContainer switchInterfaces = ipv4_switch_controller.Assign(switchDevices);
    of13Helper->InstallSwitch(switchNodes.Get(i), switchDevices);
}
Ipv4Address srcIp = Ipv4Address("10.0.0.1"); 
Ipv4Address dstIp = Ipv4Address("10.0.0.2"); 
Ptr<Node> primaryController = controllerNodes.Get(0);
Ptr<Node> backupController = controllerNodes.Get(1);
  Ptr<Node> switchNode = switchNodes.Get(0);
 std::map<uint32_t, double> serviceImportanceScore;
 std::map<uint32_t, double> wa; 
    std::map<uint32_t, double> ws; 
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        double importanceScore = 0.0;
        for (const auto& service : drones[i].GetServices()) {
            if (service == "CriticalService") {
                importanceScore += 2.0; 
            } else {
                importanceScore += 1.0; 
            }
        }
        serviceImportanceScore[i] = importanceScore;
    }
    UpdateWeights(droneToDeviceMap, serviceImportanceScore, wa, ws);
    NS_LOG_UNCOND("Weights wa and ws:");
    for (const auto& [droneId, weight] : wa) {
        NS_LOG_UNCOND("  Drone " << droneId << ": wa = " << weight << ", ws = " << ws[droneId]);
    }
    std::vector<uint32_t> keyDrones = KeyDronesDecider(adjacencyList, wa, ws);
    NS_LOG_INFO("Key Drones Identified:");
    for (uint32_t droneId : keyDrones) {
        NS_LOG_INFO("  Drone " << droneId);
    }
    double R_G = CalculateCommunicationConnectivity(adjacencyList, wa, ws);
    NS_LOG_UNCOND("Initial Communication Connectivity (R(G)): " << R_G);
    auto tempAdjacencyList = adjacencyList;
    for (uint32_t droneId : keyDrones) {
        SeverDroneConnections(tempAdjacencyList, droneId);
    }
    double R_G_minus_keyDrones = CalculateCommunicationConnectivity(tempAdjacencyList, wa, ws);
    NS_LOG_UNCOND("Communication Connectivity After Removing Key Drones (R(G \\ {keyDrones})): " << R_G_minus_keyDrones);
    double Rg = (R_G - R_G_minus_keyDrones) / R_G;
    NS_LOG_UNCOND("Generalized Connectivity Decrement (Rg): " << Rg); 
std::set<uint32_t> removedDrones;
std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> adjacencyList;
double communicationRange = 800.0;
std::vector<std::string> attackStrategies = {"HDA", "HBA", "HCA", "Random","HRA"};
std::map<std::string, int> strategyToIndex = {
    {"HDA", 0},
    {"HBA", 1},
    {"HCA", 2},
    {"Random", 3},
    {"HRA", 4}  
};

for (uint32_t deviceId = 0; deviceId < groundDeviceNodes.GetN(); ++deviceId) {
    for (uint32_t droneId = 0; droneId < uavNodes.GetN(); ++droneId) {
        serviceRequests[deviceId][droneId] = std::vector<bool>(T, false);
        serviceFailures[deviceId][droneId] = std::vector<bool>(T, false);
    }
}
for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
    for (uint32_t j = i + 1; j < uavNodes.GetN(); ++j) {
        if (WithinCommunicationRange(uavNodes.Get(i), uavNodes.Get(j), communicationRange)) {
            double distance = CalculateDistance(uavNodes.Get(i)->GetObject<MobilityModel>(), uavNodes.Get(j)->GetObject<MobilityModel>());
            adjacencyList[i].emplace_back(j, distance);
            adjacencyList[j].emplace_back(i, distance);
        }
    }
}
std::vector<double> alphaValues = {0.1, 0.2, 0.3};
std::vector<double> attackTimes = {16.0, 18.0, 20.0};
double maxSimulationTime = 20.0; 
if (alphaValues.size() != attackTimes.size()) {
    NS_LOG_ERROR("Mismatch between alphaValues and attackTimes sizes.");
    return 1;
}
std::map<std::string, std::vector<double>> clResults;
for (size_t i = 0; i < alphaValues.size(); ++i) {
    double alpha = alphaValues[i];
    double attackTime = attackTimes[i];
    Simulator::Schedule(Seconds(attackTime), [&, alpha, attackTime, i]() mutable {
    NS_LOG_UNCOND("Executing attack strategies at time " << attackTime << " with alpha = " << alpha);

    // Iterate over each attack strategy
    for (const auto& strategy : attackStrategies) {
        // Create local copies of adjacencyList and removedDrones
        std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> localAdjacencyList = adjacencyList;
        std::set<uint32_t> localRemovedDrones = removedDrones;
        std::vector<uint32_t> selectedDrones;

        // Execute the appropriate attack strategy
        if (strategy == "HDA") {
            HighDegreeAdaptiveSelection(localAdjacencyList, alpha, selectedDrones, uavNodes);
        } else if (strategy == "HBA") {
            HighBetweennessAdaptiveSelection(localAdjacencyList, alpha, selectedDrones, uavNodes);
        } else if (strategy == "HCA") {
            HighClosenessAdaptiveSelection(localAdjacencyList, alpha, selectedDrones, uavNodes);
        } else if (strategy == "Random") {
            double randomCl = RunMultipleRandomSelectionTests(50, localAdjacencyList, alpha, uavNodes, communicationRange);
            clResults["Random"].push_back(randomCl);
            NS_LOG_UNCOND("Random Strategy CL for alpha = " << alpha << ": " << randomCl);
            continue; // Skip to the next strategy
        } else if (strategy == "HRA") {
            // Use the HRA strategy to select drones
            selectedDrones = HRA(localAdjacencyList, wa, ws);
            // Select the top N drones based on alpha
            uint32_t numDronesToRemove = static_cast<uint32_t>(alpha * uavNodes.GetN());
            if (numDronesToRemove > selectedDrones.size()) {
                numDronesToRemove = selectedDrones.size();
            }
            selectedDrones.resize(numDronesToRemove); 
        }
        for (uint32_t droneId : selectedDrones) {
            localRemovedDrones.insert(droneId);
            SeverDroneConnections(localAdjacencyList, droneId);
            MarkServiceFailuresForDrone(droneId);
        }
        UpdateAdjacencyList(localAdjacencyList, uavNodes, communicationRange, localRemovedDrones);
        double Ctotal = calculateTotalRequests();
        double cl = CalculateConnectivityLoss(Ctotal);
        NS_LOG_UNCOND(strategy << " Strategy CL for alpha = " << alpha << ": " << cl);

        // Store the CL result for this strategy
        clResults[strategy].resize(alphaValues.size()); // Ensure enough space
        clResults[strategy][i] = cl;
    }
});
}
double maxTime = 0.0;
for (uint32_t numToRemove = 1; numToRemove <= uavNodes.GetN(); ++numToRemove) {
    for (const auto& strategy : attackStrategies) {
        double time = numToRemove * 1.0 + strategyToIndex[strategy] * 0.1;
        if (time > maxTime) {
            maxTime = time;
        }
    }
}
mlpack::RandomForest<> rfModel;
TrainRandomForestModel(rfModel);
  arma::mat featureMatrix(3, uavNodes.GetN()); // 3 features per drone, number of drones from uavNodes
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        featureMatrix(0, i) = (double)(i % 3); // Feature 1: Role indicator
        featureMatrix(1, i) = (double)(i % 2); // Feature 2: Workload indicator
        featureMatrix(2, i) = (double)(i % 4); // Feature 3: Connectivity indicator
    }
    GenerateDualRoleVirtualTopology(uavNodes, of13Helper, featureMatrix, rfModel, switchNodes);   
Simulator::Schedule(Seconds(1.0), &GenerateDualRoleVirtualTopology, std::ref(uavNodes), of13Helper, std::ref(featureMatrix), std::ref(rfModel), std::ref(switchNodes));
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
Simulator::Schedule(Seconds(2.0), &EnableLocalRoutingDecision, of13Helper, uavInterfaces.GetAddress(0), uavInterfaces.GetAddress(1),switchNodes);
Simulator::Schedule(heartbeatInterval, [&primaryController, &backupController, &switchNodes]() {
        CheckControllerStatus(primaryController, backupController, switchNodes);
    });
Simulator::Schedule(Seconds(6.0), &MonitorAndRedistributeWorkload, std::ref(drones));
PerformTopologyProbing(uavNodes.Get(0), Ipv4Address("10.0.1.0"));
 Simulator::Schedule(Seconds(1.0), [of13Helper, switchNode, srcIp, dstIp]() {
    AddFlowEntry(of13Helper, switchNode, srcIp, dstIp, false);
});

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
monitor->SerializeToXmlFile("flow-monitor-results.xml", true, true);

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
Simulator::Stop(Seconds(maxSimulationTime));
Simulator::Run();

std::ofstream clLogFile("cl_results3.csv");
if (!clLogFile.is_open()) {
    NS_LOG_UNCOND("Failed to open the file!");
    return 1;
}
clLogFile << "Strategy";
for (uint32_t i = 1; i <= uavNodes.GetN(); ++i) {
    clLogFile << "," << i;
}
clLogFile << "\n";
for (const auto& strategy : attackStrategies) {
    clLogFile << strategy;
    if (clResults.count(strategy)) { 
        for (double clValue : clResults[strategy]) {
            clLogFile << "," << std::fixed << std::setprecision(6) << clValue;
        }
    } else {
        for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
            clLogFile << ","; // Write empty cells
        }
    }
    clLogFile << "\n";
}
clLogFile.close();
NS_LOG_UNCOND("CL results written to cl_results.csv.");
Simulator::Destroy();
return 0;}
void ModifyFlowRules(Ptr<OFSwitch13InternalHelper> of13Helper, Ipv4Address srcNode, Ipv4Address dstNode, bool isDecoy, NodeContainer& switchNodes) {
    if (isDecoy) {
        NS_LOG_INFO("Applying decoy routing rules for " << srcNode << " -> " << dstNode);
    } else {
        NS_LOG_INFO("Applying normal routing rules for " << srcNode << " -> " << dstNode);
    }
    if (!of13Helper) {
        NS_LOG_ERROR("Error: of13Helper is null");
        return;
    }
    Ptr<Node> switchNode = switchNodes.Get(0); 
    AddFlowEntry(of13Helper, switchNode, srcNode, dstNode, isDecoy);
}
void AddFlowEntry(Ptr<OFSwitch13InternalHelper> of13Helper, Ptr<Node> switchNode, Ipv4Address srcNode, Ipv4Address dstNode, bool isDecoy) {
    std::stringstream cmd;
    cmd << "flow-mod cmd=add,table=0"
        << ",eth_type=0x0800" // IPv4
        << ",ip_src=" << srcNode
        << ",ip_dst=" << dstNode
        << ",actions=" << (isDecoy ? "output:CONTROLLER" : "output:NORMAL");
    Ptr<OFSwitch13Device> ofDevice = switchNode->GetDevice(0)->GetObject<OFSwitch13Device>();
    if (!ofDevice) {
        NS_LOG_ERROR("Failed to retrieve OFSwitch13Device from the switch node.");
        return;
    }
    uint64_t dpId = ofDevice->GetDatapathId();
    Ptr<Node> controllerNode = NodeList::GetNode(0); 
    Ptr<Application> app = controllerNode->GetApplication(0);   
    if (!app) {
        NS_LOG_ERROR("Failed to retrieve the controller application.");
        return;
    }
    Ptr<OFSwitch13Controller> controller = DynamicCast<OFSwitch13Controller>(app); 
    if (!controller) {
        NS_LOG_ERROR("Failed to cast the application to OFSwitch13Controller.");
        return;
    }
    controller->DpctlExecute(dpId, cmd.str());
    NS_LOG_UNCOND("Flow entry added: SRC=" << srcNode << ", DST=" << dstNode
                                           << ", Action=" << (isDecoy ? "Decoy" : "Normal"));
}

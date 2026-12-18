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
bool WithinCommunicationRange(Ptr<Node> nodeA, Ptr<Node> nodeB, double range = 250.0);
void LogRemovedDronesPeriodically();
class Drone {
public:
    Drone(uint32_t id, std::string service, double workload)
        : m_id(id), m_service(service), m_workload(workload), m_available(true) {}

    bool CanProvideService(const std::string& requestedService) const {
        return m_available && (m_service == requestedService);}
    void AssignService(double load) {
        m_available = false;
        m_workload += load;}
    void ReleaseService() {
        m_available = true;
        m_workload = 0;}
    uint32_t GetId() const { return m_id; }
    double GetWorkload() const { return m_workload; }
    bool IsAvailable() const { return m_available; }
    std::string GetService() const { return m_service; }  // Added to get the service name
private:
    uint32_t m_id;
    std::string m_service;
    double m_workload;
    bool m_available;};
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
std::map<uint32_t, std::vector<uint32_t>> CreateAdjacencyList(NodeContainer& uavNodes) {
    std::map<uint32_t, std::vector<uint32_t>> adjacencyList;

    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        for (uint32_t j = 0; j < uavNodes.GetN(); ++j) {
            if (i != j && WithinCommunicationRange(uavNodes.Get(i), uavNodes.Get(j))) {
                adjacencyList[i].push_back(j);
            }
        }
    }

    return adjacencyList;
}
void MonitorAndRedistributeWorkload(std::vector<Drone>& drones) {
    for (auto& drone : drones) {
        if (!drone.IsAvailable() && drone.GetWorkload() > 5.0) { // Example overload threshold
            NS_LOG_UNCOND("Drone " << drone.GetId() << " is overloaded. Redistributing services...");
            drone.ReleaseService(); // Release current service
            // Attempt to reassign the service to another drone
            bool reassigned = false;
            for (auto& otherDrone : drones) {
                if (otherDrone.CanProvideService(drone.GetService()) && otherDrone.IsAvailable()) {
                    otherDrone.AssignService(1.0); // Reassign service
                    NS_LOG_UNCOND("Service " << drone.GetService() << " reassigned to Drone " << otherDrone.GetId());
                    reassigned = true;
                    break;
                }
            }
            if (!reassigned) {
                NS_LOG_UNCOND("Failed to reassign service " << drone.GetService() << " from Drone " << drone.GetId());
            } } }
    Simulator::Schedule(Seconds(5.0), &MonitorAndRedistributeWorkload, drones);  }
class ServiceRequestApp : public Application {
public:
    ServiceRequestApp() : m_requestSent(false) {}
    virtual ~ServiceRequestApp() {}
    void Setup(uint32_t deviceId, const std::string& requestedService, std::vector<Drone>& drones) {
        m_deviceId = deviceId;
        m_requestedService = requestedService;
        m_drones = &drones; }
    std::string GetRequestedService() const {
        return m_requestedService; }
    std::vector<Drone>* GetDrones() const {
        return m_drones;  }
protected:
    virtual void StartApplication() override {
        if (!m_requestSent) {
            NS_LOG_UNCOND("Ground Device " << m_deviceId << " requesting service: " << m_requestedService);
            ForwardServiceRequestToDrone(m_deviceId, m_requestedService);
            m_requestSent = true;
        } }
private:
    uint32_t m_deviceId;
    std::string m_requestedService;
    bool m_requestSent;
    std::vector<Drone>* m_drones;

    // *** Modified Function: ForwardServiceRequestToDrone ***
    void ForwardServiceRequestToDrone(uint32_t groundDeviceId, const std::string& requestedService) {
        uint32_t srcDrone = 0; // Assume ground device is connected to drone with ID 0
        uint32_t dstDrone = FindOptimalDrone(*m_drones, requestedService); // Target drone

        if (dstDrone != std::numeric_limits<uint32_t>::max()) {
            // Use FindMultiHopPath to calculate the path
            std::vector<uint32_t> path = FindMultiHopPath(*m_drones, srcDrone, dstDrone);

            if (!path.empty()) {
                NS_LOG_UNCOND("Multi-hop path found: ");
                for (const auto& droneId : path) {
                    NS_LOG_UNCOND(" -> Drone " << droneId);
                }

                // Assign the service to the destination drone
                for (auto& drone : *m_drones) {
                    if (drone.GetId() == dstDrone) {
                        drone.AssignService(1.0); // Assign workload
                        NS_LOG_UNCOND("Drone " << dstDrone << " assigned to handle service: " << requestedService);
                        break;
                    }
                }
            } else {
                NS_LOG_UNCOND("No multi-hop path found for the requested service.");
            }
        } else {
            NS_LOG_UNCOND("No drones available for the requested service.");
        } }};
Vector DetermineOptimalPosition(uint32_t droneId) {
    return Vector(droneId * 100, 0, 100);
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
// Monitors service requests from ground devices
void MonitorServiceRequests(NodeContainer& groundDeviceNodes, Ptr<OFSwitch13InternalHelper> of13Helper) {
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        Ptr<Node> groundDevice = groundDeviceNodes.Get(i);
        Ptr<Application> app = groundDevice->GetApplication(0);
        if (app != nullptr) {
            Ptr<ServiceRequestApp> serviceApp = DynamicCast<ServiceRequestApp>(app);
            if (serviceApp) {
                std::string requestedService = serviceApp->GetRequestedService();
                NS_LOG_UNCOND("Applying service request criteria for device " << i << " with requested service: " << requestedService);
                // Track the request's path and log the processing
                std::vector<Drone>* drones = serviceApp->GetDrones();
                uint32_t targetDrone = FindOptimalDrone(*drones, requestedService);
                if (targetDrone != std::numeric_limits<uint32_t>::max()) {
                    NS_LOG_UNCOND("Request from device " << i << " is being processed by drone " << targetDrone);
                    // Assign service to drone to confirm processing
                    for (auto& drone : *drones) {
                        if (drone.GetId() == targetDrone) {
                            drone.AssignService(1.0); // Assign workload of 1.0 (example value)
                            break;
                        }
                    }
                } else {
                    NS_LOG_UNCOND("No suitable drone found to process the request from device " << i);
                } } }}}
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
    uint32_t rateLimit = 1000; // Default rate limit in kbps
    if (priorityLevel == 1) {
        rateLimit = 5000; // High-priority traffic gets 5000 kbps
    } else if (priorityLevel == 2) {
        rateLimit = 2000; // Medium-priority traffic gets 2000 kbps
    } else {
        rateLimit = 1000; // Low-priority traffic gets 1000 kbps
    }
    ApplyTrafficShaping(of13Helper, nodeId, rateLimit);
    Ipv4Address srcAddress = targetNode->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();
    for (uint32_t i = 0; i < NodeList::GetNNodes(); i++) {
        Ptr<Node> dstNode = NodeList::GetNode(i);
        if (dstNode != nullptr && dstNode != targetNode) {
            Ipv4Address dstAddress = dstNode->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();
            ModifyFlowRules(of13Helper, srcAddress, dstAddress);
            NS_LOG_UNCOND("Provisioned QoS for flow from " << srcAddress << " to " << dstAddress
                            << " with priority " << priorityLevel << " and rate limit " << rateLimit << " kbps.");
        } }}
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
Time heartbeatInterval = Seconds(1.0);  // Interval between heartbeat checks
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
    Ptr<Node> controllerNode = CreateObject<Node>();
    Ptr<OFSwitch13Controller> controller = CreateObject<OFSwitch13Controller>();
    if (primaryControllerActive) {
        NS_LOG_UNCOND("Primary controller modifying flow rules between nodes " << srcNode << " and " << dstNode);
        Ptr<OFSwitch13Controller> primaryController = of13Helper->InstallController(controllerNode, controller);
        NS_LOG_UNCOND("Primary controller: Flow rules updated for nodes " << srcNode << " -> " << dstNode);
    } else {
        NS_LOG_UNCOND("Backup controller modifying flow rules between nodes " << srcNode << " and " << dstNode);

        Ptr<Node> backupControllerNode = CreateObject<Node>();
        Ptr<OFSwitch13Controller> backupController = CreateObject<OFSwitch13Controller>();
        of13Helper->InstallController(backupControllerNode, backupController);

        NS_LOG_UNCOND("Backup controller: Flow rules updated for nodes " << srcNode << " -> " << dstNode);
    }
}
void UpdateGraphPeriodically(const NodeContainer &uavNodes, std::map<uint32_t, std::vector<uint32_t>> &adjacencyList) {
    adjacencyList.clear();
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        for (uint32_t j = 0; j < uavNodes.GetN(); ++j) {
            if (i != j) {
                Ptr<Node> nodeA = uavNodes.Get(i);
                Ptr<Node> nodeB = uavNodes.Get(j);
                if (WithinCommunicationRange(nodeA, nodeB)) {
                    adjacencyList[i].push_back(j);
                }
            }
        }
    }

    NS_LOG_UNCOND("Adjacency list updated at " << Simulator::Now().GetSeconds() << "s:");
    for (const auto &node : adjacencyList) {
        NS_LOG_UNCOND("Node " << node.first << " -> Neighbors: " << node.second.size());
    }

    Simulator::Schedule(Seconds(1.0), &UpdateGraphPeriodically, uavNodes, std::ref(adjacencyList));
}

void PerformRandomAttack(NodeContainer &uavNodes) {
    uint32_t randomNodeIndex = rand() % uavNodes.GetN();
    Ptr<Node> targetNode = uavNodes.Get(randomNodeIndex);

    NS_LOG_UNCOND("Simulating random attack: Disrupting node " << randomNodeIndex);

    Ptr<Ipv4> ipv4 = targetNode->GetObject<Ipv4>();
    if (ipv4 != nullptr) {
        uint32_t interfaceIndex = 1; 
        ipv4->SetDown(interfaceIndex);
        NS_LOG_UNCOND("Node " << targetNode->GetId() << " interface " << interfaceIndex << " marked as down.");

        numDronesRemoved++;  // Increment the counter for removed drones
        NS_LOG_UNCOND("Total number of drones removed: " << numDronesRemoved);
    } else {
        NS_LOG_UNCOND("Error: Ipv4 object not found for node " << targetNode->GetId());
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
bool WithinCommunicationRange(Ptr<Node> nodeA, Ptr<Node> nodeB, double range) {
    Ptr<MobilityModel> mobilityA = nodeA->GetObject<MobilityModel>();
    Ptr<MobilityModel> mobilityB = nodeB->GetObject<MobilityModel>();

    if (!mobilityA || !mobilityB) {
        NS_LOG_UNCOND("Error: Mobility model not set for nodes.");
        return false;
    }

    double distance = CalculateDistance(mobilityA->GetPosition(), mobilityB->GetPosition());
    return distance <= range;
}
std::map<uint32_t, uint32_t> CalculateDegreeCentrality(const std::map<uint32_t, std::vector<uint32_t>> &adjacencyList) {
    std::map<uint32_t, uint32_t> degreeCentrality;

    // Iterate through each node in the adjacency list
    for (const auto &node : adjacencyList) {
        // Calculate the degree by counting the number of neighbors
        degreeCentrality[node.first] = node.second.size();

        // Log the degree centrality for debugging or verification
        NS_LOG_UNCOND("Node " << node.first << " has degree centrality: " << degreeCentrality[node.first]);
    }

    // Return the map of degree centralities
    return degreeCentrality;
}

void PerformHDAAttack(NodeContainer& uavNodes, const std::map<uint32_t, uint32_t>& degreeCentrality) {
    auto maxNode = std::max_element(degreeCentrality.begin(), degreeCentrality.end(),
        [](const auto& a, const auto& b) { return a.second < b.second; });

    if (maxNode == degreeCentrality.end()) {
        NS_LOG_UNCOND("HDA Attack: No suitable target node found.");
        return;
    }

    Ptr<Node> targetNode = uavNodes.Get(maxNode->first);
    NS_LOG_UNCOND("HDA Attack: Disabling node " << maxNode->first);
    targetNode->GetObject<Ipv4>()->SetDown(1);  // Disable the node

    numDronesRemoved++;  // Increment the counter for removed drones
    NS_LOG_UNCOND("Total number of drones removed: " << numDronesRemoved);
}
std::map<uint32_t, double> CalculateBetweennessCentrality(const std::map<uint32_t, std::vector<uint32_t>> &adjacencyList) {
    std::map<uint32_t, double> betweennessCentrality;

    // Initialize betweenness centrality for all nodes
    for (const auto &node : adjacencyList) {
        betweennessCentrality[node.first] = 0.0;
    }

    // For each node as the source
    for (const auto &sourceNode : adjacencyList) {
        uint32_t s = sourceNode.first;
        std::stack<uint32_t> S;                               // Stack for nodes in order of non-increasing distance from s
        std::map<uint32_t, std::vector<uint32_t>> predecessors; // List of predecessors on shortest paths
        std::map<uint32_t, int> sigma;                        // Number of shortest paths from s to v
        std::map<uint32_t, int> distance;                     // Distance from s to v

        // Initialize
        for (const auto &node : adjacencyList) {
            sigma[node.first] = 0;
            distance[node.first] = -1;
            predecessors[node.first] = std::vector<uint32_t>();
        }
        sigma[s] = 1;
        distance[s] = 0;

        // Queue for BFS
        std::queue<uint32_t> Q;
        Q.push(s);

        // BFS to compute shortest paths
        while (!Q.empty()) {
            uint32_t v = Q.front();
            Q.pop();
            S.push(v);
            for (uint32_t w : adjacencyList.at(v)) {
                // w found for the first time?
                if (distance[w] < 0) {
                    distance[w] = distance[v] + 1;
                    Q.push(w);
                }
                // Shortest path to w via v?
                if (distance[w] == distance[v] + 1) {
                    sigma[w] += sigma[v];
                    predecessors[w].push_back(v);
                }
            }
        }

        // Accumulate betweenness
        std::map<uint32_t, double> delta;
        for (const auto &node : adjacencyList) {
            delta[node.first] = 0.0;
        }

        // S returns vertices in order of non-increasing distance from s
        while (!S.empty()) {
            uint32_t w = S.top();
            S.pop();
            for (uint32_t v : predecessors[w]) {
                delta[v] += (sigma[v] / (double)sigma[w]) * (1.0 + delta[w]);
            }
            if (w != s) {
                betweennessCentrality[w] += delta[w];
            }
        }
    }

    // Normalize the betweenness centrality values if desired
    // For undirected graphs, divide by 2
    for (auto &entry : betweennessCentrality) {
        entry.second /= 2.0;
    }

    return betweennessCentrality;
}


void PerformHBAAttack(NodeContainer& uavNodes, const std::map<uint32_t, double>& betweennessCentrality) {
    auto maxNode = std::max_element(betweennessCentrality.begin(), betweennessCentrality.end(),
        [](const auto& a, const auto& b) { return a.second < b.second; });

    if (maxNode == betweennessCentrality.end()) {
        NS_LOG_UNCOND("HBA Attack: No suitable target node found.");
        return;
    }

    Ptr<Node> targetNode = uavNodes.Get(maxNode->first);
    NS_LOG_UNCOND("HBA Attack: Disabling node " << maxNode->first);
    targetNode->GetObject<Ipv4>()->SetDown(1);  // Disable the node

    numDronesRemoved++;  // Increment the counter for removed drones
    NS_LOG_UNCOND("Total number of drones removed: " << numDronesRemoved);
}
std::map<uint32_t, double> CalculateClosenessCentrality(const std::map<uint32_t, std::vector<uint32_t>>& adjacencyList) {
    std::map<uint32_t, double> closenessCentrality;

    for (const auto& src : adjacencyList) {
        double totalDistance = 0.0;

        // Perform BFS for shortest paths
        std::map<uint32_t, int> distances;
        std::queue<uint32_t> queue;

        for (const auto& node : adjacencyList) {
            distances[node.first] = (node.first == src.first) ? 0 : INT_MAX;
            if (node.first == src.first) queue.push(node.first);
        }

        while (!queue.empty()) {
            uint32_t current = queue.front();
            queue.pop();

            for (const auto& neighbor : adjacencyList.at(current)) {
                if (distances[neighbor] == INT_MAX) {
                    distances[neighbor] = distances[current] + 1;
                    queue.push(neighbor);
                }
            }
        }

        // Sum up distances to calculate closeness
        for (const auto& dist : distances) {
            if (dist.second != INT_MAX) {
                totalDistance += dist.second;
            }
        }

        // Closeness is the inverse of total distance
        if (totalDistance > 0) {
            closenessCentrality[src.first] = 1.0 / totalDistance;
        } else {
            closenessCentrality[src.first] = 0.0;
        }
    }

    return closenessCentrality;
}
void PerformHCAAttack(NodeContainer& uavNodes, const std::map<uint32_t, double>& closenessCentrality) {
    auto maxNode = std::max_element(closenessCentrality.begin(), closenessCentrality.end(),
        [](const auto& a, const auto& b) { return a.second < b.second; });

    if (maxNode == closenessCentrality.end()) {
        NS_LOG_UNCOND("HCA Attack: No suitable target node found.");
        return;
    }

    Ptr<Node> targetNode = uavNodes.Get(maxNode->first);
    NS_LOG_UNCOND("HCA Attack: Disabling node " << maxNode->first);
    targetNode->GetObject<Ipv4>()->SetDown(1);  // Disable the node

    numDronesRemoved++;  // Increment the counter for removed drones
    NS_LOG_UNCOND("Total number of drones removed: " << numDronesRemoved);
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

int main(int argc, char *argv[]) {
    LogComponentEnable("UavSdnNetwork", LOG_LEVEL_ALL);

    CommandLine cmd;
    cmd.Parse(argc, argv);

    NodeContainer uavNodes, controllerNodes, groundDeviceNodes;
    uavNodes.Create(30);                // UAV Nodes
    controllerNodes.Create(2);          // SDN Controllers
    groundDeviceNodes.Create(3);        // Ground Device Nodes

    std::vector<Drone> drones;
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        drones.emplace_back(i, "Service" + std::to_string(i % 3), 0.0);
    }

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

    // UAV Mobility Model
    MobilityHelper mobilityUAV;
    mobilityUAV.SetMobilityModel("ns3::RandomWalk2dMobilityModel",
                                 "Mode", StringValue("Time"),
                                 "Time", TimeValue(Seconds(1.0)),
                                 "Speed", StringValue("ns3::ConstantRandomVariable[Constant=5.0]"),
                                 "Bounds", RectangleValue(Rectangle(-500, 500, -500, 500)));
    mobilityUAV.Install(uavNodes);

    // Ground Devices and Applications
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        Ptr<Node> groundDevice = groundDeviceNodes.Get(i);
        Ptr<ServiceRequestApp> serviceApp = CreateObject<ServiceRequestApp>();
        if (!serviceApp) {
            NS_LOG_UNCOND("Failed to create ServiceRequestApp for ground device " << i);
            return 1;
        }
        serviceApp->Setup(i, "Service" + std::to_string(i), drones);
        groundDevice->AddApplication(serviceApp);
        serviceApp->SetStartTime(Seconds(1.0));
        serviceApp->SetStopTime(Seconds(99.0)); // Matches simulation time
    }
    
    MobilityHelper mobilityGround;
    mobilityGround.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobilityGround.Install(groundDeviceNodes);
    AodvHelper aodv;
    InternetStackHelper internet;
    internet.SetRoutingHelper(aodv);
    internet.Install(uavNodes);
    internet.Install(controllerNodes);
    internet.Install(groundDeviceNodes);
    // IP Address Assignment
    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer uavInterfaces = ipv4.Assign(wifiDevices);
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
    std::map<uint32_t, std::vector<uint32_t>> adjacencyList = CreateAdjacencyList(uavNodes);
    for (const auto& node : adjacencyList) {
        NS_LOG_UNCOND("Node " << node.first << " neighbors: ");
        for (const auto& neighbor : node.second) {
            NS_LOG_UNCOND("  -> " << neighbor);
        }
    }

Simulator::Schedule(Seconds(1.0), &UpdateGraphPeriodically, uavNodes, std::ref(adjacencyList));

// Schedule adaptive attacks based on updated graph
Simulator::Schedule(Seconds(20.0), [&]() {
    std::map<uint32_t, uint32_t> degreeCentrality = CalculateDegreeCentrality(adjacencyList);
    PerformHDAAttack(uavNodes, degreeCentrality);  // High Degree Adaptivity Attack
});

Simulator::Schedule(Seconds(30.0), [&]() {
    std::map<uint32_t, double> betweennessCentrality = CalculateBetweennessCentrality(adjacencyList);
    PerformHBAAttack(uavNodes, betweennessCentrality);  // High Betweenness Adaptivity Attack
});

Simulator::Schedule(Seconds(40.0), [&]() {
    std::map<uint32_t, double> closenessCentrality = CalculateClosenessCentrality(adjacencyList);
    PerformHCAAttack(uavNodes, closenessCentrality);  // High Closeness Adaptivity Attack
});

// Schedule a random attack on the UAV nodes
Simulator::Schedule(Seconds(50.0), [&]() {
    PerformRandomAttack(uavNodes);  // Random attack on a UAV node
});


    
    Simulator::Schedule(Seconds(2.0), &MonitorControllerStatus); 
    UdpEchoServerHelper echoServer(9);
    ApplicationContainer serverApps = echoServer.Install(uavNodes.Get(1));
    serverApps.Start(Seconds(1.0));
    serverApps.Stop(Seconds(99.0));

    UdpEchoClientHelper echoClient(uavInterfaces.GetAddress(1), 9);
    echoClient.SetAttribute("MaxPackets", UintegerValue(5));
    echoClient.SetAttribute("Interval", TimeValue(Seconds(1.0)));
    echoClient.SetAttribute("PacketSize", UintegerValue(1024));
    ApplicationContainer clientApps = echoClient.Install(uavNodes.Get(2));
    clientApps.Start(Seconds(2.0));
    clientApps.Stop(Seconds(99.0));
    FlowMonitorHelper flowHelper;
    Ptr<FlowMonitor> monitor = flowHelper.InstallAll();
    if (!monitor) {
        NS_LOG_UNCOND("Failed to create FlowMonitor.");
        return 1;
    }
    clLogFile.open("connectivity_loss.csv");
    clLogFile << "Time,CL" << std::endl;

    // Animation Setup
    AnimationInterface anim("connection10.xml");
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
    Simulator::Schedule(Seconds(1.0), &MonitorServiceRequests, groundDeviceNodes, of13Helper);
    Simulator::Schedule(Seconds(5.0), &SynchronizeControllers, of13Helper, controllerNodes.Get(0), controllerNodes.Get(1));
    Simulator::Schedule(Seconds(2.0), &MonitorControllerStatus);
    Simulator::Schedule(Seconds(5.0), &CommunicateWithControllers, of13Helper, controllerNodes.Get(0), controllerNodes.Get(1));
    Simulator::Schedule(Seconds(3.0), &ElectLeaderController, controllerNodes.Get(0), controllerNodes.Get(1));
    Simulator::Schedule(Seconds(2.0), &EnableLocalRoutingDecision, of13Helper, Ipv4Address("10.1.1.1"), Ipv4Address("10.1.1.2"));
   Simulator::Schedule(heartbeatInterval, &CheckControllerStatus, controllerNodes.Get(0), controllerNodes.Get(1));
   Simulator::Schedule(Seconds(5.0), &MonitorAndRedistributeWorkload, drones);
 
    Simulator::Schedule(Seconds(1.0), &LogConnectivityLoss, monitor, std::ref(flowHelper), 1.0); 

PerformTopologyProbing(uavNodes.Get(0), Ipv4Address("10.1.1.2"));
    Simulator::Schedule(Seconds(10.0), &LogRemovedDronesPeriodically);

    Simulator::Run();
    monitor->SerializeToXmlFile("flow-monitor-results.xml", true, true);
    Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier());
    if (classifier) {
        std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats();
        for (const auto &flow : stats) {
            Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(flow.first);
            NS_LOG_UNCOND("Flow ID: " << flow.first);
            NS_LOG_UNCOND("  Source Address: " << t.sourceAddress << " Destination Address: " << t.destinationAddress);
            NS_LOG_UNCOND("  Total Packets Sent: " << flow.second.txPackets);
            NS_LOG_UNCOND("  Total Packets Received: " << flow.second.rxPackets);
            NS_LOG_UNCOND("  Lost Packets: " << flow.second.lostPackets);
            NS_LOG_UNCOND("  Throughput (Kbps): " 
                          << flow.second.rxBytes * 8.0 / (flow.second.timeLastRxPacket.GetSeconds() - flow.second.timeFirstTxPacket.GetSeconds()) / 1000);
            NS_LOG_UNCOND("  Mean Packet Delay (ms): " << flow.second.delaySum.GetMilliSeconds() / flow.second.rxPackets);
            NS_LOG_UNCOND("  Jitter (ms): " << flow.second.jitterSum.GetMilliSeconds() / flow.second.rxPackets);
            NS_LOG_UNCOND("  Packet Loss Ratio: " << (flow.second.lostPackets / (double)(flow.second.txPackets + flow.second.lostPackets)) * 100 << "%");}}
    Simulator::Stop(Seconds(100.0)); 
    NS_LOG_UNCOND("Final total number of drones removed: " << numDronesRemoved);
    Simulator::Destroy();

    clLogFile.close();
    return 0;
} 
void LogRemovedDronesPeriodically() {
    NS_LOG_UNCOND("Current total number of drones removed: " << numDronesRemoved);
    Simulator::Schedule(Seconds(10.0), &LogRemovedDronesPeriodically); // Adjust interval as needed
}


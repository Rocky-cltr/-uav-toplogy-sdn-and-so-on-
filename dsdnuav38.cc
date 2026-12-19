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
#include <queue>
#include <map>
#include <fstream>
#include <ns3/node-container.h>
#include <stack>
#include <unordered_set>
#include <random>
#include <ns3/rectangle.h>
#include <iomanip>
#include <utility>
#include <set>
#include <cmath>
#include <ns3/log.h>
#include <ns3/ipv4-address.h>
#include <ns3/ipv4-interface-container.h>
#include <ns3/node.h>
#include <ns3/ptr.h>
#include <ns3/string.h>
#include <ns3/icmpv4.h>
#include <ns3/packet-socket-helper.h>
#include <ns3/packet-socket-address.h>
#include "ns3/virtual-net-device.h"
#include "ns3/icmpv4-l4-protocol.h"
using namespace ns3;

uint32_t numDronesRemoved = 0;
NS_LOG_COMPONENT_DEFINE("UavSdnNetwork");

bool WithinCommunicationRange(Ptr<Node> nodeA, Ptr<Node> nodeB, double range = 700.0);
std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> probingAdjacencyList;
std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> flowAdjacencyList;
std::unordered_map<uint32_t, std::vector<uint32_t>> droneToDeviceMap;
NodeContainer groundDeviceNodes;
double Ctotal = 0.0;
uint32_t T = 10; // Changed from 20 to 10
std::map<uint32_t, std::map<uint32_t, std::vector<bool>>> serviceRequests;
std::map<uint32_t, std::map<uint32_t, std::vector<bool>>> serviceFailures;
std::map<uint32_t, std::map<uint32_t, std::map<std::string, std::string>>> droneServiceAssignments;
std::set<uint32_t> removedDrones;
std::vector<uint32_t> attackedDrones;
double communicationRange = 700.0;
double minSafetyDistance = 0.3 * communicationRange;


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
                optimalDrone = drone.GetId();
            }
        }
    }
    return optimalDrone;
}
std::vector<uint32_t> FindMultiHopPath(
    const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& flowAdjacencyList,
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
            // Reconstruct the path
            uint32_t temp = dstDroneId;
            while (temp != srcDroneId) {
                path.insert(path.begin(), temp); 
                temp = parent[temp]; 
            }
            path.insert(path.begin(), srcDroneId);
            return path; 
        }
        for (const auto& neighbor : flowAdjacencyList.at(current)) {
            uint32_t neighborId = neighbor.first;
            if (!visited[neighborId] && removedDrones.find(neighborId) == removedDrones.end()) {
                parent[neighborId] = current; 
                queue.push(neighborId); 
                visited[neighborId] = true; 
            }
        }
    }

    return {}; // Return an empty path if no path is found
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
    }

    void SetServiceDuration(uint32_t duration) { m_serviceDuration = duration; }

    void StartApplication() override {
        static std::random_device rd;
        static std::mt19937 gen(rd());
        std::uniform_real_distribution<> distrib(0.0, 1.0);
        double requestProbability = m_requestProbability; 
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
    const std::unordered_set<uint32_t>* m_highLoadDrones;
    const std::unordered_set<uint32_t>* m_highRequestProbabilityDrones;
    std::map<uint32_t, std::vector<uint32_t>> m_requestTimes;
    std::map<uint32_t, std::vector<std::pair<uint32_t, uint32_t>>> m_activeServices; // Store start and end times
    uint32_t m_serviceDuration = 1;
 
    void MakeServiceRequest() {
        uint32_t timeStep = static_cast<uint32_t>(Simulator::Now().GetSeconds()); // Calculate current time step
        if (timeStep >= T) {
            NS_LOG_WARN("Time step " << timeStep << " exceeds simulation duration T = " << T);
            return;
        }

        NS_LOG_UNCOND("Ground Device " << m_deviceId << " requesting service: " << m_requestedService << " at time " << timeStep);
        m_activeServices[m_deviceId].push_back(std::make_pair(timeStep, timeStep + m_serviceDuration));
        ForwardServiceRequestToDrone(m_deviceId, m_requestedService);
        this->UpdateServiceRequestsAndFailures(m_deviceId, m_deviceId % m_drones->size(), timeStep, true, false);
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
        uint32_t dstDrone = FindOptimalDrone(*m_drones, requestedService, *m_highLoadDrones);
        if (dstDrone == std::numeric_limits<uint32_t>::max()) {
            NS_LOG_UNCOND("No drones available for the requested service.");
            return; 
        }
        std::vector<uint32_t> path = FindMultiHopPath( flowAdjacencyList, *m_drones, m_deviceId % m_drones->size(), dstDrone);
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
            if (drone.GetId() == dstDrone) {
                drone.AssignService(groundDeviceId, requestedService);
                droneServiceAssignments[dstDrone][groundDeviceId][requestedService] = requestedService;
                uint32_t timeStep = static_cast<uint32_t>(Simulator::Now().GetSeconds());
                this->UpdateServiceRequestsAndFailures(groundDeviceId, dstDrone, timeStep, true, false);

                NS_LOG_UNCOND("Drone " << dstDrone << " assigned to handle service " << requestedService
                                      << " for Ground Device " << groundDeviceId);
                break;
            }
        }
    }
};

Vector DetermineOptimalPosition(const Rectangle& bounds) {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<> distribX(bounds.xMin, bounds.xMax);
    std::uniform_real_distribution<> distribY(bounds.yMin, bounds.yMax);
    std::uniform_real_distribution<> distribZ(50.0, 150.0);
    return Vector(distribX(gen), distribY(gen), distribZ(gen));
}

void AssignStrategicPositions(NodeContainer& uavNodes, std::vector<Drone>& drones, const Rectangle& bounds, double minSafetyDistance) {
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<Node> uav = uavNodes.Get(i);
        Ptr<MobilityModel> mobility = uav->GetObject<MobilityModel>();
        if (mobility) {
            Vector position = DetermineOptimalPosition(bounds);

            // Adjust position to maintain minimum safety distance from other UAVs
            for (uint32_t j = 0; j < uavNodes.GetN(); ++j) {
                if (i != j) {
                    Ptr<Node> otherUav = uavNodes.Get(j);
                    Ptr<MobilityModel> otherMobility = otherUav->GetObject<MobilityModel>();
                    if (otherMobility) {
                        Vector otherPosition = otherMobility->GetPosition();
                        Vector direction = position - otherPosition;
                        double distance = direction.GetLength();

                        if (distance < minSafetyDistance) {
                            double length = direction.GetLength();
                            direction.x /= length;
                            direction.y /= length;
                            direction.z /= length;

                            double adjustmentLength = minSafetyDistance - distance;
                            Vector adjustment = Vector(direction.x * adjustmentLength, direction.y * adjustmentLength, direction.z * adjustmentLength);

                            position = position + adjustment;
                        }
                    }
                }
            }
            position.x = std::max(bounds.xMin, std::min(position.x, bounds.xMax));
            position.y = std::max(bounds.yMin, std::min(position.y, bounds.yMax));
            position.z = std::clamp(position.z, 50.0, 150.0);
            mobility->SetPosition(position);
            NS_LOG_INFO("Assigned UAV " << i << " to position: " << position);
        } else {
            NS_LOG_ERROR("No mobility model found for UAV " << i);
        }
    }
}
Ipv4InterfaceContainer uavInterfaces;
Ipv4InterfaceContainer groundDeviceInterfaces;
Ptr<Node> GetNodeFromIp(Ipv4Address ip) {
    NodeContainer allNodes = NodeContainer::GetGlobal();
    for (uint32_t i = 0; i < allNodes.GetN(); ++i) {
        Ptr<Node> node = allNodes.Get(i);
        Ptr<Ipv4> ipv4 = node->GetObject<Ipv4>();
        if (!ipv4) {
            continue;
        }
        for (uint32_t j = 0; j < ipv4->GetNInterfaces(); ++j) {
            for (uint32_t k = 0; k < ipv4->GetNAddresses(j); ++k) {
                Ipv4InterfaceAddress addr = ipv4->GetAddress(j, k);
                if (addr.GetLocal() == ip) {
                    return node;
                }
            }
        }
    }
    return nullptr;
}
class TracerouteApp : public Application {
public:
    static TypeId GetTypeId() {
        static TypeId tid = TypeId("TracerouteApp")
            .SetParent<Application>()
            .AddConstructor<TracerouteApp>();
        return tid;
    }

    TracerouteApp() : m_socket(nullptr), m_maxTtl(20), m_currentTtl(1) {}
    virtual ~TracerouteApp() {}

    void Setup(Ptr<Node> srcNode, Ipv4Address dst, 
              std::vector<std::vector<uint32_t>>* paths, 
              NodeContainer* uavNodes, uint32_t srcIndex) {
        m_srcNode = srcNode;
        m_dstAddress = dst;
        m_paths = paths;
        m_uavNodes = uavNodes;
        m_srcIndex = srcIndex;
    }

    void SetMaxTtl(uint8_t ttl) { m_maxTtl = ttl; }

    void StartApplication() override {
        Ptr<Ipv4> ipv4 = m_srcNode->GetObject<Ipv4>();
        
        // Find the first non-loopback address
        for (uint32_t i = 0; i < ipv4->GetNInterfaces(); ++i) {
            Ipv4Address addr = ipv4->GetAddress(i, 0).GetLocal();
            if (addr != Ipv4Address::GetLoopback()) {
                m_srcAddress = addr;
                break;
            }
        }

        // Corrected validity check
        if (!m_srcAddress.IsInitialized()) {
            NS_LOG_ERROR("TracerouteApp: No non-loopback address found for node " 
                         << m_srcNode->GetId());
            return;
        }

        // Create raw socket for ICMP
        m_socket = Socket::CreateSocket(m_srcNode, 
                    TypeId::LookupByName("ns3::Ipv4RawSocketFactory"));
        m_socket->SetAttribute("Protocol", 
                    UintegerValue(Icmpv4L4Protocol::PROT_NUMBER));
        m_socket->Bind(InetSocketAddress(m_srcAddress, 0));
        m_socket->SetRecvCallback(
                    MakeCallback(&TracerouteApp::HandleResponse, this));

        // Start probing
        m_currentTtl = 1;
        Simulator::Schedule(Seconds(0.1), &TracerouteApp::SendProbe, this);
    }

    void StopApplication() override {
        if (m_socket) {
            m_socket->Close();
            m_socket = nullptr;
        }
    }

private:
    Ptr<Socket> m_socket;
    Ptr<Node> m_srcNode;
    Ipv4Address m_srcAddress;
    Ipv4Address m_dstAddress;
    std::vector<std::vector<uint32_t>>* m_paths;
    NodeContainer* m_uavNodes;
    uint32_t m_srcIndex;
    uint8_t m_maxTtl;
    uint8_t m_currentTtl;
    std::vector<uint32_t> m_currentPath;

    void SendProbe() {
        if (m_currentTtl > m_maxTtl) {
            if (!m_currentPath.empty()) {
                m_paths->push_back(m_currentPath);
            }
            Simulator::ScheduleNow(&TracerouteApp::StopApplication, this);
            return;
        }

        // Create ICMP Echo packet
        Icmpv4Echo echo;
        echo.SetSequenceNumber(m_currentTtl);
        Ptr<Packet> packet = Create<Packet>();
        packet->AddHeader(echo);

        // Add ICMP header
        Icmpv4Header icmpHeader;
        icmpHeader.SetType(Icmpv4Header::ICMPV4_ECHO);
        icmpHeader.SetCode(0);
        packet->AddHeader(icmpHeader);

        // Set TTL and send
        m_socket->SetIpTtl(m_currentTtl);
        InetSocketAddress dest(m_dstAddress, 0);
        m_socket->SendTo(packet, 0, dest);

        NS_LOG_INFO("Sent ICMP Echo with TTL=" << (int)m_currentTtl 
                    << " from " << m_srcAddress << " to " << m_dstAddress);

        // Schedule next probe
        m_currentTtl++;
        Simulator::Schedule(Seconds(0.05), &TracerouteApp::SendProbe, this);
    }
    void HandleResponse(Ptr<Socket> socket) {
    Ptr<Packet> packet;
    Address from;
    
    while ((packet = socket->RecvFrom(from))) {
        InetSocketAddress inetAddr = InetSocketAddress::ConvertFrom(from);
        Ipv4Address senderIp = inetAddr.GetIpv4();
        NS_LOG_INFO("TracerouteApp: Response from " << senderIp);

        Icmpv4Header icmp;
        packet->RemoveHeader(icmp);

        // Handle Time Exceeded messages (intermediate nodes)
        if (icmp.GetType() == Icmpv4Header::ICMPV4_TIME_EXCEEDED) {
            Ptr<Node> intermediate = GetNodeFromIp(senderIp);
            if (intermediate) {
                uint32_t nodeId = intermediate->GetId();
                
                // Get the last node in current path
                uint32_t lastNode = m_currentPath.empty() ? 
                    m_srcNode->GetId() : m_currentPath.back();

                // Update current path
                if (std::find(m_currentPath.begin(), m_currentPath.end(), nodeId) == m_currentPath.end()) {
                    m_currentPath.push_back(nodeId);
                }

                // Check if the link already exists in the adjacency list
                auto& neighbors = probingAdjacencyList[lastNode];
                auto it = std::find_if(neighbors.begin(), neighbors.end(),
                    [nodeId](const std::pair<uint32_t, double>& neighbor) {
                        return neighbor.first == nodeId;
                    });

                // Add link if it doesn't already exist
                if (it == neighbors.end()) {
                    probingAdjacencyList[lastNode].emplace_back(nodeId, 1.0);
                    probingAdjacencyList[nodeId].emplace_back(lastNode, 1.0);
                    NS_LOG_INFO("Discovered link: " << lastNode << " <-> " << nodeId);
                }
            } else {
                NS_LOG_WARN("Unknown node with IP: " << senderIp);
            }
        }
        // Handle final destination response
        else if (icmp.GetType() == Icmpv4Header::ICMPV4_ECHO_REPLY && 
                senderIp == m_dstAddress) {
            Ptr<Node> target = GetNodeFromIp(senderIp);
            if (target) {
                if (!m_currentPath.empty()) {
                    // Add final hop to destination
                    uint32_t lastNode = m_currentPath.back();
                    uint32_t targetId = target->GetId();

                    probingAdjacencyList[lastNode].emplace_back(targetId, 1.0);
                    probingAdjacencyList[targetId].emplace_back(lastNode, 1.0);
                    
                    m_currentPath.push_back(targetId);
                    m_paths->push_back(m_currentPath);
                    
                    NS_LOG_INFO("Complete path to " << targetId << ": ");
                    for (auto& n : m_currentPath) {
                        NS_LOG_INFO("  -> " << n);
                    }
                }
                m_currentPath.clear();
            }
        }
    }
}
   
};

double CalculateDistance(const Ptr<MobilityModel>& model1, const Ptr<MobilityModel>& model2) {
    if (!model1 || !model2) return 0.0;
    Vector pos1 = model1->GetPosition();
    Vector pos2 = model2->GetPosition();
    return std::sqrt(std::pow(pos2.x - pos1.x, 2) + std::pow(pos2.y - pos1.y, 2) + std::pow(pos2.z - pos1.z, 2));
}

void AnalyzeTopology(const std::vector<std::vector<uint32_t>>& paths) {
    probingAdjacencyList.clear();

    for (const auto& path : paths) {
        for (size_t i = 1; i < path.size(); ++i) {
            uint32_t prev = path[i - 1];
            uint32_t curr = path[i];

            // Add bidirectional links (undirected graph)
            probingAdjacencyList[prev].emplace_back(curr, 1.0); // Weight = 1.0
            probingAdjacencyList[curr].emplace_back(prev, 1.0);
        }
    }

    // Log the topology
    NS_LOG_UNCOND("Probed UAV Network Topology:");
    for (const auto& [node, neighbors] : probingAdjacencyList) {
        NS_LOG_UNCOND("UAV Node " << node << " is connected to:");
        for (const auto& neighbor : neighbors) {
            NS_LOG_UNCOND("  -> UAV Node " << neighbor.first << " (weight: " << neighbor.second << ")");
        }
    }
}
std::ofstream clLogFile;

double calculateTotalRequests() {
    double Ctotal = 0.0;
    for (const auto& devicePair : serviceRequests) {
        for (const auto& dronePair : devicePair.second) {
            Ctotal += std::count(dronePair.second.begin(), dronePair.second.end(), true);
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
    if (Ctotal == 0) return 0.0;
    double numerator = 0.0;
    for (const auto& devicePair : serviceRequests) {
        uint32_t deviceId = devicePair.first;
        for (const auto& dronePair : devicePair.second) {
            uint32_t droneId = dronePair.first;
            for (size_t t = 0; t < dronePair.second.size(); ++t) {
                bool requestExists = serviceRequests[deviceId][droneId][t];
                bool communicationFailed = serviceFailures[deviceId][droneId][t];
                if (requestExists && communicationFailed) numerator += 1.0;
            }
        }
    }
    return numerator / Ctotal;
}

bool WithinCommunicationRange(Ptr<Node> nodeA, Ptr<Node> nodeB, double range) {
    Ptr<MobilityModel> mobilityA = nodeA->GetObject<MobilityModel>();
    Ptr<MobilityModel> mobilityB = nodeB->GetObject<MobilityModel>();
    if (mobilityA && mobilityB) {
        return CalculateDistance(mobilityA, mobilityB) <= range;
    }
    return false;
}

void RemoveDrone(uint32_t droneId, NodeContainer& uavNodes,
                 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList,
                 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& flowAdjacencyList) {
    removedDrones.insert(droneId);
    probingAdjacencyList.erase(droneId);
    for (auto& entry : probingAdjacencyList) {
        entry.second.erase(std::remove_if(entry.second.begin(), entry.second.end(),
                                         [droneId](const std::pair<uint32_t, double>& p) { return p.first == droneId; }),
                           entry.second.end());
    }
    flowAdjacencyList.erase(droneId);
    for (auto& entry : flowAdjacencyList) {
        entry.second.erase(std::remove_if(entry.second.begin(), entry.second.end(),
                                         [droneId](const std::pair<uint32_t, double>& p) { return p.first == droneId; }),
                           entry.second.end());
    }
    MarkServiceFailuresForDrone(droneId);
    NS_LOG_INFO("Drone " << droneId << " removed from the network.");
}

void ServiceRequestApp::UpdateServiceRequestsAndFailures(uint32_t deviceId, uint32_t droneId, uint32_t timeStep, bool requestExists, bool communicationFailed) {
    if (timeStep >= T) return;
    if (serviceRequests[deviceId][droneId].size() <= timeStep) {
        serviceRequests[deviceId][droneId].resize(timeStep + 1, false);
    }
    if (serviceFailures[deviceId][droneId].size() <= timeStep) {
        serviceFailures[deviceId][droneId].resize(timeStep + 1, false);
    }
    serviceRequests[deviceId][droneId][timeStep] = requestExists;
    serviceFailures[deviceId][droneId][timeStep] = communicationFailed;
    if (requestExists && !communicationFailed) Ctotal += 1.0;
}

std::map<uint32_t, int> ComputeDegree(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList) {
    std::map<uint32_t, int> degrees;
    for (const auto& entry : probingAdjacencyList) {
        if (!removedDrones.count(entry.first)) {
            degrees[entry.first] = entry.second.size();
        }
    }
    return degrees;
}

void HighDegreeAdaptiveSelection(double alpha, NodeContainer& uavNodes,
                                 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList,
                                 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& flowAdjacencyList) {
    int numDronesToRemove = std::ceil(alpha * uavNodes.GetN());
    std::vector<uint32_t> selectedDrones;
    std::set<uint32_t> tempRemoved = removedDrones;
    for (int i = 0; i < numDronesToRemove && !probingAdjacencyList.empty(); ++i) {
        std::map<uint32_t, int> degrees = ComputeDegree(probingAdjacencyList);
        if (degrees.empty()) break;
        auto maxIt = std::max_element(degrees.begin(), degrees.end(),
                                      [](const auto& a, const auto& b) { return a.second < b.second; });
        uint32_t targetDrone = maxIt->first;
        selectedDrones.push_back(targetDrone);
        RemoveDrone(targetDrone, uavNodes, probingAdjacencyList, flowAdjacencyList);
        tempRemoved.insert(targetDrone);
    }
    NS_LOG_UNCOND("HDA removed drones: ");
    for (auto drone : selectedDrones) NS_LOG_UNCOND(drone);
}

double CalculateBetweenness(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList, uint32_t droneId) {
    std::map<uint32_t, std::vector<uint32_t>> predecessors;
    std::map<uint32_t, double> sigma, dist, delta;
    for (const auto& sourcePair : probingAdjacencyList) {
        uint32_t source = sourcePair.first;
        if (removedDrones.count(source)) continue;
        for (const auto& nodePair : probingAdjacencyList) {
            uint32_t node = nodePair.first;
            if (!removedDrones.count(node)) {
                sigma[node] = 0.0;
                dist[node] = std::numeric_limits<double>::infinity();
                predecessors[node].clear();
            }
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
            if (probingAdjacencyList.find(v) == probingAdjacencyList.end()) continue;
            for (const auto& neighbor : probingAdjacencyList.at(v)) {
                uint32_t w = neighbor.first;
                if (removedDrones.count(w)) continue;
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
            if (predecessors.find(w) == predecessors.end() || removedDrones.count(w)) continue;
            for (uint32_t v : predecessors[w]) {
                if (!removedDrones.count(v)) {
                    deltaAccumulated[v] += sigma[v] / sigma[w] * (1.0 + deltaAccumulated[w]);
                }
            }
            if (w != source) delta[w] += deltaAccumulated[w];
        }
    }
    return delta.find(droneId) != delta.end() ? delta[droneId] : 0;
}

void HighBetweennessAdaptiveSelection(double alpha, NodeContainer& uavNodes,
                                      std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList,
                                      std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& flowAdjacencyList) {
    int numDronesToRemove = std::ceil(alpha * uavNodes.GetN());
    std::vector<uint32_t> selectedDrones;
    std::set<uint32_t> tempRemoved = removedDrones;
    for (int i = 0; i < numDronesToRemove && !probingAdjacencyList.empty(); ++i) {
        std::map<uint32_t, double> betweennessValues;
        for (const auto& [node, _] : probingAdjacencyList) {
            if (!tempRemoved.count(node)) {
                betweennessValues[node] = CalculateBetweenness(probingAdjacencyList, node);
            }
        }
        if (betweennessValues.empty()) break;
        auto maxIt = std::max_element(betweennessValues.begin(), betweennessValues.end(),
                                      [](const auto& a, const auto& b) { return a.second < b.second; });
        uint32_t targetDrone = maxIt->first;
        selectedDrones.push_back(targetDrone);
        RemoveDrone(targetDrone, uavNodes, probingAdjacencyList, flowAdjacencyList);
        tempRemoved.insert(targetDrone);
    }
    NS_LOG_UNCOND("HBA removed drones: ");
    for (auto drone : selectedDrones) NS_LOG_UNCOND(drone);
}

double CalculateCloseness(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList, uint32_t startNodeId) {
    int numNodes = probingAdjacencyList.size();
    if (probingAdjacencyList.find(startNodeId) == probingAdjacencyList.end() || numNodes <= 1 || removedDrones.count(startNodeId)) return 0.0;
    std::map<uint32_t, double> distances;
    std::queue<uint32_t> q;
    std::set<uint32_t> visited;
    for (const auto& node : probingAdjacencyList) {
        if (!removedDrones.count(node.first)) {
            distances[node.first] = std::numeric_limits<double>::infinity();
        }
    }
    distances[startNodeId] = 0;
    q.push(startNodeId);
    visited.insert(startNodeId);
    while (!q.empty()) {
        uint32_t u = q.front();
        q.pop();
        if (probingAdjacencyList.find(u) == probingAdjacencyList.end()) continue;
        for (const auto& neighborPair : probingAdjacencyList.at(u)) {
            uint32_t v = neighborPair.first;
            if (visited.find(v) == visited.end() && !removedDrones.count(v)) {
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
    return (reachableNodes > 1) ? (double)(reachableNodes - 1) / sumDistances : 0.0;
}

void HighClosenessAdaptiveSelection(double alpha, NodeContainer& uavNodes,
                                    std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList,
                                    std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& flowAdjacencyList) {
    int numDronesToRemove = std::ceil(alpha * uavNodes.GetN());
    std::vector<uint32_t> selectedDrones;
    std::set<uint32_t> tempRemoved = removedDrones;
    for (int i = 0; i < numDronesToRemove && !probingAdjacencyList.empty(); ++i) {
        std::map<uint32_t, double> closenessValues;
        for (const auto& [node, _] : probingAdjacencyList) {
            if (!tempRemoved.count(node)) {
                closenessValues[node] = CalculateCloseness(probingAdjacencyList, node);
            }
        }
        if (closenessValues.empty()) break;
        auto maxIt = std::max_element(closenessValues.begin(), closenessValues.end(),
                                      [](const auto& a, const auto& b) { return a.second < b.second; });
        uint32_t targetDrone = maxIt->first;
        selectedDrones.push_back(targetDrone);
        RemoveDrone(targetDrone, uavNodes, probingAdjacencyList, flowAdjacencyList);
        tempRemoved.insert(targetDrone);
    }
    NS_LOG_UNCOND("HCA removed drones: ");
    for (auto drone : selectedDrones) NS_LOG_UNCOND(drone);
}

void SeverDroneConnections(uint32_t droneId) {
    if (removedDrones.find(droneId) != removedDrones.end()) return;
    probingAdjacencyList.erase(droneId);
    for (auto& [node, neighbors] : probingAdjacencyList) {
        neighbors.erase(std::remove_if(neighbors.begin(), neighbors.end(),
                                       [droneId](const std::pair<uint32_t, double>& neighbor) { return neighbor.first == droneId; }),
                        neighbors.end());
    }
    flowAdjacencyList.erase(droneId);
    for (auto& [node, neighbors] : flowAdjacencyList) {
        neighbors.erase(std::remove_if(neighbors.begin(), neighbors.end(),
                                       [droneId](const std::pair<uint32_t, double>& neighbor) { return neighbor.first == droneId; }),
                        neighbors.end());
    }
    removedDrones.insert(droneId);
    NS_LOG_INFO("Severed all connections for Drone " << droneId);
}

int countServiceFailures() {
    int totalFailures = 0;
    for (const auto& devicePair : serviceFailures) {
        for (const auto& dronePair : devicePair.second) {
            for (bool failure : dronePair.second) {
                if (failure) totalFailures++;
            }
        }
    }
    return totalFailures;
}

std::map<uint32_t, std::map<uint32_t, std::vector<uint32_t>>> PrecomputeShortestPaths(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& flowAdjacencyList, const std::vector<Drone>& drones) {
    std::map<uint32_t, std::map<uint32_t, std::vector<uint32_t>>> allPairsShortestPaths;
    for (const auto& src : flowAdjacencyList) {
        for (const auto& dst : flowAdjacencyList) {
            if (src.first != dst.first && !removedDrones.count(src.first) && !removedDrones.count(dst.first)) {
                std::vector<uint32_t> path = FindMultiHopPath(flowAdjacencyList, drones, src.first, dst.first);
                if (!path.empty()) {
                    allPairsShortestPaths[src.first][dst.first] = path;
                }
            }
        }
    }
    return allPairsShortestPaths;
}
void GenerateFlowRules(Ptr<OFSwitch13InternalHelper> of13Helper,
                       const std::map<uint32_t, std::map<uint32_t, std::vector<uint32_t>>>& allPairsShortestPaths,
                       const Ipv4InterfaceContainer& uavInterfaces,
                       NodeContainer& uavNodes,
                       NodeContainer& controllerNodes) {
    Ptr<Node> controllerNode = controllerNodes.Get(0);
    Ptr<OFSwitch13Controller> controller = controllerNode->GetObject<OFSwitch13Controller>();
    if (!controller) {
        NS_LOG_ERROR("No OpenFlow controller found!");
        return;
    }

    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<Node> uav = uavNodes.Get(i);
        Ptr<OFSwitch13Device> switchDevice = uav->GetObject<OFSwitch13Device>();
        if (!switchDevice) continue;
        uint64_t dpId = switchDevice->GetDpId();

        // Rule for ICMP traffic to this UAV
        std::ostringstream cmd;
        cmd << "flow-mod table=0,priority=1000,ip,protocol=1,nw_dst=" << uavInterfaces.GetAddress(i) << ",actions=output:1";
        controller->DpctlExecute(dpId, cmd.str());
        NS_LOG_INFO("Installed ICMP flow rule on UAV " << i << " for dst " << uavInterfaces.GetAddress(i));

        // Rule for forwarding between UAVs
        for (const auto& src : allPairsShortestPaths) {
            for (const auto& dst : src.second) {
                const std::vector<uint32_t>& path = dst.second;
                for (size_t j = 0; j < path.size() - 1; ++j) {
                    if (path[j] == i) {
                        uint32_t nextNodeId = path[j + 1];
                        Ipv4Address nextNodeIp = uavInterfaces.GetAddress(nextNodeId);
                        std::ostringstream fwdCmd;
                        fwdCmd << "flow-mod table=0,priority=1000,ip,protocol=1,nw_dst=" << nextNodeIp << ",actions=output:1";
                        controller->DpctlExecute(dpId, fwdCmd.str());
                        NS_LOG_INFO("Installed UAV-to-UAV ICMP flow rule on UAV " << i << " to " << nextNodeIp);
                    }
                }
            }
        }
    }
}
void UpdateFlowAdjacencyList(NodeContainer uavNodes, double communicationRange, double maxNeighbors = 4) {
    flowAdjacencyList.clear();
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        if (removedDrones.count(i)) continue;
        Ptr<Node> uav = uavNodes.Get(i);
        Ptr<MobilityModel> mobility = uav->GetObject<MobilityModel>();
        if (mobility) {
            std::vector<std::pair<uint32_t, double>> neighbors;
            for (uint32_t j = 0; j < uavNodes.GetN(); ++j) {
                if (i == j || removedDrones.count(j)) continue;
                Ptr<Node> otherUav = uavNodes.Get(j);
                Ptr<MobilityModel> otherMobility = otherUav->GetObject<MobilityModel>();
                if (otherMobility) {
                    double distance = CalculateDistance(mobility, otherMobility);
                    if (distance <= communicationRange) {
                        neighbors.emplace_back(j, distance);
                    }
                }
            }
            std::sort(neighbors.begin(), neighbors.end(), [](const auto& a, const auto& b) { return a.second < b.second; });
            if (neighbors.size() > maxNeighbors) neighbors.resize(maxNeighbors);
            flowAdjacencyList[i] = neighbors;
        }
    }
    NS_LOG_INFO("Updated flowAdjacencyList with " << flowAdjacencyList.size() << " active drones.");
}

double CalculateRSSI(Ptr<Node> groundDevice, Ptr<Node> drone) {
    Ptr<MobilityModel> groundMobility = groundDevice->GetObject<MobilityModel>();
    Ptr<MobilityModel> droneMobility = drone->GetObject<MobilityModel>();
    if (!groundMobility || !droneMobility) return -std::numeric_limits<double>::infinity();
    double distance = CalculateDistance(groundMobility, droneMobility);
    double referenceDistance = 1.0;
    double referenceLoss = 46.677;
    double exponent = 3.0;
    double pathLoss = referenceLoss + 10 * exponent * log10(distance / referenceDistance);
    double txPower = 20.0;
    return txPower - pathLoss;
}
int main(int argc, char *argv[]) {
    GlobalValue::Bind("ChecksumEnabled", BooleanValue(true));
    LogComponentEnable("UavSdnNetwork", LOG_LEVEL_ALL);
    CommandLine cmd;
    cmd.Parse(argc, argv);

    // Node creation
    NodeContainer uavNodes, controllerNodes, groundDeviceNodes, apNodes;
    uavNodes.Create(20);
    controllerNodes.Create(1);
    groundDeviceNodes.Create(1000);
    apNodes.Create(1);

    // Drone setup
    std::vector<Drone> drones;
    std::unordered_set<uint32_t> highLoadDrones, highRequestProbabilityDrones;
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> distrib(0.0, 1.0);
    int numHighLoad = static_cast<int>(0.2 * uavNodes.GetN());
    int numHighRequestProbability = static_cast<int>(0.2 * uavNodes.GetN());
    std::vector<uint32_t> allDroneIndices(uavNodes.GetN());
    std::iota(allDroneIndices.begin(), allDroneIndices.end(), 0);
    std::shuffle(allDroneIndices.begin(), allDroneIndices.end(), gen);
    for (int i = 0; i < numHighLoad; ++i) highLoadDrones.insert(allDroneIndices[i]);
    std::shuffle(allDroneIndices.begin(), allDroneIndices.end(), gen);
    for (int i = 0; i < numHighRequestProbability; ++i) highRequestProbabilityDrones.insert(allDroneIndices[i]);
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        std::vector<std::string> services = {"Service0", "Service1", "Service2"};
        std::shuffle(services.begin(), services.end(), gen);
        drones.emplace_back(i, std::vector<std::string>(services.begin(), services.begin() + 2));
    }

    // WiFi setup
    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211a);
    WifiMacHelper apMac;
    Ssid ssid = Ssid("uav-network");
    apMac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(ssid));
    YansWifiPhyHelper wifiPhy;
    wifiPhy.Set("TxPowerStart", DoubleValue(20.0));
    wifiPhy.Set("TxPowerEnd", DoubleValue(20.0));
    wifiPhy.Set("RxGain", DoubleValue(0.0));
    YansWifiChannelHelper wifiChannel;
    wifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel", "Speed", DoubleValue(3e8));
    wifiChannel.AddPropagationLoss("ns3::LogDistancePropagationLossModel",
                                   "Exponent", DoubleValue(3.0),
                                   "ReferenceDistance", DoubleValue(1.0),
                                   "ReferenceLoss", DoubleValue(46.677));
    wifiPhy.SetChannel(wifiChannel.Create());
    NetDeviceContainer apDevices = wifi.Install(wifiPhy, apMac, apNodes);
    WifiMacHelper staMac;
    staMac.SetType("ns3::StaWifiMac", "Ssid", SsidValue(ssid));
    NetDeviceContainer uavWifiDevices = wifi.Install(wifiPhy, staMac, uavNodes);
    WifiMacHelper wifiMacAdhoc;
    wifiMacAdhoc.SetType("ns3::AdhocWifiMac");
    NetDeviceContainer groundDevices = wifi.Install(wifiPhy, wifiMacAdhoc, groundDeviceNodes);
    NetDeviceContainer controllerDevices = wifi.Install(wifiPhy, wifiMacAdhoc, controllerNodes);

    // VirtualNetDevices for UAV OpenFlow ports
    NetDeviceContainer uavDevices;
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<VirtualNetDevice> virtDev = CreateObject<VirtualNetDevice>();
        virtDev->SetAddress(Mac48Address::Allocate());
        virtDev->SetSendCallback([i, uavWifiDevices](Ptr<Packet> packet, const Address& src, const Address& dst, uint16_t protocol) -> bool {
            NS_LOG_INFO("Sending packet from UAV " << i << " to " << dst << " at " << Simulator::Now().GetSeconds());
            Ptr<NetDevice> wifiDev = uavWifiDevices.Get(i);
            NS_ASSERT(wifiDev != nullptr && "WiFi device is null in send callback");
            return wifiDev->Send(packet, dst, protocol);
        });
        uavNodes.Get(i)->AddDevice(virtDev);
        uavDevices.Add(virtDev);

        Ptr<NetDevice> wifiDev = uavWifiDevices.Get(i);
        wifiDev->SetReceiveCallback([virtDev, i](Ptr<NetDevice> dev, Ptr<const Packet> packet, uint16_t protocol, const Address& sender) -> bool {
            NS_LOG_INFO("Received packet on UAV " << i << " from " << sender << " at " << Simulator::Now().GetSeconds());
            NS_ASSERT(virtDev != nullptr && "Virtual device is null in receive callback");
            virtDev->Receive(packet->Copy(), protocol, sender, dev->GetAddress(), NetDevice::PACKET_HOST);
            return true;
        });
        NS_LOG_INFO("Installed VirtualNetDevice on UAV " << i << " with WiFi device " << wifiDev->GetAddress());
    }

    // Mobility setup
    Rectangle bounds(-500.0, 500.0, -500.0, 500.0);
    MobilityHelper mobilityUAV;
    mobilityUAV.SetMobilityModel("ns3::RandomWalk2dMobilityModel",
                                 "Mode", StringValue("Time"),
                                 "Time", TimeValue(Seconds(1.0)),
                                 "Speed", StringValue("ns3::ConstantRandomVariable[Constant=5.0]"),
                                 "Bounds", RectangleValue(bounds));
    mobilityUAV.Install(uavNodes);
    AssignStrategicPositions(uavNodes, drones, bounds, minSafetyDistance);
    MobilityHelper mobilityStatic;
    mobilityStatic.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobilityStatic.Install(controllerNodes);
    mobilityStatic.Install(apNodes);
    for (uint32_t i = 0; i < controllerNodes.GetN(); ++i) {
        Ptr<Node> controller = controllerNodes.Get(i);
        Ptr<MobilityModel> mobility = controller->GetObject<MobilityModel>();
        if (mobility) mobility->SetPosition(Vector(i * 10.0, 0.0, 0.0));
    }
    for (uint32_t i = 0; i < apNodes.GetN(); ++i) {
        Ptr<Node> ap = apNodes.Get(i);
        Ptr<MobilityModel> mobility = ap->GetObject<MobilityModel>();
        if (mobility) mobility->SetPosition(Vector(i * 50.0, 50.0, 0.0));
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
            mobility->SetPosition(Vector(x, y, 0));
        }
    }

    // Internet stack and IP assignment
    InternetStackHelper internet;
    Ipv4ListRoutingHelper routing;
    internet.SetRoutingHelper(routing);
    internet.Install(uavNodes);
    internet.Install(groundDeviceNodes);
    internet.Install(controllerNodes);
    internet.Install(apNodes);

    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.0.0.0", "255.255.0.0");
    uavInterfaces = ipv4.Assign(uavDevices); // Assign IPs to VirtualNetDevices for OpenFlow
    groundDeviceInterfaces = ipv4.Assign(groundDevices);
    Ipv4InterfaceContainer apInterfaces = ipv4.Assign(apDevices);
    Ipv4InterfaceContainer controllerInterfaces = ipv4.Assign(controllerDevices);

    // SDN setup
    Ptr<OFSwitch13InternalHelper> of13Helper = CreateObject<OFSwitch13InternalHelper>();
    of13Helper->InstallController(controllerNodes.Get(0));
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        NetDeviceContainer singleDevice;
        singleDevice.Add(uavDevices.Get(i));
        of13Helper->InstallSwitch(uavNodes.Get(i), singleDevice);
    }
    of13Helper->CreateOpenFlowChannels();
    NS_LOG_INFO("OpenFlow controller installed on node " << controllerNodes.Get(0)->GetId());

  


    // Ground device assignment
    std::vector<uint32_t> deviceIndices(groundDeviceNodes.GetN());
    std::iota(deviceIndices.begin(), deviceIndices.end(), 0);
    std::shuffle(deviceIndices.begin(), deviceIndices.end(), gen);
    uint32_t baseDevicesPerDrone = 1000 / uavNodes.GetN();
    uint32_t deviceIdx = 0;
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        uint32_t numDevices = highLoadDrones.count(i) ? baseDevicesPerDrone * 10 : baseDevicesPerDrone;
        for (uint32_t j = 0; j < numDevices && deviceIdx < groundDeviceNodes.GetN(); ++j) {
            uint32_t devId = deviceIndices[deviceIdx++];
            Ptr<Node> groundDevice = groundDeviceNodes.Get(devId);
            double rssi = CalculateRSSI(groundDevice, uavNodes.Get(i));
            droneToDeviceMap[i].push_back(devId);
            NS_LOG_INFO("Ground Device " << devId << " assigned to Drone " << i << " with RSSI " << rssi);
        }
    }
    for (; deviceIdx < groundDeviceNodes.GetN(); ++deviceIdx) {
        uint32_t droneId = deviceIdx % uavNodes.GetN();
        uint32_t devId = deviceIndices[deviceIdx];
        droneToDeviceMap[droneId].push_back(devId);
        NS_LOG_INFO("Ground Device " << devId << " assigned to Drone " << droneId << " (remainder)");
    }

    // Service request setup
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        Ptr<Node> groundDevice = groundDeviceNodes.Get(i);
        Ptr<ServiceRequestApp> serviceApp = CreateObject<ServiceRequestApp>();
        std::string serviceName = "Service" + std::to_string(i % 3);
        serviceApp->Setup(i, serviceName, drones, highLoadDrones, highRequestProbabilityDrones);
        serviceApp->SetServiceDuration(5);
        double requestProb = highRequestProbabilityDrones.count(i % uavNodes.GetN()) ? 0.5 * 10 : 0.5;
        serviceApp->SetRequestProbability(std::min(requestProb, 1.0));
        groundDevice->AddApplication(serviceApp);
        Ptr<UniformRandomVariable> randomStartTime = CreateObject<UniformRandomVariable>();
        double startTime = randomStartTime->GetValue(0.0, 10.0);
        serviceApp->SetStartTime(Seconds(startTime));
        serviceApp->SetStopTime(Seconds(10.0));
    }

 
    std::vector<std::vector<uint32_t>> paths;

    // Ground-to-UAV Probing
    std::vector<uint32_t> probingDevices;
    for (uint32_t droneId = 0; droneId < uavNodes.GetN(); ++droneId) {
        if (!droneToDeviceMap[droneId].empty()) {
            size_t numToSelect = std::min<size_t>(2, droneToDeviceMap[droneId].size()); // Select 2 ground devices per UAV
            for (size_t j = 0; j < numToSelect; ++j) {
                probingDevices.push_back(droneToDeviceMap[droneId][j]);
            }
        }
    }

    std::function<void()> ScheduleGroundToUavProbing = [&groundDeviceNodes, &uavNodes,  &paths, &ScheduleGroundToUavProbing, &probingDevices]() {
        for (uint32_t i = 0; i < probingDevices.size(); ++i) {
            for (uint32_t j = 0; j < uavNodes.GetN(); ++j) {
                Ptr<Node> srcDevice = groundDeviceNodes.Get(probingDevices[i]);
                Ipv4Address dstAddr = uavInterfaces.GetAddress(j); // Target each UAV
                Ptr<TracerouteApp> traceApp = CreateObject<TracerouteApp>();
                traceApp->Setup(srcDevice, dstAddr, &paths, &uavNodes, probingDevices[i]);
                traceApp->SetMaxTtl(20);
                srcDevice->AddApplication(traceApp);
                traceApp->SetStartTime(Seconds(1.0 + (i * uavNodes.GetN() + j) * 0.001));
                traceApp->SetStopTime(Seconds(1.0 + (i * uavNodes.GetN() + j) * 0.001 + 2.0));
            }
        }
        Simulator::Schedule(Seconds(3.0), [&paths]() {
            NS_LOG_INFO("Ground-to-UAV Paths collected at " << Simulator::Now().GetSeconds() << ": " << paths.size());
            AnalyzeTopology(paths);
            paths.clear();
        });
        Simulator::Schedule(Seconds(5.0), ScheduleGroundToUavProbing); // Repeat every 5s
    };
    Simulator::Schedule(Seconds(1.0), ScheduleGroundToUavProbing);
    
    Simulator::Schedule(Seconds(0.1), &UpdateFlowAdjacencyList, uavNodes, communicationRange, 4);
    Simulator::Schedule(Seconds(0.5), [&]() {
        auto allPaths = PrecomputeShortestPaths(flowAdjacencyList, drones);
        GenerateFlowRules(of13Helper, allPaths, uavInterfaces,  uavNodes, controllerNodes);
    });
    
    // Attack strategies
    std::vector<std::string> attackStrategies = {"HDA", "HBA", "HCA"};
    std::vector<double> alphaValues = {0.0, 0.0, 0.3};
    std::vector<double> attackTimes = {0.0, 0.0, 10.0};
    std::map<std::string, std::vector<double>> clResults;
    for (size_t i = 0; i < alphaValues.size(); ++i) {
        double alpha = alphaValues[i];
        double attackTime = attackTimes[i];
        Simulator::Schedule(Seconds(attackTime), [alpha, attackTime, i, &attackStrategies, &uavNodes, &clResults]() mutable {
            NS_LOG_UNCOND("Executing attack strategies at time " << attackTime << " with alpha = " << alpha);
            for (const auto& strategy : attackStrategies) {
                std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> strategyAdjacency = probingAdjacencyList;
                std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> strategyFlowAdjacency = flowAdjacencyList;
                std::set<uint32_t> strategyRemoved = removedDrones;

                if (strategy == "HDA") {
                    HighDegreeAdaptiveSelection(alpha, uavNodes, strategyAdjacency, strategyFlowAdjacency);
                } else if (strategy == "HBA") {
                    HighBetweennessAdaptiveSelection(alpha, uavNodes, strategyAdjacency, strategyFlowAdjacency);
                } else if (strategy == "HCA") {
                    HighClosenessAdaptiveSelection(alpha, uavNodes, strategyAdjacency, strategyFlowAdjacency);
                }

                for (const auto& [droneId, _] : strategyAdjacency) {
                    if (strategyRemoved.count(droneId)) {
                        SeverDroneConnections(droneId);
                        MarkServiceFailuresForDrone(droneId);
                        NS_LOG_UNCOND("Strategy: " << strategy << ", Removed Drone: " << droneId << ", Remaining UAVs: " << strategyAdjacency.size());
                    }
                }

                double Ctotal = calculateTotalRequests();
                double cl = CalculateConnectivityLoss(Ctotal);
                NS_LOG_UNCOND("Connectivity Loss: " << cl << ", Total Requests: " << Ctotal);
                clResults[strategy].push_back(cl);
            }
        });
    }

    // Flow monitor and workload redistribution
    FlowMonitorHelper flowHelper;
    Ptr<FlowMonitor> monitor = flowHelper.InstallAll();
    Simulator::Schedule(Seconds(6.0), &MonitorAndRedistributeWorkload, std::ref(drones));

    // Animation
    AnimationInterface anim("dsdnuavnew.xml");
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        anim.UpdateNodeColor(uavNodes.Get(i), 0, 0, 255);
        anim.UpdateNodeDescription(uavNodes.Get(i), "UAV");
    }
    for (uint32_t i = 0; i < controllerNodes.GetN(); ++i) {
        anim.UpdateNodeColor(controllerNodes.Get(i), 255, 0, 0);
        anim.UpdateNodeDescription(controllerNodes.Get(i), "Controller");
    }
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        anim.SetConstantPosition(groundDeviceNodes.Get(i), -1000, -1000);
    }
    monitor->SerializeToXmlFile("flow-monitor-results.xml", true, true);

   
    // Run simulation
    Simulator::Stop(Seconds(10.0));
    Simulator::Run();

    // Write connectivity loss results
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
        }
        clLogFile << "\n";
    }
    clLogFile.close();
    NS_LOG_UNCOND("CL results written to cl_results3.csv.");

    Simulator::Destroy();
    return 0;
}

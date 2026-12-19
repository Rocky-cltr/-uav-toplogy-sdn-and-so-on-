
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
#include <limits>
#include "ns3/ipv4-address.h"
#include <iostream>
#include <vector>
#include <queue>  
#include <map>    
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
#include "ns3/virtual-net-device.h"
#include "ns3/wifi-mac-queue.h"  
#include "ns3/icmpv4.h" 

using namespace ns3;
using namespace mlpack; 

uint32_t numDronesRemoved = 0;
NS_LOG_COMPONENT_DEFINE("UavSdnNetwork");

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
uint32_t FindNearestUav(uint32_t groundDeviceId, const NodeContainer& uavNodes) {
    Ptr<Node> groundDevice = NodeList::GetNode(groundDeviceId);
    Ptr<MobilityModel> groundMobility = groundDevice->GetObject<MobilityModel>();
    Vector groundPosition = groundMobility->GetPosition();

    uint32_t nearestUavId = std::numeric_limits<uint32_t>::max();
    double minDistance = std::numeric_limits<double>::max();

    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<Node> uavNode = uavNodes.Get(i);
        Ptr<MobilityModel> uavMobility = uavNode->GetObject<MobilityModel>();
        Vector uavPosition = uavMobility->GetPosition();

        double distance = CalculateDistance(groundPosition, uavPosition);
        if (distance < minDistance) {
            minDistance = distance;
            nearestUavId = i;
        }
    }

    return nearestUavId;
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
               const std::unordered_set<uint32_t>& highRequestProbabilityDrones,
               NodeContainer& uavNodes) {  // Added uavNodes parameter
        m_deviceId = deviceId;
        m_requestedService = requestedService;
        m_drones = &drones;
        m_highLoadDrones = &highLoadDrones;
        m_highRequestProbabilityDrones = &highRequestProbabilityDrones;
        m_requestTimes.clear();
        m_assignedDroneId = deviceId % drones.size();
        m_uavNodes = &uavNodes;  // Store uavNodes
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

    void SendPacketToGroundDevice(uint32_t dstDeviceId, Ptr<Packet> packet) {
        uint32_t srcUavId = FindNearestUav(m_deviceId, *m_uavNodes);  // Use stored uavNodes
        uint32_t dstUavId = FindNearestUav(dstDeviceId, *m_uavNodes);

        std::vector<uint32_t> path = FindMultiHopPath(adjacencyList, *m_drones, srcUavId, dstUavId);

        for (uint32_t uavId : path) {
            Ptr<Node> uavNode = NodeList::GetNode(uavId);
            Ptr<NetDevice> uavDevice = nullptr;
            for (uint32_t i = 0; i < uavNode->GetNDevices(); ++i) {
                Ptr<NetDevice> device = uavNode->GetDevice(i);
                if (DynamicCast<WifiNetDevice>(device)) {
                    uavDevice = device;
                    break;
                }
            }
            if (!uavDevice) {
                NS_LOG_ERROR("No WiFi device found on UAV " << uavNode->GetId());
                return;
            }
            uavDevice->Send(packet, uavDevice->GetBroadcast(), 0x800);
        }

        NS_LOG_UNCOND("Ground Device " << m_deviceId << " sending packet to Ground Device " << dstDeviceId << " via UAVs " << srcUavId << " -> " << dstUavId);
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
    std::map<uint32_t, std::vector<std::pair<uint32_t, uint32_t>>> m_activeServices;
    uint32_t m_serviceDuration = 1;
    NodeContainer* m_uavNodes;  // Added member variable for uavNodes

    static std::random_device rd;
    static std::mt19937 gen;
    static std::uniform_real_distribution<> distrib;

    void MakeServiceRequest() {
        uint32_t timeStep = static_cast<uint32_t>(Simulator::Now().GetSeconds());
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
    }
};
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
void ExtendWeightsForHoneypots(
    std::map<uint32_t, double>& wa,
    std::map<uint32_t, double>& ws,
    uint32_t realDroneCount,
    uint32_t totalDrones
) {
    double avgWa = 0.0, avgWs = 0.0;
    size_t count = 0;
    for (const auto& [droneId, weight] : wa) {
        if (droneId < realDroneCount) {
            avgWa += weight;
            avgWs += ws.at(droneId);
            count++;
        }
    }
    avgWa = count > 0 ? avgWa / count : 0.0;
    avgWs = count > 0 ? avgWs / count : 0.0;

    for (uint32_t i = realDroneCount; i < totalDrones; ++i) {
        wa[i] = avgWa;
        ws[i] = avgWs;
    }
}
class DisjointSet {
private:
    std::map<uint32_t, uint32_t> parent;
    std::map<uint32_t, uint32_t> rank;

public:
    void make_set(uint32_t x) {
        parent[x] = x;
        rank[x] = 0;
    }

    uint32_t find(uint32_t x) {
        if (parent[x] != x) {
            parent[x] = find(parent[x]); // Path compression
        }
        return parent[x];
    }

    void union_sets(uint32_t x, uint32_t y) {
        uint32_t px = find(x), py = find(y);
        if (px == py) return;
        if (rank[px] < rank[py]) {
            parent[px] = py;
        } else if (rank[px] > rank[py]) {
            parent[py] = px;
        } else {
            parent[py] = px;
            rank[px]++;
        }
    }
};
std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> GenerateVirtualTopology(
    const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& realAdjacencyList,
    double h, double beta, uint32_t realDroneCount,
    const std::map<uint32_t, double>& wa, const std::map<uint32_t, double>& ws
) {
    std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> virtualAdjacencyList;

    // Step 1: Compute R(dr_i) for all drones
    std::map<uint32_t, double> RValues;
    for (const auto& [droneId, _] : realAdjacencyList) {
        RValues[droneId] = CalculateImportanceMetric(realAdjacencyList, wa, ws, droneId);
    }

    // Step 2: Create edge list with weights w_eij = (R(dr_i) + R(dr_j)) / 2
    std::vector<std::tuple<uint32_t, uint32_t, double>> edges;
    for (const auto& [i, neighbors] : realAdjacencyList) {
        for (const auto& [j, distance] : neighbors) {
            if (i < j) { // Avoid duplicate edges
                double weight = (RValues[i] + RValues[j]) / 2.0;
                edges.emplace_back(i, j, weight);
            }
        }
    }

    // Step 3: Kruskal's algorithm to compute MST
    std::sort(edges.begin(), edges.end(),
              [](const auto& a, const auto& b) { return std::get<2>(a) < std::get<2>(b); });

    DisjointSet ds;
    for (uint32_t i = 0; i < realDroneCount; ++i) {
        ds.make_set(i);
    }

    // Initialize virtualAdjacencyList for all drones
    for (uint32_t i = 0; i < realDroneCount; ++i) {
        virtualAdjacencyList[i] = {};
    }

    size_t edgesAdded = 0;
    for (const auto& [i, j, weight] : edges) {
        if (ds.find(i) != ds.find(j)) {
            // Find original distance from realAdjacencyList
            double distance = 100.0; // Default if not found
            for (const auto& [neighborId, dist] : realAdjacencyList.at(i)) {
                if (neighborId == j) {
                    distance = dist;
                    break;
                }
            }
            // Add edge to MST (bidirectional)
            virtualAdjacencyList[i].emplace_back(j, distance);
            virtualAdjacencyList[j].emplace_back(i, distance);
            ds.union_sets(i, j);
            edgesAdded++;
            if (edgesAdded == realDroneCount - 1) break; // MST complete
        }
    }

    // Step 4: Add honeypot drones for h > 0
    if (h > 0) {
        uint32_t totalDrones = static_cast<uint32_t>(realDroneCount / (1.0 - h));
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> dist(0.0, 1.0);

        for (uint32_t i = realDroneCount; i < totalDrones; ++i) {
            virtualAdjacencyList[i] = {};
            for (uint32_t j = 0; j < totalDrones; ++j) {
                if (j == i) continue;
                if (dist(gen) < beta) {
                    double distance = 100.0;
                    virtualAdjacencyList[i].emplace_back(j, distance);
                    virtualAdjacencyList[j].emplace_back(i, distance);
                }
            }
        }
    }

    return virtualAdjacencyList;
}
Vector PositionHoneypot(Ptr<Node> keyDrone, NodeContainer& uavNodes, double c_r) {
    Ptr<MobilityModel> keyMobility = keyDrone->GetObject<MobilityModel>();
    Vector keyPos = keyMobility->GetPosition();
    double maxSumDist = 0.0;
    Vector bestPos = keyPos;
    Rectangle bounds(-500.0, 500.0, -500.0, 500.0); // Define bounds explicitly
    for (double angle = 0; angle < 2 * M_PI; angle += 0.1) {
        for (double r = c_r / 10; r < c_r; r += c_r / 10) {
            Vector candidatePos(keyPos.x + r * cos(angle), keyPos.y + r * sin(angle), keyPos.z);
            // Check if candidatePos is within bounds
            if (!bounds.IsInside(candidatePos)) {
                continue; // Skip positions outside bounds
            }
            double sumDist = 0.0;
            bool valid = true;
            for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
                if (WithinCommunicationRange(keyDrone, uavNodes.Get(i), c_r)) {
                    double dist = CalculateDistance(candidatePos, uavNodes.Get(i)->GetObject<MobilityModel>()->GetPosition());
                    if (dist >= c_r) {
                        valid = false;
                        break;
                    }
                    sumDist += dist;
                }
            }
            if (valid && sumDist > maxSumDist) {
                maxSumDist = sumDist;
                bestPos = candidatePos;
            }
        }
    }
    // Log the selected position for debugging
    NS_LOG_INFO("Honeypot position for key drone at (" << keyPos.x << ", " << keyPos.y << ", " << keyPos.z
                << "): (" << bestPos.x << ", " << bestPos.y << ", " << bestPos.z << ")");
    return bestPos;
}
void ReassignEdges(std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& virtualAdjacencyList,
                   uint32_t keyDroneId, uint32_t honeypotId) {
    for (auto& neighbor : virtualAdjacencyList[keyDroneId]) {
        virtualAdjacencyList[honeypotId].push_back(neighbor);
        virtualAdjacencyList[neighbor.first].emplace_back(honeypotId, neighbor.second);
    }
    virtualAdjacencyList[keyDroneId].clear();
    virtualAdjacencyList[keyDroneId].emplace_back(honeypotId, 100.0);
    virtualAdjacencyList[honeypotId].emplace_back(keyDroneId, 100.0);
}
std::vector<std::pair<uint32_t, uint32_t>> SelectKeyDronesAndHoneypots(
    const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& adjacencyList,
    const std::map<uint32_t, double>& wa, const std::map<uint32_t, double>& ws,
    double h, double beta, uint32_t realDroneCount) {
    std::vector<std::pair<uint32_t, uint32_t>> keyHoneypotPairs;
    uint32_t totalDrones = static_cast<uint32_t>(realDroneCount / (1.0 - h));
    uint32_t honeypotCount = totalDrones - realDroneCount;
    uint32_t honeypotId = realDroneCount;
    std::vector<uint32_t> seq_a = HRA(adjacencyList, wa, ws); // Attacker sequence
    for (uint32_t i = 0; i < seq_a.size() && keyHoneypotPairs.size() < honeypotCount; ++i) {
        uint32_t droneId = seq_a[i];
        double R = CalculateImportanceMetric(adjacencyList, wa, ws, droneId);
        if (R > beta) {
            keyHoneypotPairs.emplace_back(droneId, honeypotId++);
        }
    }
    if (keyHoneypotPairs.size() < honeypotCount) {
        for (uint32_t i = 0; i < seq_a.size() && keyHoneypotPairs.size() < honeypotCount; ++i) {
            uint32_t droneId = seq_a[i];
            if (std::find_if(keyHoneypotPairs.begin(), keyHoneypotPairs.end(),
                             [droneId](const auto& p) { return p.first == droneId; }) == keyHoneypotPairs.end()) {
                keyHoneypotPairs.emplace_back(droneId, honeypotId++);
            }
        }
    }
    return keyHoneypotPairs;
}
std::map<uint32_t, double> ComputeIdri(
    const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& virtualAdjacencyList,
    const std::map<uint32_t, double>& wa,
    const std::map<uint32_t, double>& ws
) {
    std::map<uint32_t, double> virtualWa = wa;
    std::map<uint32_t, double> virtualWs = ws;
    uint32_t realDroneCount = wa.size();
    uint32_t totalDrones = virtualAdjacencyList.size();
    ExtendWeightsForHoneypots(virtualWa, virtualWs, realDroneCount, totalDrones);

    std::map<uint32_t, double> virtualRValues;
    for (const auto& [droneId, _] : virtualAdjacencyList) {
        virtualRValues[droneId] = CalculateImportanceMetric(virtualAdjacencyList, virtualWa, virtualWs, droneId);
    }

    std::vector<std::pair<uint32_t, double>> sortedVirtualDrones(virtualRValues.begin(), virtualRValues.end());
    std::sort(sortedVirtualDrones.begin(), sortedVirtualDrones.end(),
              [](const std::pair<uint32_t, double>& a, const std::pair<uint32_t, double>& b) {
                  return a.second > b.second;
              });

    std::map<uint32_t, uint32_t> ranks;
    for (size_t i = 0; i < sortedVirtualDrones.size(); ++i) {
        ranks[sortedVirtualDrones[i].first] = i + 1;
    }

    uint32_t maxRank = sortedVirtualDrones.size();
    std::map<uint32_t, double> IdriValues;
    for (const auto& [droneId, rank] : ranks) {
        IdriValues[droneId] = static_cast<double>(maxRank - rank) / maxRank;
    }

    return IdriValues;
}
void AnalyzeVirtualTopologyImpact(
    const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& realAdjacencyList,
    const std::map<uint32_t, double>& wa, const std::map<uint32_t, double>& ws,
    const std::vector<std::vector<uint32_t>>& groups, uint32_t realDroneCount) {
    std::vector<double> hValues = {0.0, 0.1, 0.2, 0.3};
    double beta = 0.2;
    std::ofstream IdriLogFile("idri_results.csv");
    IdriLogFile << "h,RealAvgIdri,HoneypotAvgIdri\n";
    for (double h : hValues) {
        auto virtualAdjacencyList = GenerateVirtualTopology(realAdjacencyList, h, beta, realDroneCount, wa, ws);
        auto IdriValues = ComputeIdri(virtualAdjacencyList, wa, ws);
        double realSum = 0.0, honeypotSum = 0.0;
        size_t realCount = 0, honeypotCount = 0;
        for (const auto& [droneId, idri] : IdriValues) {
            if (droneId < realDroneCount) {
                realSum += idri;
                realCount++;
            } else {
                honeypotSum += idri;
                honeypotCount++;
            }
        }
        double realAvg = realCount > 0 ? realSum / realCount : 0.0;
        double honeypotAvg = honeypotCount > 0 ? honeypotSum / honeypotCount : 0.0;
        IdriLogFile << h << "," << realAvg << "," << honeypotAvg << "\n";
        NS_LOG_UNCOND("h=" << h << ": Real Avg I(dri)=" << realAvg << ", Honeypot Avg I(dri)=" << honeypotAvg);
    }
    IdriLogFile.close();
}
bool VirtualTxCallback(Ptr<Node> node, Ptr<Packet> packet, const Address& from, const Address& to, uint16_t protocol) {
    Ptr<Ipv4> ipv4 = node->GetObject<Ipv4>();
    Ipv4Header ipHeader;
    if (!packet->PeekHeader(ipHeader)) {
        NS_LOG_WARN("No IPv4 header found in packet");
        return false;
    }

    // Check if this node is the destination
    Ipv4Address destAddr = ipHeader.GetDestination();
    for (uint32_t i = 0; i < ipv4->GetNInterfaces(); ++i) {
        if (ipv4->GetAddress(i, 0).GetLocal() == destAddr) {
            return false; // Packet is for this node, let upper layers handle it
        }
    }

    // Get the IPv4 protocol instance
    Ptr<Ipv4L3Protocol> ipv4Protocol = node->GetObject<Ipv4L3Protocol>();
    if (!ipv4Protocol) {
        NS_LOG_WARN("No Ipv4L3Protocol found on node " << node->GetId());
        return false;
    }

    // Look up the route
    Socket::SocketErrno sockerr = Socket::ERROR_NOTERROR;
    Ptr<Ipv4Route> route = ipv4Protocol->GetRoutingProtocol()->RouteOutput(packet, ipHeader, nullptr, sockerr);
    if (!route || sockerr != Socket::ERROR_NOTERROR) {
        NS_LOG_WARN("No route found for destination " << destAddr << ", error: " << sockerr);
        return false;
    }

    // Send the packet
    Ipv4Address srcAddr = ipv4->GetAddress(1, 0).GetLocal(); // Assuming interface 1 is primary
    ipv4Protocol->Send(packet, srcAddr, destAddr, static_cast<uint8_t>(protocol), route);
    return true;
}
class SimpleSdnController : public ns3::OFSwitch13Controller {
public:
    static TypeId GetTypeId(void) {
        static TypeId tid = TypeId("SimpleSdnController")
            .SetParent<OFSwitch13Controller>()
            .SetGroupName("OFSwitch13");
        return tid;
    }

    SimpleSdnController() {}

    void Setup(NodeContainer& nodes, Ipv4InterfaceContainer& interfaces) {
        m_uavNodes = &nodes;
        m_uavInterfaces = &interfaces;
    }

    void SetVirtualAdjacencyList(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& virtualAdjList) {
        m_virtualAdjacencyList = virtualAdjList;
    }

    void SetTrustedSrcIPs(const std::set<Ipv4Address>& trustedIPs) {
        m_trustedSrcIPs = trustedIPs;
    }

    bool IsMalicious(Ptr<Packet> packet) {
        Ipv4Header ipHeader;
        packet->PeekHeader(ipHeader);
        return m_trustedSrcIPs.find(ipHeader.GetSource()) == m_trustedSrcIPs.end();
    }

    void InstallRulesForSwitch(Ptr<const OFSwitch13Device> swtch) {
        uint64_t dpId = swtch->GetDpId();
        // Rule for low-TTL ICMP (malicious traceroute)
        std::ostringstream maliciousCmd;
        maliciousCmd << "flow-mod cmd=add,table=0,prio=700"
                    << " eth_type=0x0800,ip_proto=1,ip_ttl<=10"
                    << " apply:output=ctrl:128";
        DpctlExecute(dpId, maliciousCmd.str());
        // Rule for high-TTL ICMP (benign)
        std::ostringstream benignCmd;
        benignCmd << "flow-mod cmd=add,table=0,prio=600"
                  << " eth_type=0x0800,ip_proto=1,ip_ttl>10"
                  << " apply:output=local";
        DpctlExecute(dpId, benignCmd.str());
        // Add rules for virtual topology forwarding
        for (const auto& [droneId, neighbors] : m_virtualAdjacencyList) {
            Ipv4Address destIp = m_uavInterfaces->GetAddress(droneId);
            for (const auto& [neighborId, _] : neighbors) {
                std::ostringstream fwdCmd;
                fwdCmd << "flow-mod cmd=add,table=0,prio=100"
                       << " eth_type=0x0800,ip_dst=" << destIp
                       << " apply:output=" << (neighborId % m_uavNodes->GetN() + 1);
                DpctlExecute(dpId, fwdCmd.str());
            }
        }
    }

private:
    NodeContainer* m_uavNodes;
    Ipv4InterfaceContainer* m_uavInterfaces;
    std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> m_virtualAdjacencyList;
    std::set<Ipv4Address> m_trustedSrcIPs; // Store trusted IPs
};
class TracerouteApp : public Application {
public:
    TracerouteApp() : m_deviceId(0), m_targetIp(Ipv4Address()), m_maxTtl(10) {}
    void Setup(uint32_t deviceId, Ipv4Address targetIp, uint32_t maxTtl) {
        m_deviceId = deviceId;
        m_targetIp = targetIp;
        m_maxTtl = maxTtl;
    }
private:
    void StartApplication() override {
        Ptr<Node> node = NodeList::GetNode(m_deviceId);
        Ptr<Socket> socket = Socket::CreateSocket(node, Icmpv4Echo::GetTypeId());
        socket->Bind();
        for (uint8_t ttl = 1; ttl <= m_maxTtl; ++ttl) {
            socket->SetIpTtl(ttl);
            Ptr<Packet> packet = Create<Packet>();
            Icmpv4Echo echo;
            echo.SetSequenceNumber(ttl);
            echo.SetIdentifier(m_deviceId);
            packet->AddHeader(echo);
            socket->SendTo(packet, 0, InetSocketAddress(m_targetIp, 0));
            Simulator::Schedule(Seconds(0.1 * ttl), &TracerouteApp::SendPacket, this, socket, packet);
        }
    }
    void SendPacket(Ptr<Socket> socket, Ptr<Packet> packet) {
        socket->Send(packet);
    }
    uint32_t m_deviceId;
    Ipv4Address m_targetIp;
    uint32_t m_maxTtl;
};

double CalculateRssi(double distance) {
    double referenceDistance = 1.0; // Reference distance in meters
    double pathLossExponent = 2.0;  // Path loss exponent
    double referenceRssi = -30.0;   // RSSI at reference distance (dBm)
    return referenceRssi - 10.0 * pathLossExponent * std::log10(distance / referenceDistance);
}
int main(int argc, char *argv[]) {
    LogComponentEnable("UavSdnNetwork", LOG_LEVEL_ALL);

    CommandLine cmd;
    cmd.Parse(argc, argv);

    // Node creation
    NodeContainer uavNodes, controllerNodes, groundDeviceNodes;
    uavNodes.Create(40);                // 40 drones
    controllerNodes.Create(1);          // Single controller
    groundDeviceNodes.Create(1000);     // Ground devices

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
    YansWifiPhyHelper wifiPhy;
    YansWifiChannelHelper wifiChannel = YansWifiChannelHelper::Default();
    wifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    wifiChannel.AddPropagationLoss("ns3::FriisPropagationLossModel");
    wifiPhy.SetChannel(wifiChannel.Create());
    wifiPhy.Set("TxPowerStart", DoubleValue(20.0));
    wifiPhy.Set("TxPowerEnd", DoubleValue(20.0));

    WifiMacHelper wifiMac;
    wifiMac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(Ssid("UAV-Network")));
    NetDeviceContainer uavWifiDevices = wifi.Install(wifiPhy, wifiMac, uavNodes);
    wifiMac.SetType("ns3::StaWifiMac", "Ssid", SsidValue(Ssid("UAV-Network")), "ActiveProbing", BooleanValue(false));
    NetDeviceContainer groundWifiDevices = wifi.Install(wifiPhy, wifiMac, groundDeviceNodes);
    wifiMac.SetType("ns3::ApWifiMac");
    NetDeviceContainer controllerWifiDevices = wifi.Install(wifiPhy, wifiMac, controllerNodes);

    // Virtual devices for UAVs
    NetDeviceContainer uavVirtualDevices;
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<VirtualNetDevice> virtDev = CreateObject<VirtualNetDevice>();
        virtDev->SetAddress(Mac48Address::Allocate());
        virtDev->SetSendCallback(MakeBoundCallback(&VirtualTxCallback, uavNodes.Get(i)));
        uavNodes.Get(i)->AddDevice(virtDev);
        uavVirtualDevices.Add(virtDev);
    }

    // Internet Stack Installation
    Ipv4GlobalRoutingHelper globalRouting;
    InternetStackHelper internet;
    internet.SetRoutingHelper(globalRouting);
    internet.Install(uavNodes);
    internet.Install(controllerNodes);
    internet.Install(groundDeviceNodes);

    // IP Address Assignment
    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.0.0.0", "255.0.0.0");
    Ipv4InterfaceContainer uavInterfaces = ipv4.Assign(uavWifiDevices);
    Ipv4InterfaceContainer controllerInterfaces = ipv4.Assign(controllerWifiDevices);
    Ipv4InterfaceContainer groundInterfaces = ipv4.Assign(groundWifiDevices);

    std::map<Ipv4Address, uint32_t> ipToDroneId;
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        ipToDroneId[uavInterfaces.GetAddress(i)] = i;
        NS_LOG_INFO("UAV " << i << " has IP " << uavInterfaces.GetAddress(i));
    }
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        NS_LOG_INFO("Ground Device " << i << " has IP " << groundInterfaces.GetAddress(i));
    }

    // Set low TTL for traceroute simulation
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<Node> node = uavNodes.Get(i);
        Ptr<Socket> socket = Socket::CreateSocket(node, UdpSocketFactory::GetTypeId());
        int ttlValue = 1;
        socket->SetIpTtl(ttlValue);
    }

    // OpenFlow Setup
    GlobalValue::Bind("ChecksumEnabled", BooleanValue(true));
    Ptr<OFSwitch13InternalHelper> of13Helper = CreateObject<OFSwitch13InternalHelper>();
    Ptr<SimpleSdnController> controller = CreateObject<SimpleSdnController>();
    controller->Setup(uavNodes, uavInterfaces);
    of13Helper->InstallController(controllerNodes.Get(0), controller);

    std::vector<Ptr<OFSwitch13Device>> switchDevices;
    std::map<uint64_t, Ipv4Address> dpIdToIp;
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        NetDeviceContainer switchPorts;
        switchPorts.Add(uavVirtualDevices.Get(i));
        Ptr<OFSwitch13Device> switchDev = DynamicCast<OFSwitch13Device>(
            of13Helper->InstallSwitch(uavNodes.Get(i), switchPorts)
        );
        if (switchDev) {
            switchDevices.push_back(switchDev);
            uint64_t dpId = switchDev->GetDpId();
            Ipv4Address switchIp = uavNodes.Get(i)->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal();
            dpIdToIp[dpId] = switchIp;
            NS_LOG_INFO("Installed OpenFlow switch for UAV " << i << " with DPID " << dpId);
        } else {
            NS_LOG_ERROR("Failed to install OFSwitch13Device for UAV " << i);
        }
    }

    // Mobility Setup
    Rectangle bounds(-500.0, 500.0, -500.0, 500.0);
    MobilityHelper mobilityUAV;
    mobilityUAV.SetMobilityModel("ns3::RandomWalk2dMobilityModel",
                                 "Mode", StringValue("Time"),
                                 "Time", TimeValue(Seconds(1.0)),
                                 "Speed", StringValue("ns3::ConstantRandomVariable[Constant=5.0]"),
                                 "Bounds", RectangleValue(bounds));
    mobilityUAV.Install(uavNodes);
    AssignStrategicPositions(uavNodes, drones, bounds);

    // Log UAV positions
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Vector pos = uavNodes.Get(i)->GetObject<MobilityModel>()->GetPosition();
        NS_LOG_INFO("UAV " << i << " initial position: (" << pos.x << ", " << pos.y << ", " << pos.z << ")");
        if (!bounds.IsInside(pos)) {
            NS_LOG_ERROR("UAV " << i << " position (" << pos.x << ", " << pos.y << ") is outside bounds!");
        }
    }

    MobilityHelper mobilityStatic;
    mobilityStatic.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobilityStatic.Install(controllerNodes);
    mobilityStatic.Install(groundDeviceNodes);

    controllerNodes.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(0.0, 0.0, 0.0));
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        int x = (i % 10) * 50 - 225;
        int y = (i / 10) * 50 - 225;
        groundDeviceNodes.Get(i)->GetObject<MobilityModel>()->SetPosition(Vector(x, y, 0));
    }

    // Ground Device Applications
    std::unordered_map<uint32_t, std::vector<uint32_t>> droneToDeviceMap;
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        uint32_t assignedDrone = i % uavNodes.GetN();
        int deviceMultiplier = highLoadDrones.count(assignedDrone) ? 10 : 1;
        for (int j = 0; j < deviceMultiplier; ++j) {
            droneToDeviceMap[assignedDrone].push_back(i);
        }
    }
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        Ptr<ServiceRequestApp> serviceApp = CreateObject<ServiceRequestApp>();
        std::string serviceName = "Service" + std::to_string(i % 3);
        serviceApp->Setup(i, serviceName, drones, highLoadDrones, highRequestProbabilityDrones, uavNodes);
        serviceApp->SetServiceDuration(5);
        groundDeviceNodes.Get(i)->AddApplication(serviceApp);
        Ptr<UniformRandomVariable> randomStartTime = CreateObject<UniformRandomVariable>();
        double startTime = randomStartTime->GetValue(0.0, 20.0);
        serviceApp->SetStartTime(Seconds(startTime));
        serviceApp->SetStopTime(Seconds(20.0));
    }

    // Enable promiscuous mode for UAVs
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<NetDevice> dev = uavNodes.Get(i)->GetDevice(0);
        Ptr<WifiNetDevice> wifiDev = DynamicCast<WifiNetDevice>(dev);
        if (wifiDev) {
            wifiDev->GetMac()->SetPromisc();
        }
    }

    // Adjacency List and Weights
    double communicationRange = 800.0;
    UpdateAdjacencyList(adjacencyList, uavNodes, communicationRange, removedDrones);

    std::map<uint32_t, double> serviceImportanceScore, wa, ws;
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        double importanceScore = 0.0;
        for (const auto& service : drones[i].GetServices()) {
            importanceScore += (service == "Service0") ? 2.0 : 1.0;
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
    for (uint32_t droneId : keyDrones) NS_LOG_INFO("  Drone " << droneId);

    // Virtual Topology Analysis
    std::map<uint32_t, double> RValues;
    for (const auto& [droneId, _] : adjacencyList) {
        RValues[droneId] = CalculateImportanceMetric(adjacencyList, wa, ws, droneId);
    }
    std::vector<std::pair<uint32_t, double>> sortedDrones(RValues.begin(), RValues.end());
    std::sort(sortedDrones.begin(), sortedDrones.end(),
              [](const std::pair<uint32_t, double>& a, const std::pair<uint32_t, double>& b) {
                  return a.second > b.second;
              });

    std::vector<std::vector<uint32_t>> groups(10);
    size_t dronesPerGroup = sortedDrones.size() / 10;
    for (size_t i = 0; i < sortedDrones.size(); ++i) {
        size_t groupIndex = i / dronesPerGroup;
        if (groupIndex < 10) {
            groups[groupIndex].push_back(sortedDrones[i].first);
        }
    }

    AnalyzeVirtualTopologyImpact(adjacencyList, wa, ws, groups, uavNodes.GetN());

    // Original Attack Strategies
    double R_G = CalculateCommunicationConnectivity(adjacencyList, wa, ws);
    NS_LOG_UNCOND("Initial Communication Connectivity (R(G)): " << R_G);
    auto tempAdjacencyList = adjacencyList;
    for (uint32_t droneId : keyDrones) SeverDroneConnections(tempAdjacencyList, droneId);
    double R_G_minus_keyDrones = CalculateCommunicationConnectivity(tempAdjacencyList, wa, ws);
    NS_LOG_UNCOND("Communication Connectivity After Removing Key Drones: " << R_G_minus_keyDrones);
    double Rg = (R_G - R_G_minus_keyDrones) / R_G;
    NS_LOG_UNCOND("Generalized Connectivity Decrement (Rg): " << Rg);

    // Honeypot Setup and Attack Simulation
double maxSimulationTime = 20.0;
std::vector<double> hValues = {0.0, 0.1, 0.2, 0.3};
std::vector<std::string> attackStrategies = {"HBA", "HRA"};
std::vector<double> alphaValues = {0.1, 0.2, 0.3};
std::vector<double> attackTimes = {16.0, 18.0, 20.0};
std::map<std::string, std::vector<double>> clResults, rgResults;
uint32_t realDroneCount = uavNodes.GetN();
NodeContainer allUavNodes = uavNodes;
std::vector<Drone> allDrones = drones;
std::vector<NodeContainer> honeypotNodesList;
std::vector<Ipv4InterfaceContainer> honeypotInterfacesList;

for (double h : hValues) {
    uint32_t totalDrones = static_cast<uint32_t>(realDroneCount / (1.0 - h));
    uint32_t honeypotCount = totalDrones - realDroneCount;
    if (h > 0.0) {
        NodeContainer honeypotNodes;
        honeypotNodes.Create(honeypotCount);
        mobilityUAV.Install(honeypotNodes);
        allUavNodes.Add(honeypotNodes);
        internet.Install(honeypotNodes);
        NetDeviceContainer honeypotWifiDevices = wifi.Install(wifiPhy, wifiMac, honeypotNodes);
        Ipv4InterfaceContainer honeypotInterfaces = ipv4.Assign(honeypotWifiDevices);
        NetDeviceContainer honeypotVirtualDevices;
        for (uint32_t i = 0; i < honeypotNodes.GetN(); ++i) {
            Ptr<VirtualNetDevice> virtDev = CreateObject<VirtualNetDevice>();
            virtDev->SetAddress(Mac48Address::Allocate());
            virtDev->SetSendCallback(MakeBoundCallback(&VirtualTxCallback, honeypotNodes.Get(i)));
            honeypotNodes.Get(i)->AddDevice(virtDev);
            honeypotVirtualDevices.Add(virtDev);
        }
        for (uint32_t i = 0; i < honeypotNodes.GetN(); ++i) {
            NetDeviceContainer switchPorts;
            switchPorts.Add(honeypotVirtualDevices.Get(i));
            Ptr<OFSwitch13Device> switchDev = DynamicCast<OFSwitch13Device>(
                of13Helper->InstallSwitch(honeypotNodes.Get(i), switchPorts)
            );
            if (switchDev) {
                switchDevices.push_back(switchDev);
                uint64_t dpId = switchDev->GetDpId();
                Ipv4Address switchIp = honeypotInterfaces.GetAddress(i);
                dpIdToIp[dpId] = switchIp;
                NS_LOG_INFO("Installed OpenFlow switch for Honeypot " << i << " with DPID " << dpId);
            }
        }
        for (uint32_t i = 0; i < honeypotCount; ++i) {
            allDrones.emplace_back(realDroneCount + i, std::vector<std::string>{});
        }
        auto virtualAdjacencyList = GenerateVirtualTopology(adjacencyList, h, 0.2, realDroneCount, wa, ws);
        for (const auto& [keyDroneId, honeypotId] : SelectKeyDronesAndHoneypots(adjacencyList, wa, ws, h, 0.2, realDroneCount)) {
            Ptr<Node> keyDrone = uavNodes.Get(keyDroneId);
            Vector honeypotPos = PositionHoneypot(keyDrone, allUavNodes, 600.0);
            honeypotNodes.Get(honeypotId - realDroneCount)->GetObject<MobilityModel>()->SetPosition(honeypotPos);
        }
        honeypotNodesList.push_back(honeypotNodes);
        honeypotInterfacesList.push_back(honeypotInterfaces);
    }
}

of13Helper->CreateOpenFlowChannels();
NS_LOG_INFO("Created OpenFlow channels for " << switchDevices.size() << " switches.");

for (auto& swtch : switchDevices) {
    Simulator::Schedule(Seconds(1.0), &SimpleSdnController::InstallRulesForSwitch, controller, swtch);
}

// Set trusted IPs
std::set<Ipv4Address> trustedIPs = {controllerInterfaces.GetAddress(0)};
for (const auto& honeypotInterfaces : honeypotInterfacesList) {
    for (uint32_t i = 0; i < honeypotInterfaces.GetN(); ++i) {
        trustedIPs.insert(honeypotInterfaces.GetAddress(i));
        NS_LOG_INFO("Added trusted IP for honeypot: " << honeypotInterfaces.GetAddress(i));
    }
}
controller->SetTrustedSrcIPs(trustedIPs);

// Attack Simulation
auto initialVirtualAdjacencyList = GenerateVirtualTopology(adjacencyList, 0.0, 0.2, realDroneCount, wa, ws);
controller->SetVirtualAdjacencyList(initialVirtualAdjacencyList);

for (size_t i = 0; i < alphaValues.size(); ++i) {
    double alpha = alphaValues[i];
    double attackTime = attackTimes[i];
    Simulator::Schedule(Seconds(attackTime), [&, alpha, attackTime, i]() mutable {
        for (double h : hValues) {
            uint32_t totalDrones = static_cast<uint32_t>(realDroneCount / (1.0 - h));
            auto virtualAdjacencyList = GenerateVirtualTopology(adjacencyList, h, 0.2, realDroneCount, wa, ws);
            std::map<uint32_t, double> virtualWa = wa;
            std::map<uint32_t, double> virtualWs = ws;
            ExtendWeightsForHoneypots(virtualWa, virtualWs, realDroneCount, totalDrones);
            NS_LOG_INFO("Extended weights for h=" << h << ": total drones=" << totalDrones);
            controller->SetVirtualAdjacencyList(virtualAdjacencyList);
            NS_LOG_INFO("Virtual topology for h=" << h << " has " << virtualAdjacencyList.size() << " nodes.");
            for (const auto& strategy : attackStrategies) {
                std::vector<uint32_t> selectedDrones;
                if (strategy == "HBA") {
                    HighBetweennessAdaptiveSelection(virtualAdjacencyList, alpha, selectedDrones, allUavNodes);
                } else if (strategy == "HRA") {
                    selectedDrones = HRA(virtualAdjacencyList, virtualWa, virtualWs);
                    uint32_t numDronesToRemove = static_cast<uint32_t>(alpha * totalDrones);
                    if (numDronesToRemove > selectedDrones.size()) numDronesToRemove = selectedDrones.size();
                    selectedDrones.resize(numDronesToRemove);
                }
                uint32_t honeypotHits = 0;
                for (uint32_t droneId : selectedDrones) {
                    if (droneId >= realDroneCount) {
                        honeypotHits++;
                    } else {
                        RemoveDrone(droneId, allUavNodes, virtualAdjacencyList);
                    }
                }
                double successRate = selectedDrones.empty() ? 0.0 : static_cast<double>(honeypotHits) / selectedDrones.size();
                NS_LOG_UNCOND("Attack Success Rate (Honeypot Hits) for " << strategy << ", h=" << h << ": " << successRate);
                double cl = CalculateConnectivityLoss(calculateTotalRequests());
                double rg = CalculateGeneralizedConnectivityDecrement(virtualAdjacencyList, virtualWa, virtualWs, selectedDrones);
                clResults[strategy + "_h" + std::to_string(h)].push_back(cl);
                rgResults[strategy + "_h" + std::to_string(h)].push_back(rg);
                NS_LOG_UNCOND(strategy << " Strategy, h=" << h << ", alpha=" << alpha << ": CL=" << cl << ", Rg=" << rg);
            }
        }
    });
}

    // Flow Monitor and Animation
    FlowMonitorHelper flowHelper;
    Ptr<FlowMonitor> monitor = flowHelper.InstallAll();

    AnimationInterface anim("dsdnuavnew.xml");
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        anim.UpdateNodeColor(uavNodes.Get(i), 0, 0, 255);
        anim.UpdateNodeDescription(uavNodes.Get(i), "UAV");
    }
    for (const auto& honeypotNodes : honeypotNodesList) {
        for (uint32_t i = 0; i < honeypotNodes.GetN(); ++i) {
            anim.UpdateNodeColor(honeypotNodes.Get(i), 0, 255, 0);
            anim.UpdateNodeDescription(honeypotNodes.Get(i), "Honeypot");
        }
    }
    anim.UpdateNodeColor(controllerNodes.Get(0), 255, 0, 0);
    anim.UpdateNodeDescription(controllerNodes.Get(0), "Controller");

    Simulator::Stop(Seconds(maxSimulationTime));
    Simulator::Run();

    // Flow Monitor Results
    monitor->SerializeToXmlFile("flow-monitor-results.xml", true, true);
    Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier());
    if (classifier) {
        std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats();
        for (const auto& flow : stats) {
            if (flow.second.txPackets == 0 || flow.second.rxPackets == 0) continue;
            NS_LOG_UNCOND("Flow ID: " << flow.first);
            double throughput = flow.second.rxBytes * 8.0 /
                                (flow.second.timeLastRxPacket.GetSeconds() - flow.second.timeFirstTxPacket.GetSeconds()) / 1000;
            NS_LOG_UNCOND("  Throughput (Kbps): " << throughput);
            double meanDelay = flow.second.delaySum.GetMilliSeconds() / flow.second.rxPackets;
            NS_LOG_UNCOND("  Mean Packet Delay (ms): " << meanDelay);
            double jitter = flow.second.jitterSum.GetMilliSeconds() / flow.second.rxPackets;
            NS_LOG_UNCOND("  Jitter (ms): " << jitter);
        }
    }

    // Write CL Results
    std::ofstream clLogFile("cl_results3.csv");
    clLogFile << "Strategy,h";
    for (double alpha : alphaValues) clLogFile << "," << alpha;
    clLogFile << "\n";
    for (const auto& strategy : attackStrategies) {
        for (double h : hValues) {
            std::string key = strategy + "_h" + std::to_string(h);
            clLogFile << strategy << "," << h;
            if (clResults.count(key)) {
                for (double clValue : clResults[key]) {
                    clLogFile << "," << std::fixed << std::setprecision(6) << clValue;
                }
            } else {
                for (uint32_t i = 0; i < alphaValues.size(); ++i) clLogFile << ",";
            }
            clLogFile << "\n";
        }
    }
    clLogFile.close();
    NS_LOG_UNCOND("CL results written to cl_results3.csv.");

    Simulator::Destroy();
    return 0;
}

 


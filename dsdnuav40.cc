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
#include <armadillo>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <ns3/log.h>
#include <ns3/ipv4-address.h>
#include <ns3/ipv4-interface-container.h>
#include <ns3/node-container.h>
#include <ns3/node.h>
#include <ns3/ptr.h>
#include <ns3/string.h>
#include <map>
#include <vector>
#include <functional>
#include "ns3/v4traceroute-helper.h"
#include <ns3/ipv4-address.h>
#include "/home/rocky/ns-allinone-3.40/ns-3.40/src/internet-apps/model/v4traceroute.h"
#include <ns3/ptr.h>
#include <ns3/icmpv4.h>
using namespace ns3;


uint32_t numDronesRemoved = 0;
NS_LOG_COMPONENT_DEFINE("UavSdnNetwork");


bool WithinCommunicationRange(Ptr<Node> nodeA, Ptr<Node> nodeB, double range = 700.0);
std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> probingAdjacencyList;
std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> flowAdjacencyList;
 std::unordered_map<uint32_t, std::vector<uint32_t>> droneToDeviceMap;
NodeContainer groundDeviceNodes;
double Ctotal = 0.0; 
uint32_t T = 20;
std::map<uint32_t, std::map<uint32_t, std::vector<bool>>> serviceRequests; 
std::map<uint32_t, std::map<uint32_t, std::vector<bool>>> serviceFailures; 
std::map<uint32_t, std::map<uint32_t, std::map<std::string, std::string>>> droneServiceAssignments;
std::set<uint32_t> removedDrones;
std::vector<uint32_t> GetAttackedDrones(double alpha);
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
    std::vector<uint32_t> path; // Stores the resulting path
    std::map<uint32_t, bool> visited; // Tracks visited drones
    std::map<uint32_t, uint32_t> parent; // Tracks parent of each drone for path reconstruction
    
    if (flowAdjacencyList.empty() || 
        flowAdjacencyList.find(srcDroneId) == flowAdjacencyList.end() ||
        flowAdjacencyList.find(dstDroneId) == flowAdjacencyList.end()) {
        NS_LOG_WARN("Source or destination drone not found in adjacency list.");
        return path; 
    }
    for (const auto& drone : drones) {
        visited[drone.GetId()] = false;
        parent[drone.GetId()] = std::numeric_limits<uint32_t>::max(); // Initialize with invalid parent
    }
    std::queue<uint32_t> queue;
    queue.push(srcDroneId);
    visited[srcDroneId] = true;
    while (!queue.empty()) {
        uint32_t current = queue.front();
        queue.pop();
        if (current == dstDroneId) {
            uint32_t temp = dstDroneId;
            while (temp != srcDroneId) {
                path.insert(path.begin(), temp); // Insert at the beginning to reverse the path
                temp = parent[temp];
            }
            path.insert(path.begin(), srcDroneId); // Add the source drone to the path
            return path;
        }
        auto it = flowAdjacencyList.find(current);
        if (it == flowAdjacencyList.end()) {
            NS_LOG_WARN("Drone " << current << " has no neighbors in the adjacency list.");
            continue; 
        }
        for (const auto& neighbor : it->second) {
            uint32_t neighborId = neighbor.first;

            // Skip if neighbor is already visited or marked as removed
            if (!visited[neighborId] && removedDrones.find(neighborId) == removedDrones.end()) {
                parent[neighborId] = current; // Set parent for path reconstruction
                queue.push(neighborId); // Add to queue for further exploration
                visited[neighborId] = true; // Mark as visited
            }
        }
    }
    NS_LOG_WARN("No multi-hop path found from Drone " << srcDroneId << " to Drone " << dstDroneId);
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
    double x = distribX(gen);
    double y = distribY(gen);
    double z = distribZ(gen);
    return Vector(x, y, z);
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
double CalculateDistance(const Ptr<MobilityModel>& model1, const Ptr<MobilityModel>& model2) {
    if (!model1 || !model2) return 0.0;
    Vector pos1 = model1->GetPosition();
    Vector pos2 = model2->GetPosition();
    return std::sqrt(std::pow(pos2.x - pos1.x, 2) + std::pow(pos2.y - pos1.y, 2) + std::pow(pos2.z - pos1.z, 2));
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
bool WithinCommunicationRange(Ptr<Node> nodeA, Ptr<Node> nodeB, double range) {
    Ptr<MobilityModel> mobilityA = nodeA->GetObject<MobilityModel>();
    Ptr<MobilityModel> mobilityB = nodeB->GetObject<MobilityModel>();
    if (mobilityA && mobilityB) {
        double distance = CalculateDistance(mobilityA, mobilityB);
        return distance <= range;
    }
    return false;
}
void RemoveDrone(uint32_t droneId, NodeContainer& uavNodes, 
                 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList,
                 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& flowAdjacencyList) {
    removedDrones.insert(droneId);
    if (probingAdjacencyList.empty() || flowAdjacencyList.empty()) {
        NS_LOG_WARN("Adjacency list is empty. No drones to remove.");
        return;
    }
    if (probingAdjacencyList.find(droneId) == probingAdjacencyList.end() || 
        flowAdjacencyList.find(droneId) == flowAdjacencyList.end()) {
        NS_LOG_WARN("Drone " << droneId << " not found in the adjacency list.");
        return;
    }

    // Remove drone from probingAdjacencyList
    probingAdjacencyList.erase(droneId);
    for (auto& entry : probingAdjacencyList) {
        entry.second.erase(std::remove_if(entry.second.begin(), entry.second.end(),
                                         [droneId](const std::pair<uint32_t, double>& p) { 
                                             return p.first == droneId; 
                                         }),
                           entry.second.end());
    }

    // Remove drone from flowAdjacencyList
    flowAdjacencyList.erase(droneId);
    for (auto& entry : flowAdjacencyList) {
        entry.second.erase(std::remove_if(entry.second.begin(), entry.second.end(),
                                         [droneId](const std::pair<uint32_t, double>& p) { 
                                             return p.first == droneId; 
                                         }),
                           entry.second.end());
    }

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

std::map<uint32_t, int> ComputeDegree(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList) {
    std::map<uint32_t, int> degrees;
    for (const auto& entry : probingAdjacencyList) {
        degrees[entry.first] = entry.second.size();    
    }
    return degrees;
}
void HighDegreeAdaptiveSelection(double alpha, NodeContainer& uavNodes, 
                                 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList,
                                 std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& flowAdjacencyList) {
    int numDronesToRemove = std::ceil(alpha * probingAdjacencyList.size());
    std::vector<uint32_t> selectedDrones;

    for (int i = 0; i < numDronesToRemove; ++i) {
        if (probingAdjacencyList.empty()) break;

        // Compute degrees
        std::map<uint32_t, int> degrees;
        for (const auto& [node, neighbors] : probingAdjacencyList) {
            degrees[node] = neighbors.size();
        }

        // Find drone with highest degree
        auto maxIt = std::max_element(degrees.begin(), degrees.end(),
            [](const auto& a, const auto& b) { return a.second < b.second; });

        uint32_t targetDrone = maxIt->first;
        selectedDrones.push_back(targetDrone);

        // Remove the drone and its edges
        RemoveDrone(targetDrone, uavNodes, probingAdjacencyList, flowAdjacencyList);
    }

    NS_LOG_UNCOND("HDA removed drones: ");
    for (auto drone : selectedDrones) NS_LOG_UNCOND(drone);
}
double CalculateBetweenness(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList, uint32_t droneId) {
    std::map<uint32_t, std::vector<uint32_t>> predecessors;
    std::map<uint32_t, double> sigma;
    std::map<uint32_t, double> dist;
    std::map<uint32_t, double> delta;

    for (const auto& sourcePair : probingAdjacencyList) {
        uint32_t source = sourcePair.first;
        for (const auto& nodePair : probingAdjacencyList) {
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

            if (probingAdjacencyList.find(v) == probingAdjacencyList.end()) continue; 

            for (const auto& neighbor : probingAdjacencyList.at(v)) {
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
void HighBetweennessAdaptiveSelection(double alpha, NodeContainer& uavNodes, 
                                      std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList,
                                      std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& flowAdjacencyList) {
    int numDronesToRemove = std::ceil(alpha * probingAdjacencyList.size());
    std::vector<uint32_t> selectedDrones;

    for (int i = 0; i < numDronesToRemove; ++i) {
        if (probingAdjacencyList.empty()) break;

        // Compute betweenness centrality
        std::map<uint32_t, double> betweennessValues;
        for (const auto& [node, _] : probingAdjacencyList) {
            betweennessValues[node] = CalculateBetweenness(probingAdjacencyList, node);
        }

        // Find drone with highest betweenness
        auto maxIt = std::max_element(betweennessValues.begin(), betweennessValues.end(),
            [](const auto& a, const auto& b) { return a.second < b.second; });

        uint32_t targetDrone = maxIt->first;
        selectedDrones.push_back(targetDrone);

        // Remove the drone and its edges
        RemoveDrone(targetDrone, uavNodes, probingAdjacencyList, flowAdjacencyList);
    }

    NS_LOG_UNCOND("HBA removed drones: ");
    for (auto drone : selectedDrones) NS_LOG_UNCOND(drone);
}
double CalculateCloseness(const std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList, uint32_t startNodeId) {
    int numNodes = probingAdjacencyList.size();
    if (probingAdjacencyList.find(startNodeId) == probingAdjacencyList.end() || numNodes <= 1) {
        return 0.0; 
    }
    std::map<uint32_t, double> distances;
    std::queue<uint32_t> q;
    std::set<uint32_t> visited;
    for (const auto& node : probingAdjacencyList) {
        distances[node.first] = std::numeric_limits<double>::infinity();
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
void HighClosenessAdaptiveSelection(double alpha, NodeContainer& uavNodes, 
                                    std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& probingAdjacencyList,
                                    std::map<uint32_t, std::vector<std::pair<uint32_t, double>>>& flowAdjacencyList) {
    int numDronesToRemove = std::ceil(alpha * probingAdjacencyList.size());
    std::vector<uint32_t> selectedDrones;

    for (int i = 0; i < numDronesToRemove; ++i) {
        if (probingAdjacencyList.empty()) break;

        // Compute closeness centrality
        std::map<uint32_t, double> closenessValues;
        for (const auto& [node, _] : probingAdjacencyList) {
            closenessValues[node] = CalculateCloseness(probingAdjacencyList, node);
        }

        // Find drone with highest closeness
        auto maxIt = std::max_element(closenessValues.begin(), closenessValues.end(),
            [](const auto& a, const auto& b) { return a.second < b.second; });

        uint32_t targetDrone = maxIt->first;
        selectedDrones.push_back(targetDrone);

        // Remove the drone and its edges
        RemoveDrone(targetDrone, uavNodes, probingAdjacencyList, flowAdjacencyList);
    }

    NS_LOG_UNCOND("HCA removed drones: ");
    for (auto drone : selectedDrones) NS_LOG_UNCOND(drone);
}

  void ApplySecurityPolicies(Ptr<OFSwitch13InternalHelper> of13Helper, uint32_t nodeId, std::string action) {
    NS_LOG_UNCOND("Applying security policies for node " << nodeId << " with action: " << action);
    if (action == "block") {
        NS_LOG_UNCOND("Blocking traffic for node " << nodeId);
    } else if (action == "allow") {
        NS_LOG_UNCOND("Allowing traffic for node " << nodeId);
    }
}
void SeverDroneConnections(uint32_t droneId) {
    if (removedDrones.find(droneId) != removedDrones.end()) {
        NS_LOG_INFO("Drone " << droneId << " already removed.");
        return;
    }

    // Remove the drone from probingAdjacencyList
    probingAdjacencyList.erase(droneId);
    for (auto& [node, neighbors] : probingAdjacencyList) {
        neighbors.erase(std::remove_if(neighbors.begin(), neighbors.end(),
                                       [droneId](const std::pair<uint32_t, double>& neighbor) {
                                           return neighbor.first == droneId;
                                       }),
                        neighbors.end());
    }

    // Remove the drone from flowAdjacencyList
    flowAdjacencyList.erase(droneId);
    for (auto& [node, neighbors] : flowAdjacencyList) {
        neighbors.erase(std::remove_if(neighbors.begin(), neighbors.end(),
                                       [droneId](const std::pair<uint32_t, double>& neighbor) {
                                           return neighbor.first == droneId;
                                       }),
                        neighbors.end());
    }

    removedDrones.insert(droneId); // Mark the drone as removed
    NS_LOG_INFO("Severed all connections for Drone " << droneId << " in both adjacency lists.");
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
void GenerateFlowRules(Ptr<OFSwitch13Helper> of13Helper,
                       const std::map<uint32_t, std::map<uint32_t, std::vector<uint32_t>>>& allPairsShortestPaths,
                       const Ipv4InterfaceContainer& uavInterfaces,
                       const Ipv4InterfaceContainer& groundDeviceInterfaces,
                       const NodeContainer& uavNodes,
                       const NodeContainer& groundDeviceNodes,
                       const std::unordered_map<uint32_t, std::vector<uint32_t>>& droneToDeviceMap) {
   
    // Flow rules for ground-to-ground communication (always via UAVs)
    for (uint32_t srcDeviceId = 0; srcDeviceId < groundDeviceNodes.GetN(); ++srcDeviceId) {
        // Determine the UAV associated with the source ground device
        uint32_t srcUavId = std::numeric_limits<uint32_t>::max();
        for (const auto& pair : droneToDeviceMap) {
            if (std::find(pair.second.begin(), pair.second.end(), srcDeviceId) != pair.second.end()) {
                srcUavId = pair.first;
                break;
            }
        }
        if (srcUavId == std::numeric_limits<uint32_t>::max()) {
            NS_LOG_WARN("No associated UAV found for ground device " << srcDeviceId);
            continue;
        }

        for (uint32_t dstDeviceId = 0; dstDeviceId < groundDeviceNodes.GetN(); ++dstDeviceId) {
            if (srcDeviceId == dstDeviceId) continue; // Skip self

            // Determine the UAV associated with the destination ground device
            uint32_t dstUavId = std::numeric_limits<uint32_t>::max();
            for (const auto& pair : droneToDeviceMap) {
                if (std::find(pair.second.begin(), pair.second.end(), dstDeviceId) != pair.second.end()) {
                    dstUavId = pair.first;
                    break;
                }
            }
            if (dstUavId == std::numeric_limits<uint32_t>::max()) {
                NS_LOG_WARN("No associated UAV found for ground device " << dstDeviceId);
                continue;
            }

            Ipv4Address dstIp = groundDeviceInterfaces.GetAddress(dstDeviceId);
            // Even if source and destination are on the same UAV, route through the UAV explicitly
            // Step 1: Ground device to its associated UAV
            std::ostringstream cmd1;
            cmd1 << "dpctl add-flow -O OpenFlow13 table=0,priority=1000,ip,nw_src=" << groundDeviceInterfaces.GetAddress(srcDeviceId)
                 << ",nw_dst=" << dstIp << ",actions=output:" << srcUavId;
            int result1 = system(cmd1.str().c_str());
            if (result1 != 0) {
                NS_LOG_ERROR("Failed to execute dpctl command: " << cmd1.str());
            }

            if (srcUavId == dstUavId) {
                // Same UAV: UAV forwards to the destination ground device
                std::ostringstream cmd2;
                cmd2 << "dpctl add-flow -O OpenFlow13 table=0,priority=1000,ip,in_port=" << srcUavId
                     << ",nw_dst=" << dstIp << ",actions=output:" << dstDeviceId;
                int result2 = system(cmd2.str().c_str());
                if (result2 != 0) {
                    NS_LOG_ERROR("Failed to execute dpctl command: " << cmd2.str());
                }
            } else if (allPairsShortestPaths.count(srcUavId) && allPairsShortestPaths.at(srcUavId).count(dstUavId)) {
                // Different UAVs: Use shortest path between UAVs
                const std::vector<uint32_t>& path = allPairsShortestPaths.at(srcUavId).at(dstUavId);
                for (size_t i = 0; i < path.size() - 1; ++i) {
                    uint32_t currentUav = path[i];
                    uint32_t nextUav = path[i + 1];
                    std::ostringstream cmd;
                    if (nextUav == path.back()) {
                        // Last UAV forwards to the destination ground device
                        cmd << "dpctl add-flow -O OpenFlow13 table=0,priority=1000,ip,in_port=" << currentUav
                            << ",nw_dst=" << dstIp << ",actions=output:" << dstDeviceId;
                    } else {
                        // Intermediate UAV forwards to the next UAV
                        cmd << "dpctl add-flow -O OpenFlow13 table=0,priority=1000,ip,in_port=" << currentUav
                            << ",nw_dst=" << dstIp << ",actions=output:" << nextUav;
                    }
                    int result = system(cmd.str().c_str());
                    if (result != 0) {
                        NS_LOG_ERROR("Failed to execute dpctl command: " << cmd.str());
                    }
                }
            }
        }

        // Ground-to-UAV communication
        for (uint32_t dstUavId = 0; dstUavId < uavNodes.GetN(); ++dstUavId) {
            Ipv4Address dstUavIp = uavInterfaces.GetAddress(dstUavId);
            if (srcUavId == dstUavId) {
                // Direct communication to the associated UAV
                std::ostringstream cmd;
                cmd << "dpctl add-flow -O OpenFlow13 table=0,priority=1000,ip,nw_src=" << groundDeviceInterfaces.GetAddress(srcDeviceId)
                    << ",nw_dst=" << dstUavIp << ",actions=output:" << srcUavId;
                int result = system(cmd.str().c_str());
                if (result != 0) {
                    NS_LOG_ERROR("Failed to execute dpctl command: " << cmd.str());
                }
            } else if (allPairsShortestPaths.count(srcUavId) && allPairsShortestPaths.at(srcUavId).count(dstUavId)) {
                // Multi-hop through UAVs
                const std::vector<uint32_t>& path = allPairsShortestPaths.at(srcUavId).at(dstUavId);
                for (size_t i = 0; i < path.size() - 1; ++i) {
                    uint32_t currentUav = path[i];
                    uint32_t nextUav = path[i + 1];
                    std::ostringstream cmd;
                    cmd << "dpctl add-flow -O OpenFlow13 table=0,priority=1000,ip,in_port=" << currentUav
                        << ",nw_dst=" << dstUavIp << ",actions=output:" << nextUav;
                    int result = system(cmd.str().c_str());
                    if (result != 0) {
                        NS_LOG_ERROR("Failed to execute dpctl command: " << cmd.str());
                    }
                }
            }
        }
    }

    // UAV-to-ground communication
    for (uint32_t srcUavId = 0; srcUavId < uavNodes.GetN(); ++srcUavId) {
        for (uint32_t dstDeviceId = 0; dstDeviceId < groundDeviceNodes.GetN(); ++dstDeviceId) {
            uint32_t dstUavId = std::numeric_limits<uint32_t>::max();
            for (const auto& pair : droneToDeviceMap) {
                if (std::find(pair.second.begin(), pair.second.end(), dstDeviceId) != pair.second.end()) {
                    dstUavId = pair.first;
                    break;
                }
            }
            if (dstUavId == std::numeric_limits<uint32_t>::max()) continue;

            Ipv4Address dstIp = groundDeviceInterfaces.GetAddress(dstDeviceId);
            if (srcUavId == dstUavId) {
                std::ostringstream cmd;
                cmd << "dpctl add-flow -O OpenFlow13 table=0,priority=1000,ip,in_port=" << srcUavId
                    << ",nw_dst=" << dstIp << ",actions=output:" << dstDeviceId;
                int result = system(cmd.str().c_str());
                if (result != 0) {
                    NS_LOG_ERROR("Failed to execute dpctl command: " << cmd.str());
                }
            } else if (allPairsShortestPaths.count(srcUavId) && allPairsShortestPaths.at(srcUavId).count(dstUavId)) {
                const std::vector<uint32_t>& path = allPairsShortestPaths.at(srcUavId).at(dstUavId);
                for (size_t i = 0; i < path.size() - 1; ++i) {
                    uint32_t currentUav = path[i];
                    uint32_t nextUav = path[i + 1];
                    std::ostringstream cmd;
                    if (nextUav == path.back()) {
                        cmd << "dpctl add-flow -O OpenFlow13 table=0,priority=1000,ip,in_port=" << currentUav
                            << ",nw_dst=" << dstIp << ",actions=output:" << dstDeviceId;
                    } else {
                        cmd << "dpctl add-flow -O OpenFlow13 table=0,priority=1000,ip,in_port=" << currentUav
                            << ",nw_dst=" << dstIp << ",actions=output:" << nextUav;
                    }
                    int result = system(cmd.str().c_str());
                    if (result != 0) {
                        NS_LOG_ERROR("Failed to execute dpctl command: " << cmd.str());
                    }
                }
            }
        }
    }
}
void UpdateFlowAdjacencyList(NodeContainer uavNodes, double communicationRange, double maxNeighbors = 4) {
    flowAdjacencyList.clear();
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<Node> uav = uavNodes.Get(i);
        Ptr<MobilityModel> mobility = uav->GetObject<MobilityModel>();
        if (mobility) {
            std::vector<std::pair<uint32_t, double>> neighbors;
            for (uint32_t j = 0; j < uavNodes.GetN(); ++j) {
                if (i == j) continue; // Skip the same node
                Ptr<Node> otherUav = uavNodes.Get(j);
                Ptr<MobilityModel> otherMobility = otherUav->GetObject<MobilityModel>();
                if (otherMobility) {
                    double distance = CalculateDistance(mobility, otherMobility);
                    if (distance <= communicationRange) {
                        neighbors.emplace_back(j, distance);
                    }
                }
            }
            flowAdjacencyList[i] = neighbors;
        }
    }
}
double CalculateRSSI(Ptr<Node> groundDevice, Ptr<Node> drone) {
    Ptr<MobilityModel> groundMobility = groundDevice->GetObject<MobilityModel>();
    Ptr<MobilityModel> droneMobility = drone->GetObject<MobilityModel>();
    if (!groundMobility || !droneMobility) {
        return -std::numeric_limits<double>::infinity();
    }
    double distance = CalculateDistance(groundMobility, droneMobility);
    double referenceDistance = 1.0;
    double referenceLoss = 46.677;
    double exponent = 3.0;
    double pathLoss = referenceLoss + 10 * exponent * log10(distance / referenceDistance);
    double txPower = 20.0;
    double rssi = txPower - pathLoss;
    return rssi;
}
void PathTracer(Ptr<const Packet> packet, const Ipv4Address& src, const Ipv4Address& dst, const std::vector<Ipv4Address>& path) {
    NS_LOG_INFO("Traceroute Path from " << src << " to " << dst << ":");
    for (const auto& hop : path) {
        NS_LOG_INFO("  Hop: " << hop);
    }
}
void ConnectTracerouteCallbacks(NodeContainer& groundDeviceNodes, ApplicationContainer& tracerouteApps, uint32_t numProbes) {
    NS_LOG_INFO("Connecting traceroute callbacks for " << numProbes << " nodes");
    for (uint32_t i = 0; i < numProbes; ++i) {
        Ptr<Node> src = groundDeviceNodes.Get(i);
        Ptr<V4TraceRoute> traceroute = DynamicCast<V4TraceRoute>(tracerouteApps.Get(i));
        if (traceroute) {
            std::string path = "/NodeList/" + std::to_string(src->GetId()) + 
                               "/ApplicationList/" + std::to_string(0) +  // Assuming traceroute is the first app
                               "/$ns3::V4TraceRoute/Path";
            if (!Config::ConnectWithoutContextFailSafe(path, MakeCallback(&PathTracer))) {
                NS_LOG_WARN("Failed to connect callback to " << path);
            } else {
                NS_LOG_INFO("Successfully connected callback to " << path);
            }
        } else {
            NS_LOG_WARN("No V4TraceRoute application found in tracerouteApps at index " << i);
        }
    }
}

    int main(int argc, char *argv[]) {
    LogComponentEnable("UavSdnNetwork", LOG_LEVEL_ALL);
double maxSimulationTime = 20.0; //
    CommandLine cmd;
    cmd.Parse(argc, argv);
    NodeContainer uavNodes, controllerNodes, groundDeviceNodes;
    uavNodes.Create(20);
    controllerNodes.Create(1);
    groundDeviceNodes.Create(1000);

    std::vector<Drone> drones;
    std::unordered_set<uint32_t> highLoadDrones;
    std::unordered_set<uint32_t> highRequestProbabilityDrones;
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> distrib(0.0, 1.0);
    int numHighLoad = static_cast<int>(0.2 * uavNodes.GetN());
    int numHighRequestProbability = static_cast<int>(0.2 * uavNodes.GetN());
    std::vector<uint32_t> allDroneIndices(uavNodes.GetN());
    std::iota(allDroneIndices.begin(), allDroneIndices.end(), 0);
    std::shuffle(allDroneIndices.begin(), allDroneIndices.end(), gen);
    for (int i = 0; i < numHighLoad; ++i) {
        highLoadDrones.insert(allDroneIndices[i]);
    }
    std::shuffle(allDroneIndices.begin(), allDroneIndices.end(), gen);
    for (int i = 0; i < numHighRequestProbability; ++i) {
        highRequestProbabilityDrones.insert(allDroneIndices[i]);
    }
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        std::vector<std::string> services = {"Service0", "Service1", "Service2"};
        std::shuffle(services.begin(), services.end(), gen);
        drones.emplace_back(i, std::vector<std::string>(services.begin(), services.begin() + 2));
    }

    // WiFi Setup
    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211a);
    Ssid ssid = Ssid("uav-network");
    YansWifiPhyHelper wifiPhy;
    wifiPhy.Set("TxPowerStart", DoubleValue(20.0));
    wifiPhy.Set("TxPowerEnd", DoubleValue(20.0));
    wifiPhy.Set("RxGain", DoubleValue(0.0));
    YansWifiChannelHelper wifiChannel;
    wifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel", "Speed", DoubleValue(3e8));
    wifiChannel.AddPropagationLoss("ns3::LogDistancePropagationLossModel", "Exponent", DoubleValue(3.0), "ReferenceDistance", DoubleValue(1.0), "ReferenceLoss", DoubleValue(46.677));
    wifiPhy.SetChannel(wifiChannel.Create());
    WifiMacHelper apMac;
    apMac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(ssid));
    NetDeviceContainer uavDevices = wifi.Install(wifiPhy, apMac, uavNodes);
    WifiMacHelper staMac;
    staMac.SetType("ns3::StaWifiMac", "Ssid", SsidValue(ssid), "ActiveProbing", BooleanValue(false));
    NetDeviceContainer groundDevices = wifi.Install(wifiPhy, staMac, groundDeviceNodes);
    WifiMacHelper controllerMac;
    controllerMac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(ssid));
    NetDeviceContainer controllerDevices = wifi.Install(wifiPhy, controllerMac, controllerNodes);

    // UAV Mobility Model
    Rectangle bounds(-500.0, 500.0, -500.0, 500.0);
    MobilityHelper mobilityUAV;
    mobilityUAV.SetMobilityModel("ns3::RandomWalk2dMobilityModel", "Mode", StringValue("Time"), "Time", TimeValue(Seconds(1.0)), "Speed", StringValue("ns3::ConstantRandomVariable[Constant=5.0]"), "Bounds", RectangleValue(bounds));
    mobilityUAV.Install(uavNodes);
    AssignStrategicPositions(uavNodes, drones, bounds, minSafetyDistance);
    MobilityHelper mobilityStatic;
    mobilityStatic.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobilityStatic.Install(controllerNodes);

    for (uint32_t i = 0; i < controllerNodes.GetN(); ++i) {
        Ptr<Node> controller = controllerNodes.Get(i);
        Ptr<MobilityModel> mobility = controller->GetObject<MobilityModel>();
        if (mobility) {
            mobility->SetPosition(Vector(i * 10.0, 0.0, 0.0));
        }
    }

    // Assign ground devices to UAVs based on RSSI
    std::unordered_map<uint32_t, std::vector<uint32_t>> droneToDeviceMap;
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        Ptr<Node> groundDevice = groundDeviceNodes.Get(i);
        double maxRSSI = -std::numeric_limits<double>::infinity();
        uint32_t bestDroneId = 0;
        for (uint32_t j = 0; j < uavNodes.GetN(); ++j) {
            Ptr<Node> drone = uavNodes.Get(j);
            double rssi = CalculateRSSI(groundDevice, drone);
            if (rssi > maxRSSI) {
                maxRSSI = rssi;
                bestDroneId = j;
            }
        }
        int deviceMultiplier = highLoadDrones.count(bestDroneId) ? 10 : 1;
        for (int j = 0; j < deviceMultiplier; ++j) {
            droneToDeviceMap[bestDroneId].push_back(i);
        }
    }

    // Install ServiceRequestApp on ground devices
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        Ptr<Node> groundDevice = groundDeviceNodes.Get(i);
        Ptr<ServiceRequestApp> serviceApp = CreateObject<ServiceRequestApp>();
        if (!serviceApp) {
            NS_LOG_UNCOND("Failed to create ServiceRequestApp for ground device " << i);
            return 1;
        }
        std::string serviceName = "Service" + std::to_string(i % 3);
        serviceApp->Setup(i, serviceName, drones, highLoadDrones, highRequestProbabilityDrones);
        serviceApp->SetServiceDuration(5);
        groundDevice->AddApplication(serviceApp);
        Ptr<UniformRandomVariable> randomStartTime = CreateObject<UniformRandomVariable>();
        double startTime = randomStartTime->GetValue(0.0, 20.0);
        serviceApp->SetStartTime(Seconds(startTime));
        serviceApp->SetStopTime(Seconds(20.0));
    }

    // Ground Devices Mobility Model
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

    // Install Internet Stack and Enable IP Forwarding on UAVs
    InternetStackHelper internet;
    Ipv4ListRoutingHelper routing = Ipv4ListRoutingHelper();
    internet.SetRoutingHelper(routing);
    internet.Install(uavNodes);
    internet.Install(controllerNodes);
    internet.Install(groundDeviceNodes);

    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        Ptr<Ipv4> ipv4 = uavNodes.Get(i)->GetObject<Ipv4>();
        ipv4->SetForwarding(0, true); // Enable forwarding on the first interface
    }

    // IP Address Assignment
    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.0.0.0", "255.255.0.0");
    Ipv4InterfaceContainer uavInterfaces = ipv4.Assign(uavDevices);
    Ipv4InterfaceContainer groundDeviceInterfaces = ipv4.Assign(groundDevices);
    Ipv4InterfaceContainer controllerInterfaces = ipv4.Assign(controllerDevices);

    // Compute all-pairs shortest paths for UAVs
    std::map<uint32_t, std::map<uint32_t, std::vector<uint32_t>>> allPairsShortestPaths;
    UpdateFlowAdjacencyList(uavNodes, communicationRange, 4); // Ensure adjacency list is updated
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        for (uint32_t j = 0; j < uavNodes.GetN(); ++j) {
            if (i != j) {
                allPairsShortestPaths[i][j] = FindMultiHopPath(flowAdjacencyList, drones, i, j);
            }
        }
    }

    // Install OpenFlow switches and controller
    Ptr<OFSwitch13InternalHelper> ofHelper = CreateObject<OFSwitch13InternalHelper>();
    Ptr<OFSwitch13Controller> controller = ofHelper->InstallController(controllerNodes.Get(0));
    OFSwitch13DeviceContainer switches = ofHelper->InstallSwitch(uavNodes);

    // Generate flow rules for all communications
    GenerateFlowRules(ofHelper, allPairsShortestPaths, uavInterfaces, groundDeviceInterfaces, uavNodes, groundDeviceNodes, droneToDeviceMap);

    // Install UDP servers on all UAVs and ground devices
    UdpEchoServerHelper echoServer(9);
    ApplicationContainer serverApps;
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        serverApps.Add(echoServer.Install(uavNodes.Get(i)));
    }
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        serverApps.Add(echoServer.Install(groundDeviceNodes.Get(i)));
    }
    serverApps.Start(Seconds(1.0));
    serverApps.Stop(Seconds(maxSimulationTime));

    // Install UDP clients on all UAVs and ground devices
    ApplicationContainer clientApps;
    std::uniform_int_distribution<> dist(0, uavNodes.GetN() + groundDeviceNodes.GetN() - 1);
    for (uint32_t i = 0; i < uavNodes.GetN(); ++i) {
        uint32_t targetId;
        do {
            targetId = dist(gen);
        } while (targetId == i && targetId < uavNodes.GetN()); // Avoid sending to self

        Ipv4Address targetAddress;
        if (targetId < uavNodes.GetN()) {
            targetAddress = uavInterfaces.GetAddress(targetId);
        } else {
            targetAddress = groundDeviceInterfaces.GetAddress(targetId - uavNodes.GetN());
        }

        UdpEchoClientHelper echoClient(targetAddress, 9);
        echoClient.SetAttribute("MaxPackets", UintegerValue(10));
        echoClient.SetAttribute("Interval", TimeValue(Seconds(1.0)));
        echoClient.SetAttribute("PacketSize", UintegerValue(1024));
        ApplicationContainer client = echoClient.Install(uavNodes.Get(i));
        double startTime = 2.0 + (i * 0.1);
        client.Start(Seconds(startTime));
        client.Stop(Seconds(maxSimulationTime));
        clientApps.Add(client);
    }
    for (uint32_t i = 0; i < groundDeviceNodes.GetN(); ++i) {
        uint32_t targetId;
        do {
            targetId = dist(gen);
        } while (targetId == (i + uavNodes.GetN())); // Avoid sending to self

        Ipv4Address targetAddress;
        if (targetId < uavNodes.GetN()) {
            targetAddress = uavInterfaces.GetAddress(targetId);
        } else {
            targetAddress = groundDeviceInterfaces.GetAddress(targetId - uavNodes.GetN());
        }

        UdpEchoClientHelper echoClient(targetAddress, 9);
        echoClient.SetAttribute("MaxPackets", UintegerValue(10));
        echoClient.SetAttribute("Interval", TimeValue(Seconds(1.0)));
        echoClient.SetAttribute("PacketSize", UintegerValue(1024));
        ApplicationContainer client = echoClient.Install(groundDeviceNodes.Get(i));
        double startTime = 2.0 + ((i + uavNodes.GetN()) * 0.1);
        client.Start(Seconds(startTime));
        client.Stop(Seconds(maxSimulationTime));
        clientApps.Add(client);
    }

    // Traceroute setup
    ApplicationContainer tracerouteApps;
    uint32_t numProbes = 20;
    for (uint32_t i = 0; i < numProbes; ++i) {
        Ptr<Node> src = groundDeviceNodes.Get(i);
        Ipv4Address dst = groundDeviceInterfaces.GetAddress((i + 1) % groundDeviceNodes.GetN());
        V4TraceRouteHelper tracerouteHelper(dst);
        ApplicationContainer apps = tracerouteHelper.Install(src);
        apps.Start(Seconds(5.1 + i * 0.1));
        apps.Stop(Seconds(10));
        tracerouteApps.Add(apps);
    }
    Simulator::Schedule(Seconds(12.1), &ConnectTracerouteCallbacks, groundDeviceNodes, tracerouteApps, numProbes);

    // Attack strategies
    std::set<uint32_t> removedDrones;
    std::vector<std::string> attackStrategies = {"HDA", "HBA", "HCA"};
    std::map<std::string, int> strategyToIndex = {{"HDA", 0}, {"HBA", 1}, {"HCA", 2}};

    for (uint32_t deviceId = 0; deviceId < groundDeviceNodes.GetN(); ++deviceId) {
        for (uint32_t droneId = 0; droneId < uavNodes.GetN(); ++droneId) {
            serviceRequests[deviceId][droneId] = std::vector<bool>(T, false);
            serviceFailures[deviceId][droneId] = std::vector<bool>(T, false);
        }
    }
    std::vector<double> alphaValues = {0.3, 0.4, 0.5};
    std::vector<double> attackTimes = {16.0, 18.0, 20.0};
   
    if (alphaValues.size() != attackTimes.size()) {
        NS_LOG_ERROR("Mismatch between alphaValues and attackTimes sizes.");
        return 1;
    }
    std::map<std::string, std::vector<double>> clResults;
    for (size_t i = 0; i < alphaValues.size(); ++i) {
        double alpha = alphaValues[i];
        double attackTime = attackTimes[i];
        Simulator::Schedule(Seconds(attackTime), [alpha, attackTime, i, &attackStrategies, &uavNodes, &clResults, &removedDrones]() mutable {
            NS_LOG_UNCOND("Executing attack strategies at time " << attackTime << " with alpha = " << alpha);
            for (const auto& strategy : attackStrategies) {
                std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> strategyAdjacency = probingAdjacencyList;
                std::map<uint32_t, std::vector<std::pair<uint32_t, double>>> strategyFlowAdjacency = flowAdjacencyList;
                std::set<uint32_t> strategyRemoved = removedDrones;
                std::vector<uint32_t> selectedDrones;
                int numDronesToRemove = static_cast<int>(alpha * uavNodes.GetN());
                selectedDrones.reserve(numDronesToRemove);
                if (strategy == "HDA") {
                    HighDegreeAdaptiveSelection(alpha, uavNodes, strategyAdjacency, strategyFlowAdjacency);
                } else if (strategy == "HBA") {
                    HighBetweennessAdaptiveSelection(alpha, uavNodes, strategyAdjacency, strategyFlowAdjacency);
                } else if (strategy == "HCA") {
                    HighClosenessAdaptiveSelection(alpha, uavNodes, strategyAdjacency, strategyFlowAdjacency);
                }
                selectedDrones.resize(numDronesToRemove);
                for (uint32_t droneId : selectedDrones) {
                    strategyRemoved.insert(droneId);
                    SeverDroneConnections(droneId);
                    MarkServiceFailuresForDrone(droneId);
                    NS_LOG_UNCOND("Strategy: " << strategy << ", Removed Drone: " << droneId << ", Remaining UAVs: " << strategyAdjacency.size());
                }
                double Ctotal = calculateTotalRequests();
                double cl = CalculateConnectivityLoss(Ctotal);
                NS_LOG_UNCOND("Connectivity Loss: " << cl << ", Total Requests: " << Ctotal);
                clResults[strategy].push_back(cl);
            }
        });
    }

    // Flow Monitor setup
    FlowMonitorHelper flowHelper;
    Ptr<FlowMonitor> monitor = flowHelper.InstallAll();
    if (!monitor) {
        NS_LOG_UNCOND("Failed to create FlowMonitor.");
        return 1;
    }
    Simulator::Schedule(Seconds(6.0), &MonitorAndRedistributeWorkload, std::ref(drones));

    // Animation setup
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

    Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier());
    if (classifier) {
        std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats();
        for (const auto& flow : stats) {
            if (flow.second.txPackets == 0 || flow.second.rxPackets == 0) {
                NS_LOG_UNCOND("  Flow ID " << flow.first << " has no valid packets. Skipping...");
                continue;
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
            double meanDelay = (flow.second.rxPackets > 0) ? flow.second.delaySum.GetMilliSeconds() / flow.second.rxPackets : 0.0;
            NS_LOG_UNCOND("  Mean Packet Delay (ms): " << meanDelay);
            double jitter = (flow.second.rxPackets > 0) ? flow.second.jitterSum.GetMilliSeconds() / flow.second.rxPackets : 0.0;
            NS_LOG_UNCOND("  Jitter (ms): " << jitter);
        }
    }

    Simulator::Schedule(Seconds(1.0), &UpdateFlowAdjacencyList, uavNodes, communicationRange, 4);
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
                clLogFile << ",";
            }
        }
        clLogFile << "\n";
    }
    clLogFile.close();
    NS_LOG_UNCOND("CL results written to cl_results.csv.");
    Simulator::Destroy();
    return 0;
}

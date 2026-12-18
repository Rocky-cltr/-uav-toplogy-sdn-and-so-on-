# NS-3 Simulations: UAV Networks & SDN

A collection of independent NS-3 simulation projects exploring UAV
network topologies, SDN integration, mobility, routing, and machine learning.

**Author:** Md Rackybul Hasan  
**Contact:** mdrackybul@gmail.com  
**Simulation Framework:** NS-3 (C++)

---

## Complete Guide for New Users

### 1. What is this repository?
This repository contains independent NS-3 simulation projects. Each `.cc` file is a standalone simulation with its own purpose, requirements, and run instructions listed below.

### 2. Install NS-3
Download and build NS-3 from the official website:  
https://www.nsnam.org/releases/

### 3. How to run any project
NS-3 changed its build system from `waf` to `./ns3` in recent versions. Both commands are provided below.

**Step A — Copy the `.cc` file into your NS-3 `scratch/` folder:**
```bash
cp <filename>.cc /path/to/ns-3/scratch/
```

**Step B — Run the simulation from the NS-3 root directory:**

Modern NS-3 (version 3.36 and newer — uses `./ns3`):
```bash
cd /path/to/ns-3
./ns3 run "scratch/<filename>"
```

Older NS-3 (before 3.36 — uses `./waf`):
```bash
cd /path/to/ns-3
./waf --run "scratch/<filename>"
```

Example for Project 01:
```bash
./ns3 run "scratch/ml1"
```

---

## Project Index

| # | File / Folder | Description |
|---|---------------|-------------|
| 01 | `ml1.cc` | Machine learning functions inside NS-3 using the mlpack C++ library |
| 02 | `dsdnuav40.cc` | UAV-SDN network simulation with OpenFlow 1.3 (OFSwitch13 5.2.3), workload redistribution, and centrality-based attack strategies (HDA, HBA, HCA) |

---

## Project 01 — `ml1.cc` (Machine Learning in NS-3 with mlpack)

### What it does
Implements machine learning functions directly inside an NS-3 simulation using **mlpack**, a header-only C++ ML library. The ML logic is compiled into the same NS-3 binary (no separate Python or ns3-gym/ns3-ai process is required).

### Requirements
- Ubuntu / Debian Linux
- NS-3 (tested with 3.35+)
- C++ compiler (`g++`) and CMake / Waf
- mlpack dependencies:
  ```bash
  sudo apt-get install libarmadillo-dev
  sudo apt-get install libensmallen-dev
  sudo apt-get install libcereal-dev
  ```
- `mlpack` C++ library (https://github.com/mlpack/mlpack)

### How to run
1. Copy `ml1.cc` into your NS-3 `scratch/` folder:
   ```bash
   cp ml1.cc /path/to/ns-3/scratch/
   ```
2. From the NS-3 root directory:
   ```bash
   ./ns3 run "scratch/ml1"
   ```
   *(Older NS-3: `./waf --run "scratch/ml1"`)*

### Reference
Adapted from Charles Pandian's tutorial: *"Implementing machine learning functions in ns-3 using mlpack"* (Jan 2023).

---

## Project 02 — `dsdnuav40.cc` (UAV-SDN Network Resilience & Connectivity Loss Simulation)

### What it does
Simulates an SDN-enabled UAV network with **20 UAVs**, **1 OpenFlow 1.3 controller**, and **1000 ground devices** in NS-3.40. Ground devices request services (`Service0`–`Service2`), workloads are redistributed among UAVs, and three centrality-based attack strategies (**HDA**, **HBA**, **HCA**) remove UAVs to measure **Connectivity Loss (CL)**.

### Key components in the code
- **Topology:** 20 UAVs + 1 SDN controller + 1000 ground devices (`WifiHelper`, 802.11a, 700 m communication range).
- **SDN / OpenFlow 1.3:** Uses `ofswitch13-module` (`OFSwitch13InternalHelper`), OpenFlow switches installed on UAVs, and a controller node.
- **Mobility:** Random Walk 2D for UAVs (1000×1000 m bounds, 5 m/s), static grid for ground devices.
- **Service model:** `ServiceRequestApp` with 20% high-load UAVs and 20% high-request-probability UAVs. Workload redistribution runs every 5 s.
- **Attack strategies:** High Degree Adaptive (HDA), High Betweenness Adaptive (HBA), High Closeness Adaptive (HCA) at `alpha = 0.3, 0.4, 0.5`.
- **Metrics & outputs:**
  - Connectivity Loss → `cl_results3.csv`
  - FlowMonitor (Throughput, Mean Delay, Jitter) → `flow-monitor-results.xml`
  - NetAnim animation trace → `dsdnuavnew.xml`
  - Traceroute probes on the first 20 ground devices

### Requirements (NS-3.40 + OFSwitch13 5.2.3)
This project uses **OFSwitch13 release 5.2.3**, which is compatible with NS-3 versions **3.38, 3.39, and 3.40** (not older versions). It relies on the **BOFUSS** switch datapath library and requires GNU/Linux with GCC.

1. **Install minimal system dependencies:**
   ```bash
   sudo apt install g++ python3 cmake ninja-build git
   sudo apt install make pkg-config libtool libboost-dev
   sudo apt install libarmadillo-dev
   ```
2. **Clone NS-3.40:**
   ```bash
   git clone https://gitlab.com/nsnam/ns-3-dev.git
   cd ns-3-dev
   git checkout -b ns-3.40 ns-3.40
   ```
3. **Download OFSwitch13 5.2.3 into `contrib/`:**
   ```bash
   cd contrib/
   git clone https://github.com/ljerezchaves/ofswitch13.git
   cd ofswitch13
   git checkout 5.2.3
   ```
4. **Apply the ns-3.40 patch:**
   ```bash
   cd ../../
   patch -p1 < contrib/ofswitch13/utils/ofswitch13-3_40.patch
   ```
   *(Optional: you may also apply `contrib/ofswitch13/utils/csma-full-duplex.patch` for full-duplex CSMA support.)*
5. **Configure and build NS-3 (CMake automatically downloads and compiles BOFUSS):**
   ```bash
   ./ns3 configure
   ./ns3 build
   ```
   *(Ensure Internet connection is available during configure/build so CMake can fetch BOFUSS. To use a custom BOFUSS path, pass `-DNS3_OFSWITCH13_BOFUSS_PATH=<path>`.)*

### How to run the SDN simulation
1. Copy `dsdnuav40.cc` into your NS-3.40 `scratch/` folder:
   ```bash
   cp dsdnuav40.cc /path/to/ns-3.40/scratch/
   ```
2. Build and run:
   ```bash
   cd /path/to/ns-3.40
   ./ns3 build
   ./ns3 run "scratch/dsdnuav40"
   ```
   *(Older NS-3: `./waf --run "scratch/dsdnuav40"`)*

### Important notes before running
- Change the hardcoded absolute include path in `dsdnuav40.cc` so it works on any machine:
  ```cpp
  // Replace:
  #include "/home/rocky/ns-allinone-3.40/ns-3.40/src/internet-apps/model/v4traceroute.h"
  // With:
  #include "ns3/v4traceroute.h"
  ```
- The code calls `system("dpctl add-flow ...")` to install OpenFlow rules. For these rules to reach the simulated OpenFlow switches inside NS-3, use the `ofswitch13` C++ flow API or run in an environment where `dpctl` connects to the simulated switch; otherwise the commands run on the host shell and will not affect the simulated switches.
- Timeline: UDP flows and service requests start around 2 s, traceroute at 5.1 s, workload redistribution every 5 s, and attacks at 16 s, 18 s, and 20 s.

### Reference
- OFSwitch13 Module Documentation, Release 5.2.3 (Computer Networks Laboratory at Unicamp, Brazil, Mar 2024).
- Chaves et al., *"Integrating OpenFlow to ns-3"* (OFSwitch13 / BOFUSS).

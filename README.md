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

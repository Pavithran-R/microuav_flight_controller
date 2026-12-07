# Micro-UAV Flight Controller & SIL Laboratory

Portable, zero-heap **C++17** autonomy flight stack, 6-DOF indoor warehouse Software-in-the-Loop (SIL) simulator, deterministic binary flight logger/replay toolchain, and offline interactive browser workbench (**Micro-UAV Autonomy Studio**) designed for a single **STM32H753** (Arm Cortex-M7, 1 MiB RAM, 2 MiB Flash) microcontroller with **zero ROS / ROS 2 / DDS**.

---

## Architecture Document

Read the complete 11-chapter **Micro-UAV Autonomy Software Architecture** directly in Markdown at **[`docs/architecture.md`](docs/architecture.md)**, or choose the offline HTML or PDF version below:

| Format | File | Best For |
|---|---|---|
| **Markdown (Primary)** | [`docs/architecture.md`](docs/architecture.md) | Reading directly on GitHub with inline Mermaid & vector SVG diagrams |
| **Offline HTML** | [`docs/architecture.html`](docs/architecture.html) | Interactive browser guide with offline search (`Ctrl+K`), dark mode & click-to-zoom diagrams |
| **PDF** | [`docs/architecture.pdf`](docs/architecture.pdf) | Print-ready A4 document (53 pages, vector diagrams & expanded technical appendices) |

**Architecture Quick Navigation (`docs/architecture.md`):**
- [Ch. 1 — System Overview & Key Architectural Decisions](docs/architecture.md#1-system-overview)
- [Ch. 3 — Hardware Abstraction (HAL, SIL & HITL)](docs/architecture.md#3-hardware-abstraction-hal)
- [Ch. 4 — Data Transfer & Lock-Free IPC (Zero ROS/DDS)](docs/architecture.md#4-data-transfer--ipc)
- [Ch. 8 — Execution Model, FreeRTOS Scheduling & Concurrency](docs/architecture.md#8-execution--concurrency)
- [Ch. 9 — Non-Blocking Binary Logging, Live Telemetry & Camera](docs/architecture.md#9-logging-telemetry--camera)
- [Ch. 10 — STM32H753 Resource, RTA & Latency Budgets](docs/architecture.md#10-resource--timing-analysis)

---

## Demo Video

![Micro-UAV Autonomy Studio Demo](demo/autonomy_studio_demo.gif)

*Full-resolution 60 s walkthrough video: [`demo/autonomy_studio_demo.webm`](demo/autonomy_studio_demo.webm) (`5.7 MB`).*

---

## Highlights

- **Portable Zero-Heap C++17 Flight Core (`src/`):** Hardware- and simulator-independent autonomy stack with zero `#ifdef SIMULATION` branches and zero dynamic memory allocation during flight.
- **Lock-Free IPC Primitives (`src/runtime/`):** Single-writer `StaticFifo<T, N>`, atomic-word `SeqlockSnapshot<T>`, wait-free `DoubleBufferSnapshot<T>`, `UrgentAbortLatch`, and per-task `FramedSpscByteRing` log buffers.
- **Autonomy & Flight Modules (`src/autonomy/`, `src/flight/`):** Sensor conditioning, delayed-horizon state estimator with pallet terrain absorption, 18-sector tilt-leveled obstacle perception, 9-candidate swept-width local avoidance, cascaded trajectory tracking, 9-state mission supervisor, and 400 Hz attitude/rate stabilization with a 6-check fail-fast actuator safety gate.
- **6-DOF Indoor Warehouse SIL (`simulation/`):** Rigid-body quadrotor plant, warehouse aisles/racks/pallets/magnetic-anomaly zones, 8 synthetic sensor modalities, and 7 built-in test scenarios.
- **Interactive Browser Workbench (`visualization/`):** Zero-dependency Python 3 server (`visualization/server.py`) hosting a live Top-Down & Side-Elevation Flight Arena, click-and-drag Mission & Path Planner, custom obstacle/fault injection, 36+ signal Plotter, Live Architecture Explorer, and RTOS Gantt view.
- **Deterministic Binary Replay (`src/services/`, `apps/uav_replay_cli.cpp`):** Compact `UAVLOG02` length-prefixed IEEE CRC-32 flight logs enabling bit-exact offline replay.

---

## Repository Structure

```text
.
├── CMakeLists.txt            # CMake build configuration (14 targets, 11 CTest suites)
├── docs/
│   ├── architecture.md       # 11-chapter architecture guide (Markdown)
│   ├── architecture.html     # Self-contained offline single-page HTML guide
│   ├── architecture.pdf      # Print-ready A4 vector PDF (53 pages)
│   └── assets/               # Vector SVGs & resource/RTA chart referenced by architecture.md
├── demo/
│   ├── autonomy_studio_demo.gif   # Inline README preview animation
│   └── autonomy_studio_demo.webm  # Full-resolution 60 s walkthrough screencast
├── src/                      # Portable hardware-independent C++17 flight core
│   ├── domain/               # Fixed-size POD messages, config, and validation contracts
│   ├── ports/                # Abstract HAL ports (IClock, ISensorBus, IActuatorSink, IStorageSink)
│   ├── platform/             # VirtualClock and STM32H753 Cortex-M7 linker/footprint checks
│   ├── runtime/              # Lock-free IPC channels and deterministic VirtualScheduler
│   ├── autonomy/             # State estimator, clearance ring, local avoidance, trajectory tracker
│   ├── flight/               # Sensor processing, mission manager, stabilizer & safety gate, supervisor
│   └── services/             # UAVLOG02 binary logger & CRC-32 replay codec
├── simulation/               # Host-only 6-DOF warehouse physics, synthetic sensors & 7 scenarios
├── apps/                     # Runnable CLIs (uav_sim_cli, uav_dashboard_export, uav_replay_cli, demos)
├── tests/                    # Automated unit, concurrency, scheduler, mission, fault & replay tests
├── benchmarks/               # Host profiler and static sizeof/memory dumper
├── visualization/            # Micro-UAV Autonomy Studio (server.py, index.html, styles.css, app.js)
├── tools/                    # Memory budget report generator & flight-log plotting scripts
└── results/                  # Runtime output directory (generated locally, ignored by git)
```

---

## Prerequisites (Ubuntu / Debian)

- **C++17 compiler & CMake:** `g++ >= 11` (or `clang++`) and `cmake >= 3.16`
- **Python 3:** `python3 >= 3.10` (standard library only for the interactive Studio server)
- **Optional (for log analysis plots):** `python3 -m pip install matplotlib numpy`

```sh
sudo apt update && sudo apt install -y build-essential cmake python3
```

---

## How to Build & Run

### 1. Clone and Build
```sh
git clone https://github.com/Pavithran-R/microuav_flight_controller.git
cd microuav_flight_controller

cmake -S . -B build
cmake --build build -j
```

*(Optional sanitizer builds: pass `-DENABLE_ASAN_UBSAN=ON` or `-DENABLE_TSAN=ON` to `cmake -S . -B build`.)*

### 2. Run All 11 Automated CTest Suites
```sh
ctest --test-dir build --output-on-failure
```

### 3. Launch the Interactive Micro-UAV Autonomy Studio
```sh
python3 visualization/server.py --port 8080
```

Then open **`http://127.0.0.1:8080/`** in your browser to:
- Inspect Top-Down (`X–Y`) and Side-Elevation (`X–Z`) flight trajectories.
- Click **`+ Plan Waypoints`** to plot or drag custom inspection routes and **`+ Place Obstacle`** to drop custom pillars.
- Inject sensor/SD/abort faults and click **`▶ Fly Mission`** to execute live on the compiled C++17 flight stack.
- Explore the **Signal Plotter** (36+ signals), **Live Architecture** diagram, and **RTOS Gantt & Budget** views.

### 4. Run CLI Simulations, Benchmarks & Deterministic Replay
```sh
# Run all 7 closed-loop indoor warehouse SIL scenarios
./build/uav_sim_cli --scenario all

# Run host performance benchmarks & static sizeof report
./build/bench_autonomy
./build/sizeof_dump

# Record and run bit-exact deterministic binary log replay
./build/uav_replay_cli --scenario nominal_warehouse
```

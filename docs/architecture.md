# Micro-UAV Autonomy Software Architecture

A modular, deterministic, and testable flight software architecture for a size-, weight-, power-, and cost-constrained (**SWaP-C**) indoor inspection micro-UAV running on a single microcontroller—with no ROS, ROS 2, or DDS.

## 1. System Overview

- **Mission & environment:** The drone is a compact indoor warehouse inspection micro-UAV (250 g–2 kg) that flies preloaded routes (up to 120 m), dodges unmapped obstructions locally, and captures inspection photos without GPS or a trustworthy magnetic compass.
- **Target constraints:** Everything runs on a single **STM32H753** microcontroller (**Pixhawk 6X** reference board, 480 MHz, 1,024 KiB RAM ceiling, 2,048 KiB Flash) with no companion computer, no external RAM, no GPU, and no ROS, ROS 2, or DDS.
- **Architectural goal:** Keep the portable C++17 flight core zero-heap and identical across hardware and desktop simulation, while isolating fast stabilization from blocking microSD and camera I/O.
- **Companion repository & demo:** The portable C++17 flight core, 6-DOF indoor warehouse Software-in-the-Loop (**SIL**) simulator, interactive browser workbench, and walkthrough demo video are hosted at [github.com/Pavithran-R/microuav_flight_controller](https://github.com/Pavithran-R/microuav_flight_controller).

### Key Architectural Decisions

Four foundational choices shape how this flight software meets its single-MCU, real-time, portability, and observability goals:

| Area | What We Chose | Why | Details |
|---|---|---|---|
| **1. Inter-Module Communication (IPC)** | A lock-free, compile-time-wired C++17 IPC layer using four typed static primitives (`StaticFifo`, `SeqlockSnapshot`, `DoubleBufferSnapshot`, `UrgentAbortLatch`) plus direct same-task calls—with zero ROS/DDS, serialization, or heap. | Enforcing single-writer ownership and lock-free reads prevents slow modules from stalling or priority-inverting the 400 Hz flight loop—avoiding ROS/DDS overhead, FreeRTOS `xQueue` interrupt masking, and mutex locks. Every command carries timestamps, shrinking expiry (`valid_until`), and mode/reset epochs so stale references fail safe automatically. | [Ch. 4](#4-data-transfer-ipc) |
| **2. Execution Model & Concurrency** | Static FreeRTOS (`xTaskCreateStatic`) running 7 criticality-ordered preemptive tasks released on staggered phase offsets from a single 2.5 ms hardware timer (overruns coalesce instead of bursting). | A bare-metal superloop would let SD, camera, and avoidance work jitter 400 Hz stabilization; unphased tasks exceed the 100 ms obstacle timing limit; and FreeRTOS satisfies our fixed-task, single-MCU scheduling and synchronization requirements without introducing additional OS services unnecessary for this mission. Single-owner peripheral buses and lock-free channels avoid mutex-induced priority inversion. | [Ch. 8](#8-execution-concurrency) |
| **3. Hardware Abstraction (SIL / HITL)** | A strict 4-port Hardware Abstraction Layer (**HAL**: `IClock`, `ISensorBus`, `IActuatorSink`, `IStorageSink`) with compile-time backend linking for STM32H753 firmware, desktop 6-DOF SIL, and offline replay (plus a defined Hardware-in-the-Loop, **HITL**, path). | Linking the backend at build time runs the exact same flight-core code across hardware and simulation with zero `#ifdef SIMULATION` branches—avoiding hardware-coupled drivers or conditional builds that drift from real flight code. HITL (real board, simulated sensors, props off) uses the same 4 ports and remains an open hardware bring-up gate. | [Ch. 3](#3-hardware-abstraction-hal) |
| **4. Telemetry, Logging & Debugging** | Six per-task `FramedSpscByteRing` binary log rings (`UAVLOG02` + CRC-32) drained solely by a low-priority `Storage` task, paired with a 100 Hz `Telemetry` task providing live system-health updates at 5–10 Hz over MAVLink 2, an authenticated UART RX abort ISR, and an offline log replayer. | Dedicated per-task rings eliminate shared logger locks, and drop-on-full semantics with counters keep 500 ms microSD stalls off the flight loop. Live telemetry exposes mode, sensor health, drops, and obstacle clearance during flight tests, the RX ISR bypasses queues for emergency abort and phase-dependent fallback, and recorded flight data supports offline diagnostics and deterministic replay when all required inputs, timing events, and configuration parameters are captured. | [Ch. 9](#9-logging-telemetry-camera) |

### Task Color Key

Every architecture, data-flow, and timing diagram in this document uses the same color for each of the seven statically allocated FreeRTOS tasks (ordered from highest priority to lowest):

<div class="task-legend" role="region" aria-label="Task color legend">
  <span class="tl-chip tl-fast"><i class="tl-dot"></i><b>Fast</b> · 400 Hz (IMU, ESKF, Stabilization)</span>
  <span class="tl-chip tl-sensor"><i class="tl-dot"></i><b>Sensor</b> · 100 Hz (Flow, ToFs, Baro, Mag)</span>
  <span class="tl-chip tl-guidance"><i class="tl-dot"></i><b>Guidance</b> · 50 Hz (Supervisor, Tracking)</span>
  <span class="tl-chip tl-avoidance"><i class="tl-dot"></i><b>Avoidance</b> · 25 Hz (Perception, Detours)</span>
  <span class="tl-chip tl-mission"><i class="tl-dot"></i><b>Mission</b> · 10 Hz (Waypoints, Capture)</span>
  <span class="tl-chip tl-telemetry"><i class="tl-dot"></i><b>Telemetry</b> · 100 Hz + RX IRQ (MAVLink, Abort)</span>
  <span class="tl-chip tl-storage"><i class="tl-dot"></i><b>Storage</b> · 50 Hz (Binary Logs, JPEG)</span>
</div>

> **Key Safety Concepts (used throughout this document)**  
> - **Shrinking expiry (`valid_until`):** Every flight reference carries an absolute expiration timestamp that downstream modules can only keep or shorten—never extend—so old sensor or route data expires automatically.  
> - **Mode and reset epochs (`mode_epoch` / `state_reset_epoch`):** Monotonic counters bumped whenever the flight mode changes or the estimator resets its origin, guaranteeing that stale in-flight commands from an older mode or coordinate frame are rejected immediately.  
> - **Fail-fast 6-check safety gate:** A final validation step inside the 400 Hz `Fast` loop that verifies abort status, numeric bounds, expiry, live mode/reset epochs, and sensor health on every cycle—immediately switching to defined fallback behavior if any single check fails.

### System Context

![System context showing external actors, hardware subsystems, and communication protocols](assets/c4_context.svg)

### Layered System Architecture

![Canonical four-layer architecture from physical hardware up to operator ground station](assets/system_stack.svg)

| Runtime Stage (Ch. 2–7) | Architectural Layer | Input → Output |
|---|---|---|
| **Stage 0 — Physical Hardware** | Physical Hardware | Physical motion & obstacles → SPI/I2C/DMA bus bytes |
| **Stage 1 — Hardware Support (HSL)** | Hardware Support Layer | Bus bytes & IRQs → timestamped raw samples |
| **Stage 2 — Software Infrastructure** | Software Infrastructure | Typed samples → synchronized cross-task messages |
| **Stage 3 — Sensing & Awareness** | Autonomy Application | Raw samples → current-time `VehicleState` & clearance ring |
| **Stage 4 — Decision Making** | Autonomy Application | State, clearance & route → expiring `LocalReference` |
| **Stage 5 — Guidance & Control** | Autonomy Application | `LocalReference` & state → authorized 4-motor commands |
| **Return to Stages 1 & 0** | HSL & Hardware | Motor commands → propulsion torque → new sensor readings |

### Complete End-to-End Data Flow

Before zooming into each subsystem bottom-up (Chapters 2–11), the data-flow diagram below traces one complete flight cycle—from DMA sensor acquisition through state estimation, perception, decision making, trajectory tracking, and the final safety gate out to the four motors, with telemetry and SD storage isolated off the control path.

![Complete end-to-end micro-UAV flight software data flow from sensors through autonomy modules to propulsion](assets/flight_loop_flow.svg)

1. **Hardware Acquisition & HAL ([Ch. 2–3](#2-hardware-platform)):** Hardware DMA drivers capture and timestamp raw sensor packets, then hand fixed-size structs across abstract HAL ports so the flight core runs unchanged on STM32H753 silicon and desktop 6-DOF simulation.
2. **Lock-Free Data Exchange ([Ch. 4](#4-data-transfer-ipc)):** Seven static FreeRTOS tasks share data with zero heap allocation and zero interrupt-blocking locks using typed queues, snapshots, and a 32-bit abort latch. Every command carries dual timestamps, shrinking expiry (`valid_until`), and live mode/reset epochs.
3. **Sensing & State Awareness ([Ch. 5](#5-sensing-state-estimation)):** **Sensor Processing** cleans and filters raw readings; **State Estimation** fuses delayed sensors in an Error-State Kalman Filter (**ESKF**) behind real time and predicts forward to now; **Environmental Perception** turns obstacle rays into a fresh body-leveled 18-sector clearance ring.
4. **Supervision & Local Decision Making ([Ch. 6](#6-decision-making), [§7.3](#7-3-mission-supervision)):** **Mission Manager** steps along preloaded waypoints; **Local Obstacle Avoidance** picks the safest feasible detour from 9 fixed candidates plus vertical clearance; **Mission Supervisor** owns the 9-state operational mode machine (**FSM**) and authority epochs.
5. **Guidance, Stabilization & Final Gate ([Ch. 7](#7-guidance-control-supervision)):** **Trajectory Tracking** validates upstream epochs and computes attitude/thrust commands; **Flight Stabilization** enforces a fail-fast 6-check safety gate before driving the rate loop and four Electronic Speed Controllers (**ESCs**).
6. **Real-Time Isolation & Observability ([Ch. 8–10](#8-execution-concurrency)):** Coordinated periodic scheduling keeps the conservative observation-to-output timing budget well under 100 ms ([§10.3](#10-3-end-to-end-latency)) at about half the modeled CPU ([§10.2](#10-2-response-time-analysis-rta)) and about two-thirds of RAM ([§10.1](#10-1-memory-flash-budgets)), while an interrupt-driven abort path (4.45 ms analytical processing estimate) and per-task log rings keep slow microSD writes off the flight loop.

## 2. Hardware Platform

- **Reference platform & MCU:** **Pixhawk 6X** *(adopted as a representative hardware reference platform rather than a finalized production carrier)* built on **STM32H753** Cortex-M7 (480 MHz, hardware `FPv5-D16` FPU used in single-precision `float` mode for speed and RAM efficiency, multi-domain DMA, onboard redundant SPI IMUs, I2C barometer/magnetometer, UART telemetry, SDMMC1 microSD slot, and spare SPI buses for external optical flow, Time-of-Flight (**ToF**) array, and buffered RGB camera).
- **Single-owner peripheral buses:** Each physical hardware bus is assigned exclusively to one owning task (`Fast` → IMU SPI, `Sensor` → aiding & obstacle ToF SPI/I2C, `Storage` → buffered camera SPI & SDMMC1, `Telemetry` / UART RX ISR → telemetry UART), eliminating cross-task bus mutexes by construction.
- **Memory domains:** CPU-only zero-wait Data/Instruction Tightly Coupled Memory (**DTCM/ITCM**) for fast control/ESKF math; DMA-reachable AXI, D2, and D3 SRAM for sensors, UART, camera, and microSD ([Chapter 10](#10-resource-timing-analysis)).

The two-view reference schematic below shows where each sensor and payload sits physically on the Quad-X micro-UAV and which regions around the drone are observed versus left conservatively as `Unknown`:

![Micro-UAV physical sensor placement and field-of-view reference in top-down and side elevation views](assets/drone_sensors.svg)

```mermaid
%% title: STM32H753 (Pixhawk 6X) hardware peripheral buses, sensor rates, actuation, and storage diagram
flowchart LR
    subgraph SENS["Inputs: Sensors & Camera"]
        IMU["6-Axis IMU<br/>800 Hz · SPI + DMA"]
        FLOW["Optical Flow<br/>50–100 Hz · SPI / I2C"]
        DTOF["Downward ToF<br/>50 Hz · I2C"]
        BARO["Barometer & Compass<br/>25 Hz · I2C (compass software-gated)"]
        OTOF["4×4 & Directional Obstacle ToFs<br/>50 Hz · I2C / SPI"]
        CAM["JPEG Inspection Camera<br/>SPI w/ onboard frame buffer · paced chunks"]
    end

    MCU["STM32H753 · Pixhawk 6X (Cortex-M7 · 480 MHz)<br/>1,024 KiB RAM Ceiling · 2,048 KiB Flash<br/>ITCM/DTCM (CPU) · AXI/D2/D3 (DMA)"]

    subgraph ACT["Outputs & External Link"]
        ESC["4× Quad-X ESCs<br/>400 Hz DShot / PWM + Safety Switch"]
        SD["microSD Storage<br/>SDMMC1 4-bit IDMA"]
        TEL["MAVLink 2 Ground Link<br/>UART DMA + RX Idle IRQ (Abort)"]
    end

    IMU --> MCU
    FLOW --> MCU
    DTOF --> MCU
    BARO --> MCU
    OTOF --> MCU
    CAM --> MCU
    MCU --> ESC
    MCU --> SD
    MCU <--> TEL
```

*With the physical MCU, buses, and sensors defined, Chapter 3 shows how the Hardware Abstraction Layer isolates this hardware from the portable flight core.*

## 3. Hardware Abstraction (HAL)

- **Portability problem:** If flight-control code reads STM32 registers or FreeRTOS timers directly, it cannot be verified on a desktop simulator without `#ifdef SIMULATION` hacks that let bugs hide between simulation and real flight.
- **How the HAL solves it:** Every board-specific detail—SPI/I2C registers, DMA interrupts, cache maintenance, and hardware timers—sits below four small abstract C++ interfaces in `core/ports/`. Everything above `core/ports/` is 100% hardware- and simulator-independent.
- **Compile-time backend swap:** Choosing a CMake build preset links the exact same `core/` library against STM32H753 DMA drivers, a desktop 6-DOF physics simulator, or an offline binary log replayer.

| HAL Port (`core/ports/`) | Plain Role | STM32H753 Target Backend | Desktop SIL / Replay Backend |
|---|---|---|---|
| **`IClock`** | Monotonic microsecond clock (`now_us()`) | 32-bit STM32 timer (`TIM2`/`TIM5`) wrap-extended to monotonic 64-bit µs | Deterministic `VirtualClock` or `ReplayClock` |
| **`ISensorBus`** | Non-blocking reads of timestamped raw sensor samples | SPI/I2C DMA ISRs feeding lock-free FIFOs | Synthetic 6-DOF sensor models or decoded log events |
| **`IActuatorSink`** | Sends authorized 4-motor thrust commands | 400 Hz DShot / PWM timer output to 4× ESCs | Quadrotor plant thrust input (or props-off HITL tap) |
| **`IStorageSink`** | Non-blocking byte writes & stall check for logs/photos | SDMMC1 4-bit IDMA block writer (`Storage` task) | Host binary `.uavlog` file sink + stall injector |

```mermaid
%% title: Hardware Support Layer decoupling physical drivers and desktop SIL from portable core
flowchart LR
    subgraph MCU["Target Build (stm32h753 preset · Link Option A)"]
        D1["Sensor Drivers (SPI/I2C DMA)<br/>IMU 800 Hz · Flow · ToFs · Baro · Mag"]
        D2["Output Drivers<br/>DShot Motors · SDMMC1 Storage"]
    end

    subgraph SIL["Desktop SIL Build (desktop-sil preset · Link Option B)"]
        S1["6-DOF Physics & Synthetic Sensors"]
        S2["VirtualClock & VirtualScheduler"]
    end

    PORTS["Abstract HAL Ports (core/ports/)<br/>IClock · ISensorBus · IActuatorSink · IStorageSink"]
    CORE["Portable Flight Core (core/)<br/>Identical C++17 code — zero #ifdef SIMULATION"]

    D1 -- "Sensor samples" --> PORTS
    PORTS -- "Motor & log writes" --> D2
    S1 <--> PORTS
    S2 -- "Virtual ticks" --> PORTS
    PORTS <--> CORE
```

### Sensor Acquisition & HAL Boundary

```mermaid
%% title: Sensor sample acquisition sequence across hardware DMA, HAL boundary, and portable core
sequenceDiagram
    participant HW as Sensor Silicon<br/>(IMU / Flow / ToF)
    participant ISR as DMA Driver ISR<br/>(drivers/)
    participant HAL as HAL Port & FIFO<br/>(core/ports/ · StaticFifo)
    participant PROC as Sensor Processing<br/>(core/modules/)
    participant EST as State Estimation /<br/>Perception

    HW->>ISR: Data-ready IRQ
    ISR->>ISR: Capture monotonic 64-bit µs time (TIM2/TIM5)<br/>Start DMA into aligned buffer
    HW-->>ISR: DMA complete IRQ
    ISR->>ISR: Invalidate D-Cache · decode registers
    ISR->>HAL: Push typed struct (e.g., ImuRawSample)
    Note over HAL: Desktop 6-DOF SIL pushes the exact same struct here
    PROC->>HAL: Pop bounded batch (≤ 4 IMU/tick)
    PROC->>PROC: NaN/range check · calibrate · align BodyFrd · LPF
    PROC->>EST: Conditioned SI measurement
```

| Stage | Boundary | Input → Output |
|---|---|---|
| **Device driver** (`drivers/`) | Hardware-dependent | SPI/I2C register bytes → decoded measurement |
| **HAL port** (`core/ports/`) | Hardware-independent contract | Decoded reading → timestamped typed sample (`ISensorBus`, `IClock`, `IActuatorSink`, `IStorageSink`) |
| **IPC channel** (`core/ipc/`) | Hardware-independent transport | Bounded cross-task transfer (`StaticFifo`, `SeqlockSnapshot`, `DoubleBufferSnapshot`) |
| **Sensor Processing** (`core/modules/`) | Hardware-independent conditioning | Raw sample → calibrated, validated body-frame SI measurement |
| **Estimation / Perception** (`core/modules/`) | Hardware-independent autonomy | SI measurements → estimated state & clearance model |

<details class="source-detail">
<summary>View C++17 port definitions (<code>core/ports/platform_ports.hpp</code>)</summary>

```cpp
// Hardware-independent ports (core/ports/platform_ports.hpp)
struct OpticalFlowSample {
    TimeUs        sample_time_us{0};      // captured in hardware ISR (or sim clock)
    float         flow_x_rad{0.0f}, flow_y_rad{0.0f};
    std::uint32_t integration_time_us{0};
    std::uint8_t  quality{0};
    bool          valid{false};
};

struct IClock {
    virtual ~IClock() = default;
    virtual TimeUs now_us() const noexcept = 0; // STM32 TIM / VirtualClock / ReplayClock
};

struct ISensorBus {
    virtual ~ISensorBus() = default;
    virtual bool pop_imu(ImuRawSample& out) noexcept = 0;         // ISR DMA -> lock-free FIFO
    virtual bool pop_flow(OpticalFlowSample& out) noexcept = 0;
    // ... pop_down_tof, pop_baro, pop_mag, pop_obstacle_tof follow the same non-blocking pattern
};

struct IActuatorSink {
    virtual ~IActuatorSink() = default;
    virtual void write(const MotorCommand& cmd, bool armed_active, TimeUs now_us) noexcept = 0;
};

struct IStorageSink {
    virtual ~IStorageSink() = default;
    virtual bool write_bytes(const std::uint8_t* data, std::size_t len, TimeUs now_us) noexcept = 0;
    virtual bool is_stalled(TimeUs now_us) const noexcept = 0;
};
```

</details>

### Code Structure

Target firmware separates board drivers from portable core at CMake link time (zero `#ifdef SIMULATION` in core), keeping hardware drivers and desktop simulation completely isolated from `core/`:

```text
micro-uav-firmware/
├── CMakeLists.txt                   # Library targets enforcing include boundaries
├── CMakePresets.json                # Build presets: stm32h753, desktop-sil, unit-tests
├── board/                           # STM32H753 carrier hardware definition
│   ├── board_config.hpp             # Pinout, SPI/I2C/UART/SDMMC1 & DMA channel map
│   └── stm32h753.ld                 # SRAM banks & Flash linker script
├── core/                            # Portable C++17 flight software (ZERO HAL/RTOS/sim includes)
│   ├── messages/                    # Fixed-size POD structs + static_assert ceilings
│   ├── ports/                       # Abstract interfaces (IClock, ISensorBus, IActuatorSink, IStorageSink)
│   ├── ipc/                         # StaticFifo, SeqlockSnapshot, DoubleBufferSnapshot, AbortLatch, SPSC ring
│   ├── math/                        # Vectors, Hamilton quaternions, NED/FRD transforms, LPF
│   ├── modules/
│   │   ├── sensor_processing/       # Calibration, filtering, range/NaN & gap checks
│   │   ├── state_estimator/         # Delayed-horizon 17-state ESKF + output predictor + terrain height
│   │   ├── mission_manager/         # Preloaded 16-waypoint route & capture sequencing
│   │   ├── perception/              # 18-sector tilt-compensated clearance ring
│   │   ├── local_avoidance/         # 9-candidate swept-width reactive detour evaluator
│   │   ├── trajectory_tracker/      # Cascaded position/velocity tracker + anti-windup
│   │   ├── flight_stabilizer/       # Inner attitude/rate loop, Quad-X mixer, final safety gate
│   │   └── mission_supervisor/      # 9-state capability FSM & authority epochs
│   ├── runtime/                     # Static wiring of modules to channels & task step functions
│   └── logging/                     # Little-endian UAVLOG02 binary log + IEEE CRC-32 codec
├── platform/                        # Swappable OS, clock & scheduling backends (link-time swap)
│   ├── stm32h7_freertos/            # FreeRTOS static tasks, 2.5 ms TIM ISR, DMA/D-Cache, MAVLink UART
│   └── desktop_sil/                 # Desktop VirtualClock, VirtualScheduler, replay & physics bridge
├── drivers/                         # STM32H753 peripheral drivers (compiled ONLY for MCU builds)
│   ├── imu_spi_dma/                 # 800 Hz IMU SPI + DMA
│   ├── optical_flow/                # Optical flow sensor
│   ├── tof_ranging/                 # Downward, multizone (4x4) & directional ToFs
│   ├── baro_mag/                    # Barometer & magnetometer
│   ├── camera_jpeg/                 # Chunked JPEG camera DMA
│   └── sdmmc_storage/               # SDMMC1 4-bit non-blocking block writer
├── sim/                             # Desktop-only physics & virtual world (never compiled for MCU)
│   ├── warehouse_world/             # Aisles, racks, pallets, unexpected obstacles, magnetic zones
│   ├── quadrotor_plant/             # 6-DOF rigid-body dynamics & ground contact
│   └── synthetic_sensors/           # Noise, bias, delay, dropout & pallet-step models
└── tests/                           # Unit contracts, sanitizers, fault injection & SIL regression
```

### Simulation & Replay (SIL / HITL)

```mermaid
%% title: Shared flight core across binary replay, desktop SIL, and target HITL
flowchart LR
    subgraph REP["Deterministic Binary Replay (Host)"]
        R1["Recorded Log<br/>UAVLOG02 + CRC-32"] --> R2["Log Decoder<br/>Ordered events"]
        R2 -- "Sensor events" --> R4["Shared Flight Core<br/>core/"]
        R3["ReplayClock"] -. "now_us()" .-> R4
        R4 --> R5["Zero Divergence<br/>(Bit-Exact Target)"]
    end

    subgraph LOOP["Closed-Loop SIL (Host) or Target HITL (PC ↔ STM32H753)"]
        SIM1["6-DOF Warehouse<br/>Physics (sim/)"] --> SIM2["Synthetic<br/>Sensors"]
        SIM2 -- "SIL FIFO / HITL USB-SPI" --> C1["Platform &<br/>Scheduler"]
        C1 --> C2["Shared Flight Core<br/>core/"] --> C3["Actuator Sink<br/>(HITL props inhibited)"]
        C3 -- "4-motor command" --> SIM1
    end
```

- **STM32H753 (`cmake --preset stm32h753`):** Cross-compiles `core/` with `-fno-exceptions -fno-rtti -Wl,--wrap=malloc` against `platform/stm32h7_freertos/`, `drivers/`, and `board/stm32h753.ld` (`sim/` excluded).
- **Desktop SIL & Replay (`cmake --preset desktop-sil`):** Compiles identical `core/` natively against `platform/desktop_sil/` and `sim/` (or a decoded binary log); see the companion SIL implementation and interactive demo at [github.com/Pavithran-R/microuav_flight_controller](https://github.com/Pavithran-R/microuav_flight_controller).
- **Target Hardware-in-the-Loop (HITL, open gate):** Runs real FreeRTOS + `core/` on silicon with 800 Hz simulated sensors over USB/SPI DMA and propellers electrically inhibited.

*The Hardware Support Layer has now acquired and timestamped sensor samples. Next, the Software Infrastructure Layer explains how software exchanges those samples safely across tasks.*

## 4. Data Transfer & IPC

- **Concurrency challenge:** On a single-core MCU, the 400 Hz flight stabilizer (`Fast`) can preempt a slower task (`Guidance`, 50 Hz) right in the middle of writing a command.
- **Why mutexes are avoided:** Placing a mutex around shared state would force `Fast` to wait behind a slower task, introducing flight jitter and priority inversion.
- **Design rule (zero mutexes, zero heap, zero ROS/DDS):** Every channel is statically allocated with a fixed size, enforces **strictly one writer**, and selects the simplest lock-free mechanism for its writer/reader priority direction.

### Lock-Free Communication Channels

**Channel Selection by Communication Pattern:**

| Communication Pattern | Operating Principle | C++17 Primitive | Design Rationale |
|---|---|---|---|
| **Same-task handoff** | Direct reference call | Direct C++ call | Zero synchronization overhead and zero copies |
| **Slow writer → fast reader** | Alternating dual-slot switch | `DoubleBufferSnapshot<T>` | Fast always reads a completed slot — never a half-written command |
| **Fast writer → slow readers** | Version-stamped atomic snapshot | `SeqlockSnapshot<T>` | Fast never blocks or masks IRQs; slow readers retry if preempted |
| **Ordered streams & commands** | Fixed single-producer ring queue | `StaticFifo<T, N>` | Preserves arrival order; drops newest and increments a counter if full |
| **Emergency abort** | One-way atomic safety latch | `UrgentAbortLatch` | Bypasses slow tasks and SD stalls to trigger phase-dependent fallback; cleared only when disarmed on ground |
| **Binary flight logs** | Dedicated per-task byte ring | `FramedSpscByteRing` | One writer per ring (no shared producer lock); never blocks on microSD |

![Step-by-step read and write protocols of DoubleBufferSnapshot, SeqlockSnapshot, and UrgentAbortLatch](assets/ipc_primitives.svg)

**1. `DoubleBufferSnapshot` — Dual-Slot Switch *(Slow Writer → Fast Reader)***
- **How it works:** Maintains two static slots (`slots_[2]`) and one atomic index (`active_`).
- **Torn-read protection:** The slow writer (`Guidance`, 50 Hz) writes strictly into the inactive slot, then flips `active_` with a single `release` store—leaving the active slot untouched if `Fast` preempts mid-write.
- **Timing contract:** On a single core, `Fast` (400 Hz) finishes copying the active slot in < 1 ms, well before `Guidance` runs again (20 ms). Not intended for multi-core single-producer/multi-consumer (SPMC) use.

<details class="source-detail">
<summary>View C++17 implementation (<code>DoubleBufferSnapshot</code>)</summary>

```cpp
// DoubleBufferSnapshot — valid for single slow writer -> higher-priority single-core reader
template <typename T>
class DoubleBufferSnapshot {
    T slots_[2]{};
    std::atomic<std::uint8_t> active_{0};
public:
    void publish(const T& v) noexcept {
        const auto next = static_cast<std::uint8_t>(1u - active_.load(std::memory_order_relaxed));
        slots_[next] = v;                                       // write strictly to inactive slot
        active_.store(next, std::memory_order_release);         // atomic index flip
    }
    T read() const noexcept {
        return slots_[active_.load(std::memory_order_acquire)]; // bounded fixed-size copy before writer resumes
    }
};
```

</details>

**2. `SeqlockSnapshot` — Version-Stamped Snapshot *(Fast Writer → Slower Readers)***
- **How it works:** `Fast` (400 Hz) increments an atomic 32-bit counter (`seq_`) to **odd** before writing, copies 32-bit atomic payload words (`acq_rel`/`release` fences), then increments `seq_` to **even** when finished.
- **Torn-read protection:** Slower readers load `seq_` before and after copying; if both values are identical and even, the snapshot is coherent—otherwise the reader retries.
- **Bounded fallback:** Retries are capped at 16 attempts (avoiding `BASEPRI` interrupt masking); if exhausted, the consumer reuses its cached copy only while `now_us ≤ valid_until_us`, else invalidates the input.

<details class="source-detail">
<summary>View C++17 implementation (<code>SeqlockSnapshot</code>)</summary>

```cpp
// Atomic-word SeqlockSnapshot — fast-writer -> slower readers, zero BASEPRI interrupt masking
template <typename T>
class SeqlockSnapshot {
    static_assert(std::is_trivially_copyable_v<T> && (sizeof(T) % 4u == 0u));
    static constexpr std::size_t kWords = sizeof(T) / 4u;
    std::atomic<std::uint32_t> seq_{0};                         // even = stable, odd = writing
    std::atomic<std::uint32_t> words_[kWords]{};
public:
    void publish(const T& v) noexcept {
        std::uint32_t buf[kWords];
        std::memcpy(buf, &v, sizeof(T));
        const auto s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1u, std::memory_order_relaxed);          // odd: write started
        std::atomic_thread_fence(std::memory_order_acq_rel);    // keep payload stores after odd mark
        for (std::size_t i = 0; i < kWords; ++i) words_[i].store(buf[i], std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);    // finish payload stores before even mark
        seq_.store(s + 2u, std::memory_order_relaxed);          // even: coherent snapshot
    }
    bool read(T& out) const noexcept {
        std::uint32_t buf[kWords];
        for (int attempt = 0; attempt < 16; ++attempt) {        // bounded retries
            const auto s1 = seq_.load(std::memory_order_acquire);
            if ((s1 & 1u) != 0u || s1 == 0u) continue;
            for (std::size_t i = 0; i < kWords; ++i) buf[i] = words_[i].load(std::memory_order_relaxed);
            std::atomic_thread_fence(std::memory_order_acquire);
            if (s1 == seq_.load(std::memory_order_relaxed)) { std::memcpy(&out, buf, sizeof(T)); return true; }
        }
        return false; // consumer reuses cached copy only if still fresh, else invalidates input
    }
};
```

</details>

**3. `UrgentAbortLatch` — One-Way Safety Latch *(UART RX IRQ → Fast & Supervisor)***
- **How it works:** After verifying a signed emergency-abort packet, the UART RX idle ISR stores the 64-bit timestamp (`ts_lo_`, `ts_hi_`) and sets `latched_ = true` (`release`).
- **Immediate bypass:** Both `Fast` (400 Hz) and `Supervisor` (50 Hz) read `is_latched()` directly—bypassing planning queues and microSD stalls completely.
- **Ground-only reset:** Once asserted, the latch cannot be cleared in flight; it resets only when the drone is disarmed on the ground.

<details class="source-detail">
<summary>View C++17 implementation (<code>UrgentAbortLatch</code>)</summary>

```cpp
// 32-bit Cortex-M7 UrgentAbortLatch (single writer: UART RX Idle IRQ; cleared only when disarmed on ground)
class UrgentAbortLatch {
    std::atomic<bool>          latched_{false};
    std::atomic<std::uint32_t> ts_lo_{0}, ts_hi_{0}; // recorded once for post-flight abort latency audit
public:
    void latch(TimeUs now_us) noexcept {
        if (latched_.load(std::memory_order_relaxed)) return;
        ts_lo_.store(static_cast<std::uint32_t>(now_us & 0xFFFFFFFFu), std::memory_order_relaxed);
        ts_hi_.store(static_cast<std::uint32_t>(now_us >> 32u),        std::memory_order_relaxed);
        latched_.store(true, std::memory_order_release);
    }
    bool is_latched() const noexcept { return latched_.load(std::memory_order_acquire); }
    // Called only by Supervisor when disarmed on ground (with UART RX abort IRQ masked across clear)
    void clear_disarmed_on_ground() noexcept { latched_.store(false, std::memory_order_release); }
};
```

</details>

**4. `StaticFifo` & `AttitudeHistoryRing` — Ordered Queues & Tilt History**
- **`StaticFifo<T, N>`:** Single-producer ring queue for ordered sensor and operator-command streams; drops newest and increments an overflow counter when full rather than blocking.
- **`AttitudeHistoryRing<16>`:** Rolling buffer of recent drone tilts (16 poses over 75 ms at 200 Hz) published via `SeqlockSnapshot` so `Avoidance` can tilt-level obstacle ToF rays at their exact capture timestamp.

#### Architectural Decision — Lock-Free Typed IPC *(vs. Established Autopilots)*

| Decision Aspect | Details |
|---|---|
| **Requirement** | Deterministic, zero-heap cross-task exchange across 7 tasks (10–400 Hz) with zero ROS/DDS, avoiding interrupt masking (`BASEPRI` disabled during snapshots) to keep IMU timing predictable. |
| **Alternatives Considered** | <ul class="tbl-list"><li><strong>PX4 uORB</strong> (<code>src/modules/uorb</code>): topic pub/sub with poll/copy, relies on NuttX VFS/locks.</li><li><strong>FreeRTOS <code>xQueue</code></strong>: copies every item inside critical sections, masking interrupts.</li><li><strong>Mutex-protected structs</strong>: risks priority inversion when <code>Fast</code> reads from <code>Guidance</code>.</li></ul> |
| **Selected Mechanism** | <ul class="tbl-list"><li><strong>Ordered streams:</strong> single-producer <code>StaticFifo&lt;T, N&gt;</code> (atomic release/acquire).</li><li><strong>Fast → slow snapshots:</strong> atomic-fenced 32-bit <code>SeqlockSnapshot&lt;T&gt;</code>.</li><li><strong>Slow → fast snapshots:</strong> wait-free <code>DoubleBufferSnapshot&lt;T&gt;</code>.</li><li><strong>Emergency abort &amp; logs:</strong> 32-bit <code>UrgentAbortLatch</code> + per-task <code>FramedSpscByteRing</code>.</li><li><em>Origin:</em> Adapted from Linux kernel seqlock &amp; NASA F´ typed ports, tailored for single-core Cortex-M7.</li></ul> |
| **Trade-offs & Verification** | <ul class="tbl-list"><li><strong>Benefit:</strong> Avoids mutex-induced blocking and priority inversion in defined paths (~4 KiB active typed channels within a 32 KiB D2 SRAM reservation in <a href="#10-1-memory-flash-budgets">§10.1</a>).</li><li><strong>Cost:</strong> Explicit direction rules (<code>Seqlock</code> vs <code>DoubleBuffer</code>) and fixed compile-time struct sizes.</li><li><strong>Verification approach:</strong> C++17 <code>static_assert</code> size ceilings, concurrency sanitizer tests, ARM M7 <code>--wrap=malloc</code> link checks, and DMA coherency testing.</li></ul> |

### Data Exchange Map

Read the system-wide channel map below along **three clear paths**:

- **Path 1 — Sensing & State Broadcast (Blue / Purple, left side):** Hardware drivers feed raw sensor queues into `Fast` and `Sensor`; `Fast` estimates pose and broadcasts `VehicleState` outward to slower tasks via versioned snapshots (`Seqlock`).
- **Path 2 — Flight Command Pipeline (Green, right of center):** `Mission` (10 Hz) → `Avoidance` (25 Hz) → `Guidance` (50 Hz) → `Fast` (400 Hz). Every slow-to-fast command uses a dual-slot switch (`DoubleBuffer`) so commands are never torn.
- **Path 3 — Isolated Safety & Storage (Red / Orange dashed, right & bottom):** Validated UART aborts trip `AbortLatch` straight into `Fast`, while all 6 flight and telemetry tasks write binary logs into dedicated per-task rings drained solely by `Storage`.

![Subsystem-to-subsystem data exchange map organized into three clear paths](assets/data_exchange_map.svg)

**Complete Inter-Task Channel Directory** *(task scheduling in [Chapter 8](#8-execution-concurrency); SRAM banks in [Chapter 10](#10-resource-timing-analysis)):*

| Producer (Task) | Consumer(s) (Task) | Data Shared | IPC Channel | Rate & Freshness |
|---|---|---|---|---|
| **IMU SPI DMA ISR** *(Hardware)* | **Sensor Processing** *(Fast)* | `ImuRawSample` (32 B) | `StaticFifo` (8 slots) | 800 Hz, drop-newest on overflow |
| **Sensor Processing** *(Fast)* | **State Estimation** & **Stabilization** *(Fast)* | `ImuIncrement` (40 B), filtered gyro (`Vec3f`) | Direct call *(same task)* | 400 Hz (≤ 4/tick), gyro age ≤ 5 ms |
| **Sensor Processing** *(Sensor)* | **State Estimation** *(Fast)* | `AidingSample` (40 B — flow, ToF, baro, mag) | 4× `StaticFifo` (8–16 slots) | 25–100 Hz, lag gate ≤ 65 ms |
| **Sensor Processing** *(Sensor)* | **Environmental Perception** *(Avoidance)* | `RangeObservation` (96 B — obstacle ToFs) | `SeqlockSnapshot` | 50 Hz, age ≤ 100 ms |
| **State Estimation** *(Fast)* | **Flight Stabilization** *(Fast)* | `VehicleState` (128 B) | Direct call *(same task)* | 400 Hz, current-time predicted |
| **State Estimation** *(Fast)* | **Mission, Perception, Avoidance, Tracking, Supervisor & Telemetry** *(slower tasks)* | `VehicleState` (128 B) | `SeqlockSnapshot` *(fan-out)* | 400 Hz write, age ≤ 10 ms |
| **State Estimation** *(Fast)* | **Environmental Perception** *(Avoidance)* | Attitude history (528 B, 16 poses) | `SeqlockSnapshot<AttitudeHistoryRing>` | 200 Hz write (5 ms step, 75 ms span) |
| **Environmental Perception** *(Avoidance)* | **Local Obstacle Avoidance** *(Avoidance)* | `const ClearanceModel&` (336 B, 18 sectors) | Direct call *(same task)* | 25 Hz, sector age ≤ 100 ms |
| **Mission Manager** *(Mission)* | **Local Obstacle Avoidance** *(Avoidance)* | `NominalReference` (104 B) | `DoubleBufferSnapshot` | 10 Hz, age ≤ 250 ms |
| **Local Obstacle Avoidance** *(Avoidance)* | **Trajectory Tracking** & **Supervisor** *(Guidance)* | `LocalReference` (104 B), `AvoidanceStatus` | `DoubleBufferSnapshot` | 25 Hz, inherited expiry ≤ 100 ms |
| **Mission Supervisor** *(Guidance)* | **Mission, Avoidance, Telemetry** & **Actuator Gate** *(Fast)* | `ModeDirective` (56 B, `mode_epoch`) | `SeqlockSnapshot` (Mission/Avoidance/Telemetry); `DoubleBufferSnapshot` (Fast) | 50 Hz, heartbeat ≤ 100 ms |
| **Trajectory Tracking** *(Guidance)* | **Flight Stabilization** *(Fast)* | `GuidanceBundle` (88 B, setpoint + epochs) | `DoubleBufferSnapshot` | 50 Hz, age ≤ 40 ms & inherited expiry |
| **Flight Stabilization** *(Fast)* | **Trajectory Tracking, Supervisor** *(Guidance)* & **Telemetry** | `ControlStatus` (56 B, saturation & gate flags) | `SeqlockSnapshot` | 400 Hz, age ≤ 10 ms |
| **Guidance, Avoidance & Tasks** | **Telemetry** *(Low priority)* | `HealthSummary` (min clearance, sensor age) & drop/overrun counters | `SeqlockSnapshot` + relaxed atomics *(never `DoubleBuffer` from higher-prio writer)* | 25–50 Hz update, 5–10 Hz TX |
| **UART RX Idle IRQ** *(Tier 2 ISR)* | **Stabilization Gate** *(Fast)* & **Supervisor** *(Guidance)* | Emergency abort latch (32-bit atomic) | `UrgentAbortLatch` *(direct lock-free read)* | Event-driven, 4.45 ms analytical (≪ 15 ms limit) |
| **Telemetry** *(Telemetry)* | **Supervisor** *(Guidance)* | Non-urgent operator commands (Arm / Start / Route) | `StaticFifo` *(strict Single-Producer Single-Consumer, SPSC)* | 100 Hz poll, disarmed-only route upload |
| **Mission Manager** *(Mission)* ↔ **Storage** | **Storage & Payload** ↔ **Mission Manager** | `CameraCaptureRequest` (32 B) & persist status | `StaticFifo` (4 slots, request) + `DoubleBufferSnapshot` (Storage → Mission status) | Event-driven at waypoints |
| **All Flight & Telemetry Tasks** | **Storage & Payload** *(Storage)* | Binary `UAVLOG02` log/replay frames | 6× `FramedSpscByteRing` (sizes in [§9.1](#9-1-binary-logging)) | Non-blocking drop on overflow |

### Data Contracts & Actuator Gate

- **Coordinate & math conventions:** `LocalNed` (launch-anchored North-East-Down, altitude = −z), `BodyFrd` (body Forward-Right-Down), Hamilton quaternions, and SI units.
- **Safety metadata:** Dual timestamps (`sample_time_us` / `publish_time_us`), shrinking expiry (`valid_until = min(upstream, local)`), live `mode_epoch` / `state_reset_epoch`, and compile-time `static_assert` size ceilings.

![Typed message hierarchy and shared reference headers](assets/message_contracts.svg)

- **Why a final gate at 400 Hz:** Even if an upstream planner stalls, sends an outdated mode command, or loses a sensor mid-flight, `Fast` never blindly forwards commands to the four ESCs.
- **Fail-fast rule:** On every 2.5 ms cycle, `validate_reference()` runs six ordered checks below and short-circuits to phase-dependent fallback behavior on the very first failure (logging the exact rejection code).

![Fail-fast six-check actuator safety gate before 400 Hz motor output](assets/actuator_gate.svg)

*With hardware access (HSL) and typed communication channels (Software Infrastructure) in place, we now follow real sensor measurements upward into the Autonomy Application.*

## 5. Sensing & State Estimation

### 5.1 Sensor Processing

- **Why conditioning is split across two tasks:** The drone needs fresh gyroscope readings 400 times per second to stay upright and cannot wait behind slower I2C rangefinders or barometers. IMU conditioning therefore runs inside `Fast` (400 Hz, draining up to 4 raw samples per tick), while optical flow, rangefinders, barometer, and compass run in `Sensor` (100 Hz).
- **What every reading must pass:** Before any downstream algorithm sees a sample, Sensor Processing checks for NaN/saturation, applies calibration offsets, rotates readings into the drone's `BodyFrd` axes, and filters high-frequency vibration. Invalid gyro readings immediately trigger motor inhibit; invalid obstacle ToF rays become `Unknown` so avoidance treats them as blocked.

```mermaid
%% title: Sensor Processing split across Fast and Sensor tasks with IPC routing
flowchart LR
    subgraph COND["Sensor Conditioning (Split by Rate)"]
        P_IMU["IMU Conditioning · Fast (400 Hz)<br/>Drain ≤ 4 samples · NaN/sat check<br/>Calibrate · BodyFrd · Gyro LPF"]
        P_AID["Aiding & ToF Conditioning · Sensor (100 Hz)<br/>Flow · Down ToF · Baro · Mag<br/>4×4 & Directional Obstacle ToFs"]
    end

    subgraph CONS["Downstream Consumers"]
        STAB["Flight Stabilization<br/>Fast Task (400 Hz)"]
        EST["State Estimation<br/>Fast Task (400 Hz)"]
        PERC["Environmental Perception<br/>Avoidance Task (25 Hz)"]
    end

    P_IMU -- "Filtered gyro<br/>(direct call)" --> STAB
    P_IMU -- "ImuIncrement<br/>(direct call)" --> EST
    P_AID -- "AidingSample<br/>(4× StaticFifo)" --> EST
    P_AID -- "RangeObservation<br/>(Seqlock · 50 Hz)" --> PERC

    style COND fill:#f8fafc,stroke:#94a3b8,color:#1e293b
    style CONS fill:#f8fafc,stroke:#94a3b8,color:#1e293b
    style P_IMU fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style STAB fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style EST fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style P_AID fill:#e0f2fe,stroke:#0369a1,color:#0c4a6e
    style PERC fill:#ccfbf1,stroke:#0f766e,color:#134e4a
```

### 5.2 State Estimation & Localization

Indoors without GPS, the estimator blends fast inertial motion (800 Hz IMU) with slower optical flow, rangefinder, barometer, and compass updates inside a compact **17-state Delayed-Horizon ESKF** running in `Fast` (400 Hz):

- **1. Why fuse 40 ms in the past (no expensive rewind):** Optical flow, ToF, baro, and compass packets arrive 10–40 ms late over sensor buses. Instead of rewinding and recomputing a covariance matrix every time a late packet shows up, the ESKF maintains its filter state **40 ms behind real time** so delayed readings fuse cleanly at their exact capture timestamp. Measurements that arrive newer than the delayed horizon (`t_sample > t_now - 40 ms`) are held briefly in the aiding queue until the horizon reaches their capture timestamp—keeping measurement arrival time strictly separate from fusion time.
- **2. How the drone still gets a current-time pose:** Immediately after each delayed update, a lightweight forward predictor replays buffered IMU steps from `t_now - 40 ms` up to `t_now` using simple kinematics (no matrix multiplication), publishing current-time pose and velocity in launch-anchored `LocalNed`.
- **3. Why flying over a warehouse pallet does not cause an altitude dive (`h_terrain`):** Crossing a 1 m pallet makes the downward rangefinder suddenly read 1 m closer. A dedicated `h_terrain` state absorbs sudden > 0.35 m ground steps so the drone recognizes the floor stepped up—rather than thinking it dropped in height.
- **4. How bad indoor sensors are rejected:** Low-texture optical flow (`quality < 80`) is gated out; magnetic interference from steel racks or switchgear is rejected while gyros hold heading; and any origin reset bumps `state_reset_epoch` so stale in-flight commands are discarded automatically.

**Estimator Limits & Sensor Gates:**

| Parameter / Gate | Exact Limit | Purpose |
|---|---|---|
| **Filter state & workspace** | 17 states (pos, vel, att, 6 IMU biases, baro offset, `h_terrain`) · 1,156 B covariance | Fits easily inside the 32 KiB DTCM budget |
| **IMU ring & fusion horizon** | 64-slot ring (80 ms) · fusion sits 40 ms behind real time (1.25 ms step) | Leaves 40 ms fusion delay plus 40 ms burst headroom |
| **Late aiding policy** | 0–40 ms: fuse normally · 40–65 ms: inflate noise `R` + gate · > 65 ms: drop | Uses moderately late readings safely while rejecting stale packets |
| **Optical flow gate** | Reject if `quality < 80`, invalid Height Above Ground Level (`HAGL`), or residual > 3.0 m/s | Prevents low-texture drift; triggers `Degraded` descent on loss |
| **Pallet ToF step** | Range jump > 0.35 m absorbed into `h_terrain` (clamped 0.0–5.0 m) | Keeps flying over a 1 m pallet from corrupting room altitude |
| **Compass & tilt history** | Reject magnetic outliers (> 120 s unaided drops `kHeading`) · 16 tilts over 75 ms (200 Hz) | Protects heading near steel racks and levels obstacle rays |

#### Architectural Decision — State Estimation *(vs. Established Autopilots)*

| Decision Aspect | Details |
|---|---|
| **Requirement** | Real-time 6-DOF pose/velocity and pallet terrain-height estimation under GNSS denial, magnetic interference, and 10–40 ms sensor delays inside 32 KiB DTCM. |
| **Alternatives Considered** | <ul class="tbl-list"><li><strong>PX4 <code>ekf2</code></strong> (<code>src/modules/ekf2</code>): 24-state delayed-horizon ESKF + output predictor; heavier RAM/Flash footprint due to GNSS/wind/3D-mag states.</li><li><strong>Crazyflie EKF / Complementary</strong> (<code>src/modules/src/estimator/</code>): ultra-light single-MCU flow+ToF fusion, limited delayed-aiding buffer.</li></ul> |
| **Selected Mechanism** | <ul class="tbl-list"><li><strong>17-state Delayed-Horizon ESKF</strong> running a single 1,156 B covariance at <code>t_now - 40 ms</code> (no rewind).</li><li><strong>Forward kinematic output predictor</strong> replaying buffered IMU steps to <code>t_now</code>, plus an explicit <code>h_terrain</code> state for warehouse pallets.</li><li><em>Origin:</em> Adapted from PX4 <code>ekf2</code>, trimmed of GNSS/wind/3D-mag states to fit 32 KiB DTCM.</li></ul> |
| **Trade-offs & Verification** | <ul class="tbl-list"><li><strong>Benefit:</strong> Avoids expensive covariance rewinds (~70k-cycle target budget) while handling 40–65 ms late aiding cleanly.</li><li><strong>Cost:</strong> Relative indoor navigation only (requires ≤ 120 m route extent).</li><li><strong>Verification approach:</strong> Pallet-step, magnetic-anomaly, optical-flow loss, and 65 ms lag-gate scenarios in simulation and bench testing.</li></ul> |

```mermaid
%% title: Delayed-horizon 17-state ESKF (t_now - 40 ms) and current-time output predictor
flowchart TD
    subgraph S1["1. Inputs & 80 ms IMU Buffer"]
        IMU["IMU (800 Hz · gap fault > 50 ms)<br/>→ 64-Slot IMU Ring (80 ms)"]
        AID["Delayed Aiding (4× StaticFifo)<br/>0–40 ms: fuse · 40–65 ms: inflate R · > 65 ms: reject"]
    end

    subgraph S2["2. Delayed Horizon (t_now - 40 ms)"]
        ESKF["Delayed-Horizon ESKF (no rewind)<br/>Flow gate · Pallet ToF → h_terrain · Compass gate"]
    end

    subgraph S3["3. Forward Predict (to t_now)"]
        PRED["Current-Time Predictor<br/>Kinematic replay of buffered IMU steps (no matrix multiply)"]
    end

    subgraph S4["4. Outputs (Fast Task)"]
        OUT["VehicleState (400 Hz) · AttitudeHistoryRing (200 Hz)<br/>Capability flags & state_reset_epoch"]
    end

    IMU -- "Buffered [t_horizon .. t_now]" --> PRED
    IMU -- "Delayed step at t_now - 40 ms" --> ESKF
    AID --> ESKF
    ESKF -- "Corrected horizon state" --> PRED
    PRED --> OUT

    style S1 fill:#f8fafc,stroke:#94a3b8,color:#1e293b
    style S2 fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style S3 fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style S4 fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style IMU fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style AID fill:#e0f2fe,stroke:#0369a1,color:#0c4a6e
    style ESKF fill:#ffffff,stroke:#b91c1c,color:#7f1d1d
    style PRED fill:#ffffff,stroke:#b91c1c,color:#7f1d1d
    style OUT fill:#ffffff,stroke:#b91c1c,color:#7f1d1d
```

```mermaid
%% title: Time-aligned delayed-horizon fusion and forward prediction during one 400 Hz tick
sequenceDiagram
    participant FIFO as Aiding FIFOs<br/>(from Sensor)
    participant GATE as Lag & Fault Gate<br/>(Fast · 400 Hz)
    participant ESKF as Delayed ESKF<br/>(at t_now - 40 ms)
    participant PRED as Forward Predictor<br/>(t_horizon → t_now)

    Note over GATE,PRED: Fast tick at t_now (horizon sits at t_now - 40 ms)
    FIFO->>GATE: Pop ≤ 1 sample/source (timestamp t_sample)
    alt Lag 0–40 ms (nominal window)
        GATE->>ESKF: Fuse at matching horizon step (nominal noise R)
    else Lag 40–65 ms (moderately late)
        GATE->>ESKF: Inflate measurement noise R + innovation gate
    else Lag > 65 ms (too stale)
        GATE->>GATE: Reject sample & increment rejected_aiding_
    end
    ESKF->>PRED: Corrected state at t_now - 40 ms (no covariance rewind)
    PRED->>PRED: Replay buffered IMU increments [t_horizon .. t_now]
    Note over PRED: Publish current-time VehicleState (400 Hz) & AttitudeHistory (200 Hz)
```

```mermaid
%% title: Indoor sensor fault gating, pallet terrain absorption, and capability flags
flowchart LR
    IN["Incoming Aiding Sample<br/>(after lag check)<br/>Flow · Down ToF · Baro · Mag"]

    FL{"Optical Flow<br/>quality ≥ 80 &amp;<br/>residual ≤ 3.0 m/s?"}
    FL_OK["Fuse horizontal velocity<br/>(v_xy = flow × HAGL)"]
    FL_BAD["Reject flow · drop kHorizVel<br/>→ Supervisor enters Degraded"]

    TOF{"Downward ToF<br/>|Δrange| > 0.35 m<br/>(pallet edge)?"}
    TOF_PAL["Absorb step into h_terrain<br/>(room altitude stays smooth)"]
    TOF_OK["Fuse room altitude z<br/>(baro offset tracks slow drift)"]

    MAG{"Magnetometer<br/>norm &amp; yaw<br/>innovation valid?"}
    MAG_OK["Fuse heading update<br/>(reset unaided yaw timer)"]
    MAG_BAD["Reject magnetic outlier<br/>Hold yaw on gyro · > 120 s drops kHeading"]

    IN --> FL
    IN --> TOF
    IN --> MAG

    FL -- "Yes" --> FL_OK
    FL -- "No" --> FL_BAD
    TOF -- "Yes" --> TOF_PAL
    TOF -- "No" --> TOF_OK
    MAG -- "Yes" --> MAG_OK
    MAG -- "No" --> MAG_BAD

    style IN fill:#e0f2fe,stroke:#0369a1,color:#0c4a6e
    style FL_OK fill:#dcfce7,stroke:#15803d,color:#14532d
    style TOF_OK fill:#dcfce7,stroke:#15803d,color:#14532d
    style TOF_PAL fill:#ede9fe,stroke:#6d28d9,color:#4c1d95
    style MAG_OK fill:#dcfce7,stroke:#15803d,color:#14532d
    style FL_BAD fill:#fee2e2,stroke:#dc2626,color:#991b1b
    style MAG_BAD fill:#fef3c7,stroke:#b45309,color:#78350f
```

<details class="source-detail">
<summary>Show estimation model &amp; equations (17-state vector, pallet step, lag deweighting)</summary>

```text
1. 17-State Error Vector (in launch-anchored LocalNed, single 1,156 B covariance at t_now - 40 ms):
   x = [ p_ned(3), v_ned(3), delta_theta(3), b_gyro(3), b_accel(3), b_baro(1), h_terrain(1) ]

2. Optical-Flow Horizontal Velocity Measurement:
   HAGL  = clamp((-p_z) - h_terrain, 0.05 m, 5.0 m)
   v_xy  = (omega_flow - omega_gyro_comp) * HAGL
   Gate: reject if quality < 80, HAGL invalid, or |innovation| > 3.0 m/s

3. Downward ToF Pallet-Step Absorption (protects room altitude z):
   z_predicted_agl = (-p_z) - h_terrain
   If |d_tof * cos(roll) * cos(pitch) - z_predicted_agl| > 0.35 m and |v_z| < 0.8 m/s:
       h_terrain <- clamp((-p_z) - d_tof_leveled, 0.0 m, 5.0 m)   # absorb pallet height
   Else:
       fuse d_tof_leveled into room altitude (-p_z)

4. Late-Measurement Weighting (40–65 ms late aiding window):
   - Inflate measurement noise covariance R proportionally with excess lag (excess = (lag_ms - 40.0) / 25.0)
     and apply an innovation gate (reducing Kalman gain naturally).
   - Above 65 ms: reject sample and increment rejected_aiding_

5. Zero-Rewind Kinematic Forward Prediction (t_horizon -> t_now):
   Replay buffered IMU increments (<= 32 steps @ 800 Hz) using bias-corrected gyro/accel:
   q_{k+1} = q_k * Exp((omega_k - b_gyro) * dt)
   v_{k+1} = v_k + (R(q_k) * (a_k - b_accel) + g_ned) * dt
   p_{k+1} = p_k + v_k * dt + 0.5 * a_ned * dt^2
```

</details>

```mermaid
%% title: Single-writer lock-free VehicleState snapshot fan-out from Fast to slower tasks
flowchart LR
    W["State Estimation<br/>Fast Task · 400 Hz<br/>Single writer"]
    SNAP["SeqlockSnapshot&lt;VehicleState&gt;<br/>400 Hz write · atomic-word fences"]

    R1["Mission Manager<br/>Mission · 10 Hz"]
    R2["Environmental Perception<br/>Avoidance · 25 Hz"]
    R3["Local Obstacle Avoidance<br/>Avoidance · 25 Hz"]
    R4["Trajectory Tracking<br/>Guidance · 50 Hz"]
    R5["Mission Supervisor<br/>Guidance · 50 Hz"]

    W -- "VehicleState" --> SNAP
    SNAP -- "10 Hz read" --> R1
    SNAP -- "25 Hz read" --> R2
    SNAP -- "25 Hz read" --> R3
    SNAP -- "50 Hz read" --> R4
    SNAP -- "50 Hz read" --> R5

    style W fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style R1 fill:#f1f5f9,stroke:#475569,color:#1e293b
    style R2 fill:#ccfbf1,stroke:#0f766e,color:#134e4a
    style R3 fill:#ccfbf1,stroke:#0f766e,color:#134e4a
    style R4 fill:#ede9fe,stroke:#6d28d9,color:#4c1d95
    style R5 fill:#ede9fe,stroke:#6d28d9,color:#4c1d95
```

### 5.3 Environmental Perception

- **1. Fresh 18-sector clearance ring instead of a drifting 3D map:** Persistent indoor 3D maps consume heavy RAM and warp whenever odometry drifts. Instead, `Avoidance` (25 Hz) rebuilds a stateless 18-sector body-leveled `ClearanceModel` (336 B: 16 horizontal 22.5° wedges plus up and down) every cycle from recent ToF echoes.
- **2. Tilt compensation at the exact capture instant:** When the drone pitches forward to accelerate, a forward ToF tilts toward the floor. Perception looks up the drone's exact roll and pitch at each ray's `sample_time_us` (from the 200 Hz `AttitudeHistoryRing`) to project rays horizontally and keep the closest measured distance per sector.
- **3. Fail-safe reset to `Unknown`:** Any sector that ages out, falls in a blind spot, misses a pose match (|Δt| > 25 ms), or is swept past by a fast yaw turn (> 22.5°) immediately reverts to `Unknown`—treated conservatively as blocked (≤ 100 ms freshness ceiling).

```mermaid
%% title: End-to-end transformation from 4×4 ToF observations through 18-sector clearance to LocalReference
flowchart TD
    TOF["Sensor Processing<br/>(Sensor · 100 Hz / 50 Hz ToF)"]
    ATT["State Estimation (200 Hz)<br/>AttitudeHistoryRing"]

    subgraph AVD_TASK["Avoidance Task (25 Hz)"]
        VAL["1. Tilt-Compensate & Validate<br/>Level rays at sample_time_us · reject if gap > 25 ms"]
        SEC["2. 18-Sector ClearanceModel<br/>Keep min distance/sector · yaw > 22.5° or expired → Unknown"]
        AVD["3. Local Obstacle Avoidance<br/>Evaluate 9 swept-width candidates · Unknown blocks candidate"]
        VAL --> SEC --> AVD
    end

    OUT["Feasible → LocalReference | Infeasible → Supervisor Hold<br/>(DoubleBuffer → Guidance · 50 Hz)"]

    TOF -- "SeqlockSnapshot" --> VAL
    ATT -- "SeqlockSnapshot" --> VAL
    AVD --> OUT

    style TOF fill:#e0f2fe,stroke:#0369a1,color:#0c4a6e
    style ATT fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style AVD_TASK fill:#ccfbf1,stroke:#0f766e,color:#134e4a
    style VAL fill:#ffffff,stroke:#0f766e,color:#134e4a
    style SEC fill:#ffffff,stroke:#0f766e,color:#134e4a
    style AVD fill:#ffffff,stroke:#0f766e,color:#134e4a
    style OUT fill:#ede9fe,stroke:#6d28d9,color:#4c1d95
```

<details class="source-detail">
<summary>Show ray-leveling &amp; sector-binning calculation</summary>

```text
1. Tilt Lookup at Sensor Sample Time:
   Lookup (roll, pitch) at t_sample from 200 Hz AttitudeHistoryRing (75 ms span).
   Reject ray to Unknown if |t_sample - t_nearest_pose| > 25 ms or seqlock read fails.

2. Body-Leveled Projection (removes roll/pitch tilt, keeps body heading):
   r_level = R_roll_pitch(roll, pitch) * r_body_frd

3. 18-Sector Binning (minimum measured range wins per sector):
   If elevation > +45 deg:   sector = 16 (Up / overhead duct check)
   If elevation < -45 deg:   sector = 17 (Down / floor & pallet check)
   Else (horizontal ring):   az = atan2(r_level.y, r_level.x)  in [-pi, +pi)
                             sector = floor((az + 11.25 deg) / 22.5 deg) mod 16
   sector.min_dist = min(sector.min_dist, ||r_level||)

4. Fail-Safe Invalidation to Unknown:
   If |delta_yaw_since_sample| > 22.5 deg or (t_now - sector.sample_time) > expiry_limit:
       sector.state = Unknown   # avoidance treats Unknown conservatively as blocked
```

</details>

*With current drone state and a fresh 18-sector clearance ring available, Chapter 6 turns awareness into waypoint and obstacle-detour decisions.*

## 6. Decision Making

### 6.1 Mission Management

- **Preloaded, flight-frozen route:** `Mission` (10 Hz) decides *where the drone wants to go next* along up to 16 preloaded waypoints (504 B), publishing a short-lived `NominalReference` (250 ms expiry) to `Avoidance`. Routes are uploaded and validated while disarmed, then frozen during flight so nothing can alter waypoints mid-air.
- **Decoupled photo capture:** At inspection stops, `Mission` posts a `CameraCaptureRequest` to `Storage` and keeps refreshing a hover reference until `Storage` confirms the JPEG is saved to microSD (or exhausts 2 retries), so slow disk writes never stall navigation.

```mermaid
%% title: Mission waypoint progression and decoupled inspection image capture sequence
sequenceDiagram
    participant Est as State Estimator<br/>(Fast · 400 Hz)
    participant Mis as Mission Manager<br/>(Mission · 10 Hz)
    participant Avd as Local Avoidance<br/>(Avoidance · 25 Hz)
    participant Stor as Storage & Payload<br/>(Storage · 50 Hz)

    loop Along aisle (10 Hz)
        Est-->>Mis: VehicleState (Seqlock)
        Mis->>Avd: NominalReference (DoubleBuffer · valid 250 ms)
    end
    Note over Mis: Reaches inspection waypoint
    Mis->>Stor: CameraCaptureRequest (StaticFifo)
    loop While waiting for capture (10 Hz)
        Mis->>Avd: Refresh hover NominalReference (keeps 250 ms expiry alive)
    end
    alt Persisted within timeout
        Stor-->>Mis: CaptureStatus::Persisted (Status snapshot)
    else Timeout after 2 retries
        Stor-->>Mis: CaptureStatus::Skipped (logged)
    end
    Mis->>Avd: Advance NominalReference to next waypoint
```

### 6.2 Local Obstacle Avoidance

- **Nine fixed candidate moves every 40 ms:** Rather than running an expensive search tree, `Avoidance` (25 Hz) checks 9 fixed lanes—straight, slowed, three angled detours on each side, and a controlled stop—keeping CPU time constant and bounded (≤ 0.90 ms).
- **Braking distance & conservative unknowns:** A lane is allowed only if observed clearance exceeds the drone's required stopping distance (`d_stop`) across its full swept width; unobserved (`Unknown`) sectors block just like solid racks, and sticky-side hysteresis prevents left/right oscillation around pillars.
- **Overhead protection & defined fallback:** Avoidance also checks up/down clearance against overhead ducts or low hazards; if every lane is blocked—or a braking hold (`BrakingHold`) makes no progress—Supervisor switches cleanly to `Hold` and lands on timeout.

**Candidate Maneuvers & Sensor Coverage** *(runs at 25 Hz; acceleration capped at 2.5 m/s²; inherited `valid_until` ≤ 100 ms; exact stopping formula in "Show candidate scoring & stopping-distance calculation" below)*:

| Maneuver | Direction & Speed | Sensor Checking That Path |
|---|---|---|
| **Cruise / Slow** | Straight ahead (0° at 100% or 50% speed) | Forward 4×4 multizone ToF (front sector + adjacent side guards) |
| **Moderate Detour** | ±26° at 70% speed, or ±49° at 55% speed | Forward 4×4 ToF outer zones & lateral directional ToFs (±90°); under the baseline 0° / ±90° / 180° layout, diagonal ±45° gaps stay `Unknown` during straight level flight until cleared by a yaw sweep or wider-FOV/corner ToFs |
| **Lateral Sidestep** | ±72° (or ±90° fallback) at 45% speed | Left and right directional ToFs (±90°, ~70° spread covering ±67.5°–±112.5°); rear directional ToF (180°) guards aft clearance |
| **Controlled Stop** | 0 m/s braking hold | Fallback if all forward/detour moves are blocked (triggers Supervisor `Hold` if stuck > 8 s) |
| **Vertical Check** | Up / down velocity (`±v_z`, ≥ 0.45 m margin) | Upward ToF (overhead ducts/pipes) & downward ToF (floor/pallets) |

#### Architectural Decision — Local Obstacle Avoidance *(vs. Established Autopilots)*

| Decision Aspect | Details |
|---|---|
| **Requirement** | Bounded-CPU (≤ 0.90 ms), fixed-memory local reactive avoidance around unexpected warehouse obstructions with fail-safe `Unknown`-sector handling. |
| **Alternatives Considered** | <ul class="tbl-list"><li><strong>PX4 <code>collision_prevention</code></strong> (<code>src/lib/collision_prevention</code>): continuous velocity projection against a 36-bin distance histogram.</li><li><strong>VFH+ / 3D Occupancy Grid</strong>: higher RAM/CPU and tuning complexity; unnecessary since the mission requires only local reactive avoidance without persistent onboard mapping.</li></ul> |
| **Selected Mechanism** | <ul class="tbl-list"><li><strong>Fixed 9-candidate swept-width evaluator + vertical clearance gate</strong> on a stateless 18-sector body-leveled <code>ClearanceModel</code> (336 B).</li><li><em>Origin:</em> Adapted from PX4 <code>collision_prevention</code> &amp; ArduPilot <code>AP_Proximity</code>, using 9 constant-cost candidates plus sticky-side hysteresis.</li></ul> |
| **Trade-offs & Verification** | <ul class="tbl-list"><li><strong>Benefit:</strong> Constant-time O(1) execution (≤ 0.90 ms target budget) with no persistent map subject to accumulated odometry drift.</li><li><strong>Cost:</strong> No global re-planning around deep dead-ends (handled safely via Supervisor <code>Hold → Landing</code>).</li><li><strong>Verification approach:</strong> Unmapped aisle-pillar detour, overhead-duct, and <code>Unknown</code>-sector braking scenarios.</li></ul> |

```mermaid
%% title: Local obstacle avoidance candidate evaluation and infeasibility handling
flowchart TD
    A["Read VehicleState, NominalReference & 18-Sector Clearance<br/>(Sectors > 100 ms already expired to Unknown)"]
    B["Evaluate 9 horizontal candidates + vertical gate<br/>Straight, slowed, 3 detours/side, stop · up/down clearance"]
    C["Swept-width braking check (d_stop)<br/>Target sector, neighbors & vertical clearance must be observed clear"]
    D{"Any feasible<br/>candidate?"}
    E["Pick lowest-cost detour (sticky-side hysteresis)<br/>Clamp accel · inherit valid_until<br/>Publish LocalReference & Status::Feasible"]
    F["All blocked, vertical obstructed, or braking path Unknown<br/>Invalidate LocalReference (sustained BrakingHold → Hold)<br/>Publish AvoidanceStatus::Infeasible → Supervisor Hold"]

    A --> B --> C --> D
    D -- "Yes" --> E
    D -- "No" --> F

    style E fill:#dcfce7,stroke:#15803d,color:#14532d
    style F fill:#fef3c7,stroke:#b45309,color:#92400e
```

<details class="source-detail">
<summary>Show candidate scoring &amp; stopping-distance calculation</summary>

```text
1. Required Stopping Distance Along Candidate c (speed v_c, braking decel a_max = 2.5 m/s^2):
   d_stop(v_c) = vehicle_margin + v_c * 0.085 s + (v_c^2) / (2 * a_max)

2. Swept-Width & Vertical Feasibility Check:
   Candidate c is feasible ONLY if:
   - Every sector intersecting the physical corridor width 2*(r_veh + margin) along angle theta_c
     is Observed (not Unknown) with min_dist >= d_stop(v_c) (under the baseline 0° / ±90° / 180° ToFs,
     narrow diagonal ±45° gaps stay Unknown until cleared by a yaw sweep or ±90° pure-lateral sidestep)
   - Vertical sectors 16 (up) and 17 (down) satisfy >= 0.45 m clearance for commanded v_z

3. Deterministic Cost Function & Sticky-Side Hysteresis:
   J(c) = w_angle * |theta_c| + w_speed * (1 - v_c / v_nom) + w_flip * side_flip_penalty(c, last_side)
   Pick argmin J(c) over feasible candidates; if none feasible -> Infeasible (Supervisor Hold).
   Clamp output acceleration <= 2.5 m/s^2 and inherit valid_until = min(nominal.valid_until, clr + 100 ms).
```

</details>

*Once Local Obstacle Avoidance produces an expiring path reference, Chapter 7 tracks it, stabilizes the four motors, and enforces flight-mode authority.*

## 7. Guidance, Control & Supervision

Motion control is split into three clean layers so slower planning never interferes with keeping the drone upright:

- **Outer loop — Trajectory Tracking (`Guidance`, 50 Hz):** Compares where the drone is against its target path, computes a desired velocity, and converts that into a tilt angle and collective thrust (`GuidanceBundle`).
- **Inner loop & final gate — Flight Stabilization (`Fast`, 400 Hz):** Validates safety, freshness, and authority on every 2.5 ms cycle, then tracks the target tilt using direct 400 Hz gyroscope rates and mixes thrust across the four ESCs.
- **Authority manager — Mission Supervision (`Guidance`, 50 Hz):** Tracks sensor health and flight phase (`Takeoff`, `Inspection`, `Hold`, `Degraded`, `Landing`, `FaultLatched`) and increments `mode_epoch` on every mode change so commands from an older mode are rejected immediately.

### 7.1 Trajectory Tracking

- **Lightweight cascaded tracker (no heavy Model Predictive Control):** Adapted from **PX4 `mc_pos_control` / ArduPilot `AC_PosControl`**, `Guidance` (50 Hz) runs a P position → Proportional-Integral + Feedforward (PI+FF) velocity → tilt-limited attitude/thrust loop (`GuidanceBundle`) well inside its 0.45 ms budget.
- **Epoch checks before control:** Tracking verifies incoming `LocalReference` epochs against the live `ModeDirective` and `VehicleState`, rejecting any mismatch instead of re-stamping stale references.
- **Anti-windup & takeoff handoff:** Velocity integrators freeze whenever `ControlStatus` reports motor saturation (preventing overshoot after thrust limits), reset cleanly on every epoch change, and hold a 160 ms zero-velocity settle on `Takeoff → Inspection`.

**Outer & Inner Control Loop Bounds:**

| Control Stage | Task & Rate | Key Bounds & Anti-Windup Rules |
|---|---|---|
| **Outer Position → Velocity** | `Guidance` (50 Hz) | Cascaded P position → PI+FF velocity; velocity integrator frozen whenever `ControlStatus` reports saturation; reset on any `mode_epoch` or `state_reset_epoch` change |
| **Takeoff Handoff** | `Guidance` (50 Hz) | 160 ms zero-velocity hover settle on `Takeoff → Inspection` before advancing along the route |
| **Inner Attitude → Rate & Mixer** | `Fast` (400 Hz) | Quaternion attitude error → body-rate PD using direct 400 Hz filtered gyro → Quad-X mixer clamped to [0.0, 1.0] per ESC |
| **Gate Fallback** | `Fast` (400 Hz) | Ground / attitude lost: inhibit motors (0.0); airborne with valid attitude: closed-loop `v_z` damped descent (last-resort calibrated per-airframe open-loop descent thrust) |

### 7.2 Flight Stabilization

- **Sole motor owner (400 Hz):** Running inside `Fast` (16 B state), stabilization is the only module allowed to call `IActuatorSink::write()`.
- **Fail-fast gate & rate loop:** Every 2.5 ms it reads `GuidanceBundle` and Supervisor's independent `ModeDirective`, enforces the 6-check gate (`validate_reference()`), runs the attitude and direct-gyro rate loop + Quad-X mixer, and publishes saturation flags (`ControlStatus`).
- **Safe phase-dependent fallback:** On gate rejection while airborne with healthy attitude/gyro, target firmware executes a **closed-loop `v_z` level damped descent** while height is valid (falling back to a calibrated per-airframe open-loop descent thrust only if height is also lost).
- **Motor inhibit & land detection:** Motors are inhibited (0.0) on the ground or on attitude/gyro loss; target firmware uses an in-core **land detector** (sustained low thrust, near-zero vertical velocity, and low `HAGL`) to confirm touchdown safely.

```mermaid
%% title: Cascaded trajectory tracking, flight stabilization, saturation feedback, and actuator gate
flowchart TB
    subgraph GUID["Outer Loop — Trajectory Tracking (Guidance · 50 Hz)"]
        POS["Position Loop (P)<br/>Verify upstream epochs → velocity setpoint"]
        VEL["Velocity Loop (PI + Feedforward)<br/>Saturation-gated anti-windup → accel"]
        MAP["Attitude & Thrust Mapper<br/>Forwards verified mode_epoch & reset_epoch"]
        POS --> VEL --> MAP
    end

    AUTH["Independent Safety Inputs<br/>ModeDirective (Guidance · DoubleBuffer)<br/>UrgentAbortLatch (UART RX IRQ · 32-bit atomic)"]

    subgraph FAST["Inner Loop — Flight Stabilization & Gate (Fast · 400 Hz)"]
        GATE{"Final Actuator Gate<br/>Abort · ModeDirective · Live Reset Epoch · Expiry"}
        RATE["Attitude & Direct-Gyro Rate Loop<br/>Direct 400 Hz gyro + VehicleState → Quad-X"]
        FALL["Phase-Dependent Fallback<br/>Ground / attitude lost: motors 0.0<br/>Airborne: closed-loop v_z descent (last-resort calibrated thrust)"]
        SINK["IActuatorSink::write() → 4× Hardware ESCs (400 Hz)"]
        GATE -- "Accept" --> RATE --> SINK
        GATE -- "Reject" --> FALL --> SINK
    end

    MAP -- "GuidanceBundle<br/>(DoubleBuffer · 50 Hz)" --> GATE
    AUTH --> GATE
    RATE -. "ControlStatus<br/>(Seqlock · 400 Hz)" .-> VEL

    style GUID fill:#ede9fe,stroke:#6d28d9,color:#4c1d95
    style POS fill:#ffffff,stroke:#6d28d9,color:#4c1d95
    style VEL fill:#ffffff,stroke:#6d28d9,color:#4c1d95
    style MAP fill:#ffffff,stroke:#6d28d9,color:#4c1d95
    style AUTH fill:#fef3c7,stroke:#b45309,color:#78350f
    style FAST fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style RATE fill:#dcfce7,stroke:#15803d,color:#14532d
    style FALL fill:#fee2e2,stroke:#dc2626,color:#991b1b
```

<details class="source-detail">
<summary>Show cascaded control &amp; Quad-X mixer equations</summary>

```text
1. Outer Loop — Trajectory Tracking (Guidance · 50 Hz):
   v_cmd = clamp(K_p_pos * (p_sp - p_est) + v_ff, -v_max, +v_max)
   If not ControlStatus.saturated:
       I_vel <- clamp(I_vel + K_i_vel * (v_cmd - v_est) * dt, -a_i_max, +a_i_max)
   a_cmd = K_p_vel * (v_cmd - v_est) + I_vel + a_ff
   Map desired thrust vector (a_cmd - g_ned) + yaw_sp -> tilt-limited (q_sp, T_cmd) in GuidanceBundle

2. Inner Loop — Attitude & Direct-Gyro Rate Stabilization (Fast · 400 Hz):
   e_att     = 2 * vec(q_est^-1 * q_sp)                # 3-axis body attitude error
   omega_sp  = K_p_att * e_att + [0, 0, yaw_rate_ff]
   tau_body  = K_p_rate * (omega_sp - omega_gyro_400hz) + K_d_rate * d(e_rate)/dt

3. Quad-X Motor Mixer (sole IActuatorSink owner, clamped [0.0, 1.0]):
   m1 (Front-Right, CCW) = clamp(T_cmd - tau_r + tau_p + tau_y, 0.0, 1.0)
   m2 (Rear-Left,   CCW) = clamp(T_cmd + tau_r - tau_p + tau_y, 0.0, 1.0)
   m3 (Front-Left,  CW)  = clamp(T_cmd + tau_r + tau_p - tau_y, 0.0, 1.0)
   m4 (Rear-Right,  CW)  = clamp(T_cmd - tau_r - tau_p - tau_y, 0.0, 1.0)
   Set ControlStatus.saturated = true if any motor hits 0.0 or 1.0 (fed back at 400 Hz to freeze I_vel).
```

</details>

Updating the four ESCs accelerates the drone and generates new sensor readings—closing the complete end-to-end flight loop introduced in [Chapter 1 — Complete End-to-End Data Flow](#complete-end-to-end-data-flow).

### 7.3 Mission Supervision

- **Single mode authority (50 Hz):** Running in `Guidance`, Supervisor combines capability bits (`kAttitude`, `kHorizVel`, `kHorizPos`, `kHeading`, `kHeight`, `kClearance`), `UrgentAbortLatch`, `AvoidanceStatus`, battery, link, and operator commands to publish `ModeDirective` (monotonic `mode_epoch`), never overriding invalid sensors.
- **Controlled descent on flow loss (`Degraded`):** If optical flow drops while airborne, Supervisor revokes horizontal control and commands a **controlled vertical descent to touchdown**, latching `FaultLatched` on touchdown, abort, or attitude loss.
- **Ground-only fault recovery:** Leaving `FaultLatched` always requires the drone to be disarmed on the ground with an explicit manual reset.

```mermaid
%% title: Nine-state operational mode machine (nominal Airborne composite and isolated Degraded state)
stateDiagram-v2
    [*] --> Initializing
    Initializing --> Disarmed: Preflight & config OK
    Initializing --> FaultLatched: Init failure
    Disarmed --> Armed: Arm authorized & healthy
    Armed --> Disarmed: Disarm
    Armed --> FaultLatched: Abort / Attitude lost
    Armed --> Airborne: Start authorized

    state Airborne {
        [*] --> Takeoff
        Takeoff --> Inspection: Altitude ≥ 1.2 m
        Inspection --> Hold: Blocked / braking timeout / yaw drift / link loss
        Hold --> Inspection: Cleared before timeout
    }

    Airborne --> Degraded: Optical flow lost
    Airborne --> Landing: Route done / Abort / Hold timeout / Battery < 15%
    Landing --> Disarmed: Normal touchdown confirmed
    Landing --> FaultLatched: Touchdown with Abort latched / Attitude lost
    Degraded --> FaultLatched: Touchdown / Abort / Attitude lost
    Airborne --> FaultLatched: Attitude lost
    FaultLatched --> Disarmed: Ground safe & manual reset
```

### 7.4 Reference Validity & Authority

Two lightweight metadata rules prevent stale or unauthorized commands from ever reaching the motors:

- **Shrinking expiry (`valid_until`):** Every command carries an absolute expiration timestamp that downstream stages can only keep or shorten (`min(upstream, local)`)—never extend—so old sensor or route data expires automatically even if a task stalls.
- **Independent authority path:** Supervisor delivers its live `ModeDirective` (and `mode_epoch`) directly to `Fast` on a dedicated `DoubleBufferSnapshot`, so the 400 Hz gate verifies authority independently rather than trusting a command's self-reported mode.

For readability, the two diagrams below separate (1) shrinking expiry across the planning pipeline and (2) independent authority verification at the Actuator Gate:

```mermaid
%% title: Shrinking reference expiry (valid_until) across Mission, Avoidance, and Tracking
sequenceDiagram
    participant Mis as Mission<br/>(10 Hz)
    participant Avd as Avoidance<br/>(25 Hz)
    participant Trk as Tracking<br/>(Guidance · 50 Hz)

    Mis->>Avd: NominalReference<br/>valid_until = now + 250 ms
    Avd->>Avd: Check 18-sector clearance<br/>(timestamp = clearance sample_time)
    Avd->>Trk: LocalReference<br/>valid_until = min(nominal, clr + 100 ms)
    Trk->>Trk: Verify mode_epoch & reset_epoch<br/>(never re-stamp stale reference)
    Note over Trk: Publishes GuidanceBundle with<br/>valid_until = min(local_ref, now + 40 ms)
```

```mermaid
%% title: Independent authority and epoch verification at the 400 Hz Actuator Gate
sequenceDiagram
    participant Sup as Supervisor<br/>(Guidance · 50 Hz)
    participant Trk as Tracking<br/>(Guidance · 50 Hz)
    participant Gate as Actuator Gate<br/>(Fast · 400 Hz)

    Sup->>Gate: ModeDirective (independent DoubleBuffer)
    Sup->>Trk: Active ModeDirective (same task)
    Trk->>Gate: GuidanceBundle (DoubleBuffer)
    alt All checks pass (Abort clear · unexpired · epochs match)
        Gate->>Gate: Accept → 400 Hz rate loop → ESCs
    else Any check fails
        Gate->>Gate: Reject → phase-dependent fallback
    end
```

*Now that every functional module and authority contract is established, Chapter 8 derives how they run concurrently on STM32H753.*

## 8. Execution & Concurrency

### 8.1 RTOS Selection

| Execution Option | Real-Time Isolation | Footprint & Complexity | Decision |
|---|---|---|---|
| **Static FreeRTOS (`xTaskCreateStatic`)** | Preemptive priority isolation protects 400 Hz control from slow avoidance and 500 ms microSD stalls; uses static allocation and prohibits runtime dynamic allocation | Small (~12–20 KiB Flash, deterministic Task Control Block (**TCB**) and stack RAM); mature STM32H7 port | **Selected.** Best fit for deterministic priority isolation within 1 MiB RAM. |
| **Bare-Metal Superloop + Interrupts** | Minimal overhead, zero kernel RAM | Long avoidance evaluations, JPEG chunking, or SD card waits easily jitter 400 Hz control unless split into complex manual state machines | **Not selected.** Insufficient isolation between fast control and blocking I/O. |
| **Zephyr RTOS / Apache NuttX** | Full POSIX and device-tree stacks (used in multi-target flight stacks) | Larger RAM/Flash overhead and steeper build complexity than required for a single dedicated autonomy MCU | **Not selected.** Additional OS capabilities not required by this design under SWaP-C ceilings. |

### 8.2 Task Scheduling

Seven statically allocated tasks share the single Cortex-M7 core using four straightforward rules:

- **1. Same-rate neighbors share one task:** Modules that exchange data directly at the same rate run back-to-back inside a single task with direct C++ calls—IMU, ESKF, and Stabilization share **Fast** (400 Hz); Perception and Avoidance share **Avoidance** (25 Hz); Supervisor and Tracking share **Guidance** (50 Hz).
- **2. Staggered 2.5 ms beats prevent a 141.80 ms ripple:** If tasks woke up at arbitrary phases, the four-task handoff would add up to **69.80 ms** and push total obstacle-to-output latency to **141.80 ms**—violating the 100 ms limit. Releasing **Sensor → Avoidance → Guidance → Fast** on coordinated offsets from a single 2.5 ms timer cuts that four-task wave to **10.85 ms**, bringing the modeled end-to-end budget down to **82.85 ms** ([§10.3](#10-3-end-to-end-latency)).
- **3. Criticality sets priority—and aborts bypass every task:** Flight-critical work always outranks I/O—Mission (10 Hz) outranks Telemetry (100 Hz) so downlink formatting cannot delay waypoints; Telemetry outranks Storage so 500 ms microSD stalls cannot delay live health packets; and validated emergency aborts bypass all task priorities via a UART RX idle interrupt ([§9.2](#9-2-live-telemetry-interrupt-driven-abort)).
- **4. Concurrency safety by construction (no race conditions, deadlocks, or priority inversion):** Every shared channel has strictly one writer using lock-free atomic snapshots or single-producer FIFOs ([Ch. 4](#4-data-transfer-ipc)), and every peripheral bus has one owning task (`Fast` owns ESCs, `Storage` owns SDMMC1, `Telemetry` owns MAVLink UART). Because flight tasks never take blocking mutexes on shared state or peripherals, data races, lock-ordering deadlocks, and mutex-induced priority inversion are eliminated across the defined flight paths.

#### Architectural Decision — Real-Time Scheduling *(vs. Established Autopilots)*

| Decision Aspect | Details |
|---|---|
| **Requirement** | Hard 400 Hz control determinism with zero deadline misses and < 100 ms observation-to-output timing on a single Cortex-M7 core without ROS/DDS executors. |
| **Alternatives Considered** | <ul class="tbl-list"><li><strong>PX4 NuttX Work Queues</strong> (<code>platforms/common/px4_work_queue</code>): shared-thread cooperative queues grouped by bus/rate.</li><li><strong>ArduPilot <code>AP_Scheduler</code></strong> (<code>libraries/AP_Scheduler</code>): single cooperative main-loop tick table with overrun budgets.</li><li><strong>Unphased FreeRTOS tasks</strong>: adds up to 69.80 ms across 4 tasks, pushing total obstacle-to-output latency to 141.80 ms (&gt; 100 ms limit).</li></ul> |
| **Selected Mechanism** | <ul class="tbl-list"><li><strong>7 statically allocated FreeRTOS tasks</strong> under criticality-aware fixed-priority preemptive scheduling (10 Hz <code>Mission</code> outranks 100 Hz <code>Telemetry</code>).</li><li><strong>Coordinated periodic releases</strong> from one 2.5 ms timer via <code>xTaskNotifyFromISR(eSetValueWithOverwrite)</code>, coalescing overruns without catch-up bursts.</li></ul> |
| **Trade-offs & Verification** | <ul class="tbl-list"><li><strong>Benefit:</strong> Meets all analytical deadlines under specified budgets at about half the modeled CPU (<a href="#10-2-response-time-analysis-rta">§10.2</a>) and under 100 ms (<a href="#10-3-end-to-end-latency">§10.3</a>) using 52 KiB total stacks.</li><li><strong>Cost:</strong> Requires maintaining phase offsets if task rates change.</li><li><strong>Verification approach:</strong> Zero-phase-credit Response-Time Analysis (RTA), overrun-coalescing unit tests, and target MCU cycle profiling.</li></ul> |

![Seven-task priority model and 2.5 ms phased release schedule](assets/phased_schedule.svg)

| Priority | FreeRTOS Task | Modules Owned | Rate | Period | Phase | Budget `C` | Stack & SRAM Bank |
|---|---|---|---:|---:|---:|---:|---|
| Highest | **Fast** | IMU conditioning, State Estimation, Flight Stabilization | 400 Hz | 2.5 ms | +0.0 ms | 0.65 ms | 12 KiB DTCM |
| Very High | **Sensor** | Optical flow, ToFs, barometer, compass conditioning | 100 Hz | 10.0 ms | +0.0 ms | 0.35 ms | 8 KiB DTCM |
| High | **Guidance** | Mission Supervisor → Trajectory Tracking, health checks | 50 Hz | 20.0 ms | +7.5 ms | 0.45 ms | 8 KiB DTCM |
| Medium-High | **Avoidance** | Environmental Perception → Local Obstacle Avoidance | 25 Hz | 40.0 ms | +2.5 ms | 0.90 ms | 8 KiB AXI SRAM |
| Medium | **Mission** | Mission & Route Manager, capture sequencing | 10 Hz | 100.0 ms | +10.0 ms | 0.25 ms | 4 KiB AXI SRAM |
| Low | **Telemetry** | Non-blocking MAVLink UART/USB DMA TX & non-urgent RX commands (`UART RX Idle IRQ` owns `UrgentAbortLatch`) | 100 Hz | 10.0 ms | +5.0 ms | 0.30 ms | 4 KiB AXI SRAM |
| Lowest | **Storage** | Storage & Payload (sole SDMMC1 log writer + camera chunk consumer) | 50 Hz | 20.0 ms | +15.0 ms | 1.20 ms | 8 KiB AXI SRAM |

### 8.3 Fast Loop, Interrupts & Watchdog

Every 2.5 ms, the highest-priority `Fast` task executes five strictly bounded, non-blocking steps—draining capped sensor batches, updating the delayed ESKF, publishing fresh state, validating and driving the four ESCs, and recording a compact binary log frame:

```mermaid
%% title: 400 Hz Fast task deterministic 2.5 ms execution cycle
flowchart TD
    T0["2.5 ms Timer Release IRQ"]
    S1["1. Bounded Drain — ≤ 4 IMU + ≤ 1 aiding/source (StaticFifo)"]
    S2["2. Delayed ESKF — Fuse at t_now - 40 ms & predict current state"]
    S3["3. Publish State — VehicleState (Seqlock) & 200 Hz AttitudeHistory"]
    S4["4. Gate & Motors — Guidance + Mode + AbortLatch → Rate loop / Fallback → ESCs"]
    S5["5. Feedback & Log — ControlStatus (Seqlock) & Fast SPSC log ring"]

    T0 --> S1 --> S2 --> S3 --> S4 --> S5

    style T0 fill:#fef3c7,stroke:#b45309,color:#78350f
    style S1 fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style S2 fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style S3 fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style S4 fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style S5 fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
```

<details class="source-detail">
<summary>View C++17 implementation (<code>step_fast</code> in <code>core/runtime/flight_runtime.hpp</code>)</summary>

```cpp
// Deterministic 400 Hz Fast task spine (core/runtime/flight_runtime.hpp)
void step_fast(TimeUs now_us) noexcept {
    drain_imu_fifo_bounded(/* max_items = */ 4u);            // Lock-free SPSC from SPI DMA ISR
    drain_aiding_fifos_bounded(/* max_per_source = */ 1u);   // Fuse at 40 ms delayed horizon
    estimator_.finalize_step(now_us, last_filtered_gyro_);   // Current-time predicted state
    state_seqlock_.publish(estimator_.state());              // Fast -> slow SeqlockSnapshot
    if ((fast_tick_++ & 1u) == 0u) {                         // 200 Hz decimated (5 ms step -> 75 ms span)
        att_history_seqlock_.publish_push(now_us, estimator_.state().att_body_to_ned);
    }

    const GuidanceBundle gb = guidance_buf_.read();          // Bounded fixed-size DoubleBuffer copy
    const ModeDirective  md = mode_directive_buf_.read();    // Independent Supervisor authority snapshot
    const ControlStatus  cs = stabilizer_.update(
        gb, md, estimator_.state(), last_filtered_gyro_, abort_latch_, airborne_, now_us);
    actuator_sink_.write(cs.motor_cmd, cs.armed_output_active != 0u, now_us);
    control_status_seqlock_.publish(cs);                     // Saturation feedback -> Tracking
    push_fast_binary_log(now_us, cs);                        // Dedicated Fast SPSC ring (never blocks)
}
```

</details>

- **No catch-up bursts on overrun:** The 2.5 ms hardware timer releases tasks with `xTaskNotifyFromISR(..., release_gen, eSetValueWithOverwrite)`. If a task misses a beat (`delta > 1`), it counts the overrun and runs once on the latest data instead of firing a burst of stale ticks.
- **Liveness-only hardware watchdog:** Monitors **CPU and scheduler progress only** (confirming `Fast` keeps advancing and no task is hung)—never resetting the MCU on sensor or attitude faults, which would cut propulsion mid-air.
- **Fault & reset separation:** Sensor and attitude faults stay strictly inside the operational FSM and Actuator Gate; on boot, startup code checks the STM32 Reset Status Register (`RCC_RSR`) to log any unexpected watchdog reset.

**Arm NVIC Interrupt Priority Tiers** *(hardware interrupts are grouped into three priority bands so timing-critical safety pins and IMU DMA can never be delayed by slower bus I/O, while keeping RTOS-aware ISRs strictly below `BASEPRI`):*

| Arm NVIC Tier *(lower = higher priority)* | Hardware Priority | Interrupt Sources | RTOS Rule |
|---|---|---|---|
| **Tier 0** *(above `BASEPRI`)* | 0–3 | Hardware timestamps, safety motor-inhibit | Zero RTOS `FromISR` calls |
| **Tier 1** *(hard flight timing)* | 5–7 | 2.5 ms release timer, IMU SPI DMA | Bounded `FromISR` notify / FIFO push |
| **Tier 2** *(aiding & I/O DMA)* | 8–12 | Flow/ToF/Baro/Mag, UART RX Idle abort, SDMMC1, SPI camera DMA | Block DMA only — no per-byte IRQs |

```mermaid
%% title: Liveness-only hardware watchdog policy (separates CPU hang recovery from flight-health FSM)
flowchart TD
    W1["Fast Task Progress<br/>400 Hz heartbeat advancing"]
    W2["Scheduler Liveness<br/>No sustained task hang / deadlock"]
    EVAL["Watchdog Check (Guidance · 50 Hz)"]
    COND{"Tasks executing<br/>within liveness bound?"}
    OK["Kick Hardware Watchdog<br/>(Sensor/attitude faults stay in FSM + Gate)"]
    FAIL["Withhold Kick (CPU/Task Hang Only)<br/>MCU hardware reset → safe motor inhibit + RCC_RSR log"]

    W1 --> EVAL
    W2 --> EVAL
    EVAL --> COND
    COND -- "Yes" --> OK
    COND -- "No" --> FAIL

    style W1 fill:#fdf2f2,stroke:#b91c1c,color:#7f1d1d
    style EVAL fill:#ede9fe,stroke:#6d28d9,color:#4c1d95
    style OK fill:#dcfce7,stroke:#15803d,color:#14532d
    style FAIL fill:#fee2e2,stroke:#dc2626,color:#991b1b
```

### 8.4 Runtime Sequences

Three focused sequence diagrams trace the main closed-loop runtime reactions without crowding: (1) a feasible obstacle detour, (2) an infeasible blockage handing off to Supervisor `Hold`, and (3) an interrupt-driven urgent abort.

```mermaid
%% title: Obstacle response (feasible detour path from perception to motors)
sequenceDiagram
    participant Est as Estimator<br/>(Fast · 400 Hz)
    participant Avd as Perception & Avoidance<br/>(Avoidance · 25 Hz)
    participant Trk as Tracking<br/>(Guidance · 50 Hz)
    participant Ctrl as Stabilization<br/>(Fast · 400 Hz)

    Note over Avd: New RangeObservation arrives from Sensor task
    Est-->>Avd: VehicleState & AttitudeHistory (Seqlock)
    Avd->>Avd: Build 18-sector ClearanceModel<br/>Evaluate 9 swept-width candidates
    Avd->>Trk: Expiring LocalReference (DoubleBuffer)
    Trk->>Ctrl: GuidanceBundle (DoubleBuffer)
    Ctrl->>Ctrl: Validate gate → command detour motors
```

```mermaid
%% title: Obstacle response (infeasible blockage handing off to Supervisor Hold)
sequenceDiagram
    participant Avd as Avoidance<br/>(25 Hz)
    participant Sup as Supervisor<br/>(Guidance · 50 Hz)
    participant Trk as Tracking<br/>(Guidance · 50 Hz)
    participant Ctrl as Stabilization<br/>(Fast · 400 Hz)

    Note over Avd: All 9 candidates blocked or braking path Unknown
    Avd->>Sup: AvoidanceStatus::Infeasible (DoubleBuffer)
    Avd-->>Trk: Invalidate LocalReference
    Sup->>Sup: Increment mode_epoch → Hold
    Sup->>Trk: ModeDirective::Hold (same task)
    Sup->>Ctrl: ModeDirective::Hold (independent DoubleBuffer)
    Trk->>Ctrl: Hold-hover GuidanceBundle (new epoch)
    Ctrl->>Ctrl: Validate new epoch → hold position
```

```mermaid
%% title: Urgent operator abort via UART RX IRQ and mode-epoch rejection in Fast
sequenceDiagram
    participant IRQ as UART RX Idle IRQ<br/>(NVIC Tier 2)
    participant Sup as Supervisor<br/>(Guidance · 50 Hz)
    participant Trk as Tracking<br/>(Guidance · 50 Hz)
    participant Fast as Fast Gate<br/>(400 Hz)

    Note over IRQ,Fast: Active Inspection Flight — mode_epoch = 5
    Trk-->>Fast: GuidanceBundle (DoubleBuffer · epoch 5)
    IRQ->>Fast: Assert UrgentAbortLatch (4.45 ms analytical ≪ 15 ms)
    Fast->>Fast: Check 1 trips → immediate phase-dependent fallback descent
    Sup->>Sup: Read UrgentAbortLatch → epoch 5 to 6 (Landing → FaultLatched on touchdown)
    Sup->>Trk: ModeDirective (epoch 6 · same task)
    Trk->>Trk: Reset integrators to epoch 6
    Sup->>Fast: ModeDirective (independent DoubleBuffer · epoch 6)
    Fast->>Fast: Check 1 keeps rejecting all GuidanceBundles while latched (stays in fallback)
    Note over IRQ,Fast: Latch stays asserted until disarmed on ground & manually cleared
```

*With real-time execution established, we now examine the isolated observability and payload path that runs alongside flight control.*

## 9. Logging, Telemetry & Camera

### 9.1 Binary Logging

MicroSD cards pause for 100–500 ms during internal flash wear-leveling. To keep slow storage from ever stalling flight loops, every logging task writes into its own dedicated ring buffer in AXI SRAM with no shared lock:

- **One producer per ring:** Each of the six flight/telemetry tasks owns a private `FramedSpscByteRing` carrying compact length-prefixed `UAVLOG02` frames protected by IEEE CRC-32; only `Storage` drains them to the card (exact ring sizes and rates in the table below).
- **Drop-on-full, never block:** When `push_record()` sees insufficient free space, it increments `dropped_records_` and returns immediately instead of waiting; otherwise it writes the frame and advances `head_` atomically (`release`) so `Storage` only ever sees complete records.

<details class="source-detail">
<summary>View C++17 implementation (<code>push_record</code> in <code>core/ipc/channels.hpp</code>)</summary>

```cpp
// Non-blocking atomic record commit (core/ipc/channels.hpp — strictly 1 producer per ring)
bool push_record(const std::uint8_t* data, std::uint16_t len) noexcept {
    const std::size_t frame_bytes = 2u + len; // 2-byte length prefix + payload
    const std::size_t head = head_.load(std::memory_order_relaxed);
    const std::size_t tail = tail_.load(std::memory_order_acquire);
    if (frame_bytes > (Capacity - (head - tail))) {
        ++dropped_records_;                   // never block real-time producer
        return false;
    }
    write_wrapped(head, data, len);
    head_.store(head + frame_bytes, std::memory_order_release);
    return true;
}
```

</details>

```mermaid
%% title: Storage-stall lifecycle and backlog recovery state machine (Storage task)
stateDiagram-v2
    [*] --> NormalDrain
    NormalDrain --> SDStalled: SDMMC1 busy (100–500 ms)
    SDStalled --> HighWatermark: Any of 6 rings ≥ 70% (pause camera)
    SDStalled --> DrainBacklog: SD write done (rings < 70%)
    HighWatermark --> HighWatermark: Ring 100% (drop_count++, no wait)
    HighWatermark --> DrainBacklog: SD write done (drain > 1 MB/s)
    DrainBacklog --> NormalDrain: All rings < 40% (resume camera)
```

```mermaid
%% title: Non-blocking logging and microSD stall isolation
sequenceDiagram
    participant Fast as Fast Task<br/>(400 Hz)
    participant Rings as 6× SPSC Rings<br/>(AXI SRAM)
    participant Stor as Storage<br/>(50 Hz)
    participant SD as microSD<br/>(SDMMC1)
    participant RX as UART RX Idle IRQ<br/>(NVIC Tier 2)

    Fast->>Rings: Append record (never blocks)
    Stor->>Rings: Drain rings every 20 ms
    Stor->>SD: Clean D-Cache & submit sequential DMA write
    SD-->>Stor: Busy (up to 500 ms wear-leveling stall)
    loop During 500 ms SD stall
        Fast->>Rings: Keep flying & logging (zero wait)
        RX->>Fast: UrgentAbortLatch (4.45 ms analytical if commanded)
    end
    Stor->>Stor: Ring ≥ 70% → pause JPEG camera
    SD-->>Stor: DMA complete → drain backlog to SD
```

**Per-Task Binary Log Rings (AXI SRAM):**

| Dedicated SPSC Ring (AXI SRAM) | Sole Producer Task | Target Rate *(incl. framing)* | Ring Size | Stall Margin *(at 40 ms pre-stall occupancy)* |
|---|---|---:|---:|---:|
| **Fast ring** | `Fast`: 800 Hz IMU replay inputs, 50 Hz state, 100 Hz control | 82.4 kB/s | 64 KiB | 0.755 s |
| **Sensor ring** | `Sensor`: optical flow, down ToF, baro/mag, compact ToF ranges | 26.0 kB/s | 32 KiB | 1.220 s |
| **Guidance ring** | `Guidance`: mode transitions, tracking setpoints, health | 8.0 kB/s | 16 KiB | 2.008 s |
| **Avoidance ring** | `Avoidance`: clearance summary, chosen detour candidate | 6.0 kB/s | 12 KiB | 2.008 s |
| **Mission ring** | `Mission`: waypoint progression & capture status | 1.6 kB/s | 4 KiB | 2.520 s |
| **Telemetry / Fault ring** | `Telemetry`: operator commands, aborts, link/drop diagnostics | 2.0 kB/s | 8 KiB | 4.056 s |
| **Total embedded replay target** | **6 strictly single-producer rings (no shared producer lock)** | **126.0 kB/s** | **136 KiB** | **Absorbs > 500 ms from normal occupancy** |

- **Stall absorption, cache coherency & replay profiles:** From normal steady-state occupancy (40 ms), the Fast ring provides a **0.755 s** modeled stall margin (0.795 s empty)—designed to absorb 500 ms microSD wear-leveling stalls under the stated buffer and 82.4 kB/s rate assumptions—and drains the backlog in under 100 ms once sequential card writes resume above 1 MB/s. Before handing CPU-written 32 B-aligned AXI SRAM log buffers to `SDMMC1 IDMA`, `Storage` executes `SCB_CleanDCache_by_Addr` so write-back L1 D-Cache lines flush cleanly to SRAM (using explicit modulo indexing for the non-power-of-two 12 KiB Avoidance ring). Logs target a pre-allocated contiguous file with 1 Hz FAT sync (requiring bench power-fail validation). Note that the **embedded logging profile** (126.0 kB/s) records resource-constrained flight diagnostics, whereas **deterministic full replay** requires a replay-complete dataset capturing all consumed inputs, timing events, and configuration parameters.

<details class="source-detail">
<summary>Show calculation (ring stall-margin formula)</summary>

```text
T_stall = (B_capacity - B_occupied - B_reserved) / R_logging

Fast ring (64 KiB = 65,536 B at 82.4 kB/s):
- Empty capacity:                       65,536 / 82,400 = 0.795 s
- Normal occupancy (2 × 20 ms = 40 ms): 0.795 - 0.040   = 0.755 s
- At 25% initial occupancy:                               0.597 s
- At 70% camera-pause watermark:                          0.239 s
```

</details>

#### Architectural Decision — Binary Flight Logging *(vs. Established Autopilots)*

| Decision Aspect | Details |
|---|---|
| **Requirement** | Full-rate deterministic flight replay logging without ever blocking 400 Hz stabilization during 100–500 ms microSD flash stalls. |
| **Alternatives Considered** | <ul class="tbl-list"><li><strong>PX4 <code>ULog</code></strong> (<code>src/modules/logger</code>): self-describing topic stream into a shared circular buffer under a lock.</li><li><strong>ArduPilot <code>AP_Logger</code> / DataFlash</strong> (<code>libraries/AP_Logger</code>): fixed-format binary records into a shared ring.</li></ul> |
| **Selected Mechanism** | <ul class="tbl-list"><li><strong>6 single-producer <code>FramedSpscByteRing</code> buffers</strong> (ring totals in <a href="#10-1-memory-flash-budgets">§10.1</a>) using compact <code>UAVLOG02</code> length-prefixed IEEE CRC-32 frames, drained solely by <code>Storage</code>.</li><li><em>Origin:</em> Adapted from ArduPilot DataFlash framing, split per task to avoid shared producer locks.</li></ul> |
| **Trade-offs & Verification** | <ul class="tbl-list"><li><strong>Benefit:</strong> Avoids shared-producer lock contention with 0.755 s modeled Fast stall absorption at the 82.4 kB/s embedded target rate.</li><li><strong>Cost:</strong> Fixed binary schema requires a versioned decoder (less flexible than ULog).</li><li><strong>Verification approach:</strong> Forced 500 ms microSD stall injection under the stated rate budget and deterministic <code>UAVLOG02</code> CRC-32 replay when full inputs, timing events, and configuration are captured.</li></ul> |

### 9.2 Live Telemetry & Interrupt-Driven Abort

- **Live flight health inspection (5–10 Hz MAVLink 2):** `Telemetry` (100 Hz) continuously downlinks a compact health summary so the operator can diagnose sensor degradation, timing pressure, and storage backpressure in real time without attaching a debugger:

| Live Health Metric | What It Tells the Operator During Flight Tests |
|---|---|
| **Operating mode & epochs** | Current FSM state (`Takeoff`, `Inspection`, `Hold`, `Degraded`, `Landing`, `FaultLatched`) and active `mode_epoch` / `state_reset_epoch` |
| **Estimator capability flags** | Which navigation signals are currently healthy (`kAttitude`, `kHorizVel`, `kHorizPos`, `kHeading`, `kHeight`, `kClearance`) |
| **Sensor age & task overruns** | Whether aiding/ToF measurements are nearing expiry or any FreeRTOS task is experiencing deadline pressure |
| **IPC retries & FIFO/ring drops** | Whether seqlock retries, sensor FIFOs, or binary log rings are encountering overflow or storage backpressure |
| **Minimum obstacle clearance** | Closest observed hazard margin across the 18-sector ring |
| **Actuator gate rejection & power** | Exact rejection code if the 400 Hz safety gate triggers fallback, plus battery voltage and radio link status |

- **Authenticated interrupt-driven abort:** Emergency aborts cannot wait behind low-priority 100 Hz telemetry formatting or 500 ms microSD stalls. The **UART RX idle-line DMA ISR** (NVIC Tier 2, bounded within the ISR allowance) parses and **verifies the command signature/authentication before asserting `UrgentAbortLatch`**—unsigned or malformed frames are rejected and counted rather than latched—triggering phase-dependent fallback in `Fast`.
- **Strict lock-free ownership:** The UART RX ISR is the **sole writer** to `UrgentAbortLatch`; both `Fast` and `Supervisor` read the latch directly without locks, while `Telemetry` remains the sole producer to `Supervisor`'s non-urgent operator-command `StaticFifo`.
- **Abort timing budget vs. target requirement:**
  - **4.45 ms — Analytical target processing estimate** through `Fast` (1.00 ms UART frame + 0.10 ms RX ISR + 2.50 ms Fast period + 0.85 ms Fast response; physical ESC transmission/response is separate, and baud rate/DMA/authentication must fit those allocations; vs. ~18.3 ms if polled at low-priority 100 Hz).
  - **< 15 ms — Target emergency-stop latency limit** (measured from UART RX edge to motor fallback output).

```mermaid
%% title: Live MAVLink 2 telemetry and interrupt-driven urgent abort (< 15 ms)
sequenceDiagram
    participant GCS as Ground Station<br/>(Operator)
    participant RX as UART RX Idle IRQ<br/>(NVIC Tier 2 · Sole Latch Writer)
    participant Tel as Telemetry TX/Cmd<br/>(100 Hz · Low Prio)
    participant Sup as Supervisor<br/>(Guidance · 50 Hz)
    participant Fast as Fast Gate<br/>(400 Hz)

    Tel-->>GCS: 5–10 Hz Health: mode, epochs, capabilities<br/>FIFO/ring drops, retries, min clearance, battery
    GCS->>RX: Signed MAVLink 2 frame (UART DMA)
    alt Emergency Abort Frame
        RX->>Fast: Assert UrgentAbortLatch (4.45 ms analytical ≪ 15 ms)
        Sup->>Sup: Next 50 Hz tick reads UrgentAbortLatch directly → Landing / FaultLatched
    else Arm / Start / Route (disarmed only)
        RX->>Tel: Hand off non-urgent DMA buffer
        Tel->>Sup: Push validated command (sole SPSC StaticFifo writer)
    else Unsigned or route while armed
        Tel-->>GCS: Reject & increment fault counter
    end
```

### 9.3 Inspection Camera

- **Why raw images and continuous streaming are rejected:** A single uncompressed 640×480 RGB frame (~900 KiB) exceeds our payload RAM ceiling, continuous streaming would drop data during 100–500 ms microSD stalls, and parallel camera interfaces are not exposed on standard Pixhawk 6X headers.
- **How buffered SPI JPEG capture stays non-blocking:** An **SPI RGB camera with an onboard JPEG frame buffer** (ArduCAM-class) snaps and holds the compressed photo (≤ 128 KiB) inside its own local FIFO—decoupling image capture completely from MCU RAM and flight timing.
- **SD-paced pull & safe cancellation:** `Storage` pulls 16 KiB chunks into 32 B-aligned AXI SRAM slots (never dirtying RX slots with CPU writes prior to DMA, invalidating D-Cache after RX complete) strictly at microSD write speed, pauses camera transfers whenever flight log rings exceed 70% full (prioritizing crash diagnostics over photos), and frees timed-out slots only after hardware SPI DMA confirms stop:

```mermaid
%% title: Camera chunk buffer ownership lifecycle
stateDiagram-v2
    [*] --> Free
    Free --> Filling: Acquire buffer (SPI camera DMA owns)
    Filling --> Ready: SPI DMA chunk complete + D-Cache invalidate
    Filling --> CancelPending: Timeout or cancel requested
    CancelPending --> Free: Hardware SPI DMA stop confirmed
    Ready --> Writing: Storage task accepts buffer
    Ready --> Free: Discard if log rings ≥ 70% full
    Writing --> Free: SD write confirmed
```

*With every flight, telemetry, logging, and camera workload defined, Chapter 10 evaluates analytical memory, Flash, CPU, and latency feasibility on STM32H753.*

## 10. Resource & Timing Analysis

All memory, Flash, CPU, and latency figures in this chapter are **preliminary analytical design budgets** showing how the software fits inside the STM32H753 hardware ceilings:

- **Static RAM (676 of 1,024 KiB ceiling · 348 KiB headroom):** Every task stack, log ring, DMA buffer, and estimator workspace is statically allocated across STM32H753's five SRAM banks with zero runtime heap.
- **Flash memory (1,502 of 2,048 KiB ceiling · 546 KiB headroom):** Covers the portable autonomy core, FreeRTOS kernel, STM32 HAL, peripheral drivers, diagnostics, and bootloader with over a quarter of Flash free.
- **CPU load (51.25% modeled · 48.75% headroom):** All seven tasks (43.25%) plus an 8.00% interrupt/kernel allowance complete well before their deadlines even under worst-case simultaneous preemption.
- **Obstacle-to-output timing (82.85 ms modeled vs. 100 ms ceiling · 17.15 ms headroom):** Coordinated task releases keep worst-case obstacle clearance age inside the 100 ms freshness limit.

### 10.1 Memory & Flash Budgets

STM32H753 provides 1,056 KiB of physical SRAM (governed by our 1,024 KiB assignment ceiling), split across **five separate bus domains** with strict hardware DMA reachability rules (ST RM0433 / AN4891):

- **Fast CPU-only math (`ITCM` & `DTCM`):** `ITCM` (32/64 KiB) holds hot 400 Hz control/ESKF code and `DTCM` (76/128 KiB) holds the Cortex-M7 Main Stack Pointer (`MSP`), fast task stacks, and the ESKF workspace—zero wait states for the CPU, unreachable by peripheral DMA.
- **microSD & large workspaces (`AXI SRAM`):** `AXI SRAM` (408/512 KiB) is the only bank reachable by `SDMMC1 IDMA`, so all 6 binary log rings (136 KiB), camera JPEG chunks (64 KiB), and slower task stacks/workspaces live here.
- **High-rate peripheral DMA & IPC (`D2` & `D3 SRAM`):** `D2 SRAM` (144/288 KiB) hosts SPI/I2C/UART DMA rings, typed IPC channels, and a 32 KiB Memory Protection Unit (**MPU**) non-cacheable DMA block; `D3 SRAM` (16/64 KiB) holds low-rate `BDMA` buffers:

```mermaid
%% title: STM32H753 DMA bus reachability and SRAM domain placement (Cortex-M7 CPU accesses all 5 banks)
flowchart LR
    subgraph MASTERS["DMA Bus Masters (CPU accesses all 5 banks)"]
        CPU["Cortex-M7 CPU Only<br/>Zero-wait TCM bus"]
        SDDMA["SDMMC1 IDMA<br/>microSD Engine"]
        DMA12["DMA1 / DMA2<br/>SPI · I2C · UART · Camera"]
        BDMA["BDMA<br/>Low-Rate Peripherals"]
    end

    subgraph SRAM["STM32H753 SRAM (676 KiB Planned · 1,024 KiB Ceiling · 1,056 KiB Physical)"]
        TCM["ITCM (32/64 KiB) + DTCM (76/128 KiB)<br/>CPU ONLY — no DMA1/2 or SD<br/>Hot code · Fast stacks · ESKF"]
        AXI["D1 · AXI SRAM (408 / 512 KiB)<br/>SDMMC1 + DMA1/2 + CPU<br/>6× Log rings · Camera · Slower stacks"]
        D2["D2 SRAM (144 / 288 KiB)<br/>DMA1/2 + CPU (No SDMMC1)<br/>IPC channels · Sensor/UART DMA · MPU"]
        D3["D3 SRAM (16 / 64 KiB)<br/>BDMA + CPU only<br/>Low-rate sensor buffers"]
    end

    CPU --> TCM
    SDDMA -- "D1 AXI only" --> AXI
    DMA12 --> AXI
    DMA12 --> D2
    BDMA -- "D3 only" --> D3
```

<details class="source-detail">
<summary>Show full itemized Static RAM allocation (676 / 1,024 KiB across 5 SRAM banks)</summary>

| STM32H753 Region (Bank Subtotal) | Itemized Static Allocation | Planned (KiB) | DMA & Cache Rule |
|---|---|---:|---|
| **ITCM (32 / 64 KiB)** | Hot control & ESKF inner-loop routines | 32 | CPU-only zero-wait execution |
| **DTCM (76 / 128 KiB)** | `Fast` (12), `Sensor` (8), `Guidance` (8), Cortex-M7 `MSP` stack (4) | 32 | CPU only — no DMA1/2 or SDMMC1 |
| **DTCM *(cont.)*** | Delayed-horizon ESKF workspace (32 KiB ceiling) + fast state (12) | 44 | Zero-wait deterministic math |
| **AXI SRAM (408 / 512 KiB)** | 6 dedicated SPSC binary log rings (64+32+16+12+4+8) | 136 | CPU + DMA1/2 + SDMMC1 IDMA; 32 B aligned + D-Cache clean before TX |
| **AXI SRAM *(cont.)*** | Camera JPEG chunks (4 × 16 KiB) + sequential storage buffers (32) | 96 | Owned solely by Storage task |
| **AXI SRAM *(cont.)*** | Slower stacks (`Avoidance` 8, `Mission` 4, `Telemetry` 4, `Storage` 8) + `Idle/Timer` (4) + task/queue control blocks (`TCB/QCB`, 4) | 32 | Safe for DMA-adjacent stacks |
| **AXI SRAM *(cont.)*** | Route (24), portable core/perception (32), scratch (32), diagnostics (24), config/runtime (32) | 144 | Fixed-capacity workspaces |
| **D2 SRAM (144 / 288 KiB)** | Cache-maintained SPI/I2C sensor rings (32), typed IPC (32; ~4 KiB active payload + headroom), UART DMA staging (32), sensor buffers (16), PMSAv7 MPU non-cacheable DMA block (32) | 144 | DMA1/2 only (no SD); explicit D-Cache clean/invalidate on cacheable rings, zero cache ops in 32 KiB MPU block |
| **D3 SRAM (16 / 64 KiB)** | BDMA low-rate peripherals & health telemetry | 16 | BDMA only |
| **Total Planned RAM** | **All static regions combined (Margin: 348 KiB)** | **676** | **66.0% of 1,024 KiB ceiling** |

</details>

<details class="source-detail">
<summary>Show full itemized Flash allocation (1,502 / 2,048 KiB planned reservation)</summary>

| Flash Category | Planned Reservation (KiB) | Share of 2,048 KiB |
|---|---:|---:|
| Core autonomy algorithms *(target reservation including full 17-state ESKF)* | 360 | 17.6% |
| FreeRTOS kernel, STM32 HAL, and platform port adapters | 240 | 11.7% |
| Peripheral & bus drivers (IMU, optical flow, ToFs, baro, mag, camera, SDMMC1) | 220 | 10.7% |
| Runtime composition, typed IPC channels, and scheduling | 180 | 8.8% |
| Binary logger, storage writer, MAVLink 2 telemetry, and camera chunking | 150 | 7.3% |
| Bootloader, board startup, and ITCM load image | 128 | 6.3% |
| Diagnostics, fault counters, and parameter/configuration subsystem | 96 | 4.7% |
| Math library & C++17 runtime (`-fno-exceptions -fno-rtti`) | 64 | 3.1% |
| Calibration tables and preloaded mission storage | 64 | 3.1% |
| **Total Planned Flash (Margin: 546 KiB)** | **1,502** | **73.3% of 2,048 KiB ceiling** |

</details>

### 10.2 Response-Time Analysis (RTA)

- **What this analysis shows:** Rather than assuming ideal task spacing, zero-phase-credit RTA models the worst-case pile-up where every higher-priority task fires at the exact same instant (plus blocking B = 0.02 ms, jitter J = 0.10 ms, and an 8% ISR/kernel allowance). Under those conservative execution budgets, all seven tasks finish well ahead of their deadlines at **51.25% modeled CPU** (leaving 48.75% margin).
- **Fast-loop headroom:** Inside the 400 Hz `Fast` task, estimated execution (0.24–0.31 ms) uses roughly half of its 0.65 ms budget, leaving clear margin before target silicon cycle-counter (DWT) measurements.

<details class="source-detail">
<summary>Show calculation (RTA recurrence & Fast cycle breakdown)</summary>

```text
Fast cycle budget (0.65 ms @ 480 MHz = 312k cycles):
  ESKF (~70k) + 32-step predictor (~25k) + IMU/stabilizer/mixer (~15k) + log (~5k)
  ≈ 115k–150k cycles (0.24–0.31 ms)

Zero-phase-credit RTA (B = 0.02 ms, J = 0.10 ms, ISR = 0.08 ms / 1.0 ms, conditional on C_i):
  R_i = C_i + B + ceil((R_i + J) / 1.0 ms) * 0.08 ms + sum_{prio(j) > prio(i)} ceil((R_i + J) / T_j) * C_j
  Schedulable if:  R_i + J <= T_i
```

</details>

**Worst-Case Task Response Times (Zero-Phase-Credit RTA):**

| Priority | Task | Period `T` | Budget `C` | Util `C/T` | Worst-Case `R + J` | Headroom `T - (R+J)` |
|---|---|---:|---:|---:|---:|---:|
| Highest | **Fast** | 2.5 ms | 0.65 ms | 26.00% | 0.85 ms | 1.65 ms |
| Very High | **Sensor** | 10.0 ms | 0.35 ms | 3.50% | 1.28 ms | 8.72 ms |
| High | **Guidance** | 20.0 ms | 0.45 ms | 2.25% | 1.73 ms | 18.27 ms |
| Medium-High | **Avoidance** | 40.0 ms | 0.90 ms | 2.25% | 3.44 ms | 36.56 ms |
| Medium | **Mission** | 100.0 ms | 0.25 ms | 0.25% | 3.69 ms | 96.31 ms |
| Low | **Telemetry** | 10.0 ms | 0.30 ms | 3.00% | 3.99 ms | 6.01 ms |
| Lowest | **Storage** | 20.0 ms | 1.20 ms | 6.00% | 6.00 ms | 14.00 ms |
| — | *ISR / Kernel Allowance* | 1.0 ms | 0.08 ms | 8.00% | — | — |
| — | **Total Modeled CPU** | — | — | **51.25%** | **All 7 within deadline** | **48.75% CPU free** |

The chart below pairs the SRAM bank allocations from [§10.1](#10-1-memory-flash-budgets) (left) with these analytical task response-time margins (right):

![STM32H753 SRAM placement and task worst-case response times](assets/resources_and_rta.png)

### 10.3 End-to-End Latency

How fast does an obstacle entering a ToF sensor's view change motor thrust? Tracking the entire chain step by step yields a **conservative modeled observation-to-output timing budget of 82.85 ms**—leaving **17.15 ms** inside the 100 ms freshness ceiling:

- **Obstacle appearance to motor update (42.85 ms):** Up to 20.00 ms waiting for the next 50 Hz ToF sample, 10.00 ms for bus DMA and `Sensor` release alignment, 10.85 ms for the staggered four-task wave (`Sensor → Avoidance → Guidance → Fast`), and 2.00 ms for DShot/PWM ESC output.
- **Avoidance hold window (+40.00 ms = 82.85 ms):** Adding one full 25 Hz `Avoidance` period accounts for the maximum age of a clearance decision right before the next refresh overwrites it.

<details class="source-detail">
<summary>Show calculation (step-by-step latency sum)</summary>

```text
1. 50 Hz ToF sample window:                                   20.00 ms
2. ToF I2C/SPI DMA transfer + Sensor release alignment:       10.00 ms  (cum. 30.00 ms)
3. Phased 4-task wave (Sensor → Avoidance → Guidance → Fast): 10.85 ms  (cum. 40.85 ms)
   (Sensor 1.28 < +2.5 ms; Avoid +5.94 < +7.5 ms; Guid +9.23 < +10.0 ms; Fast +0.85 ms)
4. DShot / PWM actuator output:                                2.00 ms  (cum. 42.85 ms appearance-to-output)
5. 25 Hz Avoidance hold period:                               40.00 ms  (cum. 82.85 ms ≤ 100.0 ms)
Margin = 100.00 - 82.85 = 17.15 ms
```

</details>

![Worst-case phased obstacle-to-output latency waterfall (82.85 ms ≤ 100 ms)](assets/latency_waterfall.svg)

*With analytical memory, CPU, and timing feasibility established, Chapter 11 summarizes the main architectural assumptions, trade-offs, glossary terms, and engineering references.*

## 11. Conclusion & References

### 11.1 Assumptions, Trade-offs & Conclusion

- **Core architectural balance:** Replacing ROS 2 / DDS with **static FreeRTOS and typed lock-free C++17 channels** trades away dynamic runtime topic discovery in exchange for bounded single-MCU execution under specified assumptions—using about two-thirds of RAM, half the modeled CPU, and zero runtime heap ([Chapter 10](#10-resource-timing-analysis)).
- **Stateless local avoidance vs. onboard mapping:** Rebuilding a stateless 18-sector clearance ring every 40 ms keeps perception memory and CPU strictly constant-time and avoids persistent-map drift, accepting that deep dead-ends fall back to `Hold → Landing` rather than global re-planning.
- **Indoor drift & operational assumptions:** Without GNSS, relative yaw drifts gradually under gyro bias (roughly 9° in 5 min at 0.03 deg/s). Launch alignment, corridor clearance margins, routes up to 120 m, and a 120 s unaided-heading timeout keep relative navigation bounded.
- **Hardware bring-up considerations:** Moving from architectural design to physical flight requires confirming actual STM32H753 task execution times, DMA/MPU cache coherency, per-airframe thrust and sensor calibration, and microSD worst-case stall behavior on target hardware.
- **Future extension for longer corridors (> 120 m):** Adding side-ToF wall-relative lateral and yaw aiding against known warehouse rack geometry can bound heading drift over longer routes without introducing full visual SLAM.

### 11.2 Glossary

| Term | Plain-English Meaning |
|---|---|
| **BASEPRI** | Arm register masking interrupts below a priority threshold; avoided during snapshots to prevent IMU jitter. |
| **DoubleBufferSnapshot** | Wait-free 2-slot snapshot with atomic index flip for a slow writer → higher-priority single-core reader. |
| **DWT `CYCCNT`** | Cortex-M7 hardware cycle counter used on silicon to measure cycle-accurate Worst-Case Execution Time (WCET). |
| **ESKF (Delayed-Horizon)** | Error-State Kalman Filter running one covariance at `t_now - 40 ms` so delayed aiding fuses without rewind. |
| **HAGL / `h_terrain`** | Height Above Ground Level (`altitude - h_terrain`); absorbs pallet steps without corrupting room altitude. |
| **Inherited Expiry** | `valid_until = min(upstream_expiry, local_deadline)` — republishing never extends old data's lifetime. |
| **Mode / Reset Epoch** | Monotonic counters incremented on mode changes or estimator origin resets so stale commands are rejected. |
| **SeqlockSnapshot** | Lock-free snapshot with even/odd counter, memory fences, and atomic 32-bit word copies for fast writer → slow readers. |

### 11.3 References

Every mechanism in this architecture is grounded in proven embedded silicon manuals and open-source flight stacks—keeping only what fits a single zero-ROS STM32H753 MCU:

| Reference | What We Took *(Adopted / Adapted)* | Why It Fits This Architecture |
|---|---|---|
| **STMicroelectronics RM0433 (Rev 8) & AN4891** | STM32H753 5-bank SRAM bus matrix (`ITCM/DTCM/AXI/D2/D3`), DMA1/2, SDMMC1 IDMA, BDMA, and L1 D-Cache/MPU coherency rules. | Guarantees DMA masters only touch reachable SRAM domains (`AXI` for SDMMC1, `D2` MPU non-cacheable for sensor/UART DMA) while keeping zero-wait `DTCM` dedicated to 400 Hz control and ESKF math. |
| **Pixhawk 6X (FMUv6X Reference Hardware)** | Proven STM32H753 flight-controller peripheral topology (redundant SPI IMUs, I2C baro/mag, UART telemetry, SDMMC1 microSD, safety switch, spare SPI buses). | Grounds the hardware baseline in a flight-proven STM32H753 carrier layout—and explains why an SPI buffered JPEG camera is chosen instead of an unexposed parallel camera (DCMI) bus. |
| **Arm Ltd. — ARMv7-M & Cortex-M7 TRM** | PMSAv7 MPU regions, NVIC priority tiers (`BASEPRI`), FPU lazy stacking, DWT `CYCCNT`, and native 32-bit atomic word accesses. | Enables lock-free 32-bit `SeqlockSnapshot` and `UrgentAbortLatch` without masking IMU interrupts via `BASEPRI`, and defines cycle-accurate target WCET measurement. |
| **FreeRTOS Kernel (v11.x)** | Static task creation (`xTaskCreateStatic`) and overwrite notifications (`xTaskNotifyFromISR(..., eSetValueWithOverwrite)`). | Provides preemptive single-core isolation across 7 tasks with zero runtime heap allocation and natural overrun coalescing (no stale catch-up bursts). |
| **PX4 Autopilot (v1.15)** | Adapted `ekf2`'s delayed-horizon + forward output-predictor pattern, `mc_pos_control`'s cascaded P→PI+FF tracking, and `collision_prevention`'s proximity gating. | Lets delayed indoor sensors fuse accurately without covariance rewind—stripped from 24 to 17 states (dropping GNSS/wind) to fit 32 KiB DTCM, while skipping NuttX/uORB overhead. |
| **ArduPilot (Copter 4.5)** | Adapted `AP_HAL`'s compile-time hardware/SIL port swap, `AP_Proximity` sector concepts, and DataFlash's fixed-format binary logging. | Ensures identical portable C++17 flight logic runs across target silicon and desktop 6-DOF SIL with zero `#ifdef SIMULATION`, and keeps binary logs compact enough for 500 ms SD-stall buffering. |
| **Bitcraze Crazyflie Firmware (2024.x)** | Single-MCU Cortex-M fast stabilizer loop, optical-flow/downward-ToF `HAGL` velocity scaling, and compact capability-based health checks. | Proves indoor GPS-denied optical-flow + ToF autonomy is practical on a single microcontroller without a companion computer or heavy SLAM stack. |
| **Betaflight (4.5)** | DMA-driven 800 Hz IMU acquisition and direct filtered-gyro inner rate stabilization (`Fast` task). | Keeps inner-loop phase lag minimal by feeding conditioned gyro rates straight into the 400 Hz rate controller without passing through slower outer loops. |
| **NASA F´ (v3.x) & MAVLink 2** | Typed compile-time port interfaces, passive component vs. active task separation, and signed external ground-station telemetry/abort framing. | Gives ROS-like modularity with zero dynamic serialization or runtime broker overhead internally, while keeping ground-station monitoring and signed emergency aborts industry-standard. |

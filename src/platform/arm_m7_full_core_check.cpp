// ARM Cortex-M7 (STM32H753) full 8-module core portability, linker-region
// placement, and zero-heap verification (Phase 7).
//
// Links against implementation/src/platform/stm32h753_check.ld with
// -fno-exceptions -fno-rtti -nostartfiles and --wrap=malloc/calloc/realloc.

#include "runtime/autonomy_system.hpp"

#include <cstddef>
#include <cstdint>

namespace {

// Explicit STM32H753 memory-region placement checks (per ST RM0433 & ADR-04):
//  - DTCM (128 KiB, zero-wait-state): fast control modules + EKF workspace (<= 32 KiB)
//  - D2 SRAM (288 KiB, DMA-reachable): typed IPC channels (<= 32 KiB reserve)
//  - AXI SRAM (512 KiB): 64 KiB binary log ring + full AutonomySystem runtime

__attribute__((section(".dtcm_fast"))) uav::domain::SystemConfig g_cfg;
__attribute__((section(".dtcm_fast"))) uav::flight::ImuConditioner g_imu_cond;
__attribute__((section(".dtcm_fast"))) uav::flight::AidingConditioner g_aid_cond;
__attribute__((section(".dtcm_fast"))) uav::flight::MissionManager g_mission;
__attribute__((section(".dtcm_fast"))) uav::autonomy::ClearancePerception g_perception;
__attribute__((section(".dtcm_fast"))) uav::autonomy::LocalAvoidance g_avoidance;
__attribute__((section(".dtcm_fast"))) uav::autonomy::TrajectoryTracker g_tracker;
__attribute__((section(".dtcm_fast"))) uav::flight::FlightStabilizer g_stabilizer;
__attribute__((section(".dtcm_fast"))) uav::flight::MissionSupervisor g_supervisor;

__attribute__((section(".dtcm_ekf")))  uav::autonomy::DelayedHorizonEstimator g_estimator;

__attribute__((section(".d2_comm")))   uav::runtime::StaticFifo<uav::domain::ImuRawSample, 8u> g_imu_fifo;
__attribute__((section(".d2_comm")))   uav::runtime::StaticFifo<uav::domain::AidingSample, 16u> g_aid_fifo;
__attribute__((section(".d2_comm")))   uav::runtime::SeqlockSnapshot<uav::domain::VehicleState> g_state_snap;
__attribute__((section(".d2_comm")))   uav::runtime::SeqlockSnapshot<uav::domain::GuidanceBundle> g_guid_snap;
__attribute__((section(".d2_comm")))   uav::runtime::SeqlockSnapshot<uav::domain::ControlStatus> g_ctrl_snap;
__attribute__((section(".d2_comm")))   uav::runtime::SeqlockSnapshot<uav::domain::ClearanceModel> g_clr_snap;
__attribute__((section(".d2_comm")))   uav::runtime::UrgentAbortLatch g_abort_latch;
__attribute__((section(".d2_comm")))   uav::runtime::AttitudeHistoryRing<16u> g_att_hist;

__attribute__((section(".axi_log")))   uav::runtime::FramedSpscByteRing<65536u> g_log_ring;
__attribute__((section(".axi_core")))  uav::runtime::AutonomySystem g_system;

} // namespace

// Intentionally undefined wrappers: any accidental heap allocation fails link!
extern "C" void* __wrap_malloc(std::size_t);
extern "C" void* __wrap_calloc(std::size_t, std::size_t);
extern "C" void* __wrap_realloc(void*, std::size_t);

extern "C" void Reset_Handler() {
    static const uav::flight::Waypoint kRoute[2] = {
        {{2.5f, 0.0f, -1.6f}, 0.0f, 1.2f, 0.45f, 101u, true},
        {{5.5f, 0.0f, -1.6f}, 0.0f, 1.2f, 0.45f, 102u, false}
    };

    // Exercise explicit section-placed M01..M08 modules & IPC channels
    g_cfg = uav::domain::SystemConfig{};
    if (uav::domain::validate_config(g_cfg) == uav::domain::ConfigError::Ok) {
        g_imu_cond.reset();
        g_aid_cond.reset();
        g_estimator.initialize({0.0f, 0.0f, 0.0f}, 0.0f, 50'000u);
        (void)g_mission.load_route(kRoute, 2u, g_cfg.mission);
        g_perception.reset();
        g_avoidance.reset();
        g_tracker.reset();
        g_stabilizer.reset();
        g_supervisor.reset();

        uav::domain::ImuRawSample imu{};
        imu.sample_time_us = 51'250u;
        imu.dt_us          = 1'250u;
        imu.sequence       = 1u;
        (void)g_imu_fifo.try_push(imu);
        if (g_imu_fifo.try_pop(imu)) {
            const auto inc = g_imu_cond.condition(imu);
            g_estimator.push_imu(inc);
        }

        uav::domain::AidingSample aid{};
        aid.sample_time_us  = 50'000u;
        aid.publish_time_us = 52'500u;
        aid.v[0]            = 1.5f;
        aid.kind            = uav::domain::AidingKind::DownwardToF;
        aid.quality         = 220u;
        aid.valid           = 1u;
        if (g_aid_cond.validate_aiding(aid, 52'500u)) {
            (void)g_aid_fifo.try_push(aid);
            if (g_aid_fifo.try_pop(aid)) {
                (void)g_estimator.fuse_aiding(aid, 52'500u);
            }
        }
        g_estimator.finalize_step(52'500u, g_imu_cond.filtered_body_rate());
        const auto& st = g_estimator.state();
        g_state_snap.publish(st);
        g_att_hist.push({52'500u, st.att_body_to_ned, 0.0f});

        g_perception.update(nullptr, 0u, g_att_hist, 52'500u);
        g_clr_snap.publish(g_perception.view());

        uav::flight::SupervisorInputs sup_in{};
        sup_in.route_loaded = true;
        const auto mode = g_supervisor.update(st, sup_in, 57'500u);
        const auto nom  = g_mission.update(st, mode, 60'000u);
        const auto loc  = g_avoidance.update(st, nom, g_perception.view(), mode, 62'500u);
        uav::domain::ControlStatus prev_ctrl{};
        (void)g_ctrl_snap.read(prev_ctrl);
        const auto guid = g_tracker.update(loc, st, mode, prev_ctrl, 67'500u);
        g_guid_snap.publish(guid);
        const auto ctrl = g_stabilizer.update(
            guid, st, g_imu_cond.filtered_body_rate(), g_abort_latch, false, 67'500u);
        g_ctrl_snap.publish(ctrl);
        (void)g_log_ring.try_push_record(
            1u, 67'500u, &ctrl, static_cast<std::uint16_t>(sizeof(ctrl)));

        // Exercise full composed AutonomySystem runtime
        g_system.initialize(g_cfg, kRoute, 2u, {0.0f, 0.0f, 0.0f}, 0.0f, 50'000u);
        g_system.set_operator_commands(true, true, false);
        (void)g_system.push_imu_raw(imu);
        (void)g_system.step_until(70'000u);
    }

    while (true) {}
}

__attribute__((section(".isr_vector"), used))
static void (*const kVectors[])(void) = {
    reinterpret_cast<void (*)(void)>(0x20020000u),
    Reset_Handler
};

// ARM Cortex-M7 (STM32H753) portability & zero-heap check for Milestone 1 src/ foundation.
#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "platform/virtual_clock.hpp"
#include "runtime/channels.hpp"
#include "runtime/virtual_scheduler.hpp"

__attribute__((section(".dtcm_fast"))) static uav::domain::SystemConfig g_cfg;
__attribute__((section(".d2_comm")))   static uav::runtime::SeqlockSnapshot<uav::domain::VehicleState> g_state;
__attribute__((section(".d2_comm")))   static uav::runtime::SeqlockSnapshot<uav::domain::GuidanceBundle> g_guid;
__attribute__((section(".d2_comm")))   static uav::runtime::StaticFifo<uav::domain::ImuRawSample, 8> g_imu_fifo;
__attribute__((section(".d2_comm")))   static uav::runtime::UrgentAbortLatch g_abort;
__attribute__((section(".axi_log")))   static uav::runtime::FramedSpscByteRing<65536> g_log;
__attribute__((section(".axi_core")))  static uav::runtime::FixedBufferPool<16384, 4> g_cam_pool;
__attribute__((section(".axi_core")))  static uav::runtime::AttitudeHistoryRing<16> g_att_hist;

extern "C" void* __wrap_malloc(std::size_t);
extern "C" void* __wrap_calloc(std::size_t, std::size_t);
extern "C" void* __wrap_realloc(void*, std::size_t);

extern "C" void Reset_Handler() {
    if (uav::domain::validate_config(g_cfg) == uav::domain::ConfigError::Ok) {
        uav::domain::ImuRawSample s{};
        s.sample_time_us = 1250u;
        g_imu_fifo.try_push(s);
        g_imu_fifo.try_pop(s);

        uav::domain::VehicleState st{};
        st.header.sample_time_us = 2500u;
        st.header.publish_time_us = 2500u;
        st.header.validity_flags = uav::domain::kValid;
        g_state.publish(st);

        uav::domain::GuidanceBundle gb{};
        g_guid.publish(gb);
        g_att_hist.push({2500u, st.att_body_to_ned, 0.0f});
        g_log.try_push_record(1u, 2500u, &st, sizeof(st));

        std::size_t slot = 0u;
        if (g_cam_pool.acquire_for_device(slot)) {
            g_cam_pool.mark_ready(slot, 1024u);
            if (g_cam_pool.claim_for_storage(slot)) {
                g_cam_pool.complete_storage(slot);
            }
        }
        g_abort.latch(1u, 2500u);
    }
    while (true) {}
}

__attribute__((section(".isr_vector"), used))
static void (*const kVectors[])(void) = {
    reinterpret_cast<void (*)(void)>(0x20020000u),
    Reset_Handler
};

#include "autonomy/avoidance.hpp"
#include "autonomy/estimation.hpp"
#include "autonomy/perception.hpp"
#include "autonomy/tracking.hpp"
#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "flight/mission.hpp"
#include "flight/sensor_processing.hpp"
#include "flight/stabilization.hpp"
#include "flight/supervisor.hpp"
#include "platform/virtual_clock.hpp"
#include "runtime/autonomy_system.hpp"
#include "runtime/channels.hpp"
#include "runtime/virtual_scheduler.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>

namespace {

using namespace uav;

struct TypeInfo {
    const char* name;
    std::size_t size_bytes;
    std::size_t align_bytes;
    std::size_t ceiling_bytes; // 0 if no explicit ceiling
};

struct ProcMemStatus {
    std::uint64_t vm_peak_kb{0u};
    std::uint64_t vm_size_kb{0u};
    std::uint64_t vm_hwm_kb{0u};
    std::uint64_t vm_rss_kb{0u};
    std::uint64_t vm_data_kb{0u};
    std::uint64_t vm_stk_kb{0u};
    bool available{false};
};

std::uint64_t parse_kb_value(const std::string& line) {
    const std::size_t colon = line.find(':');
    if (colon == std::string::npos) {
        return 0u;
    }
    std::istringstream iss(line.substr(colon + 1u));
    std::uint64_t val = 0u;
    if (iss >> val) {
        return val;
    }
    return 0u;
}

ProcMemStatus read_proc_self_status() {
    ProcMemStatus st{};
    std::ifstream ifs("/proc/self/status");
    if (!ifs.is_open()) {
        return st;
    }
    st.available = true;
    std::string line{};
    while (std::getline(ifs, line)) {
        if (line.rfind("VmPeak:", 0u) == 0u) {
            st.vm_peak_kb = parse_kb_value(line);
        } else if (line.rfind("VmSize:", 0u) == 0u) {
            st.vm_size_kb = parse_kb_value(line);
        } else if (line.rfind("VmHWM:", 0u) == 0u) {
            st.vm_hwm_kb = parse_kb_value(line);
        } else if (line.rfind("VmRSS:", 0u) == 0u) {
            st.vm_rss_kb = parse_kb_value(line);
        } else if (line.rfind("VmData:", 0u) == 0u) {
            st.vm_data_kb = parse_kb_value(line);
        } else if (line.rfind("VmStk:", 0u) == 0u) {
            st.vm_stk_kb = parse_kb_value(line);
        }
    }
    return st;
}

template <std::size_t N>
void print_size_map(const char* key, const std::array<TypeInfo, N>& items, bool trailing_comma) {
    std::cout << "  \"" << key << "\": {\n";
    for (std::size_t i = 0u; i < N; ++i) {
        std::cout << "    \"" << items[i].name << "\": " << items[i].size_bytes;
        if ((i + 1u) < N) {
            std::cout << ',';
        }
        std::cout << '\n';
    }
    std::cout << "  }" << (trailing_comma ? "," : "") << '\n';
}

template <std::size_t N>
void print_detail_list(const char* key, const std::array<TypeInfo, N>& items, bool trailing_comma) {
    std::cout << "  \"" << key << "\": [\n";
    for (std::size_t i = 0u; i < N; ++i) {
        std::cout << "    {\"name\": \"" << items[i].name
                  << "\", \"sizeof\": " << items[i].size_bytes
                  << ", \"alignof\": " << items[i].align_bytes
                  << ", \"ceiling\": " << items[i].ceiling_bytes << "}";
        if ((i + 1u) < N) {
            std::cout << ',';
        }
        std::cout << '\n';
    }
    std::cout << "  ]" << (trailing_comma ? "," : "") << '\n';
}

// Keep a live statically allocated AutonomySystem and initialize it so resident
// process memory (/proc/self/status VmRSS / VmPeak) reflects real faulted pages.
runtime::AutonomySystem g_live_system{};

} // namespace

int main() {
    const domain::SystemConfig cfg{};
    static const std::array<flight::Waypoint, 2> kRoute = {{
        {{2.5f, 0.0f, -1.6f}, 0.0f, 1.2f, 0.45f, 101u, true},
        {{5.5f, 0.0f, -1.6f}, 0.0f, 1.2f, 0.45f, 102u, false}
    }};
    g_live_system.initialize(cfg, kRoute.data(), kRoute.size(), {0.0f, 0.0f, 0.0f}, 0.0f, 50'000u);
    (void)g_live_system.step_until(60'000u);

    const std::array<TypeInfo, 15> kDomainMessages = {{
        {"MessageHeader",        sizeof(domain::MessageHeader),        alignof(domain::MessageHeader),        32u},
        {"ReferenceHeader",      sizeof(domain::ReferenceHeader),      alignof(domain::ReferenceHeader),      56u},
        {"ImuRawSample",         sizeof(domain::ImuRawSample),         alignof(domain::ImuRawSample),         32u},
        {"AidingSample",         sizeof(domain::AidingSample),         alignof(domain::AidingSample),         48u},
        {"RangeObservation",     sizeof(domain::RangeObservation),     alignof(domain::RangeObservation),     128u},
        {"VehicleState",         sizeof(domain::VehicleState),         alignof(domain::VehicleState),         192u},
        {"NominalReference",     sizeof(domain::NominalReference),     alignof(domain::NominalReference),     128u},
        {"ClearanceModel",       sizeof(domain::ClearanceModel),       alignof(domain::ClearanceModel),       512u},
        {"LocalReference",       sizeof(domain::LocalReference),       alignof(domain::LocalReference),       128u},
        {"ModeDirective",        sizeof(domain::ModeDirective),        alignof(domain::ModeDirective),        96u},
        {"GuidanceBundle",       sizeof(domain::GuidanceBundle),       alignof(domain::GuidanceBundle),       128u},
        {"ControlStatus",        sizeof(domain::ControlStatus),        alignof(domain::ControlStatus),        64u},
        {"DiagnosticEvent",      sizeof(domain::DiagnosticEvent),      alignof(domain::DiagnosticEvent),      32u},
        {"CameraCaptureRequest", sizeof(domain::CameraCaptureRequest), alignof(domain::CameraCaptureRequest), 64u},
        {"CameraCaptureResult",  sizeof(domain::CameraCaptureResult),  alignof(domain::CameraCaptureResult),  64u}
    }};

    const std::array<TypeInfo, 8> kAuxiliaryTypes = {{
        {"ImuIncrement",     sizeof(domain::ImuIncrement),      alignof(domain::ImuIncrement),      0u},
        {"Authority",        sizeof(domain::Authority),         alignof(domain::Authority),         0u},
        {"ClearanceSector",  sizeof(domain::ClearanceSector),   alignof(domain::ClearanceSector),   16u},
        {"SystemConfig",     sizeof(domain::SystemConfig),      alignof(domain::SystemConfig),      0u},
        {"LogRecordHeader",  sizeof(runtime::LogRecordHeader),  alignof(runtime::LogRecordHeader),  16u},
        {"FastLogPayload",   sizeof(runtime::FastLogPayload),   alignof(runtime::FastLogPayload),   64u},
        {"OperatorAbortCmd", sizeof(runtime::OperatorAbortCmd), alignof(runtime::OperatorAbortCmd), 0u},
        {"TraceRecord",      sizeof(runtime::TraceRecord),      alignof(runtime::TraceRecord),      0u}
    }};

    const std::array<TypeInfo, 9> kPortableModules = {{
        {"ImuConditioner",          sizeof(flight::ImuConditioner),            alignof(flight::ImuConditioner),            0u},
        {"AidingConditioner",       sizeof(flight::AidingConditioner),         alignof(flight::AidingConditioner),         0u},
        {"DelayedHorizonEstimator", sizeof(autonomy::DelayedHorizonEstimator), alignof(autonomy::DelayedHorizonEstimator), 32768u},
        {"MissionManager",          sizeof(flight::MissionManager),            alignof(flight::MissionManager),            0u},
        {"ClearancePerception",     sizeof(autonomy::ClearancePerception),     alignof(autonomy::ClearancePerception),     0u},
        {"LocalAvoidance",          sizeof(autonomy::LocalAvoidance),          alignof(autonomy::LocalAvoidance),          0u},
        {"TrajectoryTracker",       sizeof(autonomy::TrajectoryTracker),       alignof(autonomy::TrajectoryTracker),       0u},
        {"FlightStabilizer",        sizeof(flight::FlightStabilizer),          alignof(flight::FlightStabilizer),          0u},
        {"MissionSupervisor",       sizeof(flight::MissionSupervisor),         alignof(flight::MissionSupervisor),         0u}
    }};

    const std::array<TypeInfo, 6> kRuntimeChannels = {{
        {"SeqlockSnapshot<VehicleState>", sizeof(runtime::SeqlockSnapshot<domain::VehicleState>), alignof(runtime::SeqlockSnapshot<domain::VehicleState>), 0u},
        {"StaticFifo<ImuRawSample,8>",    sizeof(runtime::StaticFifo<domain::ImuRawSample, 8u>),  alignof(runtime::StaticFifo<domain::ImuRawSample, 8u>),  0u},
        {"FramedSpscByteRing<65536>",     sizeof(runtime::FramedSpscByteRing<65536u>),            alignof(runtime::FramedSpscByteRing<65536u>),            0u},
        {"FixedBufferPool<16384,4>",      sizeof(runtime::FixedBufferPool<16384u, 4u>),           alignof(runtime::FixedBufferPool<16384u, 4u>),           0u},
        {"AttitudeHistoryRing<16>",       sizeof(runtime::AttitudeHistoryRing<16u>),              alignof(runtime::AttitudeHistoryRing<16u>),              0u},
        {"UrgentAbortLatch",              sizeof(runtime::UrgentAbortLatch),                      alignof(runtime::UrgentAbortLatch),                      0u}
    }};

    const std::array<TypeInfo, 15> kAllRuntimeInstances = {{
        {"StaticFifo<ImuRawSample,8>",           sizeof(runtime::StaticFifo<domain::ImuRawSample, 8u>),          alignof(runtime::StaticFifo<domain::ImuRawSample, 8u>),          0u},
        {"StaticFifo<AidingSample,32>",          sizeof(runtime::StaticFifo<domain::AidingSample, 32u>),         alignof(runtime::StaticFifo<domain::AidingSample, 32u>),         0u},
        {"StaticFifo<AidingSample,16>",          sizeof(runtime::StaticFifo<domain::AidingSample, 16u>),         alignof(runtime::StaticFifo<domain::AidingSample, 16u>),         0u},
        {"StaticFifo<OperatorAbortCmd,8>",       sizeof(runtime::StaticFifo<runtime::OperatorAbortCmd, 8u>),     alignof(runtime::StaticFifo<runtime::OperatorAbortCmd, 8u>),     0u},
        {"StaticFifo<CameraCaptureRequest,4>",   sizeof(runtime::StaticFifo<domain::CameraCaptureRequest, 4u>),  alignof(runtime::StaticFifo<domain::CameraCaptureRequest, 4u>),  0u},
        {"StaticFifo<CameraCaptureResult,4>",    sizeof(runtime::StaticFifo<domain::CameraCaptureResult, 4u>),   alignof(runtime::StaticFifo<domain::CameraCaptureResult, 4u>),   0u},
        {"StaticFifo<DiagnosticEvent,32>",       sizeof(runtime::StaticFifo<domain::DiagnosticEvent, 32u>),      alignof(runtime::StaticFifo<domain::DiagnosticEvent, 32u>),      0u},
        {"SeqlockSnapshot<VehicleState>",        sizeof(runtime::SeqlockSnapshot<domain::VehicleState>),         alignof(runtime::SeqlockSnapshot<domain::VehicleState>),         0u},
        {"SeqlockSnapshot<ControlStatus>",       sizeof(runtime::SeqlockSnapshot<domain::ControlStatus>),        alignof(runtime::SeqlockSnapshot<domain::ControlStatus>),        0u},
        {"SeqlockSnapshot<ModeDirective>",       sizeof(runtime::SeqlockSnapshot<domain::ModeDirective>),        alignof(runtime::SeqlockSnapshot<domain::ModeDirective>),        0u},
        {"SeqlockSnapshot<NominalReference>",    sizeof(runtime::SeqlockSnapshot<domain::NominalReference>),     alignof(runtime::SeqlockSnapshot<domain::NominalReference>),     0u},
        {"SeqlockSnapshot<LocalReference>",      sizeof(runtime::SeqlockSnapshot<domain::LocalReference>),       alignof(runtime::SeqlockSnapshot<domain::LocalReference>),       0u},
        {"SeqlockSnapshot<ClearanceModel>",      sizeof(runtime::SeqlockSnapshot<domain::ClearanceModel>),       alignof(runtime::SeqlockSnapshot<domain::ClearanceModel>),       0u},
        {"SeqlockSnapshot<GuidanceBundle>",      sizeof(runtime::SeqlockSnapshot<domain::GuidanceBundle>),       alignof(runtime::SeqlockSnapshot<domain::GuidanceBundle>),       0u},
        {"SeqlockSnapshot<RangeObservation>",    sizeof(runtime::SeqlockSnapshot<domain::RangeObservation>),     alignof(runtime::SeqlockSnapshot<domain::RangeObservation>),     0u}
    }};

    const ProcMemStatus mem = read_proc_self_status();

    std::cout << "{\n";
    std::cout << "  \"pointer_size_bytes\": " << sizeof(void*) << ",\n";
    print_size_map("domain_messages", kDomainMessages, true);
    print_detail_list("domain_messages_detail", kDomainMessages, true);
    print_size_map("auxiliary_types", kAuxiliaryTypes, true);
    print_size_map("portable_modules", kPortableModules, true);
    print_detail_list("portable_modules_detail", kPortableModules, true);
    print_size_map("runtime_channels", kRuntimeChannels, true);
    print_detail_list("runtime_channels_detail", kRuntimeChannels, true);
    print_size_map("all_runtime_channel_types", kAllRuntimeInstances, true);
    std::cout << "  \"composed_runtime\": {\n";
    std::cout << "    \"AutonomySystem\": " << sizeof(runtime::AutonomySystem) << ",\n";
    std::cout << "    \"AutonomySystem_alignof\": " << alignof(runtime::AutonomySystem) << ",\n";
    std::cout << "    \"VirtualScheduler<4096>\": " << sizeof(runtime::VirtualScheduler<4096u>) << ",\n";
    std::cout << "    \"VirtualClock\": " << sizeof(platform::VirtualClock) << "\n";
    std::cout << "  },\n";
    std::cout << "  \"host_process_memory\": {\n";
    std::cout << "    \"source\": \"/proc/self/status\",\n";
    std::cout << "    \"available\": " << (mem.available ? "true" : "false") << ",\n";
    std::cout << "    \"VmRSS_kB\": " << mem.vm_rss_kb << ",\n";
    std::cout << "    \"VmPeak_kB\": " << mem.vm_peak_kb << ",\n";
    std::cout << "    \"VmSize_kB\": " << mem.vm_size_kb << ",\n";
    std::cout << "    \"VmHWM_kB\": " << mem.vm_hwm_kb << ",\n";
    std::cout << "    \"VmData_kB\": " << mem.vm_data_kb << ",\n";
    std::cout << "    \"VmStk_kB\": " << mem.vm_stk_kb << "\n";
    std::cout << "  }\n";
    std::cout << "}\n";
    return 0;
}

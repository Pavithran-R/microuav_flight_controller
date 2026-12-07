#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "runtime/autonomy_system.hpp"
#include "services/flight_logger.hpp"
#include "simulation/environments/warehouse.hpp"
#include "simulation/physics/quadrotor_plant.hpp"
#include "simulation/scenarios/scenario_config.hpp"
#include "simulation/sensors/synthetic_sensors.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace {

using namespace uav;

int g_failures = 0;

void check(bool cond, const char* expr, const char* test_name, int line) {
    if (!cond) {
        std::cerr << "[FAIL] " << test_name << ":" << line << " -> " << expr << "\n";
        ++g_failures;
    }
}

#define EXPECT(cond) check((cond), #cond, __func__, __LINE__)

// 1. Verify IEEE 802.3 CRC32 standard test vector ("123456789" -> 0xCBF43926)
void test_crc32_known_vector() {
    const std::uint8_t msg[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    const std::uint32_t c = services::crc32(msg, sizeof(msg));
    EXPECT(c == 0xCBF43926u);
    std::cout << "[PASS] test_crc32_known_vector\n";
}

// 2. Verify LogFileHeader round-trip, explicit little-endian layout, bad magic, and 1-bit corruption
void test_file_header_roundtrip_and_corruption() {
    services::LogFileHeader hdr{};
    hdr.flags         = services::kFlagFlightLog;
    hdr.config_hash   = 0x12345678u;
    hdr.prng_seed     = 0xAABBCCDDu;
    hdr.build_id      = 0x20260402u;
    hdr.start_time_us = 0x0102030405060708ULL;

    std::array<std::uint8_t, services::kFileHeaderBytes> buf{};
    const std::size_t n = services::encode_file_header(hdr, buf.data(), buf.size());
    EXPECT(n == services::kFileHeaderBytes);

    // Explicit little-endian wire checks
    EXPECT(buf[0] == 'U' && buf[7] == '2');
    EXPECT(buf[8] == 0x02u && buf[9] == 0x00u);   // schema_version = 2 LE
    EXPECT(buf[12] == 0x78u && buf[15] == 0x12u); // config_hash LE
    EXPECT(buf[24] == 0x08u && buf[31] == 0x01u); // start_time_us LE

    services::LogFileHeader dec{};
    EXPECT(services::decode_file_header(buf.data(), buf.size(), dec) == services::DecodeStatus::Ok);
    EXPECT(dec.magic == services::kLogMagic);
    EXPECT(dec.schema_version == services::kSchemaVersion);
    EXPECT(dec.flags == hdr.flags);
    EXPECT(dec.config_hash == hdr.config_hash);
    EXPECT(dec.prng_seed == hdr.prng_seed);
    EXPECT(dec.build_id == hdr.build_id);
    EXPECT(dec.start_time_us == hdr.start_time_us);

    // Flipping any 1 bit after magic (bytes 8..35) MUST fail with CrcMismatch or UnsupportedSchema
    for (std::size_t byte_i = 10u; byte_i < buf.size(); ++byte_i) {
        auto corrupted = buf;
        corrupted[byte_i] ^= 0x01u;
        services::LogFileHeader bad{};
        EXPECT(services::decode_file_header(corrupted.data(), corrupted.size(), bad) ==
               services::DecodeStatus::CrcMismatch);
    }

    // Corrupting magic must fail with BadMagic
    auto bad_magic = buf;
    bad_magic[0] ^= 0x01u;
    services::LogFileHeader bad{};
    EXPECT(services::decode_file_header(bad_magic.data(), bad_magic.size(), bad) ==
           services::DecodeStatus::BadMagic);

    std::cout << "[PASS] test_file_header_roundtrip_and_corruption\n";
}

// 3. Round-trip every single LogRecordType (1..10) + frame 1-bit corruption checks
void test_all_record_types_roundtrip_and_crc_corruption() {
    std::array<std::uint8_t, services::kMaxPayloadBytes> pbuf{};
    std::array<std::uint8_t, services::kMaxFrameBytes> fbuf{};
    std::array<std::uint8_t, services::kMaxPayloadBytes> dec_pbuf{};

    auto check_frame_roundtrip_and_bitflips = [&](services::LogRecordType type,
                                                  std::uint32_t seq,
                                                  domain::TimeUs ts,
                                                  std::size_t plen) {
        const std::size_t flen = services::encode_frame(
            type, seq, ts, pbuf.data(), static_cast<std::uint16_t>(plen), fbuf.data(), fbuf.size());
        EXPECT(flen == services::kRecordOverheadBytes + plen);

        services::FrameHeader fhdr{};
        std::size_t consumed = 0u;
        EXPECT(services::decode_frame(
                   fbuf.data(), flen, fhdr, dec_pbuf.data(), dec_pbuf.size(), consumed) ==
               services::DecodeStatus::Ok);
        EXPECT(consumed == flen);
        EXPECT(fhdr.record_type == type);
        EXPECT(fhdr.payload_len == plen);
        EXPECT(fhdr.sequence == seq);
        EXPECT(fhdr.timestamp_us == ts);

        // Flip 1 bit in header (timestamp), payload (first & last byte), and CRC trailer
        const std::array<std::size_t, 4u> flip_offsets{{
            8u,
            services::kRecordHeaderBytes,
            services::kRecordHeaderBytes + (plen > 0u ? (plen - 1u) : 0u),
            flen - 1u
        }};
        for (std::size_t pos : flip_offsets) {
            auto bad_frame = fbuf;
            bad_frame[pos] ^= 0x04u;
            services::FrameHeader bad_hdr{};
            std::size_t bad_consumed = 0u;
            const auto st = services::decode_frame(
                bad_frame.data(), flen, bad_hdr, dec_pbuf.data(), dec_pbuf.size(), bad_consumed);
            EXPECT(st == services::DecodeStatus::CrcMismatch);
        }
    };

    // 1. ImuInput
    {
        domain::ImuRawSample in{};
        in.sample_time_us = 123'456u;
        in.accel_raw[0]   = -1234;
        in.accel_raw[1]   = 5678;
        in.accel_raw[2]   = -2048;
        in.gyro_raw[0]    = 42;
        in.gyro_raw[1]    = -99;
        in.gyro_raw[2]    = 314;
        in.temp_raw       = 2515;
        in.status_flags   = 0x0003u;
        in.sequence       = 777u;
        in.dt_us          = 1250u;
        const std::size_t n = services::encode_imu_input(in, pbuf.data(), pbuf.size());
        EXPECT(n == services::kImuInputPayloadBytes);
        check_frame_roundtrip_and_bitflips(services::LogRecordType::ImuInput, 1u, in.sample_time_us, n);
        domain::ImuRawSample out{};
        EXPECT(services::decode_imu_input(dec_pbuf.data(), n, out) == services::DecodeStatus::Ok);
        EXPECT(out.sample_time_us == in.sample_time_us);
        EXPECT(out.accel_raw[0] == in.accel_raw[0] && out.accel_raw[1] == in.accel_raw[1] && out.accel_raw[2] == in.accel_raw[2]);
        EXPECT(out.gyro_raw[0] == in.gyro_raw[0] && out.gyro_raw[1] == in.gyro_raw[1] && out.gyro_raw[2] == in.gyro_raw[2]);
        EXPECT(out.temp_raw == in.temp_raw && out.status_flags == in.status_flags);
        EXPECT(out.sequence == in.sequence && out.dt_us == in.dt_us);
    }

    // 2. AidingInput
    {
        domain::AidingSample in{};
        in.sample_time_us  = 200'000u;
        in.publish_time_us = 220'000u;
        in.kind            = domain::AidingKind::OpticalFlow;
        in.valid           = 1u;
        in.quality         = 235u;
        in.dt_us           = 10'000u;
        in.v[0]            = 0.75f;
        in.v[1]            = -0.25f;
        in.v[2]            = 1.5f;
        const std::size_t n = services::encode_aiding_input(in, pbuf.data(), pbuf.size());
        EXPECT(n == services::kAidingInputPayloadBytes);
        check_frame_roundtrip_and_bitflips(services::LogRecordType::AidingInput, 2u, in.publish_time_us, n);
        domain::AidingSample out{};
        EXPECT(services::decode_aiding_input(dec_pbuf.data(), n, out) == services::DecodeStatus::Ok);
        EXPECT(out.sample_time_us == in.sample_time_us && out.publish_time_us == in.publish_time_us);
        EXPECT(out.kind == in.kind && out.valid == in.valid && out.quality == in.quality && out.dt_us == in.dt_us);
        EXPECT(out.v[0] == in.v[0] && out.v[1] == in.v[1] && out.v[2] == in.v[2]);
    }

    // 3. RangeInput
    {
        domain::RangeObservation in{};
        in.header.sample_time_us  = 300'000u;
        in.header.publish_time_us = 310'000u;
        in.header.validity_flags  = domain::kValid;
        in.sensor_index           = 2u;
        in.zone_count             = 16u;
        in.mount_yaw_rad          = 1.5707963f;
        in.mount_pitch_rad        = -0.05f;
        in.max_range_m            = 4.0f;
        for (std::uint16_t i = 0u; i < 16u; ++i) {
            in.range_mm[i]    = static_cast<std::uint16_t>(500u + i * 111u);
            in.zone_status[i] = static_cast<std::uint8_t>(i % 3u);
        }
        const std::size_t n = services::encode_range_input(in, pbuf.data(), pbuf.size());
        EXPECT(n == services::kRangeInputPayloadBytes);
        check_frame_roundtrip_and_bitflips(services::LogRecordType::RangeInput, 3u, in.header.publish_time_us, n);
        domain::RangeObservation out{};
        EXPECT(services::decode_range_input(dec_pbuf.data(), n, out) == services::DecodeStatus::Ok);
        EXPECT(out.header.sample_time_us == in.header.sample_time_us);
        EXPECT(out.header.publish_time_us == in.header.publish_time_us);
        EXPECT(out.header.validity_flags == in.header.validity_flags);
        EXPECT(out.sensor_index == in.sensor_index && out.zone_count == in.zone_count);
        EXPECT(out.mount_yaw_rad == in.mount_yaw_rad && out.mount_pitch_rad == in.mount_pitch_rad);
        EXPECT(out.max_range_m == in.max_range_m);
        for (int i = 0; i < 16; ++i) {
            EXPECT(out.range_mm[i] == in.range_mm[i]);
            EXPECT(out.zone_status[i] == in.zone_status[i]);
        }
    }

    // 4. StateEstimate
    {
        services::StateEstimateRecord in{};
        in.timestamp_us      = 400'000u;
        in.pos_ned_m[0]      = 1.25f;
        in.pos_ned_m[1]      = -0.50f;
        in.pos_ned_m[2]      = -1.60f;
        in.vel_ned_mps[0]    = 0.80f;
        in.vel_ned_mps[1]    = 0.10f;
        in.vel_ned_mps[2]    = -0.02f;
        in.quat[0]           = 0.99f;
        in.quat[1]           = 0.01f;
        in.quat[2]           = -0.02f;
        in.quat[3]           = 0.139f;
        in.h_agl_m           = 1.60f;
        in.h_terrain_m       = 0.95f;
        in.capabilities      = domain::cap::kFullMission;
        in.state_reset_epoch = 3u;
        const std::size_t n = services::encode_state_estimate(in, pbuf.data(), pbuf.size());
        EXPECT(n == services::kStateEstimatePayloadBytes);
        check_frame_roundtrip_and_bitflips(services::LogRecordType::StateEstimate, 4u, in.timestamp_us, n);
        services::StateEstimateRecord out{};
        EXPECT(services::decode_state_estimate(dec_pbuf.data(), n, out) == services::DecodeStatus::Ok);
        EXPECT(out.timestamp_us == in.timestamp_us);
        EXPECT(out.pos_ned_m[0] == in.pos_ned_m[0] && out.pos_ned_m[2] == in.pos_ned_m[2]);
        EXPECT(out.vel_ned_mps[0] == in.vel_ned_mps[0] && out.quat[3] == in.quat[3]);
        EXPECT(out.h_agl_m == in.h_agl_m && out.h_terrain_m == in.h_terrain_m);
        EXPECT(out.capabilities == in.capabilities && out.state_reset_epoch == in.state_reset_epoch);
    }

    // 5. ModeTransition
    {
        services::ModeTransitionRecord in{};
        in.timestamp_us      = 500'000u;
        in.mode_epoch        = 5u;
        in.mode              = domain::FlightMode::Inspection;
        in.armed_permitted   = 1u;
        in.mission_permitted = 1u;
        in.fault_code        = 0u;
        const std::size_t n = services::encode_mode_transition(in, pbuf.data(), pbuf.size());
        EXPECT(n == services::kModeTransitionPayloadBytes);
        check_frame_roundtrip_and_bitflips(services::LogRecordType::ModeTransition, 5u, in.timestamp_us, n);
        services::ModeTransitionRecord out{};
        EXPECT(services::decode_mode_transition(dec_pbuf.data(), n, out) == services::DecodeStatus::Ok);
        EXPECT(out.timestamp_us == in.timestamp_us && out.mode_epoch == in.mode_epoch);
        EXPECT(out.mode == in.mode && out.armed_permitted == in.armed_permitted);
        EXPECT(out.mission_permitted == in.mission_permitted && out.fault_code == in.fault_code);
    }

    // 6. ControlOutput
    {
        services::ControlOutputRecord in{};
        in.timestamp_us        = 600'000u;
        in.motor_cmd[0]        = 0.51f;
        in.motor_cmd[1]        = 0.49f;
        in.motor_cmd[2]        = 0.52f;
        in.motor_cmd[3]        = 0.48f;
        in.saturated_axes      = 0x05u;
        in.last_reject         = domain::Reject::ResetMismatch;
        in.fallback_active     = 1u;
        in.armed_output_active = 1u;
        const std::size_t n = services::encode_control_output(in, pbuf.data(), pbuf.size());
        EXPECT(n == services::kControlOutputPayloadBytes);
        check_frame_roundtrip_and_bitflips(services::LogRecordType::ControlOutput, 6u, in.timestamp_us, n);
        services::ControlOutputRecord out{};
        EXPECT(services::decode_control_output(dec_pbuf.data(), n, out) == services::DecodeStatus::Ok);
        EXPECT(out.timestamp_us == in.timestamp_us);
        EXPECT(out.motor_cmd[0] == in.motor_cmd[0] && out.motor_cmd[3] == in.motor_cmd[3]);
        EXPECT(out.saturated_axes == in.saturated_axes && out.last_reject == in.last_reject);
        EXPECT(out.fallback_active == in.fallback_active && out.armed_output_active == in.armed_output_active);
    }

    // 7. TaskExecRecord
    {
        services::TaskExecLogRecord in{};
        in.task_id         = static_cast<std::uint8_t>(runtime::TaskId::Avoidance);
        in.deadline_missed = 0u;
        in.release_gen     = 42u;
        in.release_us      = 700'000u;
        in.start_us        = 700'020u;
        in.finish_us       = 700'470u;
        const std::size_t n = services::encode_task_exec(in, pbuf.data(), pbuf.size());
        EXPECT(n == services::kTaskExecPayloadBytes);
        check_frame_roundtrip_and_bitflips(services::LogRecordType::TaskExecRecord, 7u, in.start_us, n);
        services::TaskExecLogRecord out{};
        EXPECT(services::decode_task_exec(dec_pbuf.data(), n, out) == services::DecodeStatus::Ok);
        EXPECT(out.task_id == in.task_id && out.deadline_missed == in.deadline_missed);
        EXPECT(out.release_gen == in.release_gen && out.release_us == in.release_us);
        EXPECT(out.start_us == in.start_us && out.finish_us == in.finish_us);
    }

    // 8. FaultEvent
    {
        services::FaultEventRecord in{};
        in.timestamp_us = 800'000u;
        in.source       = domain::SourceId::M02Estimator;
        in.severity     = 2u;
        in.event_code   = 201u;
        in.detail_u32   = 0xDEADBEEFu;
        const std::size_t n = services::encode_fault_event(in, pbuf.data(), pbuf.size());
        EXPECT(n == services::kFaultEventPayloadBytes);
        check_frame_roundtrip_and_bitflips(services::LogRecordType::FaultEvent, 8u, in.timestamp_us, n);
        services::FaultEventRecord out{};
        EXPECT(services::decode_fault_event(dec_pbuf.data(), n, out) == services::DecodeStatus::Ok);
        EXPECT(out.timestamp_us == in.timestamp_us && out.source == in.source);
        EXPECT(out.severity == in.severity && out.event_code == in.event_code && out.detail_u32 == in.detail_u32);
    }

    // 9. CommDiag
    {
        services::CommDiagRecord in{};
        in.timestamp_us   = 900'000u;
        in.imu_drops      = 1u;
        in.log_drops      = 0u;
        in.log_hwm        = 4096u;
        in.max_clr_age_us = 77'500u;
        const std::size_t n = services::encode_comm_diag(in, pbuf.data(), pbuf.size());
        EXPECT(n == services::kCommDiagPayloadBytes);
        check_frame_roundtrip_and_bitflips(services::LogRecordType::CommDiag, 9u, in.timestamp_us, n);
        services::CommDiagRecord out{};
        EXPECT(services::decode_comm_diag(dec_pbuf.data(), n, out) == services::DecodeStatus::Ok);
        EXPECT(out.timestamp_us == in.timestamp_us && out.imu_drops == in.imu_drops);
        EXPECT(out.log_drops == in.log_drops && out.log_hwm == in.log_hwm);
        EXPECT(out.max_clr_age_us == in.max_clr_age_us);
    }

    // 10. GroundTruth
    {
        services::GroundTruthRecord in{};
        in.timestamp_us   = 1'000'000u;
        in.pos_ned_m[0]   = 3.5f;
        in.pos_ned_m[1]   = -0.2f;
        in.pos_ned_m[2]   = -1.6f;
        in.vel_ned_mps[0] = 1.1f;
        in.vel_ned_mps[1] = -0.1f;
        in.vel_ned_mps[2] = 0.05f;
        in.roll_rad       = 0.04f;
        in.pitch_rad      = -0.06f;
        in.yaw_rad        = 0.12f;
        in.agl_m          = 0.60f;
        in.collided       = 0u;
        const std::size_t n = services::encode_ground_truth(in, pbuf.data(), pbuf.size());
        EXPECT(n == services::kGroundTruthPayloadBytes);
        check_frame_roundtrip_and_bitflips(services::LogRecordType::GroundTruth, 10u, in.timestamp_us, n);
        services::GroundTruthRecord out{};
        EXPECT(services::decode_ground_truth(dec_pbuf.data(), n, out) == services::DecodeStatus::Ok);
        EXPECT(out.timestamp_us == in.timestamp_us);
        EXPECT(out.pos_ned_m[0] == in.pos_ned_m[0] && out.pos_ned_m[2] == in.pos_ned_m[2]);
        EXPECT(out.vel_ned_mps[0] == in.vel_ned_mps[0] && out.roll_rad == in.roll_rad);
        EXPECT(out.pitch_rad == in.pitch_rad && out.yaw_rad == in.yaw_rad);
        EXPECT(out.agl_m == in.agl_m && out.collided == in.collided);
    }

    std::cout << "[PASS] test_all_record_types_roundtrip_and_crc_corruption\n";
}

// Helper for onboard airborne detection (identical in live & replay)
void update_onboard_airborne(const runtime::AutonomySystem& sys, bool& airborne_est) noexcept {
    const auto& st  = sys.latest_state();
    const auto mode = sys.latest_mode().mode;
    if (!airborne_est) {
        if (st.h_agl_m > 0.12f &&
            mode != domain::FlightMode::Landing &&
            mode != domain::FlightMode::Disarmed &&
            mode != domain::FlightMode::FaultLatched) {
            airborne_est = true;
        }
    } else {
        const bool descending =
            (mode == domain::FlightMode::Landing) || (mode == domain::FlightMode::Degraded);
        if (descending && st.h_agl_m < 0.08f && std::fabs(st.vel_ned_mps.z) < 0.25f) {
            airborne_est = false;
        }
    }
}

void apply_step_commands(runtime::AutonomySystem& sys,
                         domain::TimeUs now_us,
                         domain::TimeUs start_us,
                         bool& airborne_est) noexcept {
    const domain::TimeUs elapsed_us = (now_us >= start_us) ? (now_us - start_us) : 0u;
    update_onboard_airborne(sys, airborne_est);
    const bool mission_done = sys.mission_completed();
    const bool arm_cmd      = (!mission_done) && (elapsed_us >= 100'000u);
    const bool start_cmd    = (!mission_done) && (elapsed_us >= 200'000u);
    sys.set_operator_commands(arm_cmd, start_cmd, false);
    sys.set_environment_flags(airborne_est, !airborne_est, false, false, false, false);
}

// 4. Full closed-loop record -> binary file -> deterministic offline replay equivalence
void test_closed_loop_record_and_deterministic_replay() {
    constexpr domain::TimeUs kStartUs = 50'000u;
    constexpr domain::TimeUs kDtUs    = 1'250u;

    const std::string flight_path = "results/_test_m4_flight_log.bin";
    const std::string gt_path     = "results/_test_m4_ground_truth.bin";
    std::filesystem::create_directories("results");

    const sim::ScenarioSpec spec = sim::make_scenario("nominal_warehouse");
    const sim::WarehouseEnvironment env =
        sim::WarehouseEnvironment::make_default_warehouse(spec.include_unexpected_pillar);

    sim::QuadrotorPlant plant{};
    plant.reset({0.0f, 0.0f, 0.0f}, 0.0f);
    sim::SyntheticSensorSuite sensors(spec.sensor_cfg);

    std::array<flight::Waypoint, flight::MissionManager::kMaxWaypoints> route{};
    const std::size_t route_len =
        std::min(spec.waypoint_count, flight::MissionManager::kMaxWaypoints);
    for (std::size_t i = 0u; i < route_len; ++i) {
        route[i].pos_ned_m           = spec.waypoints[i].pos_ned;
        route[i].yaw_rad             = spec.waypoints[i].yaw_rad;
        route[i].max_speed_mps       = spec.waypoints[i].max_speed_mps;
        route[i].acceptance_radius_m = 0.45f;
        route[i].target_id           = spec.waypoints[i].target_id;
        route[i].capture_image       = spec.waypoints[i].capture;
    }

    domain::SystemConfig cfg{};
    cfg.avoidance.vehicle_margin_m        = 0.85f;
    cfg.avoidance.conservative_decel_mps2 = 1.0f;
    cfg.avoidance.reaction_delay_s        = 0.12f;

    runtime::AutonomySystem live_sys{};
    live_sys.initialize(cfg, route.data(), route_len, {0.0f, 0.0f, 0.0f}, 0.0f, kStartUs);

    services::LogFileHeader fl_hdr{};
    fl_hdr.flags         = services::kFlagFlightLog;
    fl_hdr.config_hash   = services::hash_config(cfg);
    fl_hdr.prng_seed     = spec.seed;
    fl_hdr.build_id      = 0x20260402u;
    fl_hdr.start_time_us = kStartUs;

    services::LogFileHeader gt_hdr = fl_hdr;
    gt_hdr.flags                   = services::kFlagGroundTruth;

    {
        services::BinaryLogWriter fl_writer{};
        services::BinaryLogWriter gt_writer{};
        EXPECT(fl_writer.open(flight_path.c_str(), fl_hdr));
        EXPECT(gt_writer.open(gt_path.c_str(), gt_hdr));

        bool airborne_est             = false;
        bool has_mode                 = false;
        domain::FlightMode prev_mode  = domain::FlightMode::Initializing;
        std::uint32_t prev_mode_epoch = 0u;
        std::uint32_t prev_state_seq  = live_sys.latest_state().header.sequence;
        std::uint32_t prev_ctrl_seq   = live_sys.latest_control().header.sequence;

        const std::uint64_t total_steps = spec.duration_us / kDtUs;
        for (std::uint64_t step = 0u; step <= total_steps; ++step) {
            const domain::TimeUs now_us = kStartUs + step * kDtUs;
            const float dt_s = (step == 0u) ? 0.0f : (static_cast<float>(kDtUs) * 1e-6f);
            plant.step(live_sys.latest_control(), dt_s, env, now_us);
            const auto& gt = plant.truth();

            apply_step_commands(live_sys, now_us, kStartUs, airborne_est);

            domain::ImuRawSample imu_raw{};
            if (sensors.sample_imu(gt, imu_raw)) {
                imu_raw.status_flags =
                    (imu_raw.status_flags == static_cast<std::uint16_t>(domain::kValid))
                        ? 0u
                        : imu_raw.status_flags;
                if (live_sys.push_imu_raw(imu_raw)) {
                    EXPECT(fl_writer.write_imu_input(imu_raw, now_us));
                }
            }
            if ((step % 8u) == 0u) {
                domain::AidingSample aid{};
                if (sensors.produce_optical_flow(gt, now_us, aid)) {
                    if (live_sys.push_aiding_raw(aid)) {
                        EXPECT(fl_writer.write_aiding_input(aid, now_us));
                    }
                }
                if (sensors.produce_downward_tof(gt, env, now_us, aid)) {
                    if (live_sys.push_aiding_raw(aid)) {
                        EXPECT(fl_writer.write_aiding_input(aid, now_us));
                    }
                }
                domain::RangeObservation mz{};
                if (sensors.produce_multizone_tof(gt, env, now_us, mz)) {
                    if (live_sys.push_range_raw(mz, now_us)) {
                        EXPECT(fl_writer.write_range_input(mz, now_us));
                    }
                }
                std::array<domain::RangeObservation, 3> dirs{};
                if (sensors.produce_directional_tofs(gt, env, now_us, dirs)) {
                    for (const auto& d : dirs) {
                        if (live_sys.push_range_raw(d, now_us)) {
                            EXPECT(fl_writer.write_range_input(d, now_us));
                        }
                    }
                }
            }
            if ((step % 32u) == 0u) {
                domain::AidingSample aid{};
                if (sensors.produce_barometer(gt, now_us, aid)) {
                    if (live_sys.push_aiding_raw(aid)) {
                        EXPECT(fl_writer.write_aiding_input(aid, now_us));
                    }
                }
                if (sensors.produce_magnetometer(gt, env, now_us, aid)) {
                    if (live_sys.push_aiding_raw(aid)) {
                        EXPECT(fl_writer.write_aiding_input(aid, now_us));
                    }
                }
            }

            const std::uint32_t n_exec = live_sys.step_until(now_us);
            const std::size_t tc = live_sys.scheduler().trace_count();
            const std::size_t to_emit = std::min<std::size_t>(n_exec, tc);
            for (std::size_t i = tc - to_emit; i < tc; ++i) {
                EXPECT(fl_writer.write_task_exec(
                    services::TaskExecLogRecord::from_trace(live_sys.scheduler().trace_at(i)),
                    now_us));
            }

            const auto& st = live_sys.latest_state();
            if (st.header.sequence != prev_state_seq) {
                prev_state_seq = st.header.sequence;
                EXPECT(fl_writer.write_state_estimate(
                    services::StateEstimateRecord::from_vehicle_state(st), now_us));

                services::GroundTruthRecord gtr{};
                gtr.timestamp_us   = gt.time_us;
                gtr.pos_ned_m[0]   = gt.pos_ned.x;
                gtr.pos_ned_m[1]   = gt.pos_ned.y;
                gtr.pos_ned_m[2]   = gt.pos_ned.z;
                gtr.vel_ned_mps[0] = gt.vel_ned.x;
                gtr.vel_ned_mps[1] = gt.vel_ned.y;
                gtr.vel_ned_mps[2] = gt.vel_ned.z;
                gtr.roll_rad       = gt.roll;
                gtr.pitch_rad      = gt.pitch;
                gtr.yaw_rad        = gt.yaw;
                gtr.agl_m          = gt.true_agl_m;
                gtr.collided       = gt.collided ? 1u : 0u;
                EXPECT(gt_writer.write_ground_truth(gtr, now_us));
            }

            const auto& ctrl = live_sys.latest_control();
            if (ctrl.header.sequence != prev_ctrl_seq) {
                prev_ctrl_seq = ctrl.header.sequence;
                EXPECT(fl_writer.write_control_output(
                    services::ControlOutputRecord::from_control_status(ctrl), now_us));
            }

            const auto& md = live_sys.latest_mode();
            if ((md.header.validity_flags & domain::kValid) != 0u &&
                (!has_mode || md.mode != prev_mode || md.mode_epoch != prev_mode_epoch)) {
                has_mode        = true;
                prev_mode       = md.mode;
                prev_mode_epoch = md.mode_epoch;
                EXPECT(fl_writer.write_mode_transition(
                    services::ModeTransitionRecord::from_mode_directive(md), now_us));
            }

            if ((step % 80u) == 0u) {
                services::CommDiagRecord cd{};
                cd.timestamp_us   = now_us;
                cd.imu_drops      = live_sys.imu_fifo().dropped();
                cd.log_drops      = live_sys.fast_log_ring().dropped_records();
                cd.log_hwm        = live_sys.fast_log_ring().high_watermark();
                cd.max_clr_age_us = live_sys.max_inspection_clearance_age_us();
                EXPECT(fl_writer.write_comm_diag(cd, now_us));
            }
        }
        fl_writer.close();
        gt_writer.close();
    }

    // Offline deterministic replay into brand-new AutonomySystem (NO plant, NO sensors)
    services::BinaryLogReader reader{};
    services::LogFileHeader read_hdr{};
    EXPECT(reader.open(flight_path.c_str(), read_hdr));
    EXPECT(read_hdr.magic == services::kLogMagic);
    EXPECT(read_hdr.schema_version == services::kSchemaVersion);
    EXPECT(read_hdr.config_hash == fl_hdr.config_hash);
    EXPECT(read_hdr.prng_seed == spec.seed);
    EXPECT(read_hdr.start_time_us == kStartUs);

    runtime::AutonomySystem replay_sys{};
    replay_sys.initialize(cfg, route.data(), route_len, {0.0f, 0.0f, 0.0f}, 0.0f, read_hdr.start_time_us);

    bool airborne_est             = false;
    bool replay_has_mode          = false;
    domain::FlightMode r_prev_m   = domain::FlightMode::Initializing;
    std::uint32_t r_prev_ep       = 0u;
    std::vector<services::ModeTransitionRecord> rec_modes{};
    std::vector<services::ModeTransitionRecord> rep_modes{};

    auto step_replay = [&](domain::TimeUs tick_us) {
        apply_step_commands(replay_sys, tick_us, read_hdr.start_time_us, airborne_est);
        (void)replay_sys.step_until(tick_us);
        const auto& md = replay_sys.latest_mode();
        if ((md.header.validity_flags & domain::kValid) != 0u &&
            (!replay_has_mode || md.mode != r_prev_m || md.mode_epoch != r_prev_ep)) {
            replay_has_mode = true;
            r_prev_m        = md.mode;
            r_prev_ep       = md.mode_epoch;
            rep_modes.push_back(services::ModeTransitionRecord::from_mode_directive(md));
        }
    };

    domain::TimeUs cur_step_us = read_hdr.start_time_us;
    bool cur_step_executed     = false;
    double max_pos_diff        = 0.0;
    double max_motor_diff      = 0.0;
    std::uint64_t state_cmps   = 0u;
    std::uint64_t ctrl_cmps    = 0u;
    std::uint64_t gt_in_flight = 0u;

    std::array<std::uint8_t, services::kMaxPayloadBytes> payload{};
    services::FrameHeader fhdr{};

    while (true) {
        const auto st = reader.read_next(fhdr, payload.data(), payload.size());
        if (st == services::DecodeStatus::EndOfFile) break;
        EXPECT(st == services::DecodeStatus::Ok);
        if (st != services::DecodeStatus::Ok) break;

        if (fhdr.timestamp_us > cur_step_us) {
            if (!cur_step_executed) step_replay(cur_step_us);
            cur_step_us += kDtUs;
            while (cur_step_us < fhdr.timestamp_us) {
                step_replay(cur_step_us);
                cur_step_us += kDtUs;
            }
            cur_step_us       = fhdr.timestamp_us;
            cur_step_executed = false;
        }

        if (fhdr.record_type == services::LogRecordType::ImuInput) {
            domain::ImuRawSample imu{};
            EXPECT(services::decode_imu_input(payload.data(), fhdr.payload_len, imu) == services::DecodeStatus::Ok);
            (void)replay_sys.push_imu_raw(imu);
        } else if (fhdr.record_type == services::LogRecordType::AidingInput) {
            domain::AidingSample aid{};
            EXPECT(services::decode_aiding_input(payload.data(), fhdr.payload_len, aid) == services::DecodeStatus::Ok);
            (void)replay_sys.push_aiding_raw(aid);
        } else if (fhdr.record_type == services::LogRecordType::RangeInput) {
            domain::RangeObservation rng{};
            EXPECT(services::decode_range_input(payload.data(), fhdr.payload_len, rng) == services::DecodeStatus::Ok);
            (void)replay_sys.push_range_raw(rng, fhdr.timestamp_us);
        } else {
            if (!cur_step_executed) {
                step_replay(cur_step_us);
                cur_step_executed = true;
            }
            if (fhdr.record_type == services::LogRecordType::StateEstimate) {
                services::StateEstimateRecord rec{};
                EXPECT(services::decode_state_estimate(payload.data(), fhdr.payload_len, rec) == services::DecodeStatus::Ok);
                const auto& rs = replay_sys.latest_state();
                const double dx = static_cast<double>(rs.pos_ned_m.x) - static_cast<double>(rec.pos_ned_m[0]);
                const double dy = static_cast<double>(rs.pos_ned_m.y) - static_cast<double>(rec.pos_ned_m[1]);
                const double dz = static_cast<double>(rs.pos_ned_m.z) - static_cast<double>(rec.pos_ned_m[2]);
                max_pos_diff = std::max(max_pos_diff, std::sqrt(dx * dx + dy * dy + dz * dz));
                ++state_cmps;
            } else if (fhdr.record_type == services::LogRecordType::ControlOutput) {
                services::ControlOutputRecord rec{};
                EXPECT(services::decode_control_output(payload.data(), fhdr.payload_len, rec) == services::DecodeStatus::Ok);
                const auto& rc = replay_sys.latest_control();
                for (int m = 0; m < 4; ++m) {
                    max_motor_diff = std::max(
                        max_motor_diff,
                        std::fabs(static_cast<double>(rc.motor_cmd[m]) - static_cast<double>(rec.motor_cmd[m])));
                }
                ++ctrl_cmps;
            } else if (fhdr.record_type == services::LogRecordType::ModeTransition) {
                services::ModeTransitionRecord rec{};
                EXPECT(services::decode_mode_transition(payload.data(), fhdr.payload_len, rec) == services::DecodeStatus::Ok);
                rec_modes.push_back(rec);
            } else if (fhdr.record_type == services::LogRecordType::GroundTruth) {
                ++gt_in_flight;
            }
        }
    }
    reader.close();

    EXPECT(reader.crc_errors() == 0u);
    EXPECT(reader.sequence_gaps() == 0u);
    EXPECT(gt_in_flight == 0u);
    EXPECT(state_cmps > 1000u);
    EXPECT(ctrl_cmps > 1000u);
    EXPECT(!rec_modes.empty());
    EXPECT(rec_modes.size() == rep_modes.size());
    for (std::size_t i = 0u; i < std::min(rec_modes.size(), rep_modes.size()); ++i) {
        EXPECT(rec_modes[i].timestamp_us == rep_modes[i].timestamp_us);
        EXPECT(rec_modes[i].mode == rep_modes[i].mode);
        EXPECT(rec_modes[i].mode_epoch == rep_modes[i].mode_epoch);
        EXPECT(rec_modes[i].armed_permitted == rep_modes[i].armed_permitted);
        EXPECT(rec_modes[i].mission_permitted == rep_modes[i].mission_permitted);
        EXPECT(rec_modes[i].fault_code == rep_modes[i].fault_code);
    }
    EXPECT(max_pos_diff < 1e-3);
    EXPECT(max_motor_diff < 1e-3);

    // Verify separate ground-truth file readability & integrity
    services::BinaryLogReader gt_reader{};
    services::LogFileHeader read_gt_hdr{};
    EXPECT(gt_reader.open(gt_path.c_str(), read_gt_hdr));
    EXPECT(read_gt_hdr.flags == services::kFlagGroundTruth);
    std::uint64_t gt_count = 0u;
    while (true) {
        const auto st = gt_reader.read_next(fhdr, payload.data(), payload.size());
        if (st == services::DecodeStatus::EndOfFile) break;
        EXPECT(st == services::DecodeStatus::Ok);
        EXPECT(fhdr.record_type == services::LogRecordType::GroundTruth);
        services::GroundTruthRecord gtr{};
        EXPECT(services::decode_ground_truth(payload.data(), fhdr.payload_len, gtr) == services::DecodeStatus::Ok);
        EXPECT(std::isfinite(gtr.pos_ned_m[0]) && std::isfinite(gtr.agl_m));
        ++gt_count;
    }
    gt_reader.close();
    EXPECT(gt_reader.crc_errors() == 0u);
    EXPECT(gt_reader.sequence_gaps() == 0u);
    EXPECT(gt_count == state_cmps);

    // Verify 1-bit file corruption on disk is detected by BinaryLogReader
    {
        std::FILE* fp = std::fopen(gt_path.c_str(), "r+b");
        EXPECT(fp != nullptr);
        if (fp != nullptr) {
            EXPECT(std::fseek(fp, static_cast<long>(services::kFileHeaderBytes + 20u), SEEK_SET) == 0);
            std::uint8_t b = 0u;
            EXPECT(std::fread(&b, 1u, 1u, fp) == 1u);
            b ^= 0x01u;
            EXPECT(std::fseek(fp, static_cast<long>(services::kFileHeaderBytes + 20u), SEEK_SET) == 0);
            EXPECT(std::fwrite(&b, 1u, 1u, fp) == 1u);
            (void)std::fclose(fp);
        }
        services::BinaryLogReader corrupt_reader{};
        services::LogFileHeader tmp_hdr{};
        EXPECT(corrupt_reader.open(gt_path.c_str(), tmp_hdr));
        const auto st = corrupt_reader.read_next(fhdr, payload.data(), payload.size());
        EXPECT(st == services::DecodeStatus::CrcMismatch);
        EXPECT(corrupt_reader.crc_errors() == 1u);
        corrupt_reader.close();
    }

    std::error_code ec{};
    (void)std::filesystem::remove(flight_path, ec);
    (void)std::filesystem::remove(gt_path, ec);

    std::cout << "[PASS] test_closed_loop_record_and_deterministic_replay "
                 "(records=" << reader.records_read()
              << ", modes=" << rec_modes.size()
              << ", max_pos_diff=" << max_pos_diff
              << ", max_motor_diff=" << max_motor_diff << ")\n";
}

} // namespace

int main() {
    test_crc32_known_vector();
    test_file_header_roundtrip_and_corruption();
    test_all_record_types_roundtrip_and_crc_corruption();
    test_closed_loop_record_and_deterministic_replay();

    if (g_failures != 0) {
        std::cerr << "LOGGING & REPLAY TESTS FAILED: " << g_failures << " failure(s).\n";
        return 1;
    }
    std::cout << "ALL LOGGING & DETERMINISTIC REPLAY TESTS PASSED.\n";
    return 0;
}

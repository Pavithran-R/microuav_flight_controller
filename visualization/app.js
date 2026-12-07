(() => {
  'use strict';

  const RAD2DEG = 180 / Math.PI;
  const wrapDeg = (deg) => {
    let d = ((deg + 180) % 360 + 360) % 360 - 180;
    return d;
  };
  const fmt = (v, n = 2) => (Number.isFinite(v) ? v.toFixed(n) : '—');
  const $ = (id) => document.getElementById(id);

  // Okabe-Ito / Tableau scientific palette (high legibility on white & dark)
  const PALETTE = [
    '#2563eb', // blue
    '#dc2626', // red
    '#15803d', // green
    '#d97706', // amber
    '#7c3aed', // purple
    '#0891b2', // cyan
    '#db2777', // magenta
    '#475569', // slate
  ];

  const CAP_BITS = [
    { bit: 1 << 0, label: 'Attitude' },
    { bit: 1 << 1, label: 'Horiz Vel' },
    { bit: 1 << 2, label: 'Horiz Pos' },
    { bit: 1 << 3, label: 'Heading' },
    { bit: 1 << 4, label: 'Height' },
    { bit: 1 << 5, label: 'Clearance' },
  ];

  const TASK_PALETTE = [
    '#2563eb', // Fast
    '#0891b2', // Sensor
    '#7c3aed', // Guidance
    '#d97706', // Avoidance
    '#15803d', // Mission
    '#dc2626', // Telemetry
    '#64748b', // Storage/Payload
  ];

  // =========================================================================
  // 36 LIVE & DERIVED ARCHITECTURE SIGNALS
  // =========================================================================
  function minSectorClear(f) {
    if (!f || !f.sectors) return 4.0;
    let m = 4.0;
    for (const s of f.sectors) {
      if (s.s === 2 && s.d > 0 && s.d < m) m = s.d;
    }
    return m;
  }

  const SIGNALS = [
    // Estimation Errors
    { id: 'err.xy',       group: 'Estimation Errors', label: 'XY Position Error',   unit: 'm',   color: '#2563eb', fn: (f) => Math.hypot(f.est[0] - f.gt[0], f.est[1] - f.gt[1]) },
    { id: 'err.z',        group: 'Estimation Errors', label: 'Altitude Error |Δz|', unit: 'm',   color: '#dc2626', fn: (f) => Math.abs(-f.est[2] - (-f.gt[2])) },
    { id: 'err.3d',       group: 'Estimation Errors', label: '3D Position Error',   unit: 'm',   color: '#7c3aed', fn: (f) => Math.hypot(f.est[0] - f.gt[0], f.est[1] - f.gt[1], f.est[2] - f.gt[2]) },
    { id: 'err.vx',       group: 'Estimation Errors', label: 'Velocity X Error',    unit: 'm/s', color: '#0891b2', fn: (f) => f.est[3] - f.gt[3] },
    { id: 'err.yaw',      group: 'Estimation Errors', label: 'Yaw Error',           unit: 'deg', color: '#d97706', fn: (f) => wrapDeg((f.est[8] - f.gt[8]) * RAD2DEG) },

    // Position & Altitude
    { id: 'gt.alt',       group: 'Position & Altitude', label: 'True Altitude (-z)', unit: 'm',  color: '#0f172a', fn: (f) => -f.gt[2] },
    { id: 'est.alt',      group: 'Position & Altitude', label: 'ESKF Altitude (-z)', unit: 'm',  color: '#2563eb', fn: (f) => -f.est[2] },
    { id: 'est.h_agl',    group: 'Position & Altitude', label: 'ESKF Height AGL',    unit: 'm',  color: '#15803d', fn: (f) => f.est[9] },
    { id: 'est.h_terrain',group: 'Position & Altitude', label: 'ESKF Terrain Height',unit: 'm',  color: '#d97706', fn: (f) => f.est[10] },
    { id: 'gt.agl',       group: 'Position & Altitude', label: 'True Height AGL',    unit: 'm',  color: '#64748b', fn: (f) => f.gt[9] },
    { id: 'gt.x',         group: 'Position & Altitude', label: 'True X (Aisle)',     unit: 'm',  color: '#0f172a', fn: (f) => f.gt[0] },
    { id: 'est.x',        group: 'Position & Altitude', label: 'ESKF X (Aisle)',     unit: 'm',  color: '#2563eb', fn: (f) => f.est[0] },
    { id: 'gt.y',         group: 'Position & Altitude', label: 'True Y (Cross)',     unit: 'm',  color: '#0f172a', fn: (f) => f.gt[1] },
    { id: 'est.y',        group: 'Position & Altitude', label: 'ESKF Y (Cross)',     unit: 'm',  color: '#2563eb', fn: (f) => f.est[1] },

    // Velocity & Attitude
    { id: 'gt.vx',        group: 'Velocity & Attitude', label: 'True Vx',            unit: 'm/s', color: '#0f172a', fn: (f) => f.gt[3] },
    { id: 'est.vx',       group: 'Velocity & Attitude', label: 'ESKF Vx',            unit: 'm/s', color: '#2563eb', fn: (f) => f.est[3] },
    { id: 'gt.vy',        group: 'Velocity & Attitude', label: 'True Vy',            unit: 'm/s', color: '#64748b', fn: (f) => f.gt[4] },
    { id: 'est.vy',       group: 'Velocity & Attitude', label: 'ESKF Vy',            unit: 'm/s', color: '#0891b2', fn: (f) => f.est[4] },
    { id: 'gt.yaw',       group: 'Velocity & Attitude', label: 'True Yaw',           unit: 'deg', color: '#0f172a', fn: (f) => f.gt[8] * RAD2DEG },
    { id: 'est.yaw',      group: 'Velocity & Attitude', label: 'ESKF Yaw',           unit: 'deg', color: '#2563eb', fn: (f) => f.est[8] * RAD2DEG },
    { id: 'gt.pitch',     group: 'Velocity & Attitude', label: 'True Pitch',         unit: 'deg', color: '#15803d', fn: (f) => f.gt[7] * RAD2DEG },
    { id: 'gt.roll',      group: 'Velocity & Attitude', label: 'True Roll',          unit: 'deg', color: '#db2777', fn: (f) => f.gt[6] * RAD2DEG },

    // Raw Sensors
    { id: 'sensor.baro',     group: 'Raw Sensors', label: 'Barometer Altitude',     unit: 'm',   color: '#d97706', fn: (f) => f.sensors.baro_alt },
    { id: 'sensor.dtof',     group: 'Raw Sensors', label: 'Downward ToF Range',     unit: 'm',   color: '#15803d', fn: (f) => f.sensors.down_tof },
    { id: 'sensor.flow_vx',  group: 'Raw Sensors', label: 'Optical Flow Vx',        unit: 'm/s', color: '#0891b2', fn: (f) => f.sensors.flow_vx },
    { id: 'sensor.flow_ok',  group: 'Raw Sensors', label: 'Optical Flow Valid',     unit: '0/1', color: '#15803d', fn: (f) => (f.sensors.flow_valid ? 1 : 0) },
    { id: 'sensor.mag_yaw',  group: 'Raw Sensors', label: 'Raw Compass Yaw',        unit: 'deg', color: '#dc2626', fn: (f) => f.sensors.mag_yaw * RAD2DEG },
    { id: 'sensor.mag_norm', group: 'Raw Sensors', label: 'Mag Field Norm Error',   unit: 'frac',color: '#7c3aed', fn: (f) => f.sensors.mag_norm_err },

    // Guidance & Avoidance
    { id: 'ref.nom_y',    group: 'Guidance & Avoidance', label: 'Nominal Target Y',  unit: 'm',   color: '#64748b', fn: (f) => f.ref.nom_y },
    { id: 'ref.loc_y',    group: 'Guidance & Avoidance', label: 'Local Detour Y',    unit: 'm',   color: '#d97706', fn: (f) => f.ref.loc_y },
    { id: 'ref.loc_vx',   group: 'Guidance & Avoidance', label: 'Local Cmd Vx',      unit: 'm/s', color: '#0891b2', fn: (f) => f.ref.loc_vx },
    { id: 'avoid.min_clr',group: 'Guidance & Avoidance', label: 'Min Obstacle Clear',unit: 'm',   color: '#dc2626', fn: minSectorClear },
    { id: 'avoid.cand',   group: 'Guidance & Avoidance', label: 'Selected Candidate',unit: '#',   color: '#7c3aed', fn: (f) => f.ref.cand },

    // Control & Motors
    { id: 'motor.0',      group: 'Control & Motors', label: 'Motor 0 (FR)',          unit: '%',   color: '#2563eb', fn: (f) => f.ctrl.motors[0] * 100 },
    { id: 'motor.1',      group: 'Control & Motors', label: 'Motor 1 (RL)',          unit: '%',   color: '#15803d', fn: (f) => f.ctrl.motors[1] * 100 },
    { id: 'motor.2',      group: 'Control & Motors', label: 'Motor 2 (FL)',          unit: '%',   color: '#d97706', fn: (f) => f.ctrl.motors[2] * 100 },
    { id: 'motor.3',      group: 'Control & Motors', label: 'Motor 3 (RR)',          unit: '%',   color: '#7c3aed', fn: (f) => f.ctrl.motors[3] * 100 },
    { id: 'ctrl.fallback',group: 'Control & Motors', label: 'Fallback Active',       unit: '0/1', color: '#dc2626', fn: (f) => (f.ctrl.fallback ? 1 : 0) },

    // System & IPC Health
    { id: 'health.clr_age',   group: 'System & IPC Health', label: 'Clearance Ref Age', unit: 'ms',  color: '#2563eb', fn: (f) => f.health.clr_age_ms },
    { id: 'health.log_used',  group: 'System & IPC Health', label: 'Log Ring Used',     unit: 'B',   color: '#d97706', fn: (f) => f.health.log_used },
    { id: 'health.log_drops', group: 'System & IPC Health', label: 'Log Drops',         unit: 'cnt', color: '#dc2626', fn: (f) => f.health.log_drops },
    { id: 'health.imu_hwm',   group: 'System & IPC Health', label: 'IMU FIFO High-Water',unit: 'sl', color: '#0891b2', fn: (f) => f.health.imu_hwm },
    { id: 'health.mode_ep',   group: 'System & IPC Health', label: 'mode_epoch',        unit: '#',   color: '#7c3aed', fn: (f) => f.health.mode_epoch },
    { id: 'health.reset_ep',  group: 'System & IPC Health', label: 'state_reset_epoch', unit: '#',   color: '#db2777', fn: (f) => f.health.reset_epoch },
  ];

  const SIG_MAP = Object.fromEntries(SIGNALS.map((s) => [s.id, s]));

  const PLOT_PRESETS = {
    eskf: [
      { title: 'ESKF Position Estimation Error (m)', signals: ['err.xy', 'err.z', 'err.3d'] },
      { title: 'Velocity Tracking & Optical Flow (m/s)', signals: ['gt.vx', 'est.vx', 'sensor.flow_vx'] },
    ],
    pallet: [
      { title: 'Altitude & 1.0 m Pallet Step Tracking (m)', signals: ['gt.alt', 'est.alt', 'sensor.baro', 'est.h_terrain'] },
      { title: 'Downward ToF vs True AGL (m)', signals: ['sensor.dtof', 'gt.agl', 'est.h_agl'] },
    ],
    mag: [
      { title: 'Compass Disturbance vs ESKF Yaw Rejection (deg)', signals: ['gt.yaw', 'est.yaw', 'sensor.mag_yaw'] },
      { title: 'Magnetic Field Norm Error & Yaw Error', signals: ['sensor.mag_norm', 'err.yaw'] },
    ],
    avoid: [
      { title: 'Cross-Aisle Detour Trajectory: Nominal vs Local vs ESKF (m)', signals: ['ref.nom_y', 'ref.loc_y', 'est.y', 'gt.y'] },
      { title: 'Min Observed Obstacle Clearance (m) & Candidate #', signals: ['avoid.min_clr', 'avoid.cand'] },
    ],
    motors: [
      { title: 'Quad-X ESC Motor Commands (%)', signals: ['motor.0', 'motor.1', 'motor.2', 'motor.3'] },
      { title: 'Fallback Gate & Clearance Ref Age (ms)', signals: ['health.clr_age', 'ctrl.fallback'] },
    ],
    ipc: [
      { title: 'End-to-End Clearance Reference Age vs 100 ms Limit (ms)', signals: ['health.clr_age'], limitLine: 100 },
      { title: 'Per-Task SPSC Log Ring Occupancy (B) & Drops', signals: ['health.log_used', 'health.log_drops'] },
    ],
  };

  // =========================================================================
  // SUBSYSTEM & IPC METADATA FOR REALISTIC LIVE ARCHITECTURE SCHEMATIC
  // =========================================================================
  const ARCH_CONTAINERS = [
    { x: 18,  y: 18,  w: 166, h: 236, title: 'HARDWARE & DMA',               tint: 'hw' },
    { x: 284, y: 18,  w: 544, h: 106, title: 'Fast Task · 400 Hz · DTCM · +0.0 ms',     tint: 'fast' },
    { x: 284, y: 220, w: 544, h: 94,  title: 'Guidance Task · 50 Hz · DTCM · +7.5 ms',  tint: 'guid' },
    { x: 284, y: 374, w: 544, h: 94,  title: 'Avoidance Task · 25 Hz · AXI · +2.5 ms',  tint: 'avd' },
  ];

  const ARCH_NODES = [
    { id: 'imu_isr',     x: 28,  y: 44,  w: 146, h: 66, title: 'IMU SPI DMA ISR',     sub: '800 Hz Hardware IRQ',   task: 'SPI DMA ISR',                  domain: 'D2 DMA SRAM',        ipcIn: 'Physical 6-Axis IMU (SPI)',            ipcOut: 'StaticFifo<ImuRawSample, 8> (32 B)' },
    { id: 'sensor_task', x: 28,  y: 138, w: 146, h: 104,title: 'Sensor Task',         sub: '100 Hz · Flow/ToF/Mag', task: 'Sensor Task (100 Hz · +0.0 ms)',domain: 'AXI / D2 DMA',       ipcIn: 'Flow, Down/Obs ToF, Baro, Mag',        ipcOut: '4× StaticFifo<Aiding> · Seqlock<RangeObs>' },
    { id: 'mission',     x: 18,  y: 374, w: 166, h: 94, title: 'Mission Manager',     sub: '10 Hz · Preloaded Route',task: 'Mission Task (10 Hz · +10.0 ms)',domain: 'AXI SRAM',          ipcIn: 'Seqlock<VehicleState> · ModeDirective',ipcOut: 'DoubleBuffer<NominalRef> · Capture FIFO' },

    { id: 'sensor_proc', x: 296, y: 44,  w: 146, h: 68, title: 'Sensor Proc. (IMU)',  sub: 'Calib · BodyFrd · LPF', task: 'Fast Task (400 Hz · +0.0 ms)',  domain: 'DTCM',               ipcIn: 'StaticFifo<ImuRawSample> (≤4/tick)',   ipcOut: 'Direct ImuIncrement (40 B) + Gyro' },
    { id: 'estimator',   x: 468, y: 44,  w: 156, h: 68, title: 'State Estimation',    sub: '17-State Delayed ESKF', task: 'Fast Task (400 Hz · +0.0 ms)',  domain: 'DTCM (32 KiB)',      ipcIn: 'Direct IMU + 4× Aiding FIFOs',         ipcOut: 'Seqlock<VehicleState 128 B> + AttHist' },
    { id: 'stabilizer',  x: 650, y: 44,  w: 166, h: 68, title: 'Stabilization & Gate',sub: 'Rate Loop + 6-Check',   task: 'Fast Task (400 Hz · +0.0 ms)',  domain: 'DTCM (sole ESC)',    ipcIn: 'GuidanceBundle · ModeDir · AbortLatch',ipcOut: 'IActuatorSink (4× ESC) · ControlStatus' },

    { id: 'supervisor',  x: 296, y: 246, w: 234, h: 58, title: 'Mission Supervisor',  sub: '9-State FSM & Authority',task: 'Guidance Task (50 Hz · +7.5 ms)',domain: 'DTCM',              ipcIn: 'VehicleState · ControlStatus · Cmds',  ipcOut: 'ModeDirective (Seqlock & DoubleBuffer)' },
    { id: 'tracking',    x: 580, y: 246, w: 236, h: 58, title: 'Trajectory Tracking', sub: 'Cascaded Pos/Vel PI+FF',task: 'Guidance Task (50 Hz · +7.5 ms)',domain: 'DTCM',              ipcIn: 'LocalReference · VehicleState · Ctrl', ipcOut: 'DoubleBuffer<GuidanceBundle 88 B>' },

    { id: 'perception',  x: 296, y: 400, w: 234, h: 58, title: 'Env. Perception',     sub: '18-Sector Clearance',   task: 'Avoidance Task (25 Hz · +2.5 ms)',domain: 'AXI SRAM',         ipcIn: 'Seqlock<RangeObs 96 B> · AttHistory',  ipcOut: 'Direct const ClearanceModel& (336 B)' },
    { id: 'avoidance',   x: 580, y: 400, w: 236, h: 58, title: 'Local Avoidance',     sub: '9 Swept-Width Detours', task: 'Avoidance Task (25 Hz · +2.5 ms)',domain: 'AXI SRAM',         ipcIn: 'ClearanceModel · NominalReference',    ipcOut: 'DoubleBuffer<LocalReference 104 B>' },

    { id: 'escs',        x: 916, y: 18,  w: 186, h: 74, title: '4× Hardware ESCs',    sub: '400 Hz DShot / PWM',    task: 'Hardware Output',               domain: 'TIM / DShot DMA',    ipcIn: 'IActuatorSink::write() from Fast',     ipcOut: 'Quad-X Rotor Thrust → Airframe' },
    { id: 'telemetry',   x: 916, y: 112, w: 186, h: 86, title: 'Telemetry & Abort',   sub: '100 Hz · MAVLink 2',    task: 'Telemetry Task (100 Hz · +5 ms)',domain: 'AXI / D2 UART',    ipcIn: 'VehicleState · ModeDirective',         ipcOut: 'UrgentAbortLatch (32-bit) · Cmd FIFO' },
    { id: 'storage',     x: 916, y: 374, w: 186, h: 94, title: 'Storage & Payload',   sub: '50 Hz · SDMMC1 + JPEG', task: 'Storage Task (50 Hz · +15 ms)', domain: 'AXI / D2 IDMA',      ipcIn: '6× FramedSpscByteRing · Capture FIFO', ipcOut: 'IStorageSink (Binary Log + JPEG)' },
  ];

  const ARCH_CHANNELS = [
    { id: 'ch_imu',      kind: 'fifo',    pts: [[174, 78], [296, 78]],                                     pill: [235, 62, 'ImuRaw 32 B'],       title: 'ImuRawSample (32 B)',     proto: 'StaticFifo<ImuRawSample, 8>',  flow: 'IMU DMA ISR → Fast (800 Hz)',         contract: 'Single-owner head_/tail_, drop-newest on overflow, zero IRQ lock.' },
    { id: 'ch_aiding',   kind: 'fifo',    pts: [[174, 166], [506, 166], [506, 112]],                       pill: [340, 166, 'Aiding 40 B (4× FIFO)'], title: 'AidingSample (40 B × 4)', proto: '4× StaticFifo (Flow/ToF/Baro/Mag)', flow: 'Sensor (100 Hz) → Fast ESKF',   contract: 'Ordered aiding queues; 0–40 ms horizon fusion, 40–65 ms inflated R, >65 ms dropped.' },
    { id: 'ch_direct1',  kind: 'direct',  pts: [[442, 78], [468, 78]],                                     pill: null,                             title: 'ImuIncrement (40 B)',     proto: 'Direct C++ Call (Fast Task)',  flow: 'Sensor Proc. → State Estimation',     contract: 'Same-task zero-copy handoff (≤ 4 IMU increments per 2.5 ms release).' },
    { id: 'ch_direct2',  kind: 'direct',  pts: [[624, 78], [650, 78]],                                     pill: null,                             title: 'VehicleState (Direct)',   proto: 'Direct C++ Call (Fast Task)',  flow: 'State Estimation → Stabilization',    contract: 'Current-time predicted attitude + direct 400 Hz filtered gyro.' },
    { id: 'ch_esc',      kind: 'direct',  pts: [[816, 62], [916, 62]],                                     pill: [866, 46, 'IActuatorSink'],     title: 'Quad-X Motor Output',     proto: 'IActuatorSink::write()',       flow: 'Stabilization Gate → 4× ESCs',        contract: 'Sole actuator writer (400 Hz); phase-dependent fallback on any gate failure.' },
    { id: 'ch_vstate',   kind: 'seqlock', pts: [[548, 112], [548, 220]], branch: [[[548, 196], [254, 196], [254, 430], [296, 430]], [[254, 430], [184, 430]]],
                                                                                                           pill: [406, 196, 'VehicleState 128 B'], title: 'VehicleState (128 B)',  proto: 'SeqlockSnapshot (acq_rel/rel)',flow: 'Fast (400 Hz) → Guidance/Avoid/Mission',contract: 'Fast writer never blocks; readers retry ≤ 16 times, reuse valid cache or invalidate.' },
    { id: 'ch_range',    kind: 'seqlock', pts: [[174, 214], [206, 214], [206, 412], [296, 412]],           pill: [200, 298, 'RangeObs 96 B'],    title: 'RangeObservation (96 B)', proto: 'SeqlockSnapshot (50 Hz)',      flow: 'Sensor → Env. Perception',            contract: 'Multi-zone + directional ToF rays; sectors expire to Unknown after 100 ms.' },
    { id: 'ch_modedir',  kind: 'seqlock', pts: [[412, 304], [412, 374]], branch: [[[412, 344], [100, 344], [100, 374]]],
                                                                                                           pill: [412, 344, 'ModeDirective 56 B'], title: 'ModeDirective (56 B)', proto: 'SeqlockSnapshot (50 Hz)',      flow: 'Supervisor → Avoidance & Mission',    contract: 'Monotonic mode_epoch & permitted capability mask; heartbeat ≤ 100 ms.' },
    { id: 'ch_nomref',   kind: 'dblbuf',  pts: [[184, 452], [284, 452]],                                   pill: [234, 452, 'NominalRef'],       title: 'NominalReference (104 B)',proto: 'DoubleBufferSnapshot (10 Hz)', flow: 'Mission → Local Avoidance',           contract: 'Preloaded waypoint target; 250 ms expiry ceiling.' },
    { id: 'ch_clr',      kind: 'direct',  pts: [[530, 429], [580, 429]],                                   pill: null,                             title: 'ClearanceModel (336 B)',  proto: 'Direct C++ Ref (Avoidance)',   flow: 'Env. Perception → Local Avoidance',   contract: '18-sector body-leveled ring; invalidated on >22.5° yaw jump or >100 ms age.' },
    { id: 'ch_locref',   kind: 'dblbuf',  pts: [[698, 400], [698, 304]],                                   pill: [698, 344, 'LocalRef 104 B'],   title: 'LocalReference (104 B)',  proto: 'DoubleBufferSnapshot (25 Hz)', flow: 'Local Avoidance → Tracking',          contract: 'Lowest-cost swept-width detour; inherits valid_until ≤ 100 ms.' },
    { id: 'ch_sup_trk',  kind: 'direct',  pts: [[530, 275], [580, 275]], both: true,                       pill: null,                             title: 'Mode & Tracking Sync',    proto: 'Direct C++ Call (Guidance)',   flow: 'Supervisor ↔ Trajectory Tracking',    contract: 'Tracking validates upstream epochs against live ModeDirective before publishing.' },
    { id: 'ch_sup_gate', kind: 'dblbuf',  pts: [[530, 260], [562, 260], [562, 146], [678, 146], [678, 112]],pill: [620, 146, 'ModeDir (Gate)'], title: 'Independent ModeDirective',proto: 'DoubleBufferSnapshot (50 Hz)', flow: 'Supervisor → Final Actuator Gate',    contract: 'Independent authority channel so Tracking cannot forge a fresh mode_epoch.' },
    { id: 'ch_guid',     kind: 'dblbuf',  pts: [[732, 246], [732, 112]],                                   pill: [726, 174, 'Guidance 88 B'],    title: 'GuidanceBundle (88 B)',   proto: 'DoubleBufferSnapshot (50 Hz)', flow: 'Tracking → Stabilization Gate',       contract: 'Slow writer updates inactive slot then release-flips; Fast reads O(1) before wrap.' },
    { id: 'ch_ctrlstat', kind: 'seqlock', pts: [[794, 112], [794, 246]],                                   pill: [806, 202, 'CtrlStatus 56 B'],  title: 'ControlStatus (56 B)',    proto: 'SeqlockSnapshot (400 Hz)',     flow: 'Stabilization → Tracking/Supervisor', contract: 'Motor saturation bitmask + actuator gate rejection reason for anti-windup.' },
    { id: 'ch_abort',    kind: 'abort',   pts: [[916, 148], [862, 148], [862, 96], [816, 96]],             pill: [866, 126, 'AbortLatch'],       title: 'UrgentAbortLatch',        proto: 'Native 32-bit M7 Atomics',     flow: 'Telemetry (100 Hz) → Fast Gate',      contract: 'Bypasses Guidance & SD stalls (< 15 ms stop); cleared only when disarmed on ground.' },
    { id: 'ch_opcmd',    kind: 'fifo',    pts: [[1009, 198], [1009, 275], [828, 275]],                     pill: [936, 275, 'Operator Cmds'],    title: 'Operator Commands',       proto: 'StaticFifo (SPSC)',            flow: 'Telemetry → Mission Supervisor',      contract: 'Validated MAVLink 2 arm/start/disarm/route commands; never an internal bus.' },
    { id: 'ch_capture',  kind: 'fifo',    pts: [[100, 468], [100, 486], [964, 486], [964, 468]], both: true,pill: [540, 486, 'CameraCaptureRequest 32 B (StaticFifo)'], title: 'Camera Capture & Status', proto: 'StaticFifo (4 slots) + Snapshot', flow: 'Mission ↔ Storage & Payload', contract: 'Event-driven inspection capture at waypoints; 4×16 KiB JPEG chunks.' },
    { id: 'ch_log',      kind: 'log',     pts: [[888, 524], [1018, 524], [1018, 468]],                     pill: [956, 524, 'Drain 50 Hz'],      title: '6× FramedSpscByteRing',   proto: '6× SPSC Rings (136 KiB AXI)',  flow: 'All Flight/Telemetry Tasks → Storage',contract: 'Zero shared lock; 126.0 kB/s aggregate; non-blocking drop on SD stall.' },
  ];

  // =========================================================================
  // GLOBAL STUDIO STATE
  // =========================================================================
  const state = {
    workspace: 'arena',
    data: null,
    compareData: null,
    compareName: '',
    benchmarks: null,
    frameIdx: 0,
    playing: false,
    speed: 1.0,
    lastRafMs: 0,
    accumS: 0,
    loading: false,

    // Arena viewport & interactive mission planning tools
    proj: 'split', // 'split' | 'xy' | 'xz'
    splitRatio: 0.63,
    zoom: 1.0,
    panX: 0,
    panY: 0,
    placingWp: false,
    placingPillar: false,
    customWaypoints: [],
    customPillars: [],
    customDurationS: null,
    layers: { truth: true, est: true, route: true, radar: true, mag: true, events: true },
    hoverWorld: null,

    // Event drawer filter
    eventFilter: 'ALL',

    // Plotter state
    plots: JSON.parse(JSON.stringify(PLOT_PRESETS.eskf)),
    activePlotIdx: 0,
    zoomT0: null,
    zoomT1: null,
    hoverTimeS: null,

    // Architecture Explorer (can select either a subsystem node or an IPC channel)
    selectedNode: 'stabilizer',
    selectedChannel: null,

    // RTOS Gantt zoom
    ganttT0: 0,
    ganttT1: 100,
  };

  function css(name) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  }

  function resizeCanvas(canvas) {
    const rect = canvas.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(10, Math.floor(rect.width));
    const h = Math.max(10, Math.floor(rect.height));
    if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
      canvas.width = Math.floor(w * dpr);
      canvas.height = Math.floor(h * dpr);
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w, h };
  }

  function setStatus(msg) {
    $('statusText').textContent = msg;
  }

  // =========================================================================
  // API CALLS (SCENARIO + FAULT LAB OVERRIDES + COMPARE)
  // =========================================================================
  function buildQueryParams(scenario, includeLab) {
    const params = new URLSearchParams({ scenario });
    let customCount = 0;

    if (state.customWaypoints.length > 0) {
      for (const wp of state.customWaypoints) {
        params.append('wp', `${wp.x.toFixed(2)},${wp.y.toFixed(2)},${wp.alt.toFixed(2)},${wp.speed.toFixed(2)},${wp.capture ? 1 : 0}`);
      }
      customCount++;
      const dur = parseFloat($('missionDuration').value);
      if (Number.isFinite(dur) && dur >= 8 && dur <= 60) {
        params.set('duration', dur.toFixed(1));
      }
    } else if (state.customDurationS != null) {
      params.set('duration', state.customDurationS.toFixed(1));
      customCount++;
    }

    if (state.customPillars.length > 0) {
      for (const p of state.customPillars) {
        params.append('pillar', `${p.x.toFixed(2)},${p.y.toFixed(2)}`);
      }
      customCount++;
    }

    if (includeLab) {
      if ($('labPillarOn').checked && state.customPillars.length === 0) {
        params.append('pillar', `${$('labPillarX').value},${$('labPillarY').value}`);
        customCount++;
      }
      if ($('labNoDefaultPillar').checked) {
        params.set('no_default_pillar', '1');
        customCount++;
      }
      if ($('labFlowOn').checked) {
        params.set('flow_drop', `${$('labFlowS').value},${$('labFlowE').value}`);
        customCount++;
      }
      if ($('labBaroOn').checked) {
        params.set('baro_spike', `${$('labBaroS').value},${$('labBaroE').value},${$('labBaroM').value}`);
        customCount++;
      }
      if ($('labSdOn').checked) {
        params.set('sd_stall', `${$('labSdS').value},${$('labSdD').value}`);
        customCount++;
      }
      if ($('labAbortOn').checked) {
        params.set('abort_at', $('labAbortT').value);
        customCount++;
      }
      if ($('labResetOn').checked) {
        params.set('reset_at', $('labResetT').value);
        customCount++;
      }
      if ($('labSeedOn').checked) {
        params.set('seed', $('labSeedVal').value);
        customCount++;
      }
    }
    return { query: params.toString(), customCount };
  }

  async function runSimulation(useLab = true) {
    if (state.loading) return;
    state.loading = true;
    state.playing = false;
    updatePlayBtn();

    const scenario = $('scenarioSelect').value;
    const { query, customCount } = buildQueryParams(scenario, useLab);
    $('runBadge').hidden = customCount === 0;
    if (customCount > 0) $('runBadge').textContent = `${customCount} Custom Fault${customCount > 1 ? 's' : ''}`;

    setStatus(`Running C++17 SIL (${scenario})…`);
    const t0 = performance.now();
    try {
      const resp = await fetch(`/api/run?${query}`);
      const json = await resp.json();
      if (!resp.ok || json.error) throw new Error(json.error || `HTTP ${resp.status}`);
      state.data = json;
      state.frameIdx = Math.min(state.frameIdx, Math.max(0, json.frames.length - 1));
      state.zoomT0 = null;
      state.zoomT1 = null;
      state.ganttT0 = 0;
      state.ganttT1 = 100;

      const ms = (performance.now() - t0).toFixed(0);
      setStatus(`${scenario} · ${json.frames.length} frames (${ms} ms)`);
      onDataLoaded();
    } catch (err) {
      setStatus(`Error: ${err.message}`);
    } finally {
      state.loading = false;
    }
  }

  async function loadCompareScenario(scenario) {
    state.compareName = scenario;
    if (!scenario) {
      state.compareData = null;
      if (state.data) setStatus(`${state.data.meta.scenario} · ${state.data.frames.length} frames`);
      renderActiveWorkspace();
      return;
    }
    setStatus(`Loading comparison (${scenario})…`);
    try {
      const resp = await fetch(`/api/run?scenario=${encodeURIComponent(scenario)}`);
      const json = await resp.json();
      if (!resp.ok || json.error) throw new Error(json.error || `HTTP ${resp.status}`);
      state.compareData = json;
      setStatus(`Comparing ${state.data?.meta?.scenario || ''} vs ${scenario}`);
      renderActiveWorkspace();
    } catch (err) {
      setStatus(`Compare error: ${err.message}`);
    }
  }

  function onDataLoaded() {
    const d = state.data;
    if (!d || !d.frames.length) return;
    const maxIdx = d.frames.length - 1;
    $('scrubber').max = String(maxIdx);
    $('scrubber').value = String(state.frameIdx);
    $('timeTotal').textContent = `${fmt(d.meta.duration_s, 2)} s`;
    buildScrubberTicks();
    renderEventsList();
    renderRunSummary();
    renderTaskTable();
    renderMemoryBudget();
    renderFrame();
  }

  // =========================================================================
  // TRANSPORT & SCRUBBER
  // =========================================================================
  function buildScrubberTicks() {
    const box = $('scrubberTicks');
    box.innerHTML = '';
    const d = state.data;
    if (!d || !d.events || !d.meta.duration_s) return;
    const dur = d.meta.duration_s;
    for (const ev of d.events) {
      const pct = Math.max(0, Math.min(100, (ev.t_s / dur) * 100));
      const el = document.createElement('div');
      el.className = 's-tick';
      el.style.left = `${pct}%`;
      el.style.background = eventColor(ev.kind);
      box.appendChild(el);
    }
  }

  function eventColor(kind) {
    if (kind === 'ABORT' || kind === 'FAULT' || kind === 'GATE_REJECT') return '#dc2626';
    if (kind === 'AVOIDANCE' || kind === 'RESET' || kind === 'TERRAIN') return '#d97706';
    if (kind === 'MAG_REJECT') return '#7c3aed';
    if (kind === 'CAPTURE' || kind === 'MISSION') return '#15803d';
    return '#2563eb';
  }

  function setFrame(idx) {
    if (!state.data || !state.data.frames.length) return;
    state.frameIdx = Math.max(0, Math.min(state.data.frames.length - 1, idx));
    $('scrubber').value = String(state.frameIdx);
    renderFrame();
  }

  function jumpToTime(t_s) {
    if (!state.data || !state.data.frames.length) return;
    const frames = state.data.frames;
    let best = 0;
    let bestD = Infinity;
    for (let i = 0; i < frames.length; i++) {
      const dist = Math.abs(frames[i].t_s - t_s);
      if (dist < bestD) { bestD = dist; best = i; }
    }
    setFrame(best);
  }

  function updatePlayBtn() {
    const btn = $('btnPlay');
    btn.classList.toggle('playing', state.playing);
    btn.innerHTML = state.playing ? '&#10074;&#10074; Pause' : '&#9654; Play';
  }

  function rafLoop(ts) {
    if (state.playing && state.data && state.data.frames.length > 1) {
      if (state.lastRafMs > 0) {
        const dt = Math.min(0.1, (ts - state.lastRafMs) / 1000) * state.speed;
        state.accumS += dt;
        const hz = state.data.meta.sample_hz || 20;
        const stepS = 1 / hz;
        if (state.accumS >= stepS) {
          const steps = Math.floor(state.accumS / stepS);
          state.accumS -= steps * stepS;
          let next = state.frameIdx + steps;
          if (next >= state.data.frames.length) {
            next = state.data.frames.length - 1;
            state.playing = false;
            updatePlayBtn();
          }
          setFrame(next);
        }
      }
      state.lastRafMs = ts;
    } else {
      state.lastRafMs = 0;
    }
    requestAnimationFrame(rafLoop);
  }

  // =========================================================================
  // RENDER CURRENT FRAME ACROSS RAIL, DOCK & ACTIVE WORKSPACE
  // =========================================================================
  function renderFrame() {
    const d = state.data;
    if (!d || !d.frames.length) return;
    const f = d.frames[state.frameIdx];

    // Transport dock & rail summary
    $('timeNow').textContent = `${fmt(f.t_s, 2)} s`;
    $('dockFrame').textContent = `F ${state.frameIdx}/${d.frames.length - 1}`;
    const posErr = Math.hypot(f.est[0] - f.gt[0], f.est[1] - f.gt[1]);
    $('railMode').textContent = f.health.mode;
    $('railClrAge').textContent = `${fmt(f.health.clr_age_ms, 1)} ms`;
    $('railPosErr').textContent = `${fmt(posErr, 2)} m`;
    $('dockZoom').textContent = state.zoomT0 != null
      ? `Window: ${fmt(state.zoomT0, 1)}–${fmt(state.zoomT1, 1)} s`
      : 'Window: Full';

    renderActiveWorkspace();
  }

  function renderActiveWorkspace() {
    if (!state.data) return;
    if (state.workspace === 'arena') {
      renderArena();
      renderLiveInspector();
      highlightCurrentEvent();
    } else if (state.workspace === 'plotter') {
      renderAllPlots();
    } else if (state.workspace === 'architecture') {
      renderLiveArch();
    } else if (state.workspace === 'timing') {
      renderGantt();
    }
  }

  // =========================================================================
  // WORKSPACE 1: FLIGHT ARENA (ZOOMABLE TOP-DOWN X–Y & SIDE ELEVATION X–Z)
  // =========================================================================
  function getArenaBounds() {
    const wh = state.data.warehouse;
    return {
      xmin: wh.x_min - 0.5,
      xmax: wh.x_max + 0.5,
      ymin: wh.y_min - 0.5,
      ymax: wh.y_max + 0.5,
      zmin: 0.0,
      zmax: Math.abs(wh.z_min) + 0.2, // altitude upward (0..5.2 m)
    };
  }

  function getXYTransform(rect) {
    const b = getArenaBounds();
    const pad = 34;
    const availW = Math.max(40, rect.w - pad * 2);
    const availH = Math.max(40, rect.h - pad * 2);
    const baseScale = Math.min(availW / (b.xmax - b.xmin), availH / (b.ymax - b.ymin));
    const scale = baseScale * state.zoom;
    const cxWorld = (b.xmin + b.xmax) / 2;
    const cyWorld = (b.ymin + b.ymax) / 2;
    const ox = rect.x + rect.w / 2 + state.panX - cxWorld * scale;
    const oy = rect.y + rect.h / 2 + state.panY - cyWorld * scale;
    return {
      scale,
      toPx: (wx, wy) => [ox + wx * scale, oy + wy * scale],
      toWorld: (px, py) => [(px - ox) / scale, (py - oy) / scale],
    };
  }

  function getArenaSubRects(w, h) {
    if (state.proj === 'xy') return { xy: { x: 0, y: 0, w, h }, xz: null };
    if (state.proj === 'xz') return { xy: null, xz: { x: 0, y: 0, w, h } };
    const splitY = Math.max(120, Math.min(h - 110, Math.floor(h * state.splitRatio)));
    return {
      xy: { x: 0, y: 0, w, h: splitY },
      xz: { x: 0, y: splitY, w, h: h - splitY },
    };
  }

  function renderArena() {
    const canvas = $('arenaCanvas');
    const { ctx, w, h } = resizeCanvas(canvas);
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = css('--canvas-bg');
    ctx.fillRect(0, 0, w, h);

    const rects = getArenaSubRects(w, h);
    if (rects.xy) drawArenaXY(ctx, rects.xy);
    if (rects.xz) drawArenaXZ(ctx, rects.xz);

    if (rects.xy && rects.xz) {
      ctx.strokeStyle = css('--border-strong');
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(0, rects.xz.y + 0.5);
      ctx.lineTo(w, rects.xz.y + 0.5);
      ctx.stroke();
      // Subtle center grip indicator for draggable split divider
      ctx.fillStyle = css('--border-strong');
      ctx.fillRect(w / 2 - 22, rects.xz.y - 2, 44, 4);
    }
  }

  function drawArenaXY(ctx, rect) {
    const d = state.data;
    const f = d.frames[state.frameIdx];
    const wh = d.warehouse;
    const tf = getXYTransform(rect);
    const [toPx] = [tf.toPx];

    ctx.save();
    ctx.beginPath();
    ctx.rect(rect.x, rect.y, rect.w, rect.h);
    ctx.clip();

    // Subtle 1 m metric grid
    const gridCol = css('--canvas-grid');
    const ink3 = css('--ink-3');
    ctx.strokeStyle = gridCol;
    ctx.lineWidth = 1;
    for (let x = -2; x <= 14; x++) {
      const [px] = toPx(x, 0);
      ctx.beginPath(); ctx.moveTo(px, rect.y); ctx.lineTo(px, rect.y + rect.h); ctx.stroke();
    }
    for (let y = -5; y <= 5; y++) {
      const [, py] = toPx(0, y);
      ctx.beginPath(); ctx.moveTo(rect.x, py); ctx.lineTo(rect.x + rect.w, py); ctx.stroke();
    }

    // Warehouse perimeter
    const [rx0, ry0] = toPx(wh.x_min, wh.y_min);
    const [rx1, ry1] = toPx(wh.x_max, wh.y_max);
    ctx.strokeStyle = css('--border-strong');
    ctx.lineWidth = 1.6;
    ctx.strokeRect(rx0, ry0, rx1 - rx0, ry1 - ry0);

    // Axis ticks along bottom & left of room
    ctx.fillStyle = ink3;
    ctx.font = '10.5px ui-monospace, monospace';
    ctx.textAlign = 'center';
    for (let x = 0; x <= 12; x += 2) {
      const [px] = toPx(x, wh.y_max);
      ctx.fillText(`${x}m`, px, ry1 + 14);
    }
    ctx.textAlign = 'right';
    for (let y = -4; y <= 4; y += 2) {
      const [, py] = toPx(wh.x_min, y);
      ctx.fillText(`${y}m`, rx0 - 6, py + 3);
    }

    // Magnetic zones
    if (state.layers.mag && wh.mag_zones) {
      for (const mz of wh.mag_zones) {
        const [mx, my] = toPx(mz.center[0], mz.center[1]);
        const r = mz.radius * tf.scale;
        ctx.fillStyle = 'rgba(217, 119, 6, 0.11)';
        ctx.strokeStyle = 'rgba(217, 119, 6, 0.65)';
        ctx.lineWidth = 1.3;
        ctx.setLineDash([5, 4]);
        ctx.beginPath(); ctx.arc(mx, my, r, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = '#b45309';
        ctx.font = '600 10.5px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('Switchgear Mag Zone', mx, my - r + 14);
      }
    }

    // Obstacles
    for (const obs of wh.obstacles || []) {
      const [x0, y0] = toPx(obs.min[0], obs.min[1]);
      const [x1, y1] = toPx(obs.max[0], obs.max[1]);
      const ow = x1 - x0;
      const oh = y1 - y0;
      if (obs.name === 'overhead_duct') {
        ctx.strokeStyle = 'rgba(100, 116, 139, 0.45)';
        ctx.lineWidth = 1.1;
        ctx.setLineDash([4, 4]);
        ctx.strokeRect(x0, y0, ow, oh);
        ctx.setLineDash([]);
      } else if (obs.is_pallet) {
        ctx.fillStyle = 'rgba(245, 158, 11, 0.16)';
        ctx.strokeStyle = '#d97706';
        ctx.lineWidth = 1.3;
        ctx.fillRect(x0, y0, ow, oh);
        ctx.strokeRect(x0, y0, ow, oh);
        ctx.fillStyle = '#92400e';
        ctx.font = '600 10.5px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('1.0 m Pallet', x0 + ow / 2, y0 + oh / 2 + 4);
      } else if (obs.name === 'unexpected_pillar' || obs.name === 'custom_pillar') {
        ctx.fillStyle = 'rgba(220, 38, 38, 0.22)';
        ctx.strokeStyle = '#dc2626';
        ctx.lineWidth = 1.8;
        ctx.fillRect(x0, y0, ow, oh);
        ctx.strokeRect(x0, y0, ow, oh);
        ctx.fillStyle = '#b91c1c';
        ctx.font = '700 10.5px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(obs.name === 'custom_pillar' ? 'Custom Pillar' : 'Pillar', x0 + ow / 2, y0 - 6);
      } else {
        ctx.fillStyle = css('--surface-hover');
        ctx.strokeStyle = css('--border-strong');
        ctx.lineWidth = 1.2;
        ctx.fillRect(x0, y0, ow, oh);
        ctx.strokeRect(x0, y0, ow, oh);
        ctx.fillStyle = ink3;
        ctx.font = '600 10.5px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(obs.name.replace('_', ' '), x0 + ow / 2, y0 + oh / 2 + 3);
      }
    }

    // Nominal waypoint route
    if (state.layers.route && wh.waypoints && wh.waypoints.length) {
      ctx.strokeStyle = 'rgba(100, 116, 139, 0.55)';
      ctx.lineWidth = 1.4;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      const [sx, sy] = toPx(0, 0);
      ctx.moveTo(sx, sy);
      for (const wp of wh.waypoints) {
        const [wx, wy] = toPx(wp.x, wp.y);
        ctx.lineTo(wx, wy);
      }
      ctx.stroke();
      ctx.setLineDash([]);

      wh.waypoints.forEach((wp, idx) => {
        const [wx, wy] = toPx(wp.x, wp.y);
        const active = idx === f.health.active_wp;
        ctx.fillStyle = active ? '#2563eb' : css('--surface');
        ctx.strokeStyle = active ? '#1d4ed8' : '#64748b';
        ctx.lineWidth = active ? 2 : 1.5;
        ctx.beginPath(); ctx.arc(wx, wy, active ? 6 : 5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        ctx.fillStyle = active ? '#2563eb' : ink3;
        ctx.font = '600 10.5px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(`WP${idx + 1}${wp.capture ? ' 📷' : ''}`, wx, wy - 10);
      });
    }

    // Live Planned Custom Mission Overlay (draggable waypoints + custom obstacles preview)
    if (state.customPillars.length > 0) {
      for (const cp of state.customPillars) {
        const [x0, y0] = toPx(cp.x - 0.3, cp.y - 0.3);
        const [x1, y1] = toPx(cp.x + 0.3, cp.y + 0.3);
        ctx.fillStyle = 'rgba(220, 38, 38, 0.14)';
        ctx.strokeStyle = '#dc2626';
        ctx.lineWidth = 1.6;
        ctx.setLineDash([4, 3]);
        ctx.strokeRect(x0, y0, x1 - x0, y1 - y0);
        ctx.fillRect(x0, y0, x1 - x0, y1 - y0);
        ctx.setLineDash([]);
      }
    }
    if (state.customWaypoints.length > 0) {
      ctx.strokeStyle = '#7c3aed';
      ctx.lineWidth = 2.0;
      ctx.setLineDash([7, 4]);
      ctx.beginPath();
      const [sx, sy] = toPx(0, 0);
      ctx.moveTo(sx, sy);
      for (const wp of state.customWaypoints) {
        const [wx, wy] = toPx(wp.x, wp.y);
        ctx.lineTo(wx, wy);
      }
      ctx.stroke();
      ctx.setLineDash([]);

      state.customWaypoints.forEach((wp, idx) => {
        const [wx, wy] = toPx(wp.x, wp.y);
        ctx.fillStyle = '#7c3aed';
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 2.0;
        ctx.beginPath(); ctx.arc(wx, wy, 7, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        ctx.fillStyle = '#ffffff';
        ctx.font = '700 9.5px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(String(idx + 1), wx, wy + 3.2);
        ctx.fillStyle = '#6d28d9';
        ctx.font = '600 10px sans-serif';
        ctx.fillText(`Plan ${idx + 1} (${wp.alt.toFixed(1)}m)${wp.capture ? ' 📷' : ''}`, wx, wy - 11);
      });
    }

    // Comparison scenario trajectory overlay (dashed slate-teal)
    if (state.compareData && state.compareData.frames.length) {
      ctx.strokeStyle = '#0891b2';
      ctx.lineWidth = 1.8;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      state.compareData.frames.forEach((cf, i) => {
        const [px, py] = toPx(cf.gt[0], cf.gt[1]);
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // Truth trajectory (full subtle + elapsed solid)
    if (state.layers.truth) {
      ctx.strokeStyle = 'rgba(37, 99, 235, 0.22)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      d.frames.forEach((fr, i) => {
        const [px, py] = toPx(fr.gt[0], fr.gt[1]);
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.stroke();

      ctx.strokeStyle = '#2563eb';
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      for (let i = 0; i <= state.frameIdx; i++) {
        const [px, py] = toPx(d.frames[i].gt[0], d.frames[i].gt[1]);
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      }
      ctx.stroke();
    }

    // ESKF estimated trajectory
    if (state.layers.est) {
      ctx.strokeStyle = '#15803d';
      ctx.lineWidth = 1.8;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      for (let i = 0; i <= state.frameIdx; i++) {
        const [px, py] = toPx(d.frames[i].est[0], d.frames[i].est[1]);
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // Event dots along truth trajectory
    if (state.layers.events && d.events) {
      for (const ev of d.events) {
        if (ev.kind === 'MODE') continue;
        const fi = Math.min(d.frames.length - 1, Math.round(ev.t_s * (d.meta.sample_hz || 20)));
        const ef = d.frames[fi];
        if (!ef) continue;
        const [ex, ey] = toPx(ef.gt[0], ef.gt[1]);
        ctx.fillStyle = eventColor(ev.kind);
        ctx.beginPath(); ctx.arc(ex, ey, 3.6, 0, Math.PI * 2); ctx.fill();
      }
    }

    // 16-sector clearance radar around current drone pose
    const [dx, dy] = toPx(f.gt[0], f.gt[1]);
    if (state.layers.radar && f.sectors && f.sectors.length) {
      const n = f.sectors.length;
      const stepAng = (Math.PI * 2) / n;
      const yaw = f.est[8];
      for (let i = 0; i < n; i++) {
        const sec = f.sectors[i];
        const a0 = yaw + (i - 0.5) * stepAng;
        const a1 = yaw + (i + 0.5) * stepAng;
        const dist = sec.s === 0 ? 1.0 : Math.min(3.4, sec.d);
        const rPx = dist * tf.scale;
        if (sec.s === 2) {
          ctx.fillStyle = 'rgba(220, 38, 38, 0.16)';
          ctx.strokeStyle = 'rgba(220, 38, 38, 0.65)';
        } else if (sec.s === 1) {
          ctx.fillStyle = 'rgba(21, 128, 61, 0.08)';
          ctx.strokeStyle = 'rgba(21, 128, 61, 0.35)';
        } else {
          ctx.fillStyle = 'rgba(148, 163, 184, 0.08)';
          ctx.strokeStyle = 'rgba(148, 163, 184, 0.25)';
        }
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(dx, dy);
        ctx.arc(dx, dy, rPx, a0, a1);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      }
    }

    // Local avoidance target vector
    if (state.layers.route && (Math.abs(f.ref.loc_x) > 0.01 || Math.abs(f.ref.loc_y) > 0.01)) {
      const [lx, ly] = toPx(f.ref.loc_x, f.ref.loc_y);
      ctx.strokeStyle = '#d97706';
      ctx.lineWidth = 1.6;
      ctx.beginPath(); ctx.moveTo(dx, dy); ctx.lineTo(lx, ly); ctx.stroke();
      ctx.fillStyle = '#d97706';
      ctx.beginPath(); ctx.arc(lx, ly, 4, 0, Math.PI * 2); ctx.fill();
    }

    // Drone marker (oriented arrow)
    const yaw = f.gt[8];
    ctx.save();
    ctx.translate(dx, dy);
    ctx.rotate(yaw);
    ctx.fillStyle = '#0f172a';
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(11, 0);
    ctx.lineTo(-7, -6.5);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-7, 6.5);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    // Panel label top-right
    ctx.fillStyle = ink3;
    ctx.font = '600 11px sans-serif';
    ctx.textAlign = 'right';
    ctx.fillText('TOP-DOWN PLAN (X–Y, Local NED)', rect.x + rect.w - 14, rect.y + 22);

    ctx.restore();
  }

  function drawArenaXZ(ctx, rect) {
    const d = state.data;
    const f = d.frames[state.frameIdx];
    const wh = d.warehouse;
    const b = getArenaBounds();

    const padL = 46, padR = 20, padT = 26, padB = 26;
    const pw = Math.max(40, rect.w - padL - padR);
    const ph = Math.max(40, rect.h - padT - padB);
    const toPx = (wx, alt) => [
      rect.x + padL + ((wx - b.xmin) / (b.xmax - b.xmin)) * pw,
      rect.y + padT + (1 - alt / 4.2) * ph,
    ];

    ctx.save();
    ctx.beginPath();
    ctx.rect(rect.x, rect.y, rect.w, rect.h);
    ctx.clip();

    // Gridlines
    ctx.strokeStyle = css('--canvas-grid');
    ctx.lineWidth = 1;
    ctx.fillStyle = css('--ink-3');
    ctx.font = '10.5px ui-monospace, monospace';
    for (let z = 0; z <= 4; z++) {
      const [, py] = toPx(0, z);
      ctx.beginPath(); ctx.moveTo(rect.x + padL, py); ctx.lineTo(rect.x + rect.w - padR, py); ctx.stroke();
      ctx.textAlign = 'right';
      ctx.fillText(`${z}m`, rect.x + padL - 6, py + 3);
    }
    for (let x = 0; x <= 12; x += 2) {
      const [px] = toPx(x, 0);
      ctx.beginPath(); ctx.moveTo(px, rect.y + padT); ctx.lineTo(px, rect.y + rect.h - padB); ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(`${x}m`, px, rect.y + rect.h - 8);
    }

    // Floor line
    const [fx0, fy0] = toPx(b.xmin, 0);
    const [fx1] = toPx(b.xmax, 0);
    ctx.strokeStyle = css('--border-strong');
    ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.moveTo(fx0, fy0); ctx.lineTo(fx1, fy0); ctx.stroke();

    // Pallet stack & overhead duct in side view
    for (const obs of wh.obstacles || []) {
      if (obs.is_pallet) {
        const [x0, yTop] = toPx(obs.min[0], -obs.min[2]);
        const [x1, yBot] = toPx(obs.max[0], -obs.max[2]);
        ctx.fillStyle = 'rgba(245, 158, 11, 0.22)';
        ctx.strokeStyle = '#d97706';
        ctx.lineWidth = 1.3;
        ctx.fillRect(x0, yTop, x1 - x0, yBot - yTop);
        ctx.strokeRect(x0, yTop, x1 - x0, yBot - yTop);
        ctx.fillStyle = '#92400e';
        ctx.font = '600 10px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('1.0 m Pallet', (x0 + x1) / 2, yTop + (yBot - yTop) / 2 + 3);
      } else if (obs.name === 'overhead_duct') {
        const [x0, yTop] = toPx(obs.min[0], -obs.min[2]);
        const [x1, yBot] = toPx(obs.max[0], -obs.max[2]);
        ctx.fillStyle = 'rgba(100, 116, 139, 0.16)';
        ctx.strokeStyle = '#64748b';
        ctx.lineWidth = 1.1;
        ctx.fillRect(x0, yTop, x1 - x0, yBot - yTop);
        ctx.strokeRect(x0, yTop, x1 - x0, yBot - yTop);
        ctx.fillStyle = css('--ink-3');
        ctx.font = '600 9.5px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('Duct', (x0 + x1) / 2, yTop - 4);
      }
    }

    // ESKF estimated h_terrain step trace
    ctx.strokeStyle = '#d97706';
    ctx.lineWidth = 1.5;
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    for (let i = 0; i <= state.frameIdx; i++) {
      const [px, py] = toPx(d.frames[i].est[0], d.frames[i].est[10]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.setLineDash([]);

    // Truth altitude profile
    ctx.strokeStyle = '#2563eb';
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    for (let i = 0; i <= state.frameIdx; i++) {
      const [px, py] = toPx(d.frames[i].gt[0], -d.frames[i].gt[2]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();

    // ESKF altitude profile
    ctx.strokeStyle = '#15803d';
    ctx.lineWidth = 1.7;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    for (let i = 0; i <= state.frameIdx; i++) {
      const [px, py] = toPx(d.frames[i].est[0], -d.frames[i].est[2]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.setLineDash([]);

    // Downward ToF beam at current position
    const [cx, cy] = toPx(f.gt[0], -f.gt[2]);
    const [, cyHit] = toPx(f.gt[0], Math.max(0, -f.gt[2] - f.sensors.down_tof));
    ctx.strokeStyle = 'rgba(21, 128, 61, 0.7)';
    ctx.lineWidth = 1.8;
    ctx.setLineDash([3, 2]);
    ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx, cyHit); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#15803d';
    ctx.beginPath(); ctx.arc(cx, cyHit, 3.2, 0, Math.PI * 2); ctx.fill();

    // Planned custom mission altitude profile in Side Elevation (X-Z)
    if (state.customWaypoints.length > 0) {
      ctx.strokeStyle = '#7c3aed';
      ctx.lineWidth = 1.6;
      ctx.setLineDash([5, 3]);
      ctx.beginPath();
      const [sx, sy] = toPx(0, 0.2);
      ctx.moveTo(sx, sy);
      for (const wp of state.customWaypoints) {
        const [px, py] = toPx(wp.x, wp.alt);
        ctx.lineTo(px, py);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      state.customWaypoints.forEach((wp, idx) => {
        const [px, py] = toPx(wp.x, wp.alt);
        ctx.fillStyle = '#7c3aed';
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.arc(px, py, 5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        ctx.fillStyle = '#6d28d9';
        ctx.font = '600 9.5px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(`P${idx + 1}`, px, py - 8);
      });
    }

    // Current drone dot
    ctx.fillStyle = '#0f172a';
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.arc(cx, cy, 5.5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();

    // Label
    ctx.fillStyle = css('--ink-3');
    ctx.font = '600 11px sans-serif';
    ctx.textAlign = 'right';
    ctx.fillText('SIDE ELEVATION (X–Z Altitude & Pallet Terrain Step)', rect.x + rect.w - 14, rect.y + 18);

    ctx.restore();
  }

  function renderLiveInspector() {
    const f = state.data.frames[state.frameIdx];
    const mode = f.health.mode;
    const mc = $('modeCard');
    mc.className = 'mode-card ' + (
      mode === 'FAULT_LATCHED' ? 'st-err' :
      (mode === 'HOLD' || mode === 'DEGRADED' || mode === 'ARMED') ? 'st-warn' :
      (mode === 'INSPECTION' || mode === 'TAKEOFF' || mode === 'LANDING') ? 'st-ok' : ''
    );
    $('liveMode').textContent = mode;
    const wpTotal = state.data.warehouse.waypoints.length;
    const wpText = f.health.active_wp >= wpTotal ? `Done (${wpTotal}/${wpTotal})` : `WP ${f.health.active_wp + 1}/${wpTotal}`;
    $('liveEpochs').textContent = `mode_epoch ${f.health.mode_epoch} · reset_epoch ${f.health.reset_epoch} · ${wpText}`;

    $('liveCaps').innerHTML = CAP_BITS.map((c) => {
      const on = (f.health.caps & c.bit) !== 0;
      return `<span class="cap-tag ${on ? 'on' : ''}">${c.label}</span>`;
    }).join('');

    const xyErr = Math.hypot(f.est[0] - f.gt[0], f.est[1] - f.gt[1]);
    const zErr = Math.abs(-f.est[2] - (-f.gt[2]));
    const yawErr = wrapDeg((f.est[8] - f.gt[8]) * RAD2DEG);

    $('liveKinematics').innerHTML = [
      ['Truth Pos (x, y, z)', `${fmt(f.gt[0])}, ${fmt(f.gt[1])}, ${fmt(-f.gt[2])} m`],
      ['ESKF Pos (x, y, z)', `${fmt(f.est[0])}, ${fmt(f.est[1])}, ${fmt(-f.est[2])} m`],
      ['XY / Alt Error', `${fmt(xyErr, 3)} m · ${fmt(zErr, 3)} m`],
      ['Yaw / Err', `${fmt(f.est[8] * RAD2DEG, 1)}° (${fmt(yawErr, 1)}°)`],
      ['ToF AGL / h_terrain', `${fmt(f.sensors.down_tof, 2)} m · ${fmt(f.est[10], 2)} m`],
      ['Optical Flow Vx', f.sensors.flow_valid ? `${fmt(f.sensors.flow_vx, 2)} m/s` : 'DROPPED'],
    ].map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');

    $('liveAvoidCtrl').innerHTML = [
      ['Avoidance', `${f.ref.avoid_status} (#${f.ref.cand})`],
      ['Min Clearance', `${fmt(minSectorClear(f), 2)} m`],
      ['Ref Age', `${fmt(f.health.clr_age_ms, 1)} ms`],
      ['Safety Gate', f.ctrl.rej === 'NONE' ? (f.ctrl.armed ? 'ACCEPT' : 'DISARMED') : `REJECT (${f.ctrl.rej})`],
      ['Log Buffer', `${f.health.log_used} B (drops ${f.health.log_drops})`],
    ].map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');

    for (let i = 0; i < 4; i++) {
      const pct = Math.max(0, Math.min(100, f.ctrl.motors[i] * 100));
      $(`mf${i}`).style.height = `${pct}%`;
      $(`mf${i}`).style.background = f.ctrl.fallback ? '#d97706' : (pct > 88 ? '#dc2626' : '#2563eb');
      $(`mv${i}`).textContent = `${pct.toFixed(0)}%`;
    }
  }

  function renderRunSummary() {
    const s = state.data.summary;
    const chips = [
      ['Collision', s.collided ? 'YES' : 'None'],
      ['Min Clear', `${fmt(s.min_clearance_m, 2)} m`],
      ['Max Clr Age', `${fmt(s.max_clearance_age_ms, 1)} ms`],
      ['Detours', s.detours],
      ['Mag Rej', s.mag_rejections],
      ['Captures', s.captures_confirmed],
      ['Log Drops', s.log_dropped],
      ['DL Misses', s.deadline_misses],
    ];
    $('runSummaryChips').innerHTML = chips.map(([k, v]) => `<span class="s-chip">${k}: <strong>${v}</strong></span>`).join('');
  }

  function renderEventsList() {
    const evs = state.data?.events || [];
    $('eventBadge').textContent = String(evs.length);
    const flt = state.eventFilter;
    const filtered = evs.filter((e) => {
      if (flt === 'ALL') return true;
      if (flt === 'FAULT') return e.kind === 'FAULT' || e.kind === 'ABORT' || e.kind === 'GATE_REJECT';
      if (flt === 'EST') return e.kind === 'MAG_REJECT' || e.kind === 'TERRAIN' || e.kind === 'RESET';
      return e.kind === flt;
    });
    const list = $('eventsList');
    list.innerHTML = filtered.map((ev) => {
      const cls = ev.kind === 'ABORT' || ev.kind === 'FAULT' || ev.kind === 'GATE_REJECT' ? 'k-err' :
        ev.kind === 'AVOIDANCE' || ev.kind === 'RESET' || ev.kind === 'TERRAIN' ? 'k-warn' :
        ev.kind === 'MAG_REJECT' ? 'k-purple' :
        ev.kind === 'CAPTURE' || ev.kind === 'MISSION' ? 'k-ok' : 'k-info';
      return `<div class="ev-item" data-ts="${ev.t_s}">
        <div class="ev-top"><span class="ev-kind ${cls}">${ev.kind}</span><span class="ev-time mono">${fmt(ev.t_s, 2)} s</span></div>
        <div class="ev-detail">${ev.detail}</div>
      </div>`;
    }).join('');
    list.querySelectorAll('.ev-item').forEach((el) => {
      el.addEventListener('click', () => jumpToTime(parseFloat(el.dataset.ts)));
    });
  }

  function highlightCurrentEvent() {
    if (!state.data) return;
    const curT = state.data.frames[state.frameIdx].t_s;
    let bestEl = null;
    let bestD = Infinity;
    $('eventsList').querySelectorAll('.ev-item').forEach((el) => {
      el.classList.remove('current');
      const d = Math.abs(parseFloat(el.dataset.ts) - curT);
      if (d < bestD && d < 0.35) { bestD = d; bestEl = el; }
    });
    if (bestEl) bestEl.classList.add('current');
  }

  // =========================================================================
  // WORKSPACE 2: INTERACTIVE SIGNAL PLOTTER (PLOTJUGGLER STYLE)
  // =========================================================================
  function buildSignalTree() {
    const q = ($('signalSearch').value || '').trim().toLowerCase();
    const groups = {};
    for (const s of SIGNALS) {
      if (q && !s.label.toLowerCase().includes(q) && !s.id.toLowerCase().includes(q) && !s.group.toLowerCase().includes(q)) continue;
      (groups[s.group] = groups[s.group] || []).push(s);
    }
    const activePlot = state.plots[state.activePlotIdx] || state.plots[0];
    const activeSet = new Set(activePlot ? activePlot.signals : []);

    const tree = $('signalTree');
    tree.innerHTML = Object.entries(groups).map(([grp, items]) => `
      <div>
        <div class="sig-group-title">${grp}</div>
        ${items.map((s) => {
          const on = activeSet.has(s.id);
          return `<button class="sig-item ${on ? 'plotted' : ''}" data-sig="${s.id}">
            <span class="sig-item-left"><span class="sig-swatch" style="background:${on ? s.color : ''}"></span><span>${s.label}</span></span>
            <span class="sig-unit mono">${s.unit}</span>
          </button>`;
        }).join('')}
      </div>
    `).join('');

    tree.querySelectorAll('.sig-item').forEach((btn) => {
      btn.addEventListener('click', () => toggleSignalOnActivePlot(btn.dataset.sig));
    });
    $('activePlotLabel').textContent = `Editing Plot ${state.activePlotIdx + 1}`;
  }

  function toggleSignalOnActivePlot(sigId) {
    const p = state.plots[state.activePlotIdx];
    if (!p) return;
    const idx = p.signals.indexOf(sigId);
    if (idx >= 0) {
      if (p.signals.length > 1) p.signals.splice(idx, 1);
    } else {
      p.signals.push(sigId);
    }
    rebuildPlotCards();
    buildSignalTree();
    renderAllPlots();
  }

  function rebuildPlotCards() {
    const grid = $('plotterGrid');
    grid.classList.toggle('two-col', state.plots.length >= 3);
    grid.innerHTML = state.plots.map((p, idx) => `
      <div class="plot-card ${idx === state.activePlotIdx ? 'selected' : ''}" data-pidx="${idx}">
        <div class="plot-card-hdr" data-select="${idx}">
          <div class="plot-title-group">
            <span class="plot-title">${idx + 1}. ${p.title}</span>
            <div class="plot-chips">
              ${p.signals.map((sid) => {
                const s = SIG_MAP[sid];
                return s ? `<span class="sig-chip"><span class="sig-swatch" style="background:${s.color}"></span>${s.label}<button data-rm="${idx}:${sid}" title="Remove signal">&times;</button></span>` : '';
              }).join('')}
            </div>
          </div>
          <div class="plot-hdr-actions">
            <button class="icon-btn" data-png="${idx}" title="Download plot PNG">PNG</button>
            ${state.plots.length > 1 ? `<button class="icon-btn" data-del="${idx}" title="Remove plot">&times;</button>` : ''}
          </div>
        </div>
        <div class="plot-canvas-box"><canvas id="plotCanvas-${idx}"></canvas></div>
        <div class="plot-stats-bar mono" id="plotStats-${idx}"></div>
      </div>
    `).join('');

    grid.querySelectorAll('[data-select]').forEach((el) => {
      el.addEventListener('click', (e) => {
        if (e.target.closest('button')) return;
        state.activePlotIdx = parseInt(el.dataset.select, 10);
        grid.querySelectorAll('.plot-card').forEach((c, i) => c.classList.toggle('selected', i === state.activePlotIdx));
        buildSignalTree();
      });
    });

    grid.querySelectorAll('[data-rm]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const [pi, sid] = btn.dataset.rm.split(':');
        const p = state.plots[parseInt(pi, 10)];
        if (p && p.signals.length > 1) {
          p.signals = p.signals.filter((x) => x !== sid);
          rebuildPlotCards();
          buildSignalTree();
          renderAllPlots();
        }
      });
    });

    grid.querySelectorAll('[data-del]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const pi = parseInt(btn.dataset.del, 10);
        state.plots.splice(pi, 1);
        state.activePlotIdx = Math.min(state.activePlotIdx, state.plots.length - 1);
        rebuildPlotCards();
        buildSignalTree();
        renderAllPlots();
      });
    });

    grid.querySelectorAll('[data-png]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const c = $(`plotCanvas-${btn.dataset.png}`);
        if (!c) return;
        const a = document.createElement('a');
        a.download = `uav_plot_${parseInt(btn.dataset.png, 10) + 1}.png`;
        a.href = c.toDataURL('image/png');
        a.click();
      });
    });

    // Attach drag-to-zoom, hover crosshair, click-to-scrub & ResizeObserver on every plot canvas
    state.plots.forEach((_, idx) => {
      const c = $(`plotCanvas-${idx}`);
      attachPlotInteraction(c, idx);
      if (c && c.parentElement && typeof ResizeObserver !== 'undefined') {
        const ro = new ResizeObserver(() => drawPlotCard(state.plots[idx], idx, null));
        ro.observe(c.parentElement);
      }
    });
  }

  function attachPlotInteraction(canvas, idx) {
    if (!canvas) return;
    let dragging = false;
    let dragStartX = 0;
    let dragCurX = 0;

    const getTimeAtPx = (px) => {
      const rect = canvas.getBoundingClientRect();
      const padL = 56, padR = 16;
      const pw = Math.max(10, rect.width - padL - padR);
      const t0 = state.zoomT0 ?? 0;
      const t1 = state.zoomT1 ?? (state.data?.meta?.duration_s || 20);
      const frac = Math.max(0, Math.min(1, (px - padL) / pw));
      return t0 + frac * (t1 - t0);
    };

    canvas.addEventListener('mousedown', (e) => {
      state.activePlotIdx = idx;
      const rect = canvas.getBoundingClientRect();
      dragging = true;
      dragStartX = e.clientX - rect.left;
      dragCurX = dragStartX;
    });

    window.addEventListener('mousemove', (e) => {
      if (!dragging) return;
      const rect = canvas.getBoundingClientRect();
      dragCurX = e.clientX - rect.left;
      renderAllPlots({ plotIdx: idx, x0: dragStartX, x1: dragCurX });
    });

    window.addEventListener('mouseup', () => {
      if (!dragging) return;
      dragging = false;
      if (Math.abs(dragCurX - dragStartX) > 10) {
        const a = getTimeAtPx(Math.min(dragStartX, dragCurX));
        const b = getTimeAtPx(Math.max(dragStartX, dragCurX));
        if (b - a > 0.2) {
          state.zoomT0 = a;
          state.zoomT1 = b;
          $('dockZoom').textContent = `Window: ${fmt(a, 1)}–${fmt(b, 1)} s`;
        }
      } else {
        jumpToTime(getTimeAtPx(dragStartX));
      }
      renderAllPlots();
    });

    canvas.addEventListener('mousemove', (e) => {
      if (dragging || !state.data) return;
      const rect = canvas.getBoundingClientRect();
      state.hoverTimeS = getTimeAtPx(e.clientX - rect.left);
      renderAllPlots();
    });

    canvas.addEventListener('mouseleave', () => {
      if (!dragging) {
        state.hoverTimeS = null;
        renderAllPlots();
      }
    });

    canvas.addEventListener('dblclick', () => {
      state.zoomT0 = null;
      state.zoomT1 = null;
      $('dockZoom').textContent = 'Window: Full';
      renderAllPlots();
    });
  }

  function renderAllPlots(dragSel = null) {
    if (!state.data || state.workspace !== 'plotter') return;
    state.plots.forEach((p, idx) => drawPlotCard(p, idx, dragSel && dragSel.plotIdx === idx ? dragSel : null));
  }

  function drawPlotCard(plot, idx, dragSel) {
    const canvas = $(`plotCanvas-${idx}`);
    if (!canvas) return;
    const { ctx, w, h } = resizeCanvas(canvas);
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = css('--canvas-bg');
    ctx.fillRect(0, 0, w, h);

    const frames = state.data.frames;
    const dur = state.data.meta.duration_s || frames[frames.length - 1].t_s;
    const t0 = state.zoomT0 ?? 0;
    const t1 = state.zoomT1 ?? dur;

    const padL = 56, padR = 16, padT = 14, padB = 26;
    const pw = Math.max(20, w - padL - padR);
    const ph = Math.max(20, h - padT - padB);

    const visFrames = frames.filter((fr) => fr.t_s >= t0 - 0.06 && fr.t_s <= t1 + 0.06);
    const cmpFrames = state.compareData
      ? state.compareData.frames.filter((fr) => fr.t_s >= t0 - 0.06 && fr.t_s <= t1 + 0.06)
      : [];

    // Compute Y bounds across all plotted signals (+ compare + optional limit line)
    let yMin = Infinity, yMax = -Infinity;
    const seriesStats = [];
    for (const sid of plot.signals) {
      const sig = SIG_MAP[sid];
      if (!sig) continue;
      let mn = Infinity, mx = -Infinity, sum = 0, sq = 0, cnt = 0;
      for (const fr of visFrames) {
        const v = sig.fn(fr);
        if (!Number.isFinite(v)) continue;
        if (v < mn) mn = v;
        if (v > mx) mx = v;
        sum += v; sq += v * v; cnt++;
      }
      if (cnt > 0) {
        yMin = Math.min(yMin, mn);
        yMax = Math.max(yMax, mx);
        seriesStats.push({ sig, min: mn, mean: sum / cnt, max: mx, rms: Math.sqrt(sq / cnt) });
      }
      for (const cf of cmpFrames) {
        const v = sig.fn(cf);
        if (Number.isFinite(v)) { yMin = Math.min(yMin, v); yMax = Math.max(yMax, v); }
      }
    }
    if (plot.limitLine != null) { yMin = Math.min(yMin, plot.limitLine); yMax = Math.max(yMax, plot.limitLine); }
    if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) { yMin = 0; yMax = 1; }
    if (Math.abs(yMax - yMin) < 1e-4) { yMin -= 0.5; yMax += 0.5; }
    const yPad = (yMax - yMin) * 0.1;
    yMin -= yPad; yMax += yPad;

    const xPx = (t) => padL + ((t - t0) / (t1 - t0)) * pw;
    const yPx = (v) => padT + (1 - (v - yMin) / (yMax - yMin)) * ph;

    // Gridlines & axis labels
    ctx.strokeStyle = css('--canvas-grid');
    ctx.lineWidth = 1;
    ctx.fillStyle = css('--ink-3');
    ctx.font = '10.5px ui-monospace, monospace';

    const yTicks = 4;
    for (let i = 0; i <= yTicks; i++) {
      const v = yMin + (i / yTicks) * (yMax - yMin);
      const py = yPx(v);
      ctx.beginPath(); ctx.moveTo(padL, py); ctx.lineTo(w - padR, py); ctx.stroke();
      ctx.textAlign = 'right';
      ctx.fillText(Math.abs(v) >= 100 ? v.toFixed(0) : v.toFixed(2), padL - 7, py + 3);
    }

    const xTicks = 6;
    for (let i = 0; i <= xTicks; i++) {
      const t = t0 + (i / xTicks) * (t1 - t0);
      const px = xPx(t);
      ctx.beginPath(); ctx.moveTo(px, padT); ctx.lineTo(px, h - padB); ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(`${t.toFixed(1)}s`, px, h - 8);
    }

    // Optional safety threshold line (e.g., 100 ms freshness limit)
    if (plot.limitLine != null) {
      const ly = yPx(plot.limitLine);
      ctx.strokeStyle = '#dc2626';
      ctx.lineWidth = 1.3;
      ctx.setLineDash([5, 4]);
      ctx.beginPath(); ctx.moveTo(padL, ly); ctx.lineTo(w - padR, ly); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = '#dc2626';
      ctx.textAlign = 'right';
      ctx.fillText(`Limit ${plot.limitLine}`, w - padR - 4, ly - 4);
    }

    // Clip curves to plot box
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, pw, ph);
    ctx.clip();

    // Comparison overlay curves (dashed, muted opacity)
    if (cmpFrames.length) {
      for (const sid of plot.signals) {
        const sig = SIG_MAP[sid];
        if (!sig) continue;
        ctx.strokeStyle = sig.color;
        ctx.globalAlpha = 0.42;
        ctx.lineWidth = 1.5;
        ctx.setLineDash([5, 4]);
        ctx.beginPath();
        cmpFrames.forEach((fr, i) => {
          const px = xPx(fr.t_s), py = yPx(sig.fn(fr));
          if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.globalAlpha = 1;
      }
    }

    // Primary curves
    for (const sid of plot.signals) {
      const sig = SIG_MAP[sid];
      if (!sig) continue;
      ctx.strokeStyle = sig.color;
      ctx.lineWidth = 2.0;
      ctx.beginPath();
      visFrames.forEach((fr, i) => {
        const px = xPx(fr.t_s), py = yPx(sig.fn(fr));
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.stroke();
    }

    // Current playback cursor
    const curT = frames[state.frameIdx].t_s;
    if (curT >= t0 && curT <= t1) {
      const cx = xPx(curT);
      ctx.strokeStyle = css('--ink');
      ctx.lineWidth = 1.4;
      ctx.beginPath(); ctx.moveTo(cx, padT); ctx.lineTo(cx, padT + ph); ctx.stroke();
    }

    // Synchronized hover crosshair + readout tooltip
    if (state.hoverTimeS != null && state.hoverTimeS >= t0 && state.hoverTimeS <= t1) {
      const hx = xPx(state.hoverTimeS);
      ctx.strokeStyle = css('--accent');
      ctx.lineWidth = 1.1;
      ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(hx, padT); ctx.lineTo(hx, padT + ph); ctx.stroke();
      ctx.setLineDash([]);

      const fi = Math.max(0, Math.min(frames.length - 1, Math.round(state.hoverTimeS * (state.data.meta.sample_hz || 20))));
      const hf = frames[fi];
      const lines = [`t = ${hf.t_s.toFixed(2)} s`];
      for (const sid of plot.signals) {
        const sig = SIG_MAP[sid];
        if (sig) lines.push(`${sig.label}: ${fmt(sig.fn(hf), 2)} ${sig.unit}`);
      }
      const boxW = 196;
      const boxH = 14 + lines.length * 14;
      const bx = hx + 10 + boxW < w - padR ? hx + 10 : hx - boxW - 10;
      const by = padT + 8;
      ctx.fillStyle = css('--surface');
      ctx.strokeStyle = css('--border-strong');
      ctx.lineWidth = 1;
      ctx.fillRect(bx, by, boxW, boxH);
      ctx.strokeRect(bx, by, boxW, boxH);
      ctx.font = '10.5px ui-monospace, monospace';
      ctx.textAlign = 'left';
      lines.forEach((ln, li) => {
        ctx.fillStyle = li === 0 ? css('--ink') : (SIG_MAP[plot.signals[li - 1]]?.color || css('--ink-2'));
        ctx.fillText(ln, bx + 8, by + 15 + li * 14);
      });
    }

    // Drag zoom selection highlight
    if (dragSel) {
      const xA = Math.min(dragSel.x0, dragSel.x1);
      const xB = Math.max(dragSel.x0, dragSel.x1);
      ctx.fillStyle = 'rgba(37, 99, 235, 0.14)';
      ctx.fillRect(xA, padT, xB - xA, ph);
    }

    ctx.restore();

    // Update live window stats bar
    const statsEl = $(`plotStats-${idx}`);
    if (statsEl) {
      statsEl.innerHTML = seriesStats.map((st) => `
        <span class="stat-entry">
          <span class="sig-swatch" style="background:${st.sig.color}"></span>
          <span>${st.sig.label}:</span>
          <strong>min ${fmt(st.min)} · mean ${fmt(st.mean)} · max ${fmt(st.max)} · rms ${fmt(st.rms)}</strong>
        </span>
      `).join('') + (state.compareData ? `<span class="stat-entry"><em>(dashed = ${state.compareName})</em></span>` : '');
    }
  }

  function exportPlotCsv() {
    if (!state.data) return;
    const t0 = state.zoomT0 ?? 0;
    const t1 = state.zoomT1 ?? state.data.meta.duration_s;
    const sigIds = [...new Set(state.plots.flatMap((p) => p.signals))];
    const header = ['t_s', ...sigIds].join(',');
    const rows = state.data.frames
      .filter((f) => f.t_s >= t0 && f.t_s <= t1)
      .map((f) => [f.t_s.toFixed(3), ...sigIds.map((id) => SIG_MAP[id].fn(f).toFixed(4))].join(','));
    const blob = new Blob([[header, ...rows].join('\n')], { type: 'text/csv' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `${state.data.meta.scenario}_signals.csv`;
    a.click();
  }

  // =========================================================================
  // WORKSPACE 3: REALISTIC STM32H753 LIVE ARCHITECTURE & IPC EXPLORER
  // =========================================================================
  function arrowPoly(x0, y0, x1, y1, color) {
    const dx = x1 - x0, dy = y1 - y0;
    const d = Math.hypot(dx, dy);
    if (d < 1) return '';
    const ux = dx / d, uy = dy / d;
    const len = 8.0, hw = 3.8;
    const bx = x1 - ux * len, by = y1 - uy * len;
    const nx = -uy * hw, ny = ux * hw;
    return `<polygon points="${x1.toFixed(1)},${y1.toFixed(1)} ${(bx + nx).toFixed(1)},${(by + ny).toFixed(1)} ${(bx - nx).toFixed(1)},${(by - ny).toFixed(1)}" fill="${color}"/>`;
  }

  function svgPolyline(pts, color, dashed, both, pulse, halo) {
    const arr = pts.map((p) => [p[0], p[1]]);
    if (arr.length >= 2) {
      const n = arr.length;
      const dx = arr[n - 1][0] - arr[n - 2][0];
      const dy = arr[n - 1][1] - arr[n - 2][1];
      const dist = Math.hypot(dx, dy);
      if (dist > 8) arr[n - 1] = [arr[n - 1][0] - (dx / dist) * 6.2, arr[n - 1][1] - (dy / dist) * 6.2];
      if (both) {
        const sx = arr[1][0] - arr[0][0], sy = arr[1][1] - arr[0][1];
        const sd = Math.hypot(sx, sy);
        if (sd > 8) arr[0] = [arr[0][0] + (sx / sd) * 6.2, arr[0][1] + (sy / sd) * 6.2];
      }
    }
    const dStr = 'M ' + arr.map((p) => `${p[0].toFixed(1)} ${p[1].toFixed(1)}`).join(' L ');
    const dash = dashed ? 'stroke-dasharray="5,3.5"' : '';
    const cls = pulse ? 'class="flow-pulse"' : '';
    const out = [];
    if (halo) out.push(`<path d="${dStr}" fill="none" stroke="${css('--surface')}" stroke-width="5.2" stroke-linecap="round"/>`);
    out.push(`<path d="${dStr}" fill="none" stroke="${color}" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" ${dash} ${cls}/>`);
    if (pts.length >= 2) {
      out.push(arrowPoly(pts[pts.length - 2][0], pts[pts.length - 2][1], pts[pts.length - 1][0], pts[pts.length - 1][1], color));
      if (both) out.push(arrowPoly(pts[1][0], pts[1][1], pts[0][0], pts[0][1], color));
    }
    return out.join('');
  }

  function svgPill(cx, cy, txt, stroke, textCol, isSelected, chId) {
    const w = Math.max(54, txt.length * 5.7 + 16);
    const h = 18;
    return `
      <g class="arch-edge-hit ${isSelected ? 'selected' : ''}" data-ch="${chId}">
        <rect x="${(cx - w / 2).toFixed(1)}" y="${(cy - h / 2).toFixed(1)}" width="${w.toFixed(1)}" height="${h}" rx="9"
              fill="${css('--surface')}" stroke="${stroke}" stroke-width="1.15"/>
        <text x="${cx.toFixed(1)}" y="${(cy + 3.4).toFixed(1)}" text-anchor="middle"
              font-size="9.6" font-weight="650" fill="${textCol}">${txt}</text>
      </g>`;
  }

  function renderLiveArch() {
    const f = state.data.frames[state.frameIdx];
    const svg = $('liveArchSvg');
    const isDark = document.documentElement.dataset.theme === 'dark';
    const wpTotal = state.data.warehouse.waypoints.length;
    const wpText = f.health.active_wp >= wpTotal ? `Done (${wpTotal}/${wpTotal})` : `WP ${f.health.active_wp + 1}/${wpTotal}`;

    const isDetour = f.ref.avoid_status === 'DETOUR' || f.ref.avoid_status === 'BRAKING_HOLD';
    const isInfeas = f.ref.avoid_status === 'INFEASIBLE';
    const isAbort = f.ctrl.rej === 'ABORT_LATCHED' || f.health.mode === 'FAULT_LATCHED';
    const isDisarmedRej = f.ctrl.rej === 'NOT_PERMITTED' || f.ctrl.rej === 'NOT_AUTHORIZED';
    const isRej = f.ctrl.rej !== 'NONE';
    const isDegraded = f.health.mode === 'DEGRADED' || !f.sensors.flow_valid;
    const isMag = f.sensors.mag_norm_err > 0.25;
    const xyErr = Math.hypot(f.est[0] - f.gt[0], f.est[1] - f.gt[1]);
    const avgMotorPct = ((f.ctrl.motors[0] + f.ctrl.motors[1] + f.ctrl.motors[2] + f.ctrl.motors[3]) * 25).toFixed(0);

    const statusOf = {
      imu_isr:     f.health.imu_hwm >= 7 ? 'warn' : 'ok',
      sensor_task: isDegraded ? 'warn' : 'ok',
      mission:     'ok',
      sensor_proc: 'ok',
      estimator:   (isMag || f.health.reset_epoch > 1) ? 'warn' : 'ok',
      stabilizer:  isAbort ? 'err' : (isDisarmedRej ? 'idle' : (isRej || f.ctrl.fallback ? 'warn' : 'ok')),
      supervisor:  isAbort ? 'err' : (isDegraded || f.health.mode === 'HOLD' ? 'warn' : (f.health.mode === 'DISARMED' ? 'idle' : 'ok')),
      tracking:    isDisarmedRej ? 'idle' : (isRej ? 'warn' : 'ok'),
      perception:  f.health.clr_age_ms > 90 ? 'warn' : 'ok',
      avoidance:   isInfeas ? 'err' : (isDetour ? 'warn' : (f.ref.avoid_status === 'INVALID_INPUTS' ? 'idle' : 'ok')),
      escs:        f.ctrl.armed ? (f.ctrl.fallback ? 'warn' : 'ok') : 'idle',
      telemetry:   isAbort ? 'err' : 'ok',
      storage:     f.health.log_drops > 0 ? 'warn' : 'ok',
    };

    const liveStat = {
      imu_isr:     `HWM ${f.health.imu_hwm}/8 · 800 Hz`,
      sensor_task: `${f.sensors.flow_valid ? 'Flow OK' : 'FLOW DROP'} · ToF ${fmt(f.sensors.down_tof, 2)}m`,
      mission:     wpText,
      sensor_proc: '≤4/tick · Gyro OK',
      estimator:   `ep ${f.health.reset_epoch} · err ${fmt(xyErr, 2)}m`,
      stabilizer:  f.ctrl.rej === 'NONE' ? (f.ctrl.armed ? 'ACCEPT · 400 Hz' : 'STANDBY') : `${isDisarmedRej ? 'DISARMED' : f.ctrl.rej}`,
      supervisor:  `${f.health.mode} (ep ${f.health.mode_epoch})`,
      tracking:    `loc (${fmt(f.ref.loc_x, 1)}, ${fmt(f.ref.loc_y, 1)})`,
      perception:  `age ${fmt(f.health.clr_age_ms, 1)} ms`,
      avoidance:   `${f.ref.avoid_status} (#${f.ref.cand})`,
      escs:        f.ctrl.armed ? `Avg ${avgMotorPct}% · FR ${(f.ctrl.motors[0] * 100).toFixed(0)}%` : 'INHIBITED (0%)',
      telemetry:   isAbort ? 'ABORT LATCHED' : 'Latch clear · 100 Hz',
      storage:     `${f.health.log_used} B · ${f.health.log_drops} drops`,
    };

    const stCol = {
      ok:   { fill: css('--surface'),   stroke: css('--ok'),          sub: css('--ok') },
      idle: { fill: css('--surface'),   stroke: css('--border-strong'),sub: css('--ink-3') },
      warn: { fill: css('--warn-soft'), stroke: css('--warn'),        sub: css('--warn') },
      err:  { fill: css('--err-soft'),  stroke: css('--err'),         sub: css('--err') },
    };

    const containerTints = isDark ? {
      hw:   { fill: 'rgba(148, 163, 184, 0.07)', stroke: '#334155', text: '#94a3b8' },
      fast: { fill: 'rgba(248, 113, 113, 0.08)', stroke: '#7f1d1d', text: '#fca5a5' },
      guid: { fill: 'rgba(192, 132, 252, 0.08)', stroke: '#581c87', text: '#d8b4fe' },
      avd:  { fill: 'rgba(96, 165, 250, 0.08)',  stroke: '#1e3a8a', text: '#93c5fd' },
    } : {
      hw:   { fill: '#f8fafc', stroke: '#cbd5e1', text: '#475569' },
      fast: { fill: '#fdf2f4', stroke: '#e2a3ad', text: '#881337' },
      guid: { fill: '#f5f3ff', stroke: '#c4b5fd', text: '#4c1d95' },
      avd:  { fill: '#eff6ff', stroke: '#93c5fd', text: '#1e3a8a' },
    };

    const kindCol = {
      direct:  isDark ? '#94a3b8' : '#334155',
      fifo:    isDark ? '#60a5fa' : '#2563eb',
      seqlock: isDark ? '#c084fc' : '#7c3aed',
      dblbuf:  isDark ? '#4ade80' : '#15803d',
      abort:   isDark ? '#f87171' : '#dc2626',
      log:     isDark ? '#fbbf24' : '#b45309',
    };

    const parts = [];

    // 1. RTOS Task & Hardware Enclosures
    for (const c of ARCH_CONTAINERS) {
      const t = containerTints[c.tint];
      parts.push(`
        <rect x="${c.x}" y="${c.y}" width="${c.w}" height="${c.h}" rx="9" fill="${t.fill}" stroke="${t.stroke}" stroke-width="1.25"/>
        <text x="${c.x + 12}" y="${c.y + 18}" font-size="10.5" font-weight="700" fill="${t.text}">${c.title}</text>
      `);
    }

    // 2. Bottom 6× SPSC Log Ring Collector Bar (eliminates perimeter wire spaghetti)
    const logFill = isDark ? 'rgba(251, 191, 36, 0.08)' : '#fffbeb';
    const logStroke = isDark ? '#b45309' : '#d97706';
    const logText = isDark ? '#fbbf24' : '#92400e';
    parts.push(`
      <g class="arch-edge-hit ${state.selectedChannel === 'ch_log' ? 'selected' : ''}" data-ch="ch_log">
        <rect x="18" y="502" width="870" height="44" rx="8" fill="${logFill}" stroke="${logStroke}" stroke-width="1.3" stroke-dasharray="5,3"/>
        <text x="32" y="520" font-size="10.5" font-weight="700" fill="${logText}">6× Per-Task FramedSpscByteRing Log Buffers (136 KiB AXI · Zero shared lock · Non-blocking)</text>
        <text x="32" y="536" font-size="10.0" font-family="ui-monospace, monospace" fill="${logText}">Fast 64 KiB · Sensor 32 KiB · Guidance 16 KiB · Avoidance 12 KiB · Mission 4 KiB · Telemetry 8 KiB  |  Used: ${f.health.log_used} B · Drops: ${f.health.log_drops}</text>
      </g>
    `);

    // 3. Orthogonal IPC Channels
    const pillsOut = [];
    for (const ch of ARCH_CHANNELS) {
      let col = kindCol[ch.kind];
      let pulse = state.playing && (ch.kind !== 'abort' || isAbort);
      if (ch.id === 'ch_abort' && isAbort) { col = '#dc2626'; pulse = true; }
      if (ch.id === 'ch_locref' && isDetour) { col = '#d97706'; }
      const dashed = ch.kind === 'abort' || ch.kind === 'log';
      const halo = ch.id === 'ch_range' || ch.id === 'ch_modedir' || ch.id === 'ch_sup_gate';
      parts.push(svgPolyline(ch.pts, col, dashed, !!ch.both, pulse, halo));
      if (ch.branch) {
        for (const bPts of ch.branch) {
          parts.push(`<circle cx="${bPts[0][0]}" cy="${bPts[0][1]}" r="3.2" fill="${col}"/>`);
          parts.push(svgPolyline(bPts, col, dashed, false, pulse, halo));
        }
      }
      if (ch.pill) {
        pillsOut.push(svgPill(ch.pill[0], ch.pill[1], ch.pill[2], col, col, state.selectedChannel === ch.id, ch.id));
      }
    }

    // 4. Subsystem Blocks
    for (const n of ARCH_NODES) {
      const st = stCol[statusOf[n.id] || 'ok'];
      const sel = (!state.selectedChannel && state.selectedNode === n.id) ? 'selected' : '';
      const cy1 = n.h >= 86 ? 26 : 21;
      const cy2 = n.h >= 86 ? 44 : 37;
      const cy3 = n.h >= 86 ? 66 : (n.h >= 66 ? 55 : 51);
      parts.push(`
        <g class="arch-node ${sel}" data-node="${n.id}" transform="translate(${n.x},${n.y})">
          <rect width="${n.w}" height="${n.h}" rx="7" fill="${st.fill}" stroke="${st.stroke}" stroke-width="1.5"/>
          <text x="${n.w / 2}" y="${cy1}" text-anchor="middle" font-size="11.8" font-weight="700" fill="${css('--ink')}">${n.title}</text>
          <text x="${n.w / 2}" y="${cy2}" text-anchor="middle" font-size="9.8" fill="${css('--ink-3')}">${n.sub}</text>
          <text x="${n.w / 2}" y="${cy3}" text-anchor="middle" font-size="10.2" font-weight="650" font-family="ui-monospace, monospace" fill="${st.sub}">${liveStat[n.id]}</text>
        </g>
      `);
    }

    // Draw wire pill labels on top so they're always crisp
    parts.push(...pillsOut);
    svg.innerHTML = parts.join('');

    svg.querySelectorAll('.arch-node').forEach((g) => {
      g.addEventListener('click', () => {
        state.selectedChannel = null;
        state.selectedNode = g.dataset.node;
        renderLiveArch();
      });
    });
    svg.querySelectorAll('.arch-edge-hit').forEach((g) => {
      g.addEventListener('click', () => {
        state.selectedChannel = g.dataset.ch;
        renderLiveArch();
      });
    });

    // 5. Reference Validity Chain
    $('refChain').innerHTML = [
      ['1. Mission Manager', `NominalRef · ${wpText} · 250 ms`],
      ['2. Local Avoidance', `${f.ref.avoid_status} · inherit ≤ 100 ms`],
      ['3. Trajectory Tracking', `GuidanceBundle · ep ${f.health.mode_epoch}/${f.health.reset_epoch}`],
      ['4. Actuator Gate', f.ctrl.rej === 'NONE' ? 'ACCEPT → 4× ESC' : (isDisarmedRej ? 'INHIBITED (Disarmed)' : `REJECT (${f.ctrl.rej})`)],
    ].map(([t, s]) => `<div class="ref-step"><strong>${t}</strong><span class="mono">${s}</span></div>`).join('');

    // 6. 6-Check Fail-Fast Actuator Gate (accurate for NOT_PERMITTED / DISARMED!)
    const rej = f.ctrl.rej;
    const checks = [
      ['1. AbortLatch',    rej !== 'ABORT_LATCHED' && !isAbort],
      ['2. Finite/Bounds', rej !== 'NON_FINITE' && rej !== 'OUT_OF_BOUNDS'],
      ['3. Fresh ≤ 100 ms',f.health.clr_age_ms <= 100 && rej !== 'EXPIRED'],
      ['4. Auth & Epoch',  rej !== 'MODE_MISMATCH' && rej !== 'NOT_AUTHORIZED' && rej !== 'NOT_PERMITTED'],
      ['5. reset_epoch',   rej !== 'RESET_MISMATCH'],
      ['6. Capabilities',  (f.health.caps & 1) !== 0 && rej !== 'MISSING_CAP'],
    ];
    $('liveGateChecks').innerHTML = checks.map(([lbl, ok]) =>
      `<div class="gc-pill ${ok ? '' : 'fail'}"><span>${lbl}</span><span class="mono">${ok ? 'PASS' : (isDisarmedRej && lbl.startsWith('4.') ? 'DISARM' : 'FAIL')}</span></div>`
    ).join('');

    // 7. Right Inspector (clean vertical field stack — zero right-edge clipping!)
    if (state.selectedChannel) {
      const ch = ARCH_CHANNELS.find((c) => c.id === state.selectedChannel) || ARCH_CHANNELS[0];
      $('archInspTitle').textContent = ch.title;
      $('archInspSub').textContent = `IPC Channel · ${ch.proto}`;
      $('archInspBody').innerHTML = `
        <div class="insp-stack">
          <div class="insp-field"><span class="insp-field-k">Producer → Consumer</span><span class="insp-field-v mono">${ch.flow}</span></div>
          <div class="insp-field"><span class="insp-field-k">Synchronization Primitive</span><span class="insp-field-v mono">${ch.proto}</span></div>
          <div class="insp-field"><span class="insp-field-k">Concurrency &amp; Timing Contract</span><span class="insp-field-v">${ch.contract}</span></div>
        </div>
      `;
    } else {
      const node = ARCH_NODES.find((n) => n.id === state.selectedNode) || ARCH_NODES[0];
      $('archInspTitle').textContent = node.title;
      $('archInspSub').textContent = `${node.task} · ${node.domain}`;
      $('archInspBody').innerHTML = `
        <div class="insp-stack">
          <div class="insp-field"><span class="insp-field-k">Live State</span><span class="insp-field-v mono"><strong>${liveStat[node.id]}</strong></span></div>
          <div class="insp-field"><span class="insp-field-k">Execution Owner &amp; SRAM</span><span class="insp-field-v mono">${node.task} · ${node.domain}</span></div>
          <div class="insp-field"><span class="insp-field-k">Inbound Contract</span><span class="insp-field-v mono">${node.ipcIn}</span></div>
          <div class="insp-field"><span class="insp-field-k">Outbound Contract</span><span class="insp-field-v mono">${node.ipcOut}</span></div>
        </div>
      `;
    }

    // Clickable IPC Channels list in right sidebar
    const ipcItems = [
      ['ch_imu',      'ImuRawSample (32 B)',   'StaticFifo · 800 Hz',  `HWM ${f.health.imu_hwm}/8`],
      ['ch_vstate',   'VehicleState (128 B)',  'Seqlock · 400 Hz',     `ep ${f.health.reset_epoch}`],
      ['ch_range',    'RangeObs (96 B)',       'Seqlock · 50 Hz',      `age ${fmt(f.health.clr_age_ms, 1)} ms`],
      ['ch_locref',   'LocalReference (104 B)','DoubleBuf · 25 Hz',    f.ref.avoid_status],
      ['ch_guid',     'GuidanceBundle (88 B)', 'DoubleBuf · 50 Hz',    `ep ${f.health.mode_epoch}`],
      ['ch_abort',    'UrgentAbortLatch',      '32-bit M7 atomic',     isAbort ? 'LATCHED' : 'CLEAR'],
      ['ch_log',      '6× Log Rings (136 KiB)','SPSC AXI · 50 Hz',     `${f.health.log_used} B / ${f.health.log_drops} drop`],
    ];
    const listEl = $('ipcMiniList');
    listEl.innerHTML = ipcItems.map(([cid, a, b, c]) =>
      `<div class="ipc-mini ${state.selectedChannel === cid ? 'active' : ''}" data-pick-ch="${cid}">
        <div><strong>${a}</strong><br><span>${b}</span></div>
        <span class="mono">${c}</span>
      </div>`
    ).join('');
    listEl.querySelectorAll('[data-pick-ch]').forEach((el) => {
      el.addEventListener('click', () => {
        state.selectedChannel = el.dataset.pickCh;
        renderLiveArch();
      });
    });
  }

  // =========================================================================
  // WORKSPACE 4: RTOS EXECUTION GANTT, MEMORY MAP & VERIFICATION MATRIX
  // =========================================================================
  function renderGantt() {
    const canvas = $('ganttCanvas');
    if (!canvas || !state.data) return;
    const { ctx, w, h } = resizeCanvas(canvas);
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = css('--canvas-bg');
    ctx.fillRect(0, 0, w, h);

    const tasks = state.data.tasks || [];
    const tl = state.data.timeline || [];
    const t0 = state.ganttT0;
    const t1 = state.ganttT1;
    const padL = 134, padR = 16, padT = 16, padB = 26;
    const pw = Math.max(20, w - padL - padR);
    const ph = Math.max(20, h - padT - padB);
    const rowH = ph / Math.max(1, tasks.length);
    const xPx = (ms) => padL + ((ms - t0) / (t1 - t0)) * pw;

    // Gridlines
    ctx.strokeStyle = css('--canvas-grid');
    ctx.lineWidth = 1;
    ctx.fillStyle = css('--ink-3');
    ctx.font = '10.5px ui-monospace, monospace';
    const ticks = 8;
    for (let i = 0; i <= ticks; i++) {
      const ms = t0 + (i / ticks) * (t1 - t0);
      const px = xPx(ms);
      ctx.beginPath(); ctx.moveTo(px, padT); ctx.lineTo(px, h - padB); ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(`${ms.toFixed(1)} ms`, px, h - 8);
    }

    // Row labels
    tasks.forEach((tk, i) => {
      const ry = padT + i * rowH;
      ctx.strokeStyle = css('--canvas-grid');
      ctx.beginPath(); ctx.moveTo(padL, ry + rowH); ctx.lineTo(w - padR, ry + rowH); ctx.stroke();
      ctx.fillStyle = css('--ink');
      ctx.font = '600 11.5px sans-serif';
      ctx.textAlign = 'right';
      ctx.fillText(tk.name, padL - 10, ry + rowH / 2 + 4);
    });

    // Job execution bars
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, pw, ph);
    ctx.clip();
    for (const item of tl) {
      if (item.finish_ms < t0 || item.start_ms > t1) continue;
      const ry = padT + item.task_id * rowH;
      const bx = xPx(item.start_ms);
      const bw = Math.max(2.5, xPx(item.finish_ms) - bx);
      ctx.fillStyle = item.deadline_missed ? '#dc2626' : (TASK_PALETTE[item.task_id % TASK_PALETTE.length]);
      ctx.fillRect(bx, ry + 5, bw, Math.max(8, rowH - 10));
    }
    ctx.restore();
  }

  function renderTaskTable() {
    const tasks = state.data?.tasks || [];
    $('taskMetricsBody').innerHTML = tasks.map((t, i) => `
      <tr>
        <td><span class="sig-swatch" style="display:inline-block;margin-right:6px;background:${TASK_PALETTE[i % TASK_PALETTE.length]}"></span><strong>${t.name}</strong></td>
        <td class="mono">${(1000 / t.period_ms).toFixed(0)} Hz</td>
        <td class="mono">+${t.phase_ms.toFixed(1)} ms</td>
        <td class="mono">${t.budget_ms.toFixed(2)} ms</td>
        <td class="mono">${t.max_sim_resp_ms.toFixed(2)} ms</td>
        <td class="mono">${t.execs}</td>
        <td class="mono">${(t.mean_host_ns / 1000).toFixed(2)} µs</td>
        <td><span class="${t.misses === 0 ? 'pill-ok' : 'pill-err'}">${t.misses}</span></td>
      </tr>
    `).join('');
  }

  function renderMemoryBudget() {
    const items = [
      { label: 'DTCM SRAM (Fast stacks, ESKF, IPC)', used: 100, cap: 128, unit: 'KiB', cls: '' },
      { label: 'AXI SRAM (Log rings, avoidance, camera)', used: 416, cap: 512, unit: 'KiB', cls: '' },
      { label: 'D2 SRAM (DMA RX/TX & SDMMC1 buffers)', used: 160, cap: 288, unit: 'KiB', cls: 'ok' },
      { label: 'Total RAM Ceiling (Allocated vs 1 MiB)', used: 676, cap: 1024, unit: 'KiB', cls: 'ok' },
      { label: 'Internal Flash (Firmware + LUTs)', used: 1502, cap: 2048, unit: 'KiB', cls: '' },
      { label: 'Modeled STM32H753 CPU Utilization', used: 51.25, cap: 100, unit: '%', cls: 'ok' },
    ];
    $('memoryBudgetBars').innerHTML = items.map((it) => {
      const pct = Math.min(100, (it.used / it.cap) * 100);
      return `<div class="b-row">
        <div class="b-row-top"><strong>${it.label}</strong><span class="mono">${it.used} / ${it.cap} ${it.unit} (${pct.toFixed(0)}%)</span></div>
        <div class="b-track"><div class="b-fill ${it.cls}" style="width:${pct.toFixed(1)}%"></div></div>
      </div>`;
    }).join('');
  }

  async function runAllMatrix() {
    const btn = $('btnRunAll');
    btn.disabled = true;
    btn.textContent = 'Running 7 C++ Scenarios…';
    try {
      const resp = await fetch('/api/run_all');
      const json = await resp.json();
      if (!resp.ok || json.error) throw new Error(json.error || `HTTP ${resp.status}`);
      $('matrixBody').innerHTML = json.results.map((r) => {
        const s = r.summary;
        return `<tr class="clickable" data-load-sc="${r.id}">
          <td><strong>${r.label}</strong></td>
          <td class="mono">${s.final_mode}</td>
          <td><span class="${s.collided ? 'pill-err' : 'pill-ok'}">${s.collided ? 'HIT' : 'CLEAR'}</span></td>
          <td class="mono">${fmt(s.min_clearance_m, 2)} m</td>
          <td class="mono">${fmt(s.max_clearance_age_ms, 1)} ms</td>
          <td class="mono">${s.detours}</td>
          <td class="mono">${s.mag_rejections}</td>
          <td class="mono">${s.log_dropped}</td>
        </tr>`;
      }).join('');
      $('matrixBody').querySelectorAll('[data-load-sc]').forEach((tr) => {
        tr.addEventListener('click', () => {
          $('scenarioSelect').value = tr.dataset.loadSc;
          clearFaultLab();
          switchWorkspace('arena');
          runSimulation(false);
        });
      });
    } catch (err) {
      $('matrixBody').innerHTML = `<tr><td colspan="8" class="empty-cell">Error: ${err.message}</td></tr>`;
    } finally {
      btn.disabled = false;
      btn.textContent = 'Run All 7 Scenarios';
    }
  }

  // =========================================================================
  // INTERACTIONS & EVENT BINDINGS
  // =========================================================================
  function switchWorkspace(ws) {
    state.workspace = ws;
    document.querySelectorAll('.rail-item').forEach((b) => b.classList.toggle('active', b.dataset.workspace === ws));
    document.querySelectorAll('.workspace').forEach((s) => s.classList.toggle('active', s.dataset.workspace === ws));
    if (ws === 'plotter') {
      rebuildPlotCards();
      buildSignalTree();
    }
    requestAnimationFrame(() => renderActiveWorkspace());
  }

  function clearFaultLab() {
    ['labPillarOn', 'labNoDefaultPillar', 'labFlowOn', 'labBaroOn', 'labSdOn', 'labAbortOn', 'labResetOn', 'labSeedOn']
      .forEach((id) => { $(id).checked = false; });
    $('runBadge').hidden = true;
  }

  // =========================================================================
  // INTERACTIVE MISSION & PATH PLANNER UI
  // =========================================================================
  function calcPlannedDistance() {
    let dist = 0, px = 0, py = 0, pz = 1.6;
    for (const wp of state.customWaypoints) {
      dist += Math.hypot(wp.x - px, wp.y - py, wp.alt - pz);
      px = wp.x; py = wp.y; pz = wp.alt;
    }
    return dist;
  }

  function renderMissionPlannerUI() {
    const wps = state.customWaypoints;
    const pillars = state.customPillars;
    $('wpCountLbl').textContent = String(wps.length);
    $('pillarCountLbl').textContent = String(pillars.length);

    const hasCustom = wps.length > 0 || pillars.length > 0;
    $('btnFlyMission').hidden = !hasCustom;

    if (wps.length > 0) {
      const dist = calcPlannedDistance();
      const caps = wps.filter((w) => w.capture).length;
      const estS = Math.min(60, Math.max(12, Math.ceil(4 + dist / 0.72 + caps * 1.4)));
      $('missionMeta').textContent = `Path: ${dist.toFixed(1)} m · ${caps} captures · suggested ≥ ${estS} s`;
    } else {
      $('missionMeta').textContent = 'No custom waypoints (using selected scenario route)';
    }

    const wpList = $('missionWpList');
    if (!wps.length) {
      wpList.innerHTML = '<div class="empty-hint">Click "+ Plan Waypoints" and click on the warehouse map, or choose a template above.</div>';
    } else {
      wpList.innerHTML = wps.map((wp, i) => `
        <div class="wp-row" data-wpi="${i}">
          <div class="wp-row-top">
            <span class="wp-badge mono">WP ${i + 1}</span>
            <div class="wp-row-actions">
              <label class="wp-cap-chk"><input type="checkbox" data-wpf="capture" ${wp.capture ? 'checked' : ''}>📷</label>
              <button class="icon-btn" data-wpmove="-1" title="Move up">&uarr;</button>
              <button class="icon-btn" data-wpmove="1" title="Move down">&darr;</button>
              <button class="icon-btn" data-wpdel="1" title="Delete">&times;</button>
            </div>
          </div>
          <div class="wp-inputs">
            <label>X <input type="number" data-wpf="x" value="${wp.x.toFixed(2)}" step="0.2" min="-0.4" max="11.4"></label>
            <label>Y <input type="number" data-wpf="y" value="${wp.y.toFixed(2)}" step="0.2" min="-2.8" max="2.8"></label>
            <label>Alt <input type="number" data-wpf="alt" value="${wp.alt.toFixed(1)}" step="0.1" min="0.7" max="3.5"></label>
            <label>m/s <input type="number" data-wpf="speed" value="${wp.speed.toFixed(1)}" step="0.1" min="0.4" max="2.0"></label>
          </div>
        </div>
      `).join('');

      wpList.querySelectorAll('.wp-row').forEach((row) => {
        const idx = parseInt(row.dataset.wpi, 10);
        row.querySelectorAll('input[data-wpf]').forEach((inp) => {
          inp.addEventListener('change', () => {
            const f = inp.dataset.wpf;
            if (f === 'capture') state.customWaypoints[idx].capture = inp.checked;
            else state.customWaypoints[idx][f] = parseFloat(inp.value) || 0;
            renderMissionPlannerUI();
            renderArena();
          });
        });
        row.querySelectorAll('[data-wpmove]').forEach((btn) => {
          btn.addEventListener('click', () => {
            const dir = parseInt(btn.dataset.wpmove, 10);
            const j = idx + dir;
            if (j < 0 || j >= state.customWaypoints.length) return;
            const tmp = state.customWaypoints[idx];
            state.customWaypoints[idx] = state.customWaypoints[j];
            state.customWaypoints[j] = tmp;
            renderMissionPlannerUI();
            renderArena();
          });
        });
        row.querySelector('[data-wpdel]')?.addEventListener('click', () => {
          state.customWaypoints.splice(idx, 1);
          renderMissionPlannerUI();
          renderArena();
        });
      });
    }

    const pList = $('missionPillarList');
    if (!pillars.length) {
      pList.innerHTML = '<div class="empty-hint">Click "+ Place Obstacle" to drop 0.6×0.6 m pillars in the aisle.</div>';
    } else {
      pList.innerHTML = pillars.map((p, i) => `
        <div class="pillar-row mono">
          <span>Pillar ${i + 1}: x=${p.x.toFixed(2)} m, y=${p.y.toFixed(2)} m</span>
          <button class="icon-btn" data-pdel="${i}" title="Remove obstacle">&times;</button>
        </div>
      `).join('');
      pList.querySelectorAll('[data-pdel]').forEach((btn) => {
        btn.addEventListener('click', () => {
          state.customPillars.splice(parseInt(btn.dataset.pdel, 10), 1);
          renderMissionPlannerUI();
          renderArena();
        });
      });
    }
  }

  function applyMissionTemplate(tpl) {
    if (tpl === 'current' && state.data?.warehouse?.waypoints) {
      state.customWaypoints = state.data.warehouse.waypoints.map((w) => ({
        x: w.x, y: w.y, alt: Math.max(0.8, -w.z), speed: 1.1, capture: !!w.capture,
      }));
      $('missionDuration').value = String(Math.round(state.data.meta.duration_s || 22));
    } else if (tpl === 'slalom') {
      state.customWaypoints = [
        { x: 2.5, y: -1.2, alt: 1.7, speed: 1.0, capture: true },
        { x: 5.5, y:  1.2, alt: 1.7, speed: 1.0, capture: true },
        { x: 8.5, y: -1.0, alt: 1.7, speed: 1.0, capture: true },
        { x: 9.8, y:  0.4, alt: 1.6, speed: 1.0, capture: true },
      ];
      state.customPillars = [{ x: 4.3, y: 0.0 }, { x: 7.0, y: 0.1 }];
      $('missionDuration').value = '30';
    } else if (tpl === 'perimeter') {
      state.customWaypoints = [
        { x: 2.0, y: -2.0, alt: 1.6, speed: 1.2, capture: true },
        { x: 9.0, y: -2.0, alt: 1.6, speed: 1.2, capture: true },
        { x: 9.0, y:  2.0, alt: 1.6, speed: 1.2, capture: true },
        { x: 2.0, y:  2.0, alt: 1.6, speed: 1.2, capture: true },
      ];
      state.customPillars = [];
      $('missionDuration').value = '36';
    } else if (tpl === 'highlow') {
      state.customWaypoints = [
        { x: 2.5, y: 0.0, alt: 1.4, speed: 1.0, capture: true },
        { x: 5.5, y: 0.5, alt: 2.2, speed: 1.0, capture: true },
        { x: 8.5, y: -0.6, alt: 1.5, speed: 1.0, capture: true },
      ];
      state.customPillars = [];
      $('missionDuration').value = '24';
    }
    renderMissionPlannerUI();
    renderArena();
  }

  function openDrawerTab(tabName) {
    document.querySelectorAll('.dtab').forEach((x) => x.classList.toggle('active', x.dataset.dtab === tabName));
    document.querySelectorAll('.drawer-pane').forEach((p) => p.classList.toggle('active', p.id === `dpane-${tabName}`));
  }

  function setMapTool(tool) {
    state.placingWp = (tool === 'wp');
    state.placingPillar = (tool === 'pillar');
    $('btnPlanWp').classList.toggle('active', state.placingWp);
    $('btnPlacePillar').classList.toggle('active', state.placingPillar);
    $('arenaCanvasWrap').classList.toggle('placing', state.placingWp || state.placingPillar);
    if (state.placingWp) {
      $('arenaHint').textContent = 'PLAN MODE: Click on the warehouse map to add waypoints · Drag any purple WP circle to move it · Click Fly Mission to run';
      openDrawerTab('mission');
    } else if (state.placingPillar) {
      $('arenaHint').textContent = 'OBSTACLE MODE: Click inside the aisle to drop a 0.6×0.6 m pillar · Click Fly Mission to run';
      openDrawerTab('mission');
    } else {
      $('arenaHint').textContent = 'Scroll to zoom · Drag to pan · Drag divider in split view · Click trajectory to jump time';
    }
  }

  function bindResizers() {
    const shell = document.querySelector('.app-shell');
    document.querySelectorAll('.v-resizer').forEach((handle) => {
      handle.addEventListener('mousedown', (e) => {
        e.preventDefault();
        const mode = handle.dataset.resize;
        handle.classList.add('active');
        const onMove = (ev) => {
          if (mode === 'arena-drawer') {
            const w = Math.max(250, Math.min(640, window.innerWidth - ev.clientX));
            shell.style.setProperty('--arena-drawer-w', `${w}px`);
          } else if (mode === 'arch-drawer') {
            const w = Math.max(250, Math.min(600, window.innerWidth - ev.clientX));
            shell.style.setProperty('--arch-drawer-w', `${w}px`);
          } else if (mode === 'plotter-browser') {
            const railW = document.querySelector('.side-rail').getBoundingClientRect().width;
            const w = Math.max(170, Math.min(420, ev.clientX - railW));
            shell.style.setProperty('--browser-w', `${w}px`);
          }
          renderActiveWorkspace();
        };
        const onUp = () => {
          handle.classList.remove('active');
          window.removeEventListener('mousemove', onMove);
          window.removeEventListener('mouseup', onUp);
          renderActiveWorkspace();
        };
        window.addEventListener('mousemove', onMove);
        window.addEventListener('mouseup', onUp);
      });
    });
  }

  function bindArenaInteractions() {
    const wrap = $('arenaCanvasWrap');
    const canvas = $('arenaCanvas');
    let panning = false, moved = false, draggingSplit = false, draggingWpIdx = -1;
    let sx = 0, sy = 0, spx = 0, spy = 0;

    canvas.addEventListener('wheel', (e) => {
      if (!state.data) return;
      e.preventDefault();
      const factor = e.deltaY < 0 ? 1.14 : 1 / 1.14;
      state.zoom = Math.max(0.5, Math.min(6.0, state.zoom * factor));
      renderArena();
    }, { passive: false });

    canvas.addEventListener('mousedown', (e) => {
      if (!state.data) return;
      const rect = canvas.getBoundingClientRect();
      const px = e.clientX - rect.left;
      const py = e.clientY - rect.top;
      const sub = getArenaSubRects(rect.width, rect.height);

      // 1. Check draggable split-view horizontal divider
      if (sub.xy && sub.xz && Math.abs(py - sub.xz.y) <= 7) {
        draggingSplit = true;
        return;
      }

      // 2. Check dragging an existing custom planned waypoint
      if (sub.xy && py <= sub.xy.h && state.customWaypoints.length > 0) {
        const tf = getXYTransform(sub.xy);
        for (let i = 0; i < state.customWaypoints.length; i++) {
          const [wx, wy] = tf.toPx(state.customWaypoints[i].x, state.customWaypoints[i].y);
          if (Math.hypot(px - wx, py - wy) <= 11) {
            draggingWpIdx = i;
            return;
          }
        }
      }

      // 3. Click to place waypoint in Plan Mode
      if (state.placingWp && sub.xy && py <= sub.xy.h) {
        const tf = getXYTransform(sub.xy);
        const [wx, wy] = tf.toWorld(px, py);
        if (state.customWaypoints.length < 16) {
          const alt = parseFloat($('missionDefaultAlt').value) || 1.6;
          state.customWaypoints.push({
            x: Math.max(-0.4, Math.min(11.4, wx)),
            y: Math.max(-2.8, Math.min(2.8, wy)),
            alt: Math.max(0.7, Math.min(3.5, alt)),
            speed: 1.1,
            capture: true,
          });
          // Auto-suggest duration so long missions complete cleanly
          const dist = calcPlannedDistance();
          const estS = Math.min(60, Math.max(16, Math.ceil(5 + dist / 0.7 + state.customWaypoints.length * 1.2)));
          $('missionDuration').value = String(estS);
          renderMissionPlannerUI();
          renderArena();
        }
        return;
      }

      // 4. Click to place custom obstacle pillar
      if (state.placingPillar && sub.xy && py <= sub.xy.h) {
        const tf = getXYTransform(sub.xy);
        const [wx, wy] = tf.toWorld(px, py);
        if (state.customPillars.length < 6) {
          state.customPillars.push({
            x: Math.max(0.6, Math.min(10.6, wx)),
            y: Math.max(-2.5, Math.min(2.5, wy)),
          });
          renderMissionPlannerUI();
          renderArena();
        }
        return;
      }

      // 5. Pan map
      panning = true;
      moved = false;
      sx = e.clientX; sy = e.clientY;
      spx = state.panX; spy = state.panY;
      wrap.classList.add('panning');
    });

    window.addEventListener('mousemove', (e) => {
      if (!state.data) return;
      const rect = canvas.getBoundingClientRect();
      const px = e.clientX - rect.left;
      const py = e.clientY - rect.top;
      const sub = getArenaSubRects(rect.width, rect.height);

      if (draggingSplit) {
        state.splitRatio = Math.max(0.24, Math.min(0.82, py / Math.max(100, rect.height)));
        renderArena();
        return;
      }

      if (draggingWpIdx >= 0 && sub.xy) {
        const [wx, wy] = getXYTransform(sub.xy).toWorld(px, py);
        state.customWaypoints[draggingWpIdx].x = Math.max(-0.4, Math.min(11.4, wx));
        state.customWaypoints[draggingWpIdx].y = Math.max(-2.8, Math.min(2.8, wy));
        renderMissionPlannerUI();
        renderArena();
        return;
      }

      if (panning) {
        const dx = e.clientX - sx, dy = e.clientY - sy;
        if (Math.hypot(dx, dy) > 4) moved = true;
        state.panX = spx + dx;
        state.panY = spy + dy;
        renderArena();
      } else if (px >= 0 && px <= rect.width && py >= 0 && py <= rect.height) {
        if (sub.xy && sub.xz && Math.abs(py - sub.xz.y) <= 6) {
          canvas.style.cursor = 'row-resize';
        } else {
          canvas.style.cursor = '';
        }
        if (sub.xy && py <= sub.xy.h) {
          const [wx, wy] = getXYTransform(sub.xy).toWorld(px, py);
          $('arenaHoverReadout').textContent = `Plan cursor: x = ${wx.toFixed(2)} m · y = ${wy.toFixed(2)} m`;
        }
      }
    });

    window.addEventListener('mouseup', (e) => {
      if (draggingSplit) { draggingSplit = false; return; }
      if (draggingWpIdx >= 0) { draggingWpIdx = -1; return; }
      if (!panning) return;
      panning = false;
      wrap.classList.remove('panning');
      if (!moved && state.data) {
        const rect = canvas.getBoundingClientRect();
        const px = e.clientX - rect.left;
        const py = e.clientY - rect.top;
        const sub = getArenaSubRects(rect.width, rect.height);
        if (sub.xy && py <= sub.xy.h) {
          const [wx, wy] = getXYTransform(sub.xy).toWorld(px, py);
          let bestIdx = -1, bestD = 0.65;
          state.data.frames.forEach((fr, i) => {
            const dist = Math.hypot(fr.gt[0] - wx, fr.gt[1] - wy);
            if (dist < bestD) { bestD = dist; bestIdx = i; }
          });
          if (bestIdx >= 0) setFrame(bestIdx);
        }
      }
    });
  }

  function bindGanttInteractions() {
    const c = $('ganttCanvas');
    let drag = false, x0 = 0;
    const msAt = (px) => {
      const r = c.getBoundingClientRect();
      const pw = Math.max(20, r.width - 150);
      const frac = Math.max(0, Math.min(1, (px - 134) / pw));
      return state.ganttT0 + frac * (state.ganttT1 - state.ganttT0);
    };
    c.addEventListener('mousedown', (e) => { drag = true; x0 = e.clientX - c.getBoundingClientRect().left; });
    window.addEventListener('mouseup', (e) => {
      if (!drag) return;
      drag = false;
      const x1 = e.clientX - c.getBoundingClientRect().left;
      if (Math.abs(x1 - x0) > 12) {
        const a = msAt(Math.min(x0, x1)), b = msAt(Math.max(x0, x1));
        if (b - a > 1.0) { state.ganttT0 = a; state.ganttT1 = b; renderGantt(); }
      }
    });
    c.addEventListener('dblclick', () => { state.ganttT0 = 0; state.ganttT1 = 100; renderGantt(); });
  }

  function init() {
    // Workspace rail
    document.querySelectorAll('.rail-item').forEach((b) =>
      b.addEventListener('click', () => switchWorkspace(b.dataset.workspace)));

    // Header actions
    $('scenarioSelect').addEventListener('change', () => {
      clearFaultLab();
      state.customWaypoints = [];
      state.customPillars = [];
      state.customDurationS = null;
      setMapTool(null);
      renderMissionPlannerUI();
      runSimulation(false);
    });
    $('compareSelect').addEventListener('change', () => loadCompareScenario($('compareSelect').value));
    $('btnRunSim').addEventListener('click', () => { setMapTool(null); runSimulation(true); });
    $('btnTogglePanel').addEventListener('click', () => {
      const shell = document.querySelector('.app-shell');
      const hidden = shell.classList.toggle('panel-hidden');
      $('btnTogglePanel').textContent = hidden ? 'Show Panel' : 'Hide Panel';
      requestAnimationFrame(() => renderActiveWorkspace());
    });
    $('btnTheme').addEventListener('click', () => {
      const next = document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark';
      document.documentElement.dataset.theme = next;
      $('btnTheme').textContent = next === 'dark' ? 'Light' : 'Dark';
      renderActiveWorkspace();
    });

    // Arena controls & Mission Planner
    document.querySelectorAll('[data-proj]').forEach((b) => b.addEventListener('click', () => {
      state.proj = b.dataset.proj;
      document.querySelectorAll('[data-proj]').forEach((x) => x.classList.toggle('active', x === b));
      renderArena();
    }));
    $('btnResetView').addEventListener('click', () => {
      state.zoom = 1; state.panX = 0; state.panY = 0; state.splitRatio = 0.63;
      renderArena();
    });
    $('btnPlanWp').addEventListener('click', () => setMapTool(state.placingWp ? null : 'wp'));
    $('btnPlacePillar').addEventListener('click', () => setMapTool(state.placingPillar ? null : 'pillar'));
    $('btnFlyMission').addEventListener('click', () => {
      setMapTool(null);
      state.frameIdx = 0;
      runSimulation(true).then(() => { state.playing = true; updatePlayBtn(); });
    });
    $('mapLayerChips').querySelectorAll('input[data-layer]').forEach((cb) => {
      cb.addEventListener('change', () => { state.layers[cb.dataset.layer] = cb.checked; renderArena(); });
    });

    // Mission drawer actions
    document.querySelectorAll('[data-tpl]').forEach((b) => b.addEventListener('click', () => applyMissionTemplate(b.dataset.tpl)));
    $('btnAddWpRow').addEventListener('click', () => {
      if (state.customWaypoints.length >= 16) return;
      const last = state.customWaypoints[state.customWaypoints.length - 1];
      state.customWaypoints.push({
        x: last ? Math.min(10.5, last.x + 2.0) : 2.5,
        y: last ? last.y : 0.0,
        alt: parseFloat($('missionDefaultAlt').value) || 1.6,
        speed: 1.1,
        capture: true,
      });
      renderMissionPlannerUI();
      renderArena();
    });
    $('btnClearWps').addEventListener('click', () => { state.customWaypoints = []; renderMissionPlannerUI(); renderArena(); });
    $('btnClearPillars').addEventListener('click', () => { state.customPillars = []; renderMissionPlannerUI(); renderArena(); });
    $('btnMissionFly').addEventListener('click', () => {
      setMapTool(null);
      state.frameIdx = 0;
      runSimulation(true).then(() => { state.playing = true; updatePlayBtn(); });
    });
    $('btnMissionReset').addEventListener('click', () => {
      state.customWaypoints = [];
      state.customPillars = [];
      state.customDurationS = null;
      setMapTool(null);
      renderMissionPlannerUI();
      runSimulation(true);
    });

    // Drawer sub-tabs
    document.querySelectorAll('.dtab').forEach((b) => b.addEventListener('click', () => openDrawerTab(b.dataset.dtab)));

    // Fault lab buttons
    $('btnLabApply').addEventListener('click', () => runSimulation(true));
    $('btnLabReset').addEventListener('click', () => { clearFaultLab(); runSimulation(false); });

    // Event filters
    $('eventFilterRow').querySelectorAll('.ef-btn').forEach((b) => b.addEventListener('click', () => {
      state.eventFilter = b.dataset.ef;
      $('eventFilterRow').querySelectorAll('.ef-btn').forEach((x) => x.classList.toggle('active', x === b));
      renderEventsList();
    }));

    // Plotter controls
    $('signalSearch').addEventListener('input', buildSignalTree);
    $('plotPresets').querySelectorAll('.preset-btn').forEach((b) => b.addEventListener('click', () => {
      $('plotPresets').querySelectorAll('.preset-btn').forEach((x) => x.classList.toggle('active', x === b));
      state.plots = JSON.parse(JSON.stringify(PLOT_PRESETS[b.dataset.preset]));
      state.activePlotIdx = 0;
      rebuildPlotCards();
      buildSignalTree();
      renderAllPlots();
    }));
    $('btnAddPlot').addEventListener('click', () => {
      if (state.plots.length >= 4) return;
      state.plots.push({ title: `Custom Plot ${state.plots.length + 1}`, signals: ['err.xy'] });
      state.activePlotIdx = state.plots.length - 1;
      rebuildPlotCards();
      buildSignalTree();
      renderAllPlots();
    });
    $('btnResetZoom').addEventListener('click', () => {
      state.zoomT0 = null; state.zoomT1 = null;
      $('dockZoom').textContent = 'Window: Full';
      renderAllPlots();
    });
    $('btnExportCsv').addEventListener('click', exportPlotCsv);

    // Timing controls
    $('btnGanttReset').addEventListener('click', () => { state.ganttT0 = 0; state.ganttT1 = 100; renderGantt(); });
    $('btnGantt20').addEventListener('click', () => { state.ganttT0 = 0; state.ganttT1 = 20; renderGantt(); });
    $('btnRunAll').addEventListener('click', runAllMatrix);

    // Transport dock
    $('btnPlay').addEventListener('click', () => {
      if (!state.data) return;
      if (state.frameIdx >= state.data.frames.length - 1) state.frameIdx = 0;
      state.playing = !state.playing;
      updatePlayBtn();
    });
    $('btnBack').addEventListener('click', () => { state.playing = false; updatePlayBtn(); setFrame(state.frameIdx - 1); });
    $('btnFwd').addEventListener('click', () => { state.playing = false; updatePlayBtn(); setFrame(state.frameIdx + 1); });
    $('btnRestart').addEventListener('click', () => { state.playing = false; updatePlayBtn(); setFrame(0); });
    $('speedSelect').addEventListener('change', () => { state.speed = parseFloat($('speedSelect').value) || 1; });
    $('scrubber').addEventListener('input', () => { state.playing = false; updatePlayBtn(); setFrame(parseInt($('scrubber').value, 10)); });

    // Keyboard shortcuts
    window.addEventListener('keydown', (e) => {
      if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
      if (e.code === 'Space') { e.preventDefault(); $('btnPlay').click(); }
      else if (e.code === 'ArrowLeft') { e.preventDefault(); $('btnBack').click(); }
      else if (e.code === 'ArrowRight') { e.preventDefault(); $('btnFwd').click(); }
    });

    window.addEventListener('resize', () => renderActiveWorkspace());

    bindResizers();
    bindArenaInteractions();
    bindGanttInteractions();
    renderMissionPlannerUI();
    requestAnimationFrame(rafLoop);
    runSimulation(false);
  }

  init();
})();

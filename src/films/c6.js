/* 第 6 章 · PX4 飞控软件 — film tour (engine: src/film.js; author manual: FILM_GUIDE.md; storyboard: storyboards/c6film.md).
   Content source: src/c6.js (readability-reviewed text, fact-checked numbers, demos, quiz, K.more), storyboards/c6.md, tests_basics/c56/numbers.js.

   Numbers (stock PX4 v1.18 defaults, recomputed in node, see storyboards/c6film.md):
   CTBR example T = 0.60, w_pitch = -0.50 rad/s; rate loop tau = MC_PITCHRATE_P (0.15) x (-0.50 - 0) = -0.075;
   allocation u = T -+ 0.7071 tau -> front 0.547, rear 0.653; (ours) omega = 150 + u x 882.2 -> 633 / 726 rad/s.
   Rates: rate loop up to 800 Hz (IMU_GYRO_RATEMAX), attitude 200 Hz (IMU_INTEG_RATE), position about 100 Hz (EKF2_PREDICT_US 10 ms, inferred).
   Failsafes: COM_OF_LOSS_T 1.0 s -> COM_OBL_RC_ACT 0 (position); COM_RC_LOSS_T 0.5 s -> NAV_RCL_ACT 2 (return);
   COM_DL_LOSS_T 10 s -> NAV_DLL_ACT 0; battery 15 / 7 / 5 % -> COM_LOW_BAT_ACT 0; COM_FAIL_ACT_T 5 s. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
  const img = (file, alt, credit, w) => `<figure class="svgfig narrow" style="margin:0"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto;background:#fff;border-radius:6px"><figcaption>${credit}</figcaption></figure>`;
  const wide = (svg, px) => svg.replace('<svg ', `<svg style="width:min(${px}px,calc(100vw - 48px))" `);
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const pill = (x, y, w, h, t, cls, tc) => `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="6" class="sv-box ${cls || ''}"/>` + S.text(x + w / 2, y + h / 2 + 4, t, tc || 'sv-s');

  /* ---------- numbers of the CTBR walkthrough ---------- */
  const THR = 0.60, P_RATE = 0.15, W_SP = -0.50, W_MEAS = 0, MIX = 0.7071;
  const TAU = P_RATE * (W_SP - W_MEAS);                         /* -0.075 */
  const U_FRONT = THR + MIX * TAU, U_REAR = THR - MIX * TAU;    /* 0.547 / 0.653 */
  const F1 = 52.41 / 4;                                          /* 13.10 N per rotor (chapter 3): only used to draw the arrows */
  const OM = u => 150 + u * 882.2;

  /* ---------- travelling dot (the message of the uORB / communication scenes) ---------- */
  function fly(root, sels, inst) {
    const svg = root.querySelector('.flm-plate svg'); if (!svg) return;
    svg.querySelectorAll('.dotm').forEach(e => e.remove());
    const paths = [].concat(sels).map(q => svg.querySelector(q)).filter(Boolean); if (!paths.length) return;
    const dot = document.createElementNS('http://www.w3.org/2000/svg', 'g'); dot.setAttribute('class', 'dotm');
    dot.innerHTML = '<circle r="11" class="sv-fill-warn" opacity=".25"/><circle r="6" class="sv-fill-warn"/>';
    svg.appendChild(dot);
    const lens = paths.map(p => p.getTotalLength()), tot = lens.reduce((a, b) => a + b, 0);
    const place = L => { let k = 0; while (k < paths.length - 1 && L > lens[k]) { L -= lens[k]; k++; } const p = paths[k].getPointAtLength(Math.min(L, lens[k])); dot.setAttribute('transform', `translate(${p.x} ${p.y})`); };
    if (inst || /[?&]rm\b/.test(location.search) || (window.matchMedia && matchMedia('(prefers-reduced-motion: reduce)').matches)) { place(tot); return; }
    const dur = Math.min(2.6, 0.5 + tot / 520) * 1000, t0 = performance.now();
    place(0);
    const step = now => { if (!svg.isConnected) return; const u = Math.min(1, (now - t0) / dur), e = u < 0.5 ? 2 * u * u : 1 - Math.pow(-2 * u + 2, 2) / 2; place(tot * e); if (u < 1) requestAnimationFrame(step); };
    requestAnimationFrame(step);
  }

  /* ---------- figure: the PX4 software stack on the board (540 wide) ---------- */
  const mod = (c, r, t, s) => g(r < 2 || (r === 2 && c === 0) ? 'mA' : 'mB', S.box(16 + c * 188, 66 + r * 44, 180, 38, t, s, ''));
  const figStack = wide(S.svg(540, 408,
    `<rect x="0" y="4" width="400" height="396" rx="12" class="sv-box" stroke-dasharray="6 5"/>` + S.text(14, 26, '飞控板（第 1 章）', 'sv-t', 'start') +
    g('hw-px4', `<rect x="8" y="36" width="384" height="260" rx="8" class="sv-box hl"/>` + S.text(20, 56, 'PX4：开源飞控软件，由许多“模块”组成', 'sv-s acc', 'start')) +
    mod(0, 0, 'sensors', '读传感器') + mod(1, 0, 'ekf2', '状态估计') + mod(0, 1, 'commander', '飞行模式、安全') + mod(1, 1, 'navigator', '自动航线') + mod(0, 2, 'logger', '记日志') +
    mod(1, 2, '控制器 ×3', '位置、姿态、角速度') + mod(0, 3, 'control_allocator', '电机分配') + mod(1, 3, 'mavlink', '和机外通信') + mod(0, 4, 'uxrce_dds_client', '和 ROS 2 通信') +
    g('hw-os', S.box(8, 304, 384, 40, '实时操作系统 NuttX', '让模块按时运行', '')) +
    g('hw-hw', S.box(8, 352, 384, 40, '硬件：处理器、IMU、气压计……', '', 'dim')) +
    g('hw-ext', S.box(440, 14, 100, 52, '外接传感器', 'GNSS、磁力计') + S.arrow(438, 40, 404, 40) +
      S.box(440, 90, 100, 52, '电调 → 电机', '第 1 章') + S.arrow(404, 116, 438, 116, { c: 'acc' }) +
      S.box(440, 166, 100, 52, '遥控器接收机', '人在地面打杆') + S.arrow(438, 192, 404, 192) +
      S.box(440, 242, 100, 52, '地面站', '地面电脑软件') + S.arrow(438, 268, 404, 268) +
      S.box(440, 318, 100, 52, '伴随计算机', '跑你的程序', 'px') + S.arrow(438, 344, 404, 344, { c: 'warn' })),
    'PX4 是软件，跑在飞控板上；外面连着传感器、电调、遥控器、地面站和伴随计算机'), 540);

  /* ---------- figure: modules talk through uORB topics (hops of a travelling dot) ---------- */
  const MODS = [['sensors', '读传感器', 'sensor_combined', 'IMU 读数：陀螺仪 + 加速度计'], ['ekf2', '状态估计（第 5 章）', 'vehicle_local_position', '估计的位置、速度 + vehicle_attitude'],
    ['mc_pos_control', '位置环 + 速度环', 'vehicle_attitude_setpoint', '想要的姿态 + 推力'], ['mc_att_control', '姿态环', 'vehicle_rates_setpoint', '想要的角速度 + 推力'],
    ['mc_rate_control', '角速度环', 'vehicle_torque_setpoint', '想要的力矩（+ vehicle_thrust_setpoint 推力）'], ['control_allocator', '电机分配（第 3 章）', 'actuator_motors', '4 个电机各 0–1 的指令']];
  const RY = i => 8 + i * 58, MX = 24, TX = 214, TW = 290, TC = TX + TW / 2;
  const hop = i => i < 5 ? `M${MX + 170} ${RY(i) + 22} L${TC} ${RY(i) + 22} L${TC} ${RY(i) + 51} L${MX + 85} ${RY(i) + 51} L${MX + 85} ${RY(i + 1)}` : `M${MX + 170} ${RY(5) + 22} L${TC} ${RY(5) + 22} L${TX + TW + 20} ${RY(5) + 22}`;
  const figUORB = wide(S.svg(560, 500,
    MODS.map((m, i) => g('r' + i, S.box(MX, RY(i), 170, 44, m[0], m[1], i >= 2 && i <= 4 ? 'hl' : '') + S.arrow(MX + 170, RY(i) + 22, TX - 2, RY(i) + 22, { c: 'soft' }) + S.box(TX, RY(i), TW, 44, m[2], m[3], 'px') +
      (i < 5 ? S.path([[TC, RY(i) + 44], [TC, RY(i) + 51], [MX + 85, RY(i) + 51], [MX + 85, RY(i + 1) - 1]], { c: 'soft' }) : '')) + `<path class="hop${i}" d="${hop(i)}" fill="none" stroke="none"/>`).join('') +
    g('r5', S.arrow(TX + TW, RY(5) + 22, TX + TW + 18, RY(5) + 22, { c: 'acc' }) + S.text(TX + TW + 22, RY(5) + 26, '电调', 'sv-s', 'start')) +
    `<line x1="8" y1="352" x2="552" y2="352" class="sv-l-grid" stroke-dasharray="4 4"/>` + S.text(24, 368, '下面两个模块决定“想要什么”和“哪几个环开着”', 'sv-s', 'start') +
    g('cmd', S.box(MX, 376, 170, 44, 'commander', '管模式、安全', '') + S.arrow(MX + 170, 398, TX - 2, 398, { c: 'soft' }) + S.box(TX, 376, TW, 44, 'vehicle_control_mode', '现在哪几个环开着', 'px')) +
    g('fmm', S.box(MX, 434, 170, 44, 'flight_mode_manager', '或外部电脑（offboard）', 'px') + S.arrow(MX + 170, 456, TX - 2, 456, { c: 'warn' }) + S.box(TX, 434, TW, 44, 'trajectory_setpoint', '目标位置 / 速度 / 加速度', 'px') +
      S.path([[TC, 478], [TC, 490], [8, 490], [8, RY(2) + 22], [MX - 1, RY(2) + 22]], { c: 'warn' })) +
    `<path class="hopT" d="M${MX + 170} 456 L${TC} 456 L${TC} 490 L8 490 L8 ${RY(2) + 22} L${MX} ${RY(2) + 22}" fill="none" stroke="none"/>`,
    '模块之间不直接调用，而是通过 uORB 话题（橙色）发布和订阅消息'), 560);

  /* ---------- figure: the loop chain, vertical (flight modes, rates, setpoint picker) ---------- */
  const BN = [['位置环', '位置 → 速度'], ['速度环', '速度 → 加速度'], ['换算', '加速度 → 姿态 + 推力'], ['姿态环', '姿态 → 角速度'], ['角速度环', '角速度 → 力矩'], ['电机分配', '力矩 + 推力 → 电机'], ['电调 → 电机', '第 1 章']];
  const KEYS = ['pos', 'vel', 'acc', 'att', 'ctbr', 'tt', 'act'];
  const BX = 150, BW = 230, BH = 36, BP = 50, BY = i => 8 + i * BP;
  const block = (i, cls, sub) => `<g class="b${i}" data-k="${KEYS[i]}" style="cursor:pointer">` + S.box(BX, BY(i), BW, BH, BN[i][0], sub == null ? BN[i][1] : sub, cls || '') + '</g>';
  const blockArrows = (c0, skip) => [0, 1, 2, 3, 4, 5].map(i => S.arrow(BX + BW / 2, BY(i) + BH, BX + BW / 2, BY(i + 1) - 1, { c: i >= (skip || 0) ? (c0 || 'soft') : 'soft', dash: i < (skip || 0) })).join('');
  const bracket = (i0, i1, t, cls, col) => { const y0 = BY(i0), y1 = BY(i1) + BH, x = BX + BW + 12; return `<path d="M${x} ${y0} h8 V${y1} h-8" class="sv-l-${col}" style="stroke-width:1.5"/>` + S.text(x + 14, (y0 + y1) / 2 + 4, t, cls, 'start'); };
  const chainBase = (skip) => BN.map((_, i) => block(i, skip == null ? '' : i < skip ? 'dim' : i < 6 ? 'hl' : '', skip != null && i < skip ? '跳过' : null)).join('') + blockArrows('acc', skip || 0);
  const figModes = wide(S.svg(540, 356, chainBase(null).replace(/ style="cursor:pointer"/g, '') + S.text(10, 24, '外', 'sv-s warn', 'start') + S.text(10, 44, '↓', 'sv-s warn', 'start') + S.text(10, BY(5) + 16, '↓', 'sv-s warn', 'start') + S.text(10, BY(5) + 36, '内', 'sv-s warn', 'start'),
    '多旋翼的控制环，从外到内：位置、速度、姿态、角速度'), 540);
  /* heartbeat LEDs (slowed down, so that they can be seen) */
  const led = (i, dur) => `<circle cx="${BX + BW - 12}" cy="${BY(i) + 10}" r="4.5" class="sv-fill-acc"><animate attributeName="opacity" values="1;.15;1" dur="${dur}s" repeatCount="indefinite"/></circle>`;
  const figLoops = wide(S.svg(540, 356,
    BN.map((_, i) => block(i, i === 6 ? 'dim' : 'hl').replace(' style="cursor:pointer"', '')).join('') + blockArrows('acc', 0) + led(0, 1.6) + led(1, 1.6) + led(3, 0.8) + led(4, 0.2) + led(5, 0.2) +
    g('hz0', bracket(0, 2, '约 100 次/秒', 'sv-n', 'warn')) + g('hz1', bracket(3, 3, '约 200 次/秒', 'sv-n', 'warn')) + g('hz2', bracket(4, 5, '可到 800 次/秒', 'sv-n', 'warn')),
    '位置环到角速度环：越往里算得越快（心跳圆点已放慢）'), 540);
  /* the setpoint-type picker */
  const BL_E = { pos: 0, vel: 1, acc: 2, att: 3, ctbr: 4, tt: 5, act: 6 };
  const TYPES = {
    pos: { name: '位置', ros: 'TrajectorySetpoint（position 字段）', mav: 'SET_POSITION_TARGET_LOCAL_NED', what: '目标位置 x, y, z（NED，米）和航向；速度、加速度可同时给，让 PX4 提前动起来（叫前馈）', est: '位置', px4: '全部：位置环到电机分配；还会帮你限速（MPC_XY_VEL_MAX 等）、限倾角（MPC_TILTMAX_AIR）', you: '给出合理的目标点（例如一条平滑的轨迹）' },
    vel: { name: '速度', ros: 'TrajectorySetpoint（velocity 字段）', mav: 'SET_POSITION_TARGET_LOCAL_NED', what: '目标速度（NED，m/s）', est: '速度', px4: '速度环及以内', you: '想去哪里：位置误差要你自己换算成速度' },
    acc: { name: '加速度', ros: 'TrajectorySetpoint（acceleration 字段）', mav: 'SET_POSITION_TARGET_LOCAL_NED', what: '目标加速度（NED，m/s²）', est: '姿态', px4: '把加速度换成倾角和推力（要用悬停推力），再跑姿态环、角速度环', you: '位置和速度的反馈' },
    att: { name: '姿态 + 推力', ros: 'VehicleAttitudeSetpoint', mav: 'SET_ATTITUDE_TARGET（四元数 + 推力）', what: '目标姿态四元数（FRD 到 NED，第 2 章）+ 0–1 的总推力', est: '姿态', px4: '姿态环、角速度环、电机分配', you: '算出要歪多少、总推力多大（包括悬停要多大推力）' },
    ctbr: { name: 'CTBR', ros: 'VehicleRatesSetpoint', mav: 'SET_ATTITUDE_TARGET（角速度 + 推力）', what: '三个机体角速度（FRD，rad/s）+ 0–1 的总推力', est: '角速度（陀螺仪）', px4: '只跑角速度环和电机分配', you: '位置、速度、姿态三层，以及悬停要多大推力' },
    tt: { name: '推力 + 力矩', ros: 'VehicleThrustSetpoint + VehicleTorqueSetpoint', mav: '官方 offboard 文档的 MAVLink 部分没有列出', what: '0–1 的总推力和三轴归一化力矩（FRD）', est: '不需要', px4: '只做电机分配', you: '连角速度环也要自己做；官方文档提醒：绕过所有内部控制环，务必小心' },
    act: { name: '直接给电机', ros: 'ActuatorMotors', mav: '官方 offboard 文档的 MAVLink 部分没有列出', what: '每个电机 0–1 的指令', est: '不需要', px4: '不做任何控制计算', you: '全部，包括混控（第 3 章）' },
  };
  function typeSvg(k) {
    const T = TYPES[k], e = BL_E[k];
    let b = chainBase(e);
    b += S.box(0, BY(e) - 4, 128, 44, '外部电脑发', T.name, 'px') + S.arrow(128, BY(e) + 18, BX - 2, BY(e) + 18, { c: 'warn', w: 2.5 });
    if (e > 0) b += bracket(0, e - 1, '要你自己算', 'sv-s warn', 'warn');
    if (e < 6) b += bracket(e, 5, e === 5 ? 'PX4 只做这一块' : 'PX4 还在跑', 'sv-s acc', 'acc');
    return wide(S.svg(540, 356, b, '指令类型：' + T.name), 440);
  }

  /* ---------- figure: the CTBR command walks into PX4 (steps 1-3; 540 wide) ---------- */
  const PN = ['位置环', '速度环', '姿态环', '角速度环', '电机分配'];
  const figWalk = wide(S.svg(540, 332,
    g('s1', S.box(0, 4, 540, 92, '', '', 'px') + S.text(270, 28, '伴随计算机算出一条指令', 'sv-t') + S.text(270, 52, '总推力 0.60（0 到 1 的比例）', 'sv-nw') + S.text(270, 72, '角速度：滚转 0，俯仰 −0.50 rad/s，偏航 0', 'sv-nw') + S.text(270, 90, 'FRD 机体系：俯仰为负 = 低头', 'sv-s')) +
    g('s2', S.box(0, 128, 262, 58, '/fmu/in/offboard_control_mode', 'body_rate = true', '') + S.box(278, 128, 262, 58, '/fmu/in/vehicle_rates_setpoint', 'roll 0, pitch −0.50, yaw 0', '') +
      S.arrow(130, 98, 130, 126, { c: 'warn' }) + S.arrow(408, 98, 408, 126, { c: 'warn' }) + S.text(270, 206, '↓ 进入 PX4（变成同名的 uORB 话题）', 'sv-s warn')) +
    S.text(8, 238, 'PX4 里的环', 'sv-s', 'start') +
    PN.map((n, i) => g('pw' + i, S.box(i * 112, 248, 92, 44, n, '', i < 3 ? 'hl' : 'hl')) + (i < 4 ? S.arrow(i * 112 + 92, 270, i * 112 + 110, 270, { c: 'soft' }) : '')).join('') +
    g('s3', S.text(150, 316, '外部电脑已替这三层算好，关掉', 'sv-s warn') + S.text(448, 316, 'PX4 只跑这两块', 'sv-s acc')),
    'CTBR 指令进入 PX4：消息、环的开关'), 540);
  /* the timeline of the "next tick" scene */
  const figTick = wide(S.svg(540, 190,
    `<line x1="14" y1="100" x2="530" y2="100" class="sv-l-ink" style="stroke-width:1.2" marker-end="url(#AH-ink)"/>` +
    Array.from({ length: 33 }, (_, i) => `<line x1="${24 + i * 15.5}" y1="94" x2="${24 + i * 15.5}" y2="106" class="sv-l-acc" style="stroke-width:1.2"/>`).join('') +
    [0, 1, 2, 3, 4].map(i => `<circle cx="${24 + i * 124}" cy="66" r="6" class="sv-fill-warn"/>`).join('') +
    S.text(14, 36, '橙点：伴随计算机发来新指令（例如每 8 ms 一次）', 'sv-s warn', 'start') + S.text(14, 134, '蓝绿竖线：角速度环每次都用新的陀螺仪读数重算', 'sv-s acc', 'start') + S.text(14, 152, '（Pixhawk 上可到 800 次/秒）', 'sv-s acc', 'start') +
    S.text(14, 178, '两条指令之间，PX4 一直用最后收到的那条', 'sv-s', 'start'), '时间线：稀疏的指令和密集的角速度环'), 540);

  /* ---------- figure: two routes between the companion computer and PX4 (vertical) ---------- */
  const figComms = wide(S.svg(540, 404,
    `<rect x="0" y="4" width="540" height="152" rx="12" class="sv-box px"/>` + S.text(14, 28, '伴随计算机（Linux 小电脑）', 'sv-t', 'start') +
    g('cA', S.box(14, 44, 250, 54, 'ROS 2 节点', '发布 /fmu/in/vehicle_rates_setpoint') + S.box(14, 108, 250, 38, 'uXRCE-DDS agent（代理）', '')) +
    g('cB', S.box(276, 44, 250, 102, 'MAVSDK / MAVROS 程序', 'MAVLink 消息 SET_ATTITUDE_TARGET')) +
    g('rA', S.arrow(139, 148, 139, 274, { c: 'warn' }) + S.text(150, 196, '路线 A：uXRCE-DDS', 'sv-s warn', 'start')) +
    g('rB', S.arrow(401, 148, 401, 274, { c: 'b' }) + S.text(412, 196, '路线 B：MAVLink', 'sv-s b', 'start')) +
    S.text(270, 232, '串口、网线或 Wi-Fi', 'sv-s') +
    `<rect x="0" y="244" width="540" height="152" rx="12" class="sv-box hl"/>` + S.text(14, 266, '飞控板上的 PX4', 'sv-t', 'start') +
    g('pA', S.box(14, 278, 250, 38, 'uxrce_dds_client 模块', '')) + g('pB', S.box(276, 278, 250, 38, 'mavlink 模块', '')) +
    S.arrow(139, 316, 139, 340, { c: 'warn' }) + S.arrow(401, 316, 401, 340, { c: 'b' }) + g('uorb', S.box(14, 342, 512, 42, 'uORB 话题', '两条路最后都变成 PX4 里的话题', 'px')) +
    `<path class="dA" d="M139 70 L139 126 L139 296 L139 342" fill="none" stroke="none"/><path class="dB" d="M401 94 L401 296 L401 342" fill="none" stroke="none"/>`,
    '伴随计算机和 PX4 之间有两条路：uXRCE-DDS（ROS 2 用）和 MAVLink'), 540);

  /* ---------------- demos ---------------- */
  /* demo 1: pick a setpoint type, see which blocks stay in PX4 (buttons or click a block of the figure) */
  function pick(box, api) {
    const d = K.demo(box, '动手', '选一种指令，看 PX4 还剩哪几环', '');
    const ctl = K.box(d, 'controls');
    const seen = new Set();
    const typ = K.seg(ctl, { label: '外部电脑发的指令类型', options: [['pos', '位置'], ['vel', '速度'], ['acc', '加速度'], ['att', '姿态 + 推力'], ['ctbr', 'CTBR'], ['tt', '推力 + 力矩'], ['act', '直接给电机']], value: 'ctbr', on: () => paint() });
    const fig = K.box(d, 'cvs');
    const info = K.box(d, 'tblwrap');
    fig.addEventListener('click', e => { const b = e.target.closest('[data-k]'); if (b) typ.set(b.dataset.k); });
    K.box(d, 'assume', '<b>简化：</b>这不是飞行仿真，只是示意 PX4 的逻辑。哪些环开着、要哪种估计、对应哪个消息，按 PX4 官方 offboard 文档的表和 v1.18 源码。');
    function paint() {
      const T = TYPES[typ.v];
      fig.innerHTML = K.fig(typeSvg(typ.v), '');
      info.innerHTML = `<table class="tbl"><tr><th style="width:9em">你发什么</th><td>${T.what}</td></tr><tr><th>PX4 还替你做</th><td>${T.px4}</td></tr><tr><th>你得自己负责</th><td>${T.you}</td></tr></table>` +
        K.more('展开：消息名、需要的估计', `<table class="tbl"><tr><th style="width:9em">ROS 2 消息</th><td>${T.ros}，配合 offboard_control_mode 里对应的开关（至少每秒 2 次）</td></tr><tr><th>MAVLink 消息</th><td>${T.mav}</td></tr><tr><th>PX4 需要的估计</th><td>${T.est}</td></tr></table>`);
      seen.add(typ.v);
      if (seen.size >= KEYS.length) api.done('从“位置”一路试到“直接给电机”：你自己要算的层越来越多，PX4 还在跑的越来越少。');
    }
    paint();
  }

  /* demo 2: stream the setpoint, stop it, watch the offboard-loss failsafe */
  function stream(box, api) {
    const d2 = K.demo(box, '动手', '指令断了，PX4 怎么办', '');
    const ctl2 = K.box(d2, 'controls');
    const RATES = [0.5, 2, 5, 10, 50, 125, 250];
    const sR = K.slider(ctl2, { id: 'c6-r', label: '发送频率', min: 0, max: RATES.length - 1, step: 1, value: 5, fmt: v => RATES[v] + ' Hz' });
    const br = K.box(ctl2, 'btnrow');
    let sending = true, mode = 'off', t = 0, lastPkt = 0, nextPkt = 0, pkts = [], lostSeen = false;
    const bStop = K.btn(br, '停止发送', () => { sending = !sending; bStop.textContent = sending ? '停止发送' : '恢复发送'; if (sending) nextPkt = t; }, 'primary');
    K.btn(br, '重新切回 Offboard', () => { if (t - lastPkt < 1.0) { mode = 'off'; if (lostSeen) api.done('完整走了一遍：断了超过 1 秒 → 失效保护 → 恢复发送 → 重新切回 Offboard。'); } });
    const cv = K.canvas(d2, 0.2, 130);
    if (K.glow) K.glow(cv);
    const tl = K.telemetry(d2, [{ key: 'gap', label: '距上一条指令', unit: 'ms', fmt: v => v.toFixed(0), warn: v => v > 1000 ? 'bad' : v > 500 ? 'warn' : '' },
      { key: 'mode', label: 'PX4 当前模式' }, { key: 'tgt', label: 'PX4 正在用的目标' }]);
    K.box(d2, 'legend', '橙色竖线 = 伴随计算机发出的一条指令，横轴是最近 4 秒（右端是现在）。灰色底 = 距上一条指令已经过了多久，超过 1 秒会变红。');
    K.box(d2, 'assume', '<b>简化：</b>只示意逻辑。失效保护只演示“offboard 丢失”这一种，用 v1.18 出厂值 COM_OF_LOSS_T = 1.0 s、COM_OBL_RC_ACT = 0（位置模式）；真机上还和是否接遥控器、有没有可靠的位置估计有关。指令恢复以后，PX4 不会自己切回 offboard，要重新切模式（按“重新切回 Offboard”）。');
    api.loop(dt => {
      t += dt;
      const rate = RATES[sR.v];
      if (sending && t >= nextPkt) { pkts.push(t); lastPkt = t; nextPkt = t + 1 / rate; }
      if (nextPkt - t > 1 / rate) nextPkt = t + 1 / rate;
      pkts = pkts.filter(p => p > t - 4);
      const gap = t - lastPkt;
      if (mode === 'off' && gap > 1.0) { mode = 'lost'; lostSeen = true; }
      if (!cv.wrap.offsetParent) return;
      const c = K.col(), a = cv.fit(), ctx = a.ctx, W = a.w, H = a.h, X = s => 10 + (s - (t - 4)) / 4 * (W - 20);
      ctx.strokeStyle = c.line; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(10, H - 34); ctx.lineTo(W - 10, H - 34); ctx.stroke();
      for (let s = Math.ceil(t - 4); s <= t; s++) K.text(ctx, (s - t).toFixed(0) + ' s', X(s), H - 16, c.soft, '11px ui-monospace, monospace', 'center');
      if (rate >= 50 && sending) { ctx.fillStyle = c.warn; ctx.globalAlpha = 0.35; const p0 = Math.max(t - 4, pkts.length ? pkts[0] : t); ctx.fillRect(X(p0), H - 74, X(lastPkt) - X(p0), 36); ctx.globalAlpha = 1; }
      ctx.strokeStyle = c.warn; ctx.lineWidth = 1.5; pkts.forEach(p => { ctx.beginPath(); ctx.moveTo(X(p), H - 74); ctx.lineTo(X(p), H - 38); ctx.stroke(); });
      if (gap > 0.05) { ctx.fillStyle = gap > 1 ? c.bad : c.soft; ctx.globalAlpha = 0.18; ctx.fillRect(X(lastPkt), H - 80, X(t) - X(lastPkt), 46); ctx.globalAlpha = 1; }
      const l1 = Math.max(lastPkt + 1, t - 4); if (gap > 1) { ctx.strokeStyle = c.bad; ctx.setLineDash([4, 4]); ctx.beginPath(); ctx.moveTo(X(l1), H - 96); ctx.lineTo(X(l1), H - 34); ctx.stroke(); ctx.setLineDash([]); K.text(ctx, '超过 1 s', X(l1) + 4, H - 86, c.bad, '12px "Noto Sans SC", sans-serif', 'left'); }
      K.text(ctx, '最近 4 秒发出的指令（右端是现在）', 10, 16, c.soft, '12px "Noto Sans SC", sans-serif', 'left');
      const modeTxt = mode === 'lost' ? '位置模式' : 'Offboard', tgtTxt = mode === 'lost' ? '原地悬停' : gap > 0.05 ? '最后收到的' : '刚收到的';
      tl.set({ gap: gap * 1000, mode: modeTxt, tgt: tgtTxt });
    });
  }

  /* ---------------- the film ---------------- */
  const SUB_OURS = K.ours('', '');
  K.film({
    id: 'c6', num: 6, part: 1, title: 'PX4 飞控软件', sub: '模块、消息、飞行模式、offboard 指令和失效保护', minutes: 18,
    model: 'x500',
    phys: { m: 2.74, twr: 1.95 }, kf: 0.028,
    next: { id: 'c7', num: 7, title: '反馈控制与 PID' },
    state: {},
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, side: { caz: PI / 2, cel: 0.16, cdist: 1.7, cty: 0 },
      wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: { arrows: [], lines: [], arcs: [], labels: [] },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', kick: '第 6 章', say: 'PX4 到底是什么？', toc: 'PX4 到底是什么？', model: K.ours('', 'x500'),
        sub: '这一章回答三个问题：① PX4 和飞控板是什么关系？模块之间怎么传消息？② 外部电脑发位置、速度、姿态或 CTBR 时，PX4 还管哪几环？③ 伴随计算机怎么和 PX4 说话？指令断了会怎样？',
        note: '先修：<a href="#c0">第 0 章</a> 全貌 · <a href="#c1">第 1 章</a> 飞控板 · <a href="#c2">第 2 章</a> NED / FRD · <a href="#c3">第 3 章</a> 混控 · <a href="#c5">第 5 章</a> EKF2。点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。',
        st: { cam: 'hero', spin: 1, rot: 0.3, flow: 0.3 },
        beats: [{ at: 0.2, set: { caz: PI + 1.2, cel: 0.24, cdist: 1.8 }, dur: 7, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause；NXP HoverGames 机架，桨按 10 英寸缩放）。${K.ours('', '')}</p>` }] },

      /* ---------- PX4 是软件，板子是硬件 ---------- */
      { sec: 'PX4 是软件，板子是硬件', id: 'rw', rw: { from: '飞控板就是 PX4？', to: 'PX4 是跑在飞控板上的软件；板子只是硬件。' }, toc: '飞控板 ≠ PX4：软件和硬件',
        sub: '飞控板（第 1 章）是一块电路板，PX4 是装在它里面运行的程序。就像手机和手机里的 App：换一个 App，手机还是那部手机。',
        st: { cam: 'hero', cdist: 2.3, cty: 0.1, spin: 1, rot: 0.3 },
        beats: [{ at: 0.9, strike: 1 }, { at: 1.6, type: 1 }] },
      { kick: '硬件', say: '这一块板子，是硬件。', toc: '硬件：Pixhawk 6C',
        fig: img('pixhawk6c.png', 'Pixhawk 6C 飞控板', '图：PX4 User Guide，CC BY 4.0', 200).replace('width:100%;max-width:200px;height:auto', 'height:min(340px,calc(100vh - 500px));width:auto;max-width:100%'), figCap: '一块 Pixhawk 6C 飞控板（Pixhawk 是一类开放标准的飞控板，PX4 可以在它上面运行）。',
        sub: '板子上有处理器、IMU（惯性测量单元：陀螺仪 + 加速度计）、气压计，还有一排接口，用来接外面的东西。这些都是看得见摸得着的元件。下一幕看看：板子里面跑着什么。' },
      { id: 'hwsw', kick: '软件', say: '板子上跑 NuttX，NuttX 上跑 PX4 的模块。', small: 1, toc: '软件：NuttX + PX4 的许多模块',
        fig: figStack, figCap: '从下往上：硬件、操作系统 NuttX、PX4 的模块。右边是板子外面连着的东西。橙色框 = 伴随计算机。',
        cap: '板子里一层一层叠着。<b>点一下</b>，从最下面开始。',
        beats: [
          { click: true, on: ['.hw-hw'], cap: '<b>硬件</b>：处理器、IMU、气压计这些元件（第 1 章讲过）。' },
          { click: true, on: ['.hw-os'], cap: '<b>实时操作系统 NuttX</b>：一个很小的操作系统，保证每个任务按时运行。' },
          { click: true, on: ['.hw-px4', '.mA', '.mB'], cap: '<b>PX4</b>：开源（BSD 3-Clause 许可）的飞控软件，由许多<b>模块</b>组成，每个模块是一个只管一件事的小程序。' },
          { click: true, on: ['.hw-px4', '.mA'], cap: 'sensors 读传感器；ekf2 状态估计（第 5 章）；commander 管飞行模式和安全；navigator 管自动航线；logger 记日志。' },
          { click: true, on: ['.hw-px4', '.mB'], cap: '“控制器 ×3”是位置、姿态、角速度三个<b>控制环</b>（第 0 章讲过：环就是“量 → 算 → 改”反复跑的循环）；control_allocator 是电机分配（第 3 章的混控）；mavlink 和 uxrce_dds_client 负责和机外的电脑说话（本章后面讲）。' },
          { click: true, on: ['.hw-ext'], cap: '板子外面连着：传感器、电调、<b>遥控器</b>接收机、<b>地面站</b>（地面电脑上的软件，常用 QGroundControl，用来看状态、改参数）、<b>伴随计算机</b>（第 1 章：机上另一台小电脑，跑你自己的程序）。' }],
        more: [{ t: 'NuttX、SITL、QGroundControl', html: '<p>PX4 以 BSD 3-Clause 许可开源。NuttX 是一个实时操作系统，保证每个任务按时运行。PX4 也能跑在 Linux 上，仿真时就跑在普通电脑上（SITL：软件在环仿真）。地面站软件 <b>QGroundControl</b> 用来看状态、改参数、规划航线。</p>' }] },

      /* ---------- 模块之间贴公告 ---------- */
      { sec: '模块之间贴公告', kick: 'uORB', say: '模块不直接打电话，而是往公告栏上贴消息。', toc: '公告栏：发布与订阅',
        sub: '像宿舍楼的公告栏：写通知的人贴上去，谁需要谁来看最新一张。PX4 里这块公告栏叫 <b>uORB</b>。一个模块把算出的结果<b>发布</b>到一个有名字的<b>话题</b>上；需要它的模块<b>订阅</b>这个话题，随时拿最新一条。',
        st: { cam: 'hero', cdist: 2.2, spin: 1, rot: 0.3 } },
      { id: 'uorb', kick: '一条消息的旅程', say: '跟着一条消息，从传感器走到电调。', small: 1, toc: '消息从传感器走到电调',
        fig: figUORB, figCap: '左列：模块。橙色框：话题（发布出来的消息）。话题名里的 setpoint = “目标值”（想要的值）。橙色圆点 = 正在传的那条消息。',
        cap: '<b>点一下</b>，一个模块发布一条消息，下一个模块订阅它。',
        beats: [
          { click: true, on: ['.r0'], fn: c => fly(c.root, '.hop0'), cap: '<b>sensors</b> 把 IMU 读数（陀螺仪 + 加速度计）发布到话题 sensor_combined。' },
          { click: true, on: ['.r1'], fn: c => fly(c.root, '.hop1'), cap: '<b>ekf2</b> 订阅它，算出估计的位置、速度和姿态（第 5 章），发布到 vehicle_local_position 和 vehicle_attitude。' },
          { click: true, on: ['.r2'], fn: c => fly(c.root, '.hop2'), cap: '<b>位置环</b>（里面含速度环）订阅估计值，发布“想要的姿态 + 推力”：vehicle_attitude_setpoint。' },
          { click: true, on: ['.r3'], fn: c => fly(c.root, '.hop3'), cap: '<b>姿态环</b>发布“想要的角速度 + 推力”：vehicle_rates_setpoint。' },
          { click: true, on: ['.r4'], fn: c => fly(c.root, '.hop4'), cap: '<b>角速度环</b>发布“想要的力矩 + 推力”：vehicle_torque_setpoint 和 vehicle_thrust_setpoint。' },
          { click: true, on: ['.r5'], fn: c => fly(c.root, '.hop5'), cap: '<b>电机分配</b>发布 4 个电机指令 actuator_motors（每个 0–1），电调（第 1 章）照着转。' },
          { click: true, on: ['.fmm'], fn: c => fly(c.root, '.hopT'), cap: '位置环要的“目标”从哪来？PX4 自己的模式（flight_mode_manager），或机外的电脑（offboard）：它们发布 trajectory_setpoint。' },
          { click: true, on: ['.cmd', '.r2', '.r3', '.r4'], cap: '还有一个模块 <b>commander</b>，发布 vehicle_control_mode：“现在哪几个环开着”。它像总开关：飞行模式一变，环就跟着开关。' },
          { click: true, on: null, fn: c => fly(c.root, ['.hop0', '.hop1', '.hop2', '.hop3', '.hop4', '.hop5']), cap: '把整条链连起来：IMU → 估计 → 位置环 → 姿态环 → 角速度环 → 电机分配 → 电调。<b>每一环都在不停地重复这一圈。</b>' }],
        more: [{ t: 'uORB 的细节；PX4 官方的架构全景图', html: `<p><b>uORB</b> 是 PX4 内部的异步“发布 / 订阅”消息机制：一个模块把结果<b>发布</b>到一个有名字的话题上，其他模块<b>订阅</b>它，默认拿到最新一条。<b>commander</b> 发布 vehicle_control_mode，决定哪几个环开着；目标（trajectory_setpoint）来自 flight_mode_manager（PX4 自己的模式）或外部电脑（offboard）。话题名核对自 PX4 v1.18 各模块源码。</p><ul>
<li>在 PX4 的命令行（地面站里的 MAVLink Console）输入 <code>listener vehicle_attitude</code> 可以打印一个话题的最新内容；<code>uorb top</code> 列出所有话题和它们每秒发布几次。</li>
<li>logger 模块把话题写成 <b>ULog</b> 日志文件，飞完可以用 Flight Review 网站或 PlotJuggler 画曲线。</li>
<li>每个话题的格式定义在 PX4 源码的 <code>msg/</code> 目录里（.msg 文件），ROS 2 那边用的 px4_msgs 就是同一套定义。</li></ul>` + img('px4_architecture.svg', 'PX4 架构全景图', 'PX4 官方的架构全景图（中间的 Message Bus 就是 uORB）。Image: PX4 User Guide, CC BY 4.0', 640) }] },

      /* ---------- 飞行模式 ---------- */
      { sec: '飞行模式：谁给目标', id: 'modes', kick: '飞行模式', say: '飞行模式：谁给目标，给到哪一环。', small: 1, toc: '飞行模式：摇杆喂给哪一环',
        fig: figModes, figCap: '多旋翼的控制环，从上（外）到下（内）：位置 → 速度 → 姿态 → 角速度 → 电机。亮着 = 这一环和它里面的环还在 PX4 里跑；灰掉 = 这个模式下不用。框住的是摇杆（或程序）给目标的那一环。',
        sub: '<b>飞行模式</b>决定“谁给目标、目标给到哪一环”。人用遥控器上的<b>摇杆</b>飞时，摇杆推多少，就被当成某一环的目标；<b>松杆</b>就是放开摇杆。',
        cap: '<b>点一下</b>，从左到右：人管得越来越少，PX4 管得越来越多。',
        beats: [
          { click: true, on: ['.b4', '.b5', '.b6'], focus: { t: '.b4', label: '摇杆给这里' }, cap: '<b>Acro（特技）</b>：摇杆直接给<b>角速度</b>。松杆，飞机停止转动，但不回平。' },
          { click: true, on: ['.b3', '.b4', '.b5', '.b6'], focus: { t: '.b3', label: '摇杆给这里' }, cap: '<b>Stabilized（自稳）</b>：摇杆给<b>倾角</b>，油门直接给推力。松杆，飞机回平。' },
          { click: true, on: ['.b3', '.b4', '.b5', '.b6'], focus: { t: '.b3', label: '摇杆给这里' }, cap: '<b>Altitude（定高）</b>：摇杆给倾角，油门给<b>爬升速度</b>。松杆，高度不变，但会随风漂。' },
          { click: true, on: ['.b1', '.b2', '.b3', '.b4', '.b5', '.b6'], focus: { t: '.b1', label: '摇杆给这里' }, cap: '<b>Position（定点）</b>：摇杆给<b>水平速度</b>和爬升速度。松杆，原地悬停。' },
          { click: true, on: ['.b0', '.b1', '.b2', '.b3', '.b4', '.b5', '.b6'], focus: { t: '.b0', label: 'PX4 自己给目标' }, cap: '<b>自动模式</b>（起飞、降落、悬停 Hold、返航 Return、按航线飞 Mission）：PX4 自己给<b>目标位置</b>，人不用动杆。' },
          { click: true, on: ['.b0', '.b1', '.b2', '.b3', '.b4', '.b5', '.b6'], focus: { t: '.b0', label: '可以从任意一层接手' }, cap: '<b>Offboard（机外控制）</b>：机外的电脑（伴随计算机）给目标，可以从任意一层接手。本章后面两个实验就是它。' }],
        more: [{ t: '模式细节', html: '<p>Acro：摇杆给角速度，松杆停转但不回平。Stabilized：摇杆给倾角，油门直接给推力，松杆回平。Altitude：油门给爬升速度，松杆定高但会随风漂。Position：摇杆给水平速度，松杆原地悬停。自动模式包括起飞、降落、悬停（Hold）、返航（Return）、按航线飞（Mission）。需要位置的模式（Position、Hold、Return、Mission、位置类的 Offboard），在第 5 章的估计器没给出可靠位置时进不去。描述核对自 PX4 官方文档的多旋翼飞行模式页。</p>' }] },

      /* ---------- 越往里的环越快 ---------- */
      { sec: '越往里的环越快', id: 'loops', kick: '各环的频率', say: '越往里的环，算得越快。', toc: '越往里的环算得越快',
        fig: figLoops, figCap: '每个方块的右上角有一个闪烁的圆点，是这一环的“心跳”（已放慢，只看快慢）。右边是每秒算几次。',
        sub: 'Hz（赫兹）= 每秒几次。为什么里面要快：越往里管的量变得越快（机身的转动几十毫秒就变了，位置要慢得多），所以要更频繁地去量、去纠正。这种一环套一环的结构叫<b>级联</b>，每一环怎么算第二部分细讲。',
        cap: '外面的环算出“想要什么”，交给里面一环去追。<b>点一下</b>，一环一环看。',
        beats: [
          { click: true, on: ['.b0', '.b1', '.b2', '.hz0'], cap: '<b>位置环、速度环</b>：约 <b>100 次/秒</b>，跟着 EKF2（第 5 章的状态估计器）的输出。' },
          { click: true, on: ['.b3', '.hz1'], cap: '<b>姿态环</b>：约 <b>200 次/秒</b>。' },
          { click: true, on: ['.b4', '.b5', '.hz2'], cap: '<b>角速度环 + 电机分配</b>：Pixhawk 上可到 <b>800 次/秒</b>。' },
          { click: true, on: null, cap: '800 : 200 : 100。越往里越快，每一环都比外面一环快好几倍。' }],
        more: [{ t: '这些频率由什么决定；PX4 官方的级联图', html: `<ul>
<li><b>角速度环 + 电机分配</b>：每来一个滤波后的陀螺仪读数算一次，上限是 IMU_GYRO_RATEMAX；通用出厂值 400 Hz，多旋翼默认启动脚本提到 800 Hz。</li>
<li><b>姿态环</b>：每来一个姿态估计算一次，频率由 IMU_INTEG_RATE 决定，出厂 200 Hz。</li>
<li><b>位置 + 速度环</b>：每来一个 EKF2 的位置估计算一次；EKF2_PREDICT_US 出厂 10 ms，所以约 100 Hz（按参数推算）。</li>
<li>实际频率还取决于飞控板的算力和其他参数。核对自 PX4 官方参数表和 v1.18 源码。</li></ul>` + img('px4_mc_control_arch.jpg', 'PX4 多旋翼级联控制结构图', 'PX4 官方的多旋翼控制结构图。Image: PX4 User Guide, CC BY 4.0', 640) }] },

      /* ---------- 一条 CTBR 指令怎么走 ---------- */
      { sec: '一条 CTBR 指令怎么走', id: 'walk', kick: '把一条真实的指令放进 PX4', say: '跟着一条 CTBR 指令走进 PX4。', toc: '一条 CTBR 指令走进 PX4',
        fig: figWalk, figCap: '上：伴随计算机。中：它发出的两条消息（橙色）。下：PX4 里的环，亮 = 开着，灰 = 被关掉。',
        sub: '<b>offboard</b> 模式：让机外的电脑给 PX4 发目标。本课程的外部控制器发的是 <b>CTBR</b> 指令（Collective Thrust and Body Rates 的缩写）：一个总推力 + 三个机体角速度（绕机身滚转、俯仰、偏航轴每秒转多少，单位 rad/s，弧度每秒；1 rad/s ≈ 57°/s）。',
        cap: '<b>点一下</b>，跟着这条指令走。',
        beats: [
          { click: true, on: ['.s1'], cap: '外部控制器决定：<b>总推力 0.60</b>（用 0–1 的比例表示），<b>以 0.50 rad/s 低头</b>。PX4 用 <b>FRD</b> 机体系（第 2 章：x 向前、y 向右、z 向下），俯仰角速度为正是抬头，所以低头写成 −0.50。' },
          { click: true, on: ['.s2'], cap: '同时发两条消息（ROS 2 经 uXRCE-DDS 进入 PX4，路线见本章后面）：<b>offboard_control_mode</b> 说“我要接管到哪一层”（这里 body_rate = true），<b>vehicle_rates_setpoint</b> 是具体数值。推力写成 thrust_body 的 z 分量 −0.60，因为 FRD 里“向上”是 −z。offboard_control_mode 必须一直发，官方文档要求至少每秒 2 次。' },
          { click: true, on: ['.pw3', '.pw4', '.s3'], cap: '<b>commander 模块</b>看到 body_rate = true，就把 vehicle_control_mode（“现在哪几个环开着”）改成：位置环、速度环、姿态环<b>关掉</b>，只留角速度环和电机分配。关掉的三层，由外部控制器负责。' }],
        more: [{ t: '为什么推力是 0.60', html: '<p>推力用 0–1 的比例表示。PX4 的 X500 仿真机型把悬停推力参数 MPC_THR_HOVER 设为 0.6。第 3 章的示例飞机悬停约需最大推力的 51%，两者是不同的设定，这里只是举个数。</p>' }] },
      { id: 'rate', kick: '角速度环', type: 'formula', say: '力矩 = 增益 ×（想要的角速度 − 测到的角速度）。', toc: '式子：角速度环算力矩',
        tex: ['\\cb{\\tau} = K_P\\,(\\cwarn{\\omega_{\\text{sp}}} - \\cacc{\\omega})', '\\cb{\\tau} = 0.15 \\times (-0.50 - 0) = -0.075'],
        sym: [['\\tau', '俯仰力矩（0–1 的比例，叫归一化，第 3 章讲过；不是 N·m；τ 读“套”）'], ['K_P', '增益 = 0.15（MC_PITCHRATE_P 的出厂值）。增益：误差要乘的系数，越大纠得越猛'], ['\\omega_{\\text{sp}}', '想要的角速度 −0.50 rad/s（橙色）'], ['\\omega', '陀螺仪测到的角速度，此刻 0（青色）']],
        sub: '想要 −0.50 rad/s，陀螺仪说现在 0，差了 −0.50。这个差乘上增益，就是要加的力矩：−0.075。',
        sub2: '这一环其实还有另外两项：看误差累计了多少的<b>积分项</b>（I），看测到的角速度变得多快的<b>微分项</b>（D），此刻都是 0。三项合起来叫 PID，第二部分细讲。',
        st: { cam: 'hero', cdist: 2.2, spin: 1, rot: 0.3 }, beats: [{ at: 0.8, show: '.flm-sub2' }] },
      { id: 'alloc', kick: '电机分配', say: '电机分配：前面两个少推，后面两个多推。', small: 1, toc: '电机分配：0.547 / 0.653',
        sub: '<b>电机分配</b>（第 3 章的混控）：每个电机 = 总推力 ± 0.7071 × 力矩。0.7071 = cos 45°，因为 X 型机架的四个臂斜 45°。后面推得多，机头往下。输出话题 actuator_motors，电调再把 0–1 变成转速。',
        read: [ro('前面两个电机', U_FRONT, 3, '', 'b', '0.60 − 0.7071 × 0.075 ='), ro('后面两个电机', U_REAR, 3, '', 'acc', '0.60 + 0.7071 × 0.075 =')],
        note: '三维图里的箭头只是示意：按“指令 × 13.1 N”画出，机头低下去 8°。',
        st: { cam: 'side', cdist: 2.0, lab: 1, lt: 'num', rot: 1, spin: 1, f1: U_FRONT * F1, f3: U_FRONT * F1, f2: U_REAR * F1, f4: U_REAR * F1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 1.4, set: { pitch: -8 }, dur: 2.2, e: 'io' }, { at: 3.4, show: '.flm-note' }],
        more: [] },
      { id: 'tick', kick: '下一拍', say: '下一拍：角速度环比指令快得多。', toc: '下一拍：稀疏的指令，密集的环',
        fig: figTick, figCap: '横轴：时间。橙点 = 指令到达，蓝绿竖线 = 角速度环每次重算。',
        sub: '角速度环比指令快得多：两条指令之间，它一直用最后一条做目标，用新的陀螺仪读数重算力矩。如果指令断了超过 COM_OF_LOSS_T（出厂 1.0 s），PX4 判定 offboard 丢失，进入失效保护（后面的实验可以试）。',
        more: [] },

      /* ---------- 动手：从哪一层接手 ---------- */
      { sec: '动手：从哪一层接手', id: 'pickq', kick: '停一下，想一想', type: 'pause', say: '发 CTBR 时，姿态环增益调大一倍，会怎样？', toc: '想一想：调大姿态环增益',
        sub: '姿态环的增益参数叫 MC_PITCH_P。三个选项：A 姿态更“硬”；B 没有变化；C 姿态更“软”。',
        think: { a: 'B：没有变化。', why: '发 CTBR 时，位置环、速度环、姿态环都关着，姿态环根本不跑，它的增益不起作用。下一幕点一点各种指令类型，看每种指令 PX4 还剩哪几环。' },
        st: { cam: 'hero', cdist: 2.2, spin: 1, rot: 0.3 } },
      { id: 'pick', kick: '动手', type: 'demo', place: 'plate', say: '选一种指令，看 PX4 还剩哪几环。', toc: '动手：选一种指令类型',
        task: '<ol><li>点按钮，或直接点图里的方块：外部电脑从那一层接手。</li><li>从“位置”一路点到“直接给电机”：灰掉的方块（外部电脑自己算）越来越多，亮着的（PX4 还在跑）越来越少。</li><li>每点一种，读下面的表：你发什么、PX4 还替你做什么、你得自己负责什么。</li></ol>',
        st: { cam: 'hero' }, mount: pick },

      /* ---------- 动手：指令断了会怎样 ---------- */
      { sec: '动手：指令断了会怎样', id: 'fail', kick: '失效保护', say: '指令断了超过 1 秒，PX4 启动失效保护。', toc: '失效保护：断了超过 1 秒',
        sub: '<b>失效保护</b>（failsafe）：出问题时（指令断了、遥控信号丢了、电量低……），PX4 自动采取的保底动作。offboard 指令多久没来算“断了”，由参数 COM_OF_LOSS_T 决定，出厂 1.0 s；断了以后做什么，由 COM_OBL_RC_ACT 决定，出厂是切到位置模式（原地悬停）。',
        st: { cam: 'hero', cdist: 2.2, spin: 1, rot: 0.3 },
        more: [{ t: '其他失效保护（v1.18 出厂值）', html: `<div class="tblwrap"><table class="tbl">
<tr><th>情况</th><th>多久算“丢了”</th><th>出厂动作</th></tr>
<tr><td>offboard 指令断了</td><td>COM_OF_LOSS_T = 1.0 s</td><td>COM_OBL_RC_ACT = 0：切到位置模式（原地悬停）</td></tr>
<tr><td>遥控器信号断了</td><td>COM_RC_LOSS_T = 0.5 s</td><td>NAV_RCL_ACT = 2：返航</td></tr>
<tr><td>地面站数据链断了</td><td>COM_DL_LOSS_T = 10 s</td><td>NAV_DLL_ACT = 0：不动作</td></tr>
<tr><td>电量低</td><td>BAT_LOW_THR 15%、BAT_CRIT_THR 7%、BAT_EMERGEN_THR 5%</td><td>COM_LOW_BAT_ACT = 0：只警告</td></tr>
</table></div><ul>
<li>出厂值核对自 PX4 v1.18 的 commander 参数文件和官方参数表。动作选项还有悬停、降落、返航、锁定电机等；电子围栏（GF_ACTION）等其他检查见官方 Safety 页面。</li>
<li>返航、降落、悬停这类失效保护动作，PX4 默认先悬停 COM_FAIL_ACT_T = 5 s，给人反应的时间。</li>
<li>如果要切去的模式进不去（比如没有可靠的位置估计，位置模式不可用），PX4 会退到更保守的模式。具体的退化顺序和是否接有遥控器有关，本章没有逐条核对，请以官方文档为准。</li></ul>` }] },
      { id: 'failq', kick: '停一下，想一想', type: 'pause', say: '伴随计算机停发 0.5 秒，PX4 会怎样？', toc: '想一想：停发 0.5 秒',
        sub: '三个选项：A 继续用最后收到的那条指令；B 立刻切到位置模式；C 立刻锁定电机。提示：超时参数 COM_OF_LOSS_T 出厂是 1.0 s。',
        think: { a: 'A：继续用最后收到的那条指令。', why: '不到 1.0 s 都还算在线。超过 1.0 s 才进入失效保护，下一幕试试。' },
        st: { cam: 'hero', cdist: 2.2, spin: 1, rot: 0.3 } },
      { id: 'failsim', kick: '动手', type: 'demo', place: 'plate', say: '停掉指令，看超过 1 秒会怎样。', toc: '动手：停发指令',
        task: '<ol><li>点“停止发送”，或把<b>发送频率</b>拉到最低（0.5 Hz = 2 秒一条）：看超过 1 秒没有指令时，“PX4 当前模式”从 Offboard 变成什么（丢失后 PX4 自己的原地悬停）。</li><li>点“恢复发送”，然后点“重新切回 Offboard”：PX4 不会自己切回来。</li></ol>',
        st: { cam: 'hero' }, mount: stream },

      /* ---------- 和 PX4 说话的两条路 ---------- */
      { sec: '和 PX4 说话的两条路', id: 'comms', kick: '通信', say: '和 PX4 说话，有两条路。', toc: '伴随计算机和 PX4 的两条路',
        fig: figComms, figCap: '上：伴随计算机。下：飞控板上的 PX4。橙色 = 路线 A，蓝色 = 路线 B。',
        sub: '伴随计算机上的程序要和 PX4 说话，有两条路。两条路进了 PX4，最后都变成 uORB 话题。',
        cap: '<b>点一下</b>，一条路一条路看。',
        beats: [
          { click: true, on: ['.cA', '.rA', '.pA'], fn: c => fly(c.root, '.dA'), cap: '<b>路线 A</b>：<b>ROS 2</b>（第 2 章提过的机器人软件框架；“节点”就是 ROS 2 里的一个程序）通过 <b>uXRCE-DDS</b> 直接读写 PX4 里的 uORB 话题：PX4 里跑一个客户端（uxrce_dds_client），伴随计算机上跑一个代理（agent）帮忙转发。' },
          { click: true, on: ['.cB', '.rB', '.pB'], fn: c => fly(c.root, '.dB'), cap: '<b>路线 B</b>：<b>MAVLink</b>，无人机领域通用的消息格式，地面站也用它。伴随计算机上常用 MAVSDK 或 MAVROS 这两个程序库收发；PX4 里由 mavlink 模块接收。' },
          { click: true, on: ['.uorb'], cap: '两条路最后都变成 PX4 里的 <b>uORB 话题</b>：对 PX4 的模块来说，指令从哪条路来并没有区别。' }],
        more: [{ t: 'MAVLink 和 uXRCE-DDS；PX4 官方示意图', html: `<p><b>MAVLink</b> 是无人机领域通用的轻量消息协议，地面站和很多工具都用它；伴随计算机上常用 MAVSDK 或 MAVROS 收发。<b>uXRCE-DDS</b>（PX4 v1.14 起）让 ROS 2 直接看到 PX4 的 uORB 话题：PX4 里跑一个客户端，伴随计算机上跑一个代理（agent），话题名形如 /fmu/in/…（发给 PX4）和 /fmu/out/…（PX4 发出来）；ROS 2 那边只依赖 px4_msgs 消息定义，两边版本要一致。offboard 时 offboard_control_mode 至少每秒发 2 次。</p>` + img('px4_arch_fc_companion.svg', '飞控板与伴随计算机示意图', '飞控板 + 伴随计算机的典型连接。Image: PX4 User Guide, CC BY 4.0', 640) }] },

      /* ---------- 参数、前后章 ---------- */
      { sec: '参数与前后章', id: 'params', kick: '参数', say: '参数名的前缀，告诉你它属于谁。', toc: '参数：前缀告诉你属于谁',
        sub: '<b>参数</b>就是程序里可以改的数（增益、上限、超时时间……），在地面站 QGroundControl 里查看和修改。卡片里的 P、I、D 是角速度环三项的增益（前面“一条 CTBR 指令”那一节提过）。',
        cap: '<b>点一下</b>，先看六个前缀，再看发 CTBR 时哪些还有用。',
        chipCols: 2, chips: [
          { t: 'MPC_ 位置控制', s: 'MPC_XY_P 0.95 · MPC_XY_VEL_MAX 12 m/s · MPC_TILTMAX_AIR 45°' }, { t: 'MC_ 姿态环', s: 'MC_PITCH_P 4.0 · MC_PITCHRATE_MAX 220°/s（在姿态环里限幅）' },
          { t: 'MC_*RATE_ 角速度环', s: 'MC_PITCHRATE_P 0.15 · I 0.2 · D 0.003' }, { t: 'EKF2_ 状态估计', s: 'EKF2_HGT_REF 1（卫星定位）' },
          { t: 'COM_ / NAV_ 模式与失效保护', s: 'COM_OF_LOSS_T 1.0 s' }, { t: 'CA_ 电机分配', s: 'CA_ROTOR0_PX 等电机位置' }],
        beats: [
          { click: true, chip: [0, 1, 2, 3, 4, 5], cap: '每个前缀属于一个模块：MPC_ 位置环和速度环，MC_ 姿态环和角速度环，EKF2_ 估计器，COM_ 和 NAV_ 模式与失效保护，CA_ 电机分配。' },
          { click: true, chip: [2, 3, 4, 5], cap: '<b>你发 CTBR 时</b>：位置、速度、姿态环关着，MPC_ 和 MC_PITCH_P 这些增益不起作用；亮着的这几个仍然起作用。' }],
        more: [{ t: '参数前缀表（v1.18 出厂值）', html: `<div class="tblwrap"><table class="tbl">
<tr><th>前缀</th><th>属于谁</th><th>例子（v1.18 出厂值）</th></tr>
<tr><td>MPC_*</td><td>多旋翼位置控制（位置环、速度环）</td><td>MPC_XY_P = 0.95；MPC_XY_VEL_MAX = 12 m/s；MPC_TILTMAX_AIR = 45°；MPC_THR_HOVER（悬停推力）</td></tr>
<tr><td>MC_*</td><td>多旋翼姿态环、角速度环</td><td>MC_PITCH_P = 4.0；MC_PITCHRATE_P = 0.15；MC_PITCHRATE_MAX = 220°/s</td></tr>
<tr><td>EKF2_*</td><td>状态估计（第 5 章）</td><td>EKF2_HGT_REF = 1（卫星定位）；EKF2_EV_CTRL（融合动捕 / 视觉）</td></tr>
<tr><td>COM_*、NAV_*</td><td>commander、navigator：模式、解锁、失效保护</td><td>COM_OF_LOSS_T = 1.0 s</td></tr>
<tr><td>CA_*、IMU_*、BAT_*</td><td>电机分配几何、IMU 频率和滤波、电池</td><td>IMU_GYRO_RATEMAX；CA_ROTOR0_PX（电机位置）</td></tr>
</table></div>` },
          { t: '发 CTBR 时哪些参数还起作用', html: '<p>参数只在它所属的环开着时起作用。发 CTBR 时，位置环、速度环、姿态环关着，所以 MPC_XY_P、MC_PITCH_P 这些增益<b>不起作用</b>；角速度环的 MC_*RATE_P / I / D 和电机分配仍然起作用。容易忽略的一点：MC_PITCHRATE_MAX 这类角速度上限是在姿态环里加的，发 CTBR 时姿态环不跑，这个上限也就不管用了（核对自 PX4 v1.18 的 mc_att_control / mc_rate_control 源码）。</p>' }] },
      { kick: '和前后章的关系', say: '这一章把前面几章接在了一起。', toc: '和前后章的关系',
        sub: '想回顾哪一章，点它：<a href="#c1">第 1 章</a> · <a href="#c2">第 2 章</a> · <a href="#c3">第 3 章</a> · <a href="#c4">第 4 章</a> · <a href="#c5">第 5 章</a>。接下来是第二部分：每一环怎么设计、怎么调。',
        chipCols: 2, chips: [{ t: '第 1 章', s: '飞控板 = 硬件' }, { t: '第 2 章', s: 'NED / FRD = 指令坐标系' }, { t: '第 3 章', s: '混控 = control_allocator' }, { t: '第 4 章', s: '模型参数 = MPC_THR_HOVER、CA_ROTOR*' }, { t: '第 5 章', s: '状态估计 = ekf2' }, { t: '第二部分', s: '每个环怎么设计、怎么调' }],
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, spin: 1, rot: 0.3 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.5, chip: [0] }, { at: 1.0, chip: [0, 1] }, { at: 1.5, chip: [0, 1, 2] }, { at: 2.0, chip: [0, 1, 2, 3] }, { at: 2.5, chip: [0, 1, 2, 3, 4] }, { at: 3.0, chip: [0, 1, 2, 3, 4, 5] }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: 'PX4 和 Pixhawk 是什么关系？',
        o: ['是同一个东西的两个名字', 'PX4 是飞控软件，Pixhawk 是可以运行它的飞控板（硬件）', 'Pixhawk 是 PX4 里的一个模块', 'PX4 是地面站软件'], a: 1,
        e: 'PX4 是开源的飞控软件；Pixhawk 是一类开放标准的飞控板，PX4 跑在它上面（也能跑在 Linux 和仿真里）。容易选的“同一个东西”忽略了软件和硬件的区别。地面站软件是 QGroundControl。',
        w: { 0: '一个是程序（软件），一个是电路板（硬件），不是同一个东西（@{rw}）。', 2: '范围反了：Pixhawk 是一块板子，模块是 PX4 软件里的小程序。', 3: '地面站软件是 QGroundControl；PX4 跑在飞控板上（@{hwsw}）。' },
        h: '翻回@{rw}：哪个是软件，哪个是硬件？', st: { cam: 'hero', spin: 1, rot: 0.3 } },
      { type: 'quiz', q: 'PX4 里的 ekf2 模块怎么把估计值交给控制器？',
        o: ['直接调用控制器的函数', '发布到 uORB 话题（如 vehicle_attitude），控制器订阅它', '写成日志文件，控制器再去读', '通过 MAVLink 发给控制器'], a: 1,
        e: 'uORB 是 PX4 内部的发布 / 订阅机制：发布者把最新结果放到有名字的话题上，订阅者拿最新一条。MAVLink 是和外部（地面站、伴随计算机）通信用的。',
        w: { 0: '模块之间不直接互相调用，而是贴到话题上（@{uorb}）。', 2: '把话题写成日志文件是 logger 模块的事，用来飞完回看，不是模块之间传实时数据的办法。', 3: 'MAVLink 是和机外（地面站、伴随计算机）通信用的，不是机内模块之间用的。' },
        h: '翻回@{uorb}：ekf2 发布的消息，下一个模块是怎么拿到的？', st: { cam: 'hero', spin: 1, rot: 0.3 } },
      { type: 'quiz', q: 'offboard 模式下发 CTBR（总推力 + 机体角速度）指令，PX4 还在跑哪些？',
        o: ['位置环到电机分配全部', '速度环、姿态环、角速度环', '只有角速度环和电机分配', '什么都不跑，直接给电机'], a: 2,
        e: '外部控制器替代了位置、速度、姿态三层；PX4 只剩最里面的角速度环和电机分配。所以 MPC_* 的增益此时不起作用，MC_*RATE_* 仍起作用。',
        w: { 0: '这是发“位置”指令时的情况；发 CTBR 时外部控制器替代了前面三层（@{pick}）。', 1: '速度环、姿态环已被 commander 关掉，由外部控制器负责（@{walk}）。', 3: '“直接给电机”是另一档，PX4 连角速度环也不跑；CTBR 还留着角速度环和电机分配。' },
        h: '翻到@{pick}：CTBR 那一档，亮着的方块有几个？', st: { cam: 'hero', spin: 1, rot: 0.3 } },
      { type: 'quiz', q: '多旋翼的控制环里，哪一个最快？',
        o: ['位置环', '速度环', '姿态环', '角速度环'], a: 3,
        e: '越往里越快：位置 / 速度环约 100 Hz，姿态环约 200 Hz，角速度环在 Pixhawk 上可到 800 Hz。容易选的“位置环”看起来最重要，但重要不等于快。为什么要这样安排，第二部分讲。',
        w: { 0: '位置环在最外面，约 100 Hz，是最慢的（@{loops}）。', 1: '速度环和位置环一样，约 100 Hz。', 2: '姿态环约 200 Hz，比角速度环慢。' },
        h: '翻回@{loops}：每个环右边写着每秒算几次。', st: { cam: 'hero', spin: 1, rot: 0.3 } },
      { type: 'quiz', q: 'offboard 模式下伴随计算机停止发送指令，出厂参数下会发生什么？',
        o: ['PX4 一直用最后那条指令飞下去', '立刻锁定电机', '超过 COM_OF_LOSS_T（1.0 s）后判定 offboard 丢失，按 COM_OBL_RC_ACT 切到位置模式', '自动降落到原地'], a: 2,
        e: '1 秒以内 PX4 继续用最后一条指令，但不会“一直”用下去；超过 COM_OF_LOSS_T 就进入 offboard 丢失失效保护，出厂动作是切到位置模式（原地悬停），不是锁电机，也不是降落。指令恢复后要重新切回 offboard。',
        w: { 0: '只有 1 秒以内才继续用最后一条；超过 COM_OF_LOSS_T 就进入失效保护（@{failsim}）。', 1: '出厂动作是切到位置模式，不是锁电机。', 3: '出厂动作是切到位置模式（原地悬停），不是降落。' },
        h: '回看@{fail}和@{failsim}：超过 1 秒之后，“PX4 当前模式”变成了什么？', st: { cam: 'hero', spin: 1, rot: 0.3 } },
      { type: 'quiz', q: '想用 ROS 2 直接收发 PX4 的话题，用的是什么？',
        o: ['uXRCE-DDS：PX4 里的客户端 + 伴随计算机上的代理', 'QGroundControl', 'NuttX', 'logger 模块'], a: 0,
        e: 'PX4 v1.14 起用 uXRCE-DDS 连接 ROS 2，话题名形如 /fmu/in/…、/fmu/out/…。另一条路是 MAVLink（MAVSDK、MAVROS）。',
        w: { 1: 'QGroundControl 是地面站软件，用来看状态、改参数。', 2: 'NuttX 是飞控板上的实时操作系统，让模块按时运行。', 3: 'logger 模块是记日志的。' },
        h: '翻到@{comms}：路线 A 的名字。', st: { cam: 'hero', spin: 1, rot: 0.3 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 6 章 · 完', say: '这一章，就这三件事。',
        take: ['PX4 是跑在飞控板上的软件，由许多模块组成；模块之间通过 <b>uORB</b> 发布 / 订阅消息，不直接调用。', '控制环一环套一环，<b>越往里越快</b>；发 CTBR 时，PX4 只剩角速度环和电机分配。', '机外的指令要<b>持续发</b>：断了超过 1 s，PX4 就启动失效保护。'],
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, spin: 1, rot: 0.3 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>L. Meier, D. Honegger, M. Pollefeys, 2015. PX4: A Node-Based Multithreaded Open Source Robotics Framework for Deeply Embedded Platforms. <i>IEEE ICRA</i>.</li>
<li>PX4 官方文档：Offboard 模式 <span class="mono">docs.px4.io/main/en/flight_modes/offboard.html</span></li>
<li>PX4 官方文档：控制器结构图 <span class="mono">docs.px4.io/main/en/flight_stack/controller_diagrams.html</span></li>
<li>PX4 官方文档：uORB <span class="mono">docs.px4.io/main/en/middleware/uorb.html</span>；ROS 2 用户指南 <span class="mono">docs.px4.io/main/en/ros2/user_guide.html</span></li>
<li>PX4 官方文档：Safety（失效保护）<span class="mono">docs.px4.io/main/en/config/safety.html</span>；参数表 <span class="mono">docs.px4.io/main/en/advanced_config/parameter_reference.html</span></li></ul>
<p><b>图片与模型来源：</b>Pixhawk 6C 照片、PX4 架构图、多旋翼控制结构图、飞控 + 伴随计算机示意图：PX4 User Guide，CC BY 4.0，未修改。X500 三维模型：PX4-gazebo-models x500，© 2022 Rudis Laboratories，BSD-3-Clause（NXP HoverGames 机架，桨按 10 英寸缩放）。${K.ours('', '')}</p>` }] },
    ],
  });
})();

K.add({ id: 'c6', num: 6, title: 'PX4 飞控软件', sub: '模块、消息、飞行模式、offboard 指令和失效保护', render(el) {
const S = K.S;
/* page-enter motion: lines draw themselves in (not dashed / grid ones), groups pop in; delays in seconds */
const drawify = (b, d) => `<g style="--d:${d || 0.25}s">` + b.replace(/<(line|polyline|path)\b[^>]*>/g, t => (/stroke-dasharray|sv-l-grid|pathLength/.test(t) || !/class="sv-l-/.test(t)) ? t : t.replace(/class="(sv-l-[a-z]+)"/, 'class="$1 draw" pathLength="1"')) + '</g>';
const pop = (b, d) => `<g class="pop" style="--d:${d}s">${b}</g>`;
/* K.stage with the figure on top (full width, readable) and the step cards as a compact row below */
const stage = (host, o) => { const s = K.stage(host, o); s.el.style.gridTemplateColumns = 'minmax(0, 1fr)';
  const cl = s.el.querySelector('.stage-cards'); if (cl) cl.style.cssText = 'display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:8px';
  const fg = s.el.querySelector('.stage-fig'); if (fg) fg.style.position = 'static'; return s; };
/* small labelled pill (rect + one line of small text), cls: '' | 'hl' | 'px' | 'b' | 'dim' */
const pill = (x, y, w, h, t, cls, tc) => `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="6" class="sv-box ${cls || ''}"/>` + S.text(x + w / 2, y + h / 2 + 4, t, tc || 'sv-s');
/* card with a title and short lines: lines = [[text, cls], ...] */
const card = (x, y, w, h, title, lines, cls) => `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="8" class="sv-box ${cls || ''}"/>` + S.text(x + w / 2, y + 24, title, 'sv-t') +
  lines.map((l, i) => S.text(x + w / 2, y + 48 + i * 19, l[0], l[1] || 'sv-s')).join('');

/* ---------- numbers of the walkthrough (stock PX4 v1.18 defaults; mix of the X500 geometry, see the report) ---------- */
const THR = 0.60, P_RATE = 0.15, W_SP = -0.50, W_MEAS = 0, MIX = 0.7071;
const TAU = P_RATE * (W_SP - W_MEAS);                 /* -0.075 normalised pitch torque (FRD) */
const U_FRONT = THR + MIX * TAU, U_REAR = THR - MIX * TAU;   /* 0.547 / 0.653 */


/* ---------- figure (stage): hardware vs software, with the Pixhawk 6C photo (PX4 User Guide, CC BY 4.0) ---------- */
const figHW = S.svg(960, 300,
  `<g class="hw-photo"><image href="assets/img/pixhawk6c.png" x="6" y="24" width="128" height="228" preserveAspectRatio="xMidYMid meet"/>${S.text(70, 272, 'Pixhawk 6C', 'sv-s')}${S.text(70, 290, '图：PX4 User Guide，CC BY 4.0', 'sv-s')}</g>` +
  `<g transform="translate(140 0)">` +
  `<rect x="180" y="12" width="460" height="278" rx="12" class="sv-box" stroke-dasharray="6 5"/>` + S.text(196, 34, '飞控板（第 1 章）', 'sv-t', 'start') +
  `<g class="hw-px4"><rect x="190" y="46" width="440" height="128" rx="8" class="sv-box hl"/>${S.text(202, 66, 'PX4：开源飞控软件，由许多“模块”组成', 'sv-s acc', 'start')}` +
  [['sensors', 78], ['ekf2', 60], ['commander', 92], ['navigator', 88], ['logger', 66]].reduce((a, [t, w]) => { a.s += pill(a.x, 78, w, 32, t); a.x += w + 9; return a; }, { s: '', x: 200 }).s +
  [['控制器 ×3', 88], ['control_allocator', 132], ['mavlink', 70], ['uxrce_dds_client', 122]].reduce((a, [t, w]) => { a.s += pill(a.x, 122, w, 32, t); a.x += w + 8; return a; }, { s: '', x: 200 }).s + '</g>' +
  `<g class="hw-os">${S.box(190, 184, 440, 40, '实时操作系统 NuttX（让模块按时运行）', '')}</g>` +
  `<g class="hw-hw">${S.box(190, 234, 440, 44, '硬件：处理器、IMU、气压计、各种接口', '', 'dim')}</g>` +
  `<g class="hw-ext">${S.box(10, 40, 150, 64, '外接传感器', 'GNSS、磁力计、测距仪')}${S.arrow(160, 72, 188, 72)}` +
  `${S.box(10, 180, 150, 64, '电调 ×4 → 电机', '第 1 章')}${S.arrow(188, 212, 162, 212, { c: 'acc' })}` +
  `${S.box(660, 20, 150, 60, '遥控器接收机', '人在地面打杆')}${S.arrow(658, 50, 642, 50)}` +
  `${S.box(660, 110, 150, 60, '地面站', 'QGroundControl')}${S.arrow(658, 140, 642, 140)}` +
  `${S.box(660, 200, 150, 60, '伴随计算机', '跑你的程序', 'px')}${S.arrow(658, 230, 642, 230, { c: 'warn' })}</g></g>`,
  'PX4 是软件，跑在飞控板上；外面连着传感器、电调、遥控器、地面站和伴随计算机');

/* ---------- figure (stage): modules talk through uORB topics; one hop per step ---------- */
const MODS = [['sensors', '读传感器 + 滤波', 'sensor_combined 等（IMU 读数）'], ['ekf2', '状态估计（第 5 章）', 'vehicle_attitude / vehicle_local_position'],
  ['mc_pos_control', '位置 + 速度环', 'vehicle_attitude_setpoint（姿态 + 推力）'], ['mc_att_control', '姿态环', 'vehicle_rates_setpoint（角速度 + 推力）'],
  ['mc_rate_control', '角速度环', 'vehicle_torque / thrust_setpoint'], ['control_allocator', '电机分配（第 3 章）', 'actuator_motors（4 个 0–1 的指令）']];
const RY = i => 14 + i * 52;
const hop = i => i < 5 ? `M230 ${RY(i) + 22} L414 ${RY(i) + 22} L414 ${RY(i) + 48} L130 ${RY(i) + 48} L130 ${RY(i + 1)}` : `M230 ${RY(5) + 22} L600 ${RY(5) + 22}`;
const figUORB = S.svg(820, 344,
  MODS.map((m, i) => `<g class="r${i}">` + S.box(30, RY(i), 200, 44, m[0], m[1], i >= 2 && i <= 4 ? 'hl' : '') +
    S.arrow(230, RY(i) + 22, 262, RY(i) + 22, { c: 'soft' }) + pill(264, RY(i) + 8, 300, 28, m[2], 'px') +
    (i < 5 ? S.path([[414, RY(i) + 36], [414, RY(i) + 48], [130, RY(i) + 48], [130, RY(i + 1) - 2]], { c: 'soft' }) : '') + '</g>' +
    `<path class="hop${i}" d="${hop(i)}" fill="none" stroke="none"/>`).join('') +
  `<g class="r5">${S.arrow(564, RY(5) + 22, 600, RY(5) + 22, { c: 'acc' })}${S.text(606, RY(5) + 26, '电调', 'sv-s', 'start')}</g>` +
  `<g class="cmd">${S.box(630, 14, 180, 64, 'commander', '管模式、解锁、失效保护')}${S.text(720, 96, '发布 vehicle_control_mode：', 'sv-s')}${S.text(720, 114, '现在哪几个环开着', 'sv-s')}</g>` +
  `<g class="fmm">${S.box(630, 138, 180, 64, 'flight_mode_manager', '或外部电脑（offboard）', 'px')}${S.text(720, 220, '发布 trajectory_setpoint：', 'sv-s warn')}${S.text(720, 238, '目标位置 / 速度 / 加速度', 'sv-s warn')}` +
  `${S.path([[720, 246], [720, 336], [12, 336], [12, RY(2) + 22], [28, RY(2) + 22]], { c: 'warn' })}</g>` +
  `<path class="hopT" d="M720 246 L720 336 L12 336 L12 ${RY(2) + 22} L28 ${RY(2) + 22}" fill="none" stroke="none"/>`,
  '模块之间不直接调用，而是通过 uORB 话题（橙色）发布和订阅消息');

/* ---------- mini cascade strip for the flight-mode tiles ---------- */
const STRIP = [['位置环', 'pos'], ['速度环', 'vel'], ['姿态环', 'att'], ['角速度环', 'rate'], ['电机分配', 'alloc']];
const modeStrip = (feed, label) => S.svg(820, 96,
  STRIP.map(([n, k], i) => S.box(20 + i * 160, 30, 130, 44, n, '', k === feed ? 'hl on' : STRIP.findIndex(s => s[1] === feed) >= 0 && i > STRIP.findIndex(s => s[1] === feed) ? 'hl' : 'dim') +
    (i < 4 ? S.arrow(150 + i * 160, 52, 178 + i * 160, 52, { c: 'soft' }) : '')).join('') + S.text(20, 18, label, 'sv-s warn', 'start'), '摇杆或程序喂给哪一环');
const MODEFEED = [['rate', 'Acro：摇杆直接给角速度'], ['att', 'Stabilized：摇杆给倾角，油门直接给推力'], ['att', 'Altitude：摇杆给倾角，油门给爬升速度'], ['vel', 'Position：摇杆给水平速度和爬升速度'], ['pos', '自动模式：PX4 自己给目标位置'], ['pos', 'Offboard：外部电脑给目标（可以从任意一层接手）']];

/* ---------- figure (stage): the loop chain, rates at a glance, blinking "heartbeats" (slowed) ---------- */
const LOOPS = [['位置环', '位置 → 速度'], ['速度环', '速度 → 加速度'], ['换算', '加速度 → 姿态 + 推力'], ['姿态环', '姿态 → 角速度'], ['角速度环', '角速度 → 力矩'], ['电机分配', '力矩 + 推力 → 电机'], ['电调 → 电机', '第 1 章']];
const LX = i => 6 + i * 116, LW = 104;
const brace = (x1, x2, y, t, cls, line) => `<path d="M${x1} ${y - 8} v8 h${x2 - x1} v-8" class="sv-l-${line}" style="stroke-width:1.5"/>` + S.text((x1 + x2) / 2, y + 18, t, cls);
const led = (x, y, dur) => `<circle cx="${x}" cy="${y}" r="5" class="sv-fill-acc"><animate attributeName="opacity" values="1;.15;1" dur="${dur}s" repeatCount="indefinite"/></circle>`;
const LGRP = i => i < 3 ? 'lp-out' : i === 3 ? 'lp-att' : i < 6 ? 'lp-rate' : 'lp-esc';
const figLoops = S.svg(820, K.ours('', 176) || 176,
  LOOPS.map((l, i) => `<g class="${LGRP(i)}">` + S.box(LX(i), 20, LW, 66, l[0], '', i < 2 ? 'hl' : i === 2 ? '' : i < 6 ? 'hl' : 'dim') + S.text(LX(i) + LW / 2, 106, l[1], 'sv-s') +
    (i < 2 ? led(LX(i) + LW - 10, 30, 1.6) : i === 3 ? led(LX(i) + LW - 10, 30, 0.8) : i === 4 || i === 5 ? led(LX(i) + LW - 10, 30, 0.2) : '') + '</g>').join('') +
  LOOPS.slice(0, 6).map((_, i) => `<line class="la${i} sv-l-acc" x1="${LX(i) + LW}" y1="53" x2="${LX(i + 1) - 1}" y2="53" marker-end="url(#AH-acc)"/>`).join('') +
  `<g class="lp-out">${brace(LX(0), LX(2) + LW, 132, 'Pixhawk 典型：约 100 Hz（跟着 EKF2 输出）', 'sv-nw', 'warn')}</g><g class="lp-att">${brace(LX(3), LX(3) + LW, 132, '约 200 Hz', 'sv-nw', 'warn')}</g><g class="lp-rate">${brace(LX(4), LX(5) + LW, 132, '可到 800 Hz', 'sv-nw', 'warn')}</g>` +
  K.ours('', ''),
  '多旋翼控制是一串环，一环套一环，越往里越快');

/* ---------- figure (stage): how a companion computer talks to PX4 ---------- */
const figComms = S.svg(820, 270,
  `<rect x="10" y="10" width="300" height="250" rx="12" class="sv-box px"/>` + S.text(24, 34, '伴随计算机（Linux 小电脑）', 'sv-t', 'start') +
  `<rect x="510" y="10" width="300" height="250" rx="12" class="sv-box hl"/>` + S.text(524, 34, '飞控板上的 PX4', 'sv-t', 'start') +
  `<g class="rA">${S.box(26, 52, 268, 48, 'ROS 2 节点', '发布 /fmu/in/vehicle_rates_setpoint')}${S.box(26, 112, 268, 40, 'uXRCE-DDS agent（代理）', '')}${S.arrow(160, 100, 160, 110, { c: 'warn' })}` +
  `${S.box(526, 92, 268, 40, 'uxrce_dds_client 模块', '')}${S.arrow(294, 132, 524, 112, { c: 'warn', label: '路线 A：uXRCE-DDS', side: 'above' })}${S.arrow(660, 132, 660, 144, { c: 'warn' })}</g>` +
  `<g class="rB">${S.box(26, 186, 268, 56, 'MAVSDK / MAVROS 程序', 'MAVLink 消息 SET_ATTITUDE_TARGET')}${S.box(526, 194, 268, 40, 'mavlink 模块', '')}` +
  `${S.arrow(294, 214, 524, 214, { c: 'b', label: '路线 B：MAVLink', side: 'above' })}${S.arrow(660, 194, 660, 184, { c: 'b' })}</g>` +
  S.text(410, 160, '串口、网线或 Wi-Fi', 'sv-s') +
  `<g class="uorb">${S.box(600, 146, 120, 36, 'uORB 话题', '', 'px')}</g>` +
  `<path class="pA" d="M160 76 L160 132 L294 132 L524 112 L660 112 L660 146" fill="none" stroke="none"/><path class="pB" d="M160 214 L524 214 L660 214 L660 182" fill="none" stroke="none"/>`,
  '伴随计算机和 PX4 之间有两条路：uXRCE-DDS（ROS 2 用）和 MAVLink');

/* ---------- 3D inset for the walkthrough: the motor split of step 5 ---------- */

/* ---------- walkthrough: one CTBR command travelling through PX4 ---------- */
const chain = (k, extra) => {
  const N = ['位置环', '速度环', '姿态环', '角速度环', '电机分配'], X = i => 20 + i * 160;
  return S.svg(820, 170, N.map((n, i) => S.box(X(i), 70, 140, 56, n, i < 3 ? (k >= 2 ? '关着' : '') : (k >= 2 ? '开着' : ''), k >= 2 ? (i < 3 ? 'dim' : i === 3 && k === 3 ? 'hl on' : i === 4 && k === 4 ? 'hl on' : 'hl') : '')).join('') +
    N.slice(0, 4).map((_, i) => S.arrow(X(i) + 140, 98, X(i + 1) - 2, 98, { c: i >= 3 && k >= 2 ? 'acc' : 'soft', dash: i < 3 && k >= 2 })).join('') + (extra || ''), 'PX4 的环');
};
const quadTop = () => {
  const c = [410, 100], r = 62, m = [[-1, -1, '左前'], [1, -1, '右前'], [-1, 1, '左后'], [1, 1, '右后']];
  return S.svg(820, 210, m.map(([sx, sy, n]) => { const x = c[0] + sx * r, y = c[1] + sy * r * 0.85, f = sy < 0;
      return `<line x1="${c[0]}" y1="${c[1]}" x2="${x}" y2="${y}" class="sv-l-ink" style="stroke-width:3"/><circle cx="${x}" cy="${y}" r="26" class="sv-box ${f ? 'b' : 'hl'}"/>` +
        S.text(x, y + 5, (f ? U_FRONT : U_REAR).toFixed(3), f ? 'sv-nb' : 'sv-n') + S.text(x + sx * 44, y + 5, n, 'sv-s', sx < 0 ? 'end' : 'start'); }).join('') +
    `<rect x="${c[0] - 18}" y="${c[1] - 12}" width="36" height="24" rx="4" class="sv-fill-ink"/>` + S.arrow(c[0], c[1] - 14, c[0], c[1] - 40, { c: 'ink' }) + S.text(c[0] + 8, c[1] - 30, '机头', 'sv-s', 'start') +
    S.text(40, 60, '前面两个：', 'sv-s b', 'start') + S.text(40, 80, `0.60 − 0.7071 × 0.075 = ${U_FRONT.toFixed(3)}`, 'sv-nb', 'start') +
    S.text(560, 160, '后面两个：', 'sv-s acc', 'start') + S.text(560, 180, `0.60 + 0.7071 × 0.075 = ${U_REAR.toFixed(3)}`, 'sv-n', 'start') +
    S.text(410, 204, '后面推得多 → 机头往下（低头）', 'sv-s'), '电机分配（俯视）');
};
const walk = [
  { svg: S.svg(820, 170, `<rect x="200" y="20" width="420" height="130" rx="8" class="sv-box px"/>` + S.text(410, 50, '伴随计算机算出一条指令', 'sv-t') +
      S.text(410, 84, '总推力 0.60（0 到 1 的比例）', 'sv-nw') + S.text(410, 108, '角速度：滚转 0，俯仰 −0.50 rad/s，偏航 0', 'sv-nw') + S.text(410, 132, 'FRD 机体系：俯仰为负 = 低头', 'sv-s'), 'CTBR 指令'),
    t: '外部控制器决定：<b>总推力 0.60</b>（推力用 0–1 的比例表示；PX4 的 X500 仿真机型把悬停推力参数 MPC_THR_HOVER 设为 0.6。第 3 章的示例飞机悬停约需最大推力的 51%，两者是不同的设定，这里只是举个数），<b>以 0.50 rad/s 低头</b>。PX4 用 <span class="term">FRD</span> 机体系（x 向前、y 向右、z 向下，第 2 章），俯仰角速度为正是抬头，所以写成 −0.50。这种“总推力 + 三个角速度”的指令叫 <span class="term">CTBR</span>（Collective Thrust and Body Rates）。' },
  { svg: S.svg(820, 170, S.box(10, 50, 170, 64, '伴随计算机', 'ROS 2 节点', 'px') + S.box(250, 20, 300, 44, '/fmu/in/offboard_control_mode', '') + S.box(250, 100, 300, 44, '/fmu/in/vehicle_rates_setpoint', '') +
      S.arrow(180, 70, 248, 42, { c: 'warn' }) + S.arrow(180, 94, 248, 122, { c: 'warn' }) + S.box(630, 50, 180, 64, 'PX4 里的 uORB', '同名话题', 'hl') + S.arrow(550, 42, 628, 70, { c: 'warn' }) + S.arrow(550, 122, 628, 94, { c: 'warn' }) +
      S.text(400, 82, 'body_rate = true：“我要从角速度这一层接手”', 'sv-s warn') + S.text(400, 162, 'roll 0, pitch −0.50, yaw 0, thrust_body z = −0.60', 'sv-s'), '发送'),
    t: '同时发两条消息（ROS 2 经 uXRCE-DDS 进入 PX4）：<b>offboard_control_mode</b> 说“我要接管到哪一层”（这里 body_rate = true），<b>vehicle_rates_setpoint</b> 是具体数值。推力写成 thrust_body 的 z 分量 −0.60，因为 FRD 里“向上”是 −z。offboard_control_mode 必须一直发，官方文档要求至少每秒 2 次。' },
  { svg: chain(2, S.text(250, 40, '外部电脑已经替这三层算好了', 'sv-s warn') + S.text(650, 40, 'PX4 只跑这两块', 'sv-s acc')),
    t: '<b>commander 模块</b>看到 body_rate = true，就把“现在哪几个环开着”（vehicle_control_mode）改成：位置环、速度环、姿态环<b>关掉</b>，只留角速度环和电机分配。这三层的工作由外部控制器负责。' },
  { svg: chain(3, S.text(570, 154, `0.15 × (−0.50 − 0) = ${TAU.toFixed(3)}`, 'sv-n') + S.text(570, 36, '陀螺仪：现在俯仰角速度 0', 'sv-s')),
    t: `<b>角速度环</b>：想要 −0.50 rad/s，陀螺仪说现在 0，差 −0.50。乘上<span class="term">增益</span>（误差要乘的系数，越大纠得越猛）MC_PITCHRATE_P = 0.15（出厂值），得到俯仰力矩 <b>${TAU.toFixed(3)}</b>（同样是 0–1 尺度的比例，叫归一化，第 3 章讲过；不是 N·m）。这一环还有另外两项：看误差累计了多少的积分项（I），看测到的角速度变得多快的微分项（D），此刻都是 0。三项合起来叫 PID，第二部分细讲。` },
  { svg: quadTop(),
    t: `<b>电机分配</b>（第 3 章的混控）：每个电机 = 总推力 ± 0.7071 × 力矩。0.7071 = cos 45°，因为 X 型机架的四个臂斜 45°。前面两个 <b>${U_FRONT.toFixed(3)}</b>，后面两个 <b>${U_REAR.toFixed(3)}</b>：后面推得多，机头往下。输出话题 actuator_motors，电调再把 0–1 变成转速。` + K.ours('', '') },
  { svg: S.svg(820, 170, `<line x1="30" y1="90" x2="790" y2="90" class="sv-l-ink" style="stroke-width:1.2" marker-end="url(#AH-ink)"/>` +
      Array.from({ length: 49 }, (_, i) => `<line x1="${40 + i * 15}" y1="84" x2="${40 + i * 15}" y2="96" class="sv-l-acc" style="stroke-width:1.2"/>`).join('') +
      [0, 1, 2, 3, 4, 5, 6].map(i => `<circle cx="${40 + i * 120}" cy="60" r="6" class="sv-fill-warn"/>`).join('') +
      S.text(40, 40, '橙点：伴随计算机发来新指令（例如每 8 ms 一次）', 'sv-s warn', 'start') + S.text(40, 124, '蓝绿竖线：角速度环每次都用新的陀螺仪读数重算（Pixhawk 上可到 800 Hz）', 'sv-s acc', 'start') +
      S.text(40, 152, '两条指令之间，PX4 一直用最后收到的那条', 'sv-s', 'start'), '时间线'),
    t: '<b>下一拍</b>：角速度环比指令快得多，两条指令之间它一直用最后一条做目标，用新的陀螺仪读数重算力矩。如果指令断了超过 COM_OF_LOSS_T（出厂 1.0 s），PX4 判定 offboard 丢失，进入失效保护（下面的实验可以试）。' + K.ours('', '') },
];

/* ---------- setpoint types: which loops stay in PX4 (offboard docs table + PX4 v1.18 source) ---------- */
const BL = [['位置环', 0], ['速度环', 0], ['加速度 →\n姿态 + 推力', 0], ['姿态环', 0], ['角速度环', 0], ['电机分配', 0], ['电调 → 电机', 1]];
const TYPES = {
  pos: { e: 0, name: '位置', ros: 'TrajectorySetpoint（position 字段）', mav: 'SET_POSITION_TARGET_LOCAL_NED', what: '目标位置 x, y, z（NED，米）和航向；速度、加速度可同时给，让 PX4 提前动起来（叫前馈）', est: '位置', px4: '全部：位置环到电机分配；还会帮你限速（MPC_XY_VEL_MAX 等）、限倾角（MPC_TILTMAX_AIR）', you: '给出合理的目标点（例如一条平滑的轨迹）' },
  vel: { e: 1, name: '速度', ros: 'TrajectorySetpoint（velocity 字段）', mav: 'SET_POSITION_TARGET_LOCAL_NED', what: '目标速度（NED，m/s）', est: '速度', px4: '速度环及以内', you: '想去哪里：位置误差要你自己换算成速度' },
  acc: { e: 2, name: '加速度', ros: 'TrajectorySetpoint（acceleration 字段）', mav: 'SET_POSITION_TARGET_LOCAL_NED', what: '目标加速度（NED，m/s²）', est: '姿态', px4: '把加速度换成倾角和推力（要用悬停推力），再跑姿态环、角速度环', you: '位置和速度的反馈' },
  att: { e: 3, name: '姿态 + 推力', ros: 'VehicleAttitudeSetpoint', mav: 'SET_ATTITUDE_TARGET（四元数 + 推力）', what: '目标姿态四元数（FRD 到 NED，第 2 章）+ 0–1 的总推力', est: '姿态', px4: '姿态环、角速度环、电机分配', you: '算出要歪多少、总推力多大（包括悬停要多大推力）' },
  ctbr: { e: 4, name: 'CTBR', ros: 'VehicleRatesSetpoint', mav: 'SET_ATTITUDE_TARGET（角速度 + 推力）', what: '三个机体角速度（FRD，rad/s）+ 0–1 的总推力', est: '角速度（陀螺仪）', px4: '只跑角速度环和电机分配', you: '位置、速度、姿态三层，以及悬停要多大推力' },
  tt: { e: 5, name: '推力 + 力矩', ros: 'VehicleThrustSetpoint + VehicleTorqueSetpoint', mav: '官方 offboard 文档的 MAVLink 部分没有列出', what: '0–1 的总推力和三轴归一化力矩（FRD）', est: '不需要', px4: '只做电机分配', you: '连角速度环也要自己做；官方文档提醒：绕过所有内部控制环，务必小心' },
  act: { e: 6, name: '直接给电机', ros: 'ActuatorMotors', mav: '官方 offboard 文档的 MAVLink 部分没有列出', what: '每个电机 0–1 的指令', est: '不需要', px4: '不做任何控制计算', you: '全部，包括混控（第 3 章）' },
};
const KEYS = ['pos', 'vel', 'acc', 'att', 'ctbr', 'tt', 'act'];
function typeSvg(k) {
  const T = TYPES[k], X = i => 6 + i * 116, W = 104;
  const ex = K.clamp(X(T.e) + W / 2 - 110, 6, 814 - 220);
  let b = S.box(ex, 6, 220, 50, '外部电脑发：' + T.name, '', 'px') + S.arrow(X(T.e) + W / 2, 56, X(T.e) + W / 2, 92, { c: 'warn', w: 2.5 });
  BL.forEach((bl, i) => { b += `<g data-k="${KEYS[i]}" style="cursor:pointer">` + S.box(X(i), 94, W, 64, bl[0], i < T.e ? '跳过' : '', bl[1] ? '' : i < T.e ? 'dim' : 'hl') + '</g>'; });
  for (let i = 0; i < 6; i++) b += S.arrow(X(i) + W, 126, X(i + 1) - 1, 126, { c: i >= T.e ? 'acc' : 'soft', dash: i < T.e });
  if (T.e > 0) b += brace(X(0), X(T.e - 1) + W, 178, '这几层要外部控制器自己算', 'sv-s warn', 'warn');
  if (T.e < 6) b += brace(X(T.e), X(5) + W, 178, T.e === 5 ? 'PX4 只做这一块' : '这几层还在 PX4 里跑', 'sv-s acc', 'acc');
  return S.svg(820, 206, b, '指令类型：' + T.name);
}


el.innerHTML = `
<div id="hook6"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>PX4 和飞控板什么关系？模块之间怎么传消息？</li>
<li>offboard 发位置、速度、姿态或 CTBR 时，PX4 还管哪几环？</li>
<li>伴随计算机怎么和 PX4 说话？指令断了会怎样？</li>
</ol></div>
<p><b>先修：</b><a href="#c0">第 0 章</a> 全貌 · <a href="#c1">第 1 章</a> 飞控板 · <a href="#c2">第 2 章</a> NED / FRD · <a href="#c3">第 3 章</a> 混控 · <a href="#c5">第 5 章</a> EKF2</p>
${K.more('展开：这三个数从哪来', `<p>角速度环：每来一个滤波后的陀螺仪读数算一次，上限 IMU_GYRO_RATEMAX；参数表里的通用出厂值是 400 Hz，多旋翼的默认启动脚本把它提到 800 Hz。姿态环：频率由 IMU_INTEG_RATE 决定，出厂 200 Hz。位置环：每来一个 EKF2 的位置估计算一次，EKF2_PREDICT_US 出厂 10 ms，所以约 100 Hz（这一点是按参数推算的）。核对自 PX4 官方参数表和 v1.18 源码。</p>`)}

<h2>PX4 是软件，板子是硬件</h2>
<p class="lead1">飞控板是一块电路板（硬件），PX4 是跑在它上面的程序（软件）。</p>
<p>PX4 由许多<span class="term">模块</span>组成，每个模块是一个只管一件事的小程序。图里的英文是模块名：sensors 读传感器；ekf2 状态估计（第 5 章）；commander 管飞行模式和安全；navigator 管自动航线；logger 记日志；控制器 ×3 是位置、姿态、角速度三个控制环（第 0 章讲过：<span class="term">环</span>就是“量 → 算 → 改”反复跑的循环）；control_allocator 是电机分配（第 3 章的混控）；mavlink 和 uxrce_dds_client 负责和机外的电脑说话（本章后面讲）。板子外面连着：<span class="term">地面站</span>，地面电脑上的软件（常用 QGroundControl），用来看状态、改参数；<span class="term">伴随计算机</span>（第 1 章），机上另一台小电脑，跑你自己的程序。</p>
<div id="stHW"></div>
${K.more('展开：NuttX、SITL、QGroundControl', `<p>PX4 以 BSD 3-Clause 许可开源。NuttX 是一个实时操作系统，保证每个任务按时运行。PX4 也能跑在 Linux 上，仿真时就跑在普通电脑上（SITL：软件在环仿真）。地面站软件 <b>QGroundControl</b> 用来看状态、改参数、规划航线。</p>`)}

<h2>模块之间贴公告</h2>
<p class="lead1">模块之间不直接互相调用，而是往一块“公告栏”上贴消息。这块公告栏叫 uORB。</p>
<p>一个模块把算出的结果<b>发布</b>到一个有名字的<span class="term">话题</span>上（图里橙色框里的英文就是话题名）；需要它的模块<b>订阅</b>这个话题，随时拿最新一条。话题名里的 setpoint 意思是“目标值”（想要的值），比如 vehicle_attitude_setpoint 就是“想要的姿态”。<b>试一试</b>：点下面的卡片或 ▶，看一条消息从传感器一路传到电调。</p>
<div id="stUORB"></div>
${K.more('展开：uORB 的细节；PX4 官方的架构全景图', `<p><span class="term">uORB</span> 是 PX4 内部的异步“发布 / 订阅”消息机制：一个模块把结果<b>发布</b>到一个有名字的话题上，其他模块<b>订阅</b>它，默认拿到最新一条。<b>commander</b> 发布 vehicle_control_mode，决定哪几个环开着；目标（trajectory_setpoint）来自 flight_mode_manager（PX4 自己的模式）或外部电脑（offboard）。话题名核对自 PX4 v1.18 各模块源码。</p><ul>
<li>在 PX4 的命令行（地面站里的 MAVLink Console）输入 <code>listener vehicle_attitude</code> 可以打印一个话题的最新内容；<code>uorb top</code> 列出所有话题和它们每秒发布几次。</li>
<li>logger 模块把话题写成 <b>ULog</b> 日志文件，飞完可以用 Flight Review 网站或 PlotJuggler 画曲线。</li>
<li>每个话题的格式定义在 PX4 源码的 <code>msg/</code> 目录里（.msg 文件），ROS 2 那边用的 px4_msgs 就是同一套定义。</li>
</ul><figure class="svgfig"><img src="assets/img/px4_architecture.svg" alt="PX4 架构全景图" style="width:100%;background:#fff;border-radius:6px"><figcaption>PX4 官方的架构全景图（中间的 Message Bus 就是 uORB）。Image: PX4 User Guide, CC BY 4.0</figcaption></figure>`)}

<h2>飞行模式：谁给目标</h2>
<p class="lead1">从 Acro（01）到自动模式（05），人管得越来越少，PX4 管得越来越多。</p>
<p><span class="term">飞行模式</span>决定“谁给目标、目标给到哪一环”。控制环从外到内是：位置 → 速度 → 姿态 → 角速度。人用遥控器上的<span class="term">摇杆</span>飞时，摇杆推多少就被当成某一环的目标；“松杆”就是放开摇杆。<b>试一试</b>：把鼠标移到（或点）一个模式卡片上，最下面的条会标出摇杆喂给哪一环：粗框 = 摇杆或程序给目标的那一环，蓝绿 = PX4 自动跑的环，无色 = 这个模式下不用。</p>
<div id="modes6"></div>
<div id="strip6"></div>
${K.more('展开：模式细节', `<p>Acro：摇杆给角速度，松杆停转但不回平。Stabilized：摇杆给倾角，油门直接给推力，松杆回平。Altitude：油门给爬升速度，松杆定高但会随风漂。Position：摇杆给水平速度，松杆原地悬停。自动模式包括起飞、降落、悬停（Hold）、返航（Return）、按航线飞（Mission）。需要位置的模式（Position、Hold、Return、Mission、位置类的 Offboard），在第 5 章的估计器没给出可靠位置时进不去。描述核对自 PX4 官方文档的多旋翼飞行模式页。</p>`)}

<h2>越往里的环越快</h2>
<p class="lead1">外面的环算出“想要什么”，交给里面一环去追。越往里，算得越快。</p>
<p>Hz（赫兹）= 每秒几次。为什么里面要快：越往里管的量变得越快（机身的转动几十毫秒就变了，位置要慢得多），所以要更频繁地去量、去纠正。这种一环套一环的结构叫<span class="term">级联</span>，每一环怎么算第二部分细讲。图里闪烁的圆点是各环的“心跳”，已放慢以便看清。</p>
<div id="stLoops"></div>
${K.more('展开：这些频率由什么决定；PX4 官方的级联图', `<ul>
<li><b>角速度环 + 电机分配</b>：每来一个滤波后的陀螺仪读数算一次，上限是 IMU_GYRO_RATEMAX；通用出厂值 400 Hz，多旋翼默认启动脚本提到 800 Hz。</li>
<li><b>姿态环</b>：每来一个姿态估计算一次，频率由 IMU_INTEG_RATE 决定，出厂 200 Hz。</li>
<li><b>位置 + 速度环</b>：每来一个 EKF2 的位置估计算一次；EKF2_PREDICT_US 出厂 10 ms，所以约 100 Hz（按参数推算）。</li>
<li>实际频率还取决于飞控板的算力和其他参数。</li>
</ul><figure class="svgfig"><img src="assets/img/px4_mc_control_arch.jpg" alt="PX4 多旋翼级联控制结构图" style="width:100%;background:#fff;border-radius:6px"><figcaption>PX4 官方的多旋翼控制结构图。Image: PX4 User Guide, CC BY 4.0</figcaption></figure>`)}

<h2>一条 CTBR 指令怎么走</h2>
<p class="lead1">把一条真实的指令放进 PX4，看它经过哪些模块、每一步算出什么数。</p>
<p><span class="term">offboard</span> 模式：让机外的电脑给 PX4 发目标。本课程的外部控制器发的是 <span class="term">CTBR</span> 指令：总推力 + 三个机体角速度（英文 Collective Thrust and Body Rates 的缩写）。</p>
<div id="walk6"></div>
<div id="v3d6"></div>

<h2>动手：从哪一层接手</h2>
<div id="p6"></div>
<div id="d6"></div>

<h2>动手：指令断了会怎样</h2>
<p class="lead1">伴随计算机的指令要一直发。断了超过 1 秒，PX4 就启动失效保护。</p>
<p><span class="term">失效保护</span>（failsafe）：出问题时（指令断了、遥控信号丢了、电量低……）PX4 自动采取的保底动作。offboard 指令多久没来算“断了”，由参数 COM_OF_LOSS_T 决定，出厂 1.0 s；断了以后做什么，由 COM_OBL_RC_ACT 决定，出厂是切到位置模式（原地悬停）。</p>
<div id="p6b"></div>
<div id="d6b"></div>
${K.more('展开：其他失效保护（v1.18 出厂值）', `<div class="tblwrap"><table class="tbl">
<tr><th>情况</th><th>多久算“丢了”</th><th>出厂动作</th></tr>
<tr><td>offboard 指令断了</td><td>COM_OF_LOSS_T = 1.0 s</td><td>COM_OBL_RC_ACT = 0：切到位置模式（原地悬停）</td></tr>
<tr><td>遥控器信号断了</td><td>COM_RC_LOSS_T = 0.5 s</td><td>NAV_RCL_ACT = 2：返航</td></tr>
<tr><td>地面站数据链断了</td><td>COM_DL_LOSS_T = 10 s</td><td>NAV_DLL_ACT = 0：不动作</td></tr>
<tr><td>电量低</td><td>BAT_LOW_THR 15%、BAT_CRIT_THR 7%、BAT_EMERGEN_THR 5%</td><td>COM_LOW_BAT_ACT = 0：只警告</td></tr>
</table></div><ul>
<li>出厂值核对自 PX4 v1.18 的 commander 参数文件和官方参数表。动作选项还有悬停、降落、返航、锁定电机等；电子围栏（GF_ACTION）等其他检查见官方 Safety 页面。</li>
<li>返航、降落、悬停这类失效保护动作，PX4 默认先悬停 COM_FAIL_ACT_T = 5 s，给人反应的时间。</li>
<li>如果要切去的模式进不去（比如没有可靠的位置估计，位置模式不可用），PX4 会退到更保守的模式。具体的退化顺序和是否接有遥控器有关，本章没有逐条核对，请以官方文档为准。</li>
</ul>`)}

<h2>和 PX4 说话的两条路</h2>
<p class="lead1">伴随计算机上的程序要和 PX4 说话，有两条路。</p>
<p><b>路线 A</b>：<span class="term">ROS 2</span>（第 2 章提过的机器人软件框架；“节点”就是 ROS 2 里的一个程序）通过 <span class="term">uXRCE-DDS</span> 直接读写 PX4 里的 uORB 话题：PX4 里跑一个客户端（uxrce_dds_client），伴随计算机上跑一个代理（agent）帮忙转发。<b>路线 B</b>：<span class="term">MAVLink</span>，无人机领域通用的消息格式，地面站也用它；伴随计算机上常用 MAVSDK 或 MAVROS 这两个程序库收发。两条路进了 PX4，最后都变成 uORB 话题。</p>
<div id="stComms"></div>
${K.more('展开：MAVLink 和 uXRCE-DDS；PX4 官方示意图', `<p><b>MAVLink</b> 是无人机领域通用的轻量消息协议，地面站和很多工具都用它；伴随计算机上常用 MAVSDK 或 MAVROS 收发。<b>uXRCE-DDS</b>（PX4 v1.14 起）让 ROS 2 直接看到 PX4 的 uORB 话题：PX4 里跑一个客户端，伴随计算机上跑一个代理（agent），话题名形如 /fmu/in/…（发给 PX4）和 /fmu/out/…（PX4 发出来）；ROS 2 那边只依赖 px4_msgs 消息定义，两边版本要一致。offboard 时 offboard_control_mode 至少每秒发 2 次。</p>
<figure class="svgfig"><img src="assets/img/px4_arch_fc_companion.svg" alt="飞控板与伴随计算机示意图" style="width:100%;background:#fff;border-radius:6px"><figcaption>飞控板 + 伴随计算机的典型连接。Image: PX4 User Guide, CC BY 4.0</figcaption></figure>`)}

<h2>和前后章的关系</h2>
<div id="rel6"></div>

<h2>参数：前缀告诉你属于谁</h2>
<p class="lead1">PX4 的参数很多，名字的前缀告诉你它属于哪个模块。</p>
<p><span class="term">参数</span>就是程序里可以改的数（增益、上限、超时时间……），在地面站 QGroundControl 里查看和修改。卡片里的 P、I、D 是角速度环三项的增益（“一条 CTBR 指令怎么走”那一节提过）。<b>试一试</b>：把下面的开关切到“CTBR”，看哪些卡片变灰：它们所属的环不跑了，改它们没有用。</p>
<div id="par6"></div>
<div id="parT"></div>
${K.more('展开：参数前缀表（v1.18 出厂值）', `<div class="tblwrap"><table class="tbl">
<tr><th>前缀</th><th>属于谁</th><th>例子（v1.18 出厂值）</th></tr>
<tr><td>MPC_*</td><td>多旋翼位置控制（位置环、速度环）</td><td>MPC_XY_P = 0.95；MPC_XY_VEL_MAX = 12 m/s；MPC_TILTMAX_AIR = 45°；MPC_THR_HOVER（悬停推力）</td></tr>
<tr><td>MC_*</td><td>多旋翼姿态环、角速度环</td><td>MC_PITCH_P = 4.0；MC_PITCHRATE_P = 0.15；MC_PITCHRATE_MAX = 220°/s</td></tr>
<tr><td>EKF2_*</td><td>状态估计（第 5 章）</td><td>EKF2_HGT_REF = 1（卫星定位）；EKF2_EV_CTRL（融合动捕 / 视觉）</td></tr>
<tr><td>COM_*、NAV_*</td><td>commander、navigator：模式、解锁、失效保护</td><td>COM_OF_LOSS_T = 1.0 s</td></tr>
<tr><td>CA_*、IMU_*、BAT_*</td><td>电机分配几何、IMU 频率和滤波、电池</td><td>IMU_GYRO_RATEMAX；CA_ROTOR0_PX（电机位置）</td></tr>
</table></div><p>参数在地面站 QGroundControl 里查看和修改。</p>`)}
${K.more('展开：发 CTBR 时哪些参数还起作用', `<p>参数只在它所属的环开着时起作用。发 CTBR 时，位置环、速度环、姿态环关着，所以 MPC_XY_P、MC_PITCH_P 这些增益<b>不起作用</b>；角速度环的 MC_*RATE_P / I / D 和电机分配仍然起作用。容易忽略的一点：MC_PITCHRATE_MAX 这类角速度上限是在姿态环里加的，发 CTBR 时姿态环不跑，这个上限也就不管用了（核对自 PX4 v1.18 的 mc_att_control / mc_rate_control 源码）。</p>`)}
${K.ours('')}

<h2>小测验</h2>
<div id="key6"></div>
<div id="q6"></div>

<h2>延伸阅读</h2>
<ul>
<li>L. Meier, D. Honegger, M. Pollefeys, 2015. PX4: A Node-Based Multithreaded Open Source Robotics Framework for Deeply Embedded Platforms. <i>IEEE ICRA</i>.</li>
<li>PX4 官方文档：Offboard 模式。<a href="https://docs.px4.io/main/en/flight_modes/offboard.html">docs.px4.io/…/offboard.html</a></li>
<li>PX4 官方文档：控制器结构图。<a href="https://docs.px4.io/main/en/flight_stack/controller_diagrams.html">docs.px4.io/…/controller_diagrams.html</a></li>
<li>PX4 官方文档：uORB、ROS 2 用户指南。<a href="https://docs.px4.io/main/en/middleware/uorb.html">uorb.html</a>，<a href="https://docs.px4.io/main/en/ros2/user_guide.html">ros2/user_guide.html</a></li>
<li>PX4 官方文档：Safety（失效保护）和参数表。<a href="https://docs.px4.io/main/en/config/safety.html">safety.html</a>，<a href="https://docs.px4.io/main/en/advanced_config/parameter_reference.html">parameter_reference.html</a></li>
</ul>
<p class="credits" style="font-size:13px;color:var(--soft)">图片与模型：Pixhawk 6C 照片、PX4 架构图、多旋翼控制结构图、飞控 + 伴随计算机示意图 — PX4 User Guide, CC BY 4.0；X500 三维模型 — PX4-gazebo-models x500，© 2022 Rudis Laboratories，BSD-3-Clause（NXP HoverGames 机架，桨按 10 英寸缩放）。</p>`;

/* page 0: cover */
K.hook(el.querySelector('#hook6'), { title: '第 6 章 · PX4 飞控软件',
  lead: 'PX4：跑在飞控板上的开源飞控软件。越往里的环，算得越快。',
  stats: [{ v: 800, unit: '次/秒', label: '角速度环（Pixhawk）' }, { v: 200, unit: '次/秒', label: '姿态环（约）' }, { v: 100, unit: '次/秒', label: '位置环（约）' }],
  visual: 'x500', model3d: { view: { az: -0.75, el: 0.5, dist: 1.2 } } });

/* page 1: hardware / software stack */
stage(el.querySelector('#stHW'), { svg: figHW, title: '飞控板是硬件，PX4 是跑在上面的软件', steps: [
  { t: '飞控板：处理器、IMU、气压计（第 1 章）', on: ['.hw-photo', '.hw-hw'] },
  { t: '实时操作系统 NuttX，让模块按时运行', on: '.hw-os' },
  { t: 'PX4：许多模块，开源（BSD 3-Clause）', on: '.hw-px4' },
  { t: '外面接传感器、电调、遥控器、地面站、伴随计算机', on: '.hw-ext' } ] });

/* page 2: a message hopping through uORB */
stage(el.querySelector('#stUORB'), { svg: figUORB, title: '一次控制里，消息怎么走', steps: [
  { t: 'sensors 发布 IMU 读数', on: '.r0', dot: '.hop0' },
  { t: 'ekf2 订阅它，发布估计值（第 5 章）', on: '.r1', dot: '.hop1' },
  { t: '位置环发布想要的姿态 + 推力', on: '.r2', dot: '.hop2' },
  { t: '姿态环发布想要的角速度', on: '.r3', dot: '.hop3' },
  { t: '角速度环发布力矩和推力', on: '.r4', dot: '.hop4' },
  { t: '电机分配发布 4 个电机指令 → 电调', on: '.r5', dot: '.hop5' },
  { t: '目标从哪来：PX4 自己的模式，或外部电脑', on: '.fmm', dot: '.hopT' },
  { t: 'commander 决定哪几个环开着', on: '.cmd' } ] });

/* page 3: flight-mode tiles + which loop the stick feeds */
const modesW = K.tiles(el.querySelector('#modes6'), [
  { icon: 'rotate-360', title: 'Acro 特技', text: '摇杆 → 角速度；松杆停转，不回平。' },
  { icon: 'adjustments', title: 'Stabilized 自稳', text: '摇杆 → 倾角；油门直接给推力。' },
  { icon: 'arrows-move', title: 'Altitude 定高', text: '油门 → 爬升速度；松杆定高，会随风漂。' },
  { icon: 'map-pin', title: 'Position 定点', text: '摇杆 → 水平速度；松杆原地悬停。' },
  { icon: 'route', title: '自动模式', text: '起飞、降落、悬停、返航、按航线飞。' },
  { icon: 'cpu', title: 'Offboard 机外控制', text: '机外的电脑（伴随计算机）发目标，可以从任意一环接手（本章后半部分）。' } ]);
const stripBox = el.querySelector('#strip6');
const showMode = k => { stripBox.innerHTML = K.fig(modeStrip(MODEFEED[k][0], MODEFEED[k][1]), ''); };
showMode(3);
(modesW ? modesW.querySelectorAll('.uq-tile') : []).forEach((t, k) => { t.addEventListener('pointerenter', () => showMode(k)); t.addEventListener('click', () => showMode(k)); t.addEventListener('focus', () => showMode(k)); });

/* page 4: loop chain with heartbeats */
stage(el.querySelector('#stLoops'), { svg: figLoops, title: '每一环把“想要的”交给里面一环', steps: [
  { t: '位置环、速度环：约 100 次/秒，跟着 EKF2 的输出', on: '.lp-out', dot: ['.la0', '.la1', '.la2'] },
  { t: '姿态环：约 200 次/秒', on: '.lp-att', dot: '.la3' },
  { t: '角速度环 + 电机分配：Pixhawk 上可到 800 次/秒', on: '.lp-rate', dot: ['.la4', '.la5'] } ] });

/* page 5: walkthrough + 3D inset of the motor split */
K.steps(el.querySelector('#walk6'), { title: '用数字走一遍：一条 CTBR 指令在 PX4 里怎么走', steps: walk });
const v3 = K.drone3d ? K.drone3d(el.querySelector('#v3d6'), { model: 'x500', axes: true, numbers: true, arrows: true, ratio: '16 / 6', hint: '拖动旋转视角',
  view: { az: -1.9, el: 0.3, dist: 1.1 }, hud: () => `<span>前两个 <b>${U_FRONT.toFixed(3)}</b></span><span>后两个 <b>${U_REAR.toFixed(3)}</b></span><span>→ 低头</span>` }) : null;
if (v3) v3.set({ pitch: -8, thrust: [U_FRONT, U_REAR, U_FRONT, U_REAR] });

/* page 9: relation tiles */
K.tiles(el.querySelector('#rel6'), [
  { title: '第 1 章：飞控板 = PX4 的硬件', text: 'Pixhawk 上跑 NuttX + PX4。', href: '#c1', go: '回顾第 1 章' },
  { title: '第 2 章：NED / FRD', text: 'offboard 指令用的坐标系。', href: '#c2', go: '回顾第 2 章' },
  { title: '第 3 章：混控', text: '= control_allocator 模块。', href: '#c3', go: '回顾第 3 章' },
  { title: '第 4 章：模型参数', text: 'MPC_THR_HOVER、CA_ROTOR* 电机位置。', href: '#c4', go: '回顾第 4 章' },
  { title: '第 5 章：状态估计', text: '= ekf2 模块。', href: '#c5', go: '回顾第 5 章' },
  { icon: 'route', title: '接下来：第二部分', text: '每一环怎么设计、怎么调。' } ]);

/* page 10: parameter families with a "我发 CTBR" toggle */
const parW = K.tiles(el.querySelector('#par6'), [
  { icon: 'map-pin', title: 'MPC_ 位置控制', text: 'MPC_XY_P 0.95 · MPC_XY_VEL_MAX 12 m/s · MPC_TILTMAX_AIR 45°' },
  { icon: 'adjustments', title: 'MC_ 姿态环', text: 'MC_PITCH_P 4.0 · MC_PITCHRATE_MAX 220°/s（在姿态环里限幅）' },
  { icon: 'rotate-360', title: 'MC_*RATE_ 角速度环', text: 'MC_PITCHRATE_P 0.15 · I 0.2 · D 0.003' },
  { icon: 'eye', title: 'EKF2_ 状态估计', text: 'EKF2_HGT_REF 1（卫星定位）' },
  { icon: 'alert-triangle', title: 'COM_ / NAV_ 模式与失效保护', text: 'COM_OF_LOSS_T 1.0 s' },
  { icon: 'propeller', title: 'CA_ 电机分配', text: 'CA_ROTOR0_PX 等电机位置' } ]);
const parTiles = parW ? [...parW.querySelectorAll('.uq-tile')] : [];
const ACTIVE_CTBR = [false, false, true, true, true, true];
K.seg(el.querySelector('#parT'), { label: '你发的指令', options: [['pos', '位置指令（PX4 全部的环都跑）'], ['ctbr', 'CTBR（只剩角速度环）']], value: 'pos',
  on: v => parTiles.forEach((t, k) => { t.style.transition = 'opacity .3s, filter .3s'; t.style.opacity = v === 'ctbr' && !ACTIVE_CTBR[k] ? 0.3 : 1; t.style.filter = v === 'ctbr' && !ACTIVE_CTBR[k] ? 'grayscale(1)' : ''; }) });

/* page 11: key tiles */
K.tiles(el.querySelector('#key6'), [
  { icon: 'topology-star-3', title: '模块 + uORB', text: '模块之间发布 / 订阅消息，不直接调用。' },
  { icon: 'gauge', stat: { v: 800, unit: '次/秒' }, title: '越往里越快', text: '发 CTBR 时 PX4 只跑角速度环和电机分配。' },
  { icon: 'clock', title: '断联 > 1 s ⇒ 失效保护', text: 'MAVLink 或 uXRCE-DDS 的指令要持续发。' },
  { title: '回到第 5 章：EKF2', text: '估计值从 ekf2 模块来。', href: '#c5', go: '回顾第 5 章' } ]);

/* page 8: two communication routes */
stage(el.querySelector('#stComms'), { svg: figComms, title: '伴随计算机和 PX4 之间的两条路', steps: [
  { t: '路线 A：ROS 2 → uXRCE-DDS 代理 → PX4 里的客户端', on: '.rA', dot: '.pA' },
  { t: '路线 B：MAVSDK / MAVROS → MAVLink → mavlink 模块', on: '.rB', dot: '.pB' },
  { t: '两条路最后都变成 PX4 里的 uORB 话题', on: '.uorb' } ] });

/* ---------- demo 1: pick a setpoint type (buttons or click a block in the figure) ---------- */
const d = K.demo(el.querySelector('#d6'), '动手', '选一种指令，看 PX4 还剩哪几环',
  '点按钮，或直接点图里的方块：外部电脑从那一层接手。<b>试一试</b>：从“位置”一路点到“直接给电机”，看灰掉的方块（外部电脑自己算）越来越多，亮着的（PX4 还在跑）越来越少；下面的表说明你要自己负责什么。');
const ctl = K.box(d, 'controls');
const typ = K.seg(ctl, { label: '外部电脑发的指令类型', options: [['pos', '位置'], ['vel', '速度'], ['acc', '加速度'], ['att', '姿态 + 推力'], ['ctbr', 'CTBR'], ['tt', '推力 + 力矩'], ['act', '直接给电机']], value: 'ctbr', on: () => paint() });
const fig = K.box(d, 'cvs');
const info = K.box(d, 'tblwrap');
fig.addEventListener('click', e => { const g = e.target.closest('[data-k]'); if (g) typ.set(g.dataset.k); });
function paint() {
  const T = TYPES[typ.v];
  fig.innerHTML = K.fig(typeSvg(typ.v), '');
  info.innerHTML = `<table class="tbl"><tr><th style="width:9em">你发什么</th><td>${T.what}</td></tr><tr><th>PX4 还替你做</th><td>${T.px4}</td></tr><tr><th>你得自己负责</th><td>${T.you}</td></tr></table>` +
    K.more('展开：消息名、需要的估计', `<table class="tbl"><tr><th style="width:9em">ROS 2 消息</th><td>${T.ros}，配合 offboard_control_mode 里对应的开关（至少每秒 2 次）</td></tr><tr><th>MAVLink 消息</th><td>${T.mav}</td></tr><tr><th>PX4 需要的估计</th><td>${T.est}</td></tr></table>`);
}
paint();
K.predict(el.querySelector('#p6'), { q: '发 CTBR 时，把姿态环增益 MC_PITCH_P 调大一倍，飞机会怎样？', options: ['姿态更“硬”', '没有变化', '姿态更“软”'], answer: 1,
  hint: '发 CTBR 时，PX4 里还剩哪几环在跑？', reveal: '对：发 CTBR 时姿态环根本不跑，它的增益不起作用。下面点一点各种指令类型。', onReveal: () => typ.set('ctbr') });
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>它不是飞行仿真，只是示意 PX4 的逻辑。哪些环开着、要哪种估计、对应哪个消息，按 PX4 官方 offboard 文档的表和 v1.18 源码。');

/* ---------- demo 2: stream the setpoint, stop it, watch the offboard-loss failsafe ---------- */
const d2 = K.demo(el.querySelector('#d6b'), '动手', '指令断了，PX4 怎么办',
  '橙色竖线是发出的指令。<b>试一试</b>：点“停止发送”，或把频率拉到最低（0.5 Hz = 2 秒一条），看超过 1 秒没有指令时“PX4 当前模式”怎么变；再点“恢复发送”，然后点“重新切回 Offboard”。');
const ctl2 = K.box(d2, 'controls');
const RATES = [0.5, 2, 5, 10, 50, 125, 250];
const sR = K.slider(ctl2, { id: 'c6-r', label: '发送频率', min: 0, max: RATES.length - 1, step: 1, value: 5, fmt: v => RATES[v] + ' Hz' });
const br = K.box(ctl2, 'btnrow');
let sending = true, mode = 'off', t = 0, lastPkt = 0, nextPkt = 0, pkts = [];
const bStop = K.btn(br, '停止发送', () => { sending = !sending; bStop.textContent = sending ? '停止发送' : '恢复发送'; if (sending) nextPkt = t; }, 'primary');
K.btn(br, '重新切回 Offboard', () => { if (t - lastPkt < 1.0) mode = 'off'; });
const cv = K.canvas(d2, 0.2, 130);
if (K.glow) K.glow(cv);
const tl = K.telemetry ? K.telemetry(d2, [{ key: 'gap', label: '距上一条指令', unit: 'ms', fmt: v => v.toFixed(0), warn: v => v > 1000 ? 'bad' : v > 500 ? 'warn' : '' },
  { key: 'mode', label: 'PX4 当前模式' }, { key: 'tgt', label: 'PX4 正在用的目标' }]) : null;
const ro = tl ? null : K.box(d2, 'readout');
K.predict(el.querySelector('#p6b'), { q: '伴随计算机停发 0.5 秒，PX4 会怎样？', options: ['继续用最后收到的那条指令', '立刻切到位置模式', '立刻锁定电机'], answer: 0,
  hint: '超时参数 COM_OF_LOSS_T 出厂是 1.0 s。', reveal: '对：不到 1.0 s 都还算在线，PX4 用最后一条指令。超过 1.0 s 才进入失效保护，下面试试。' });
K.loop(dt => {
  t += dt;
  const rate = RATES[sR.v];
  if (sending && t >= nextPkt) { pkts.push(t); lastPkt = t; nextPkt = t + 1 / rate; }
  if (nextPkt - t > 1 / rate) nextPkt = t + 1 / rate;
  pkts = pkts.filter(p => p > t - 4);
  const gap = t - lastPkt;
  if (mode === 'off' && gap > 1.0) mode = 'lost';
  if (!cv.wrap.offsetParent) return;
  const c = K.col(), a = cv.fit(), ctx = a.ctx, W = a.w, H = a.h, X = s => 10 + (s - (t - 4)) / 4 * (W - 20);
  ctx.strokeStyle = c.line; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(10, H - 34); ctx.lineTo(W - 10, H - 34); ctx.stroke();
  for (let s = Math.ceil(t - 4); s <= t; s++) K.text(ctx, (s - t).toFixed(0) + ' s', X(s), H - 16, c.soft, '11px ui-monospace, monospace', 'center');
  if (rate >= 50 && sending) { ctx.fillStyle = c.warn; ctx.globalAlpha = 0.35; const p0 = Math.max(t - 4, pkts.length ? pkts[0] : t); ctx.fillRect(X(p0), H - 74, X(lastPkt) - X(p0), 36); ctx.globalAlpha = 1; }
  ctx.strokeStyle = c.warn; ctx.lineWidth = 1.5; pkts.forEach(p => { ctx.beginPath(); ctx.moveTo(X(p), H - 74); ctx.lineTo(X(p), H - 38); ctx.stroke(); });
  if (gap > 0.05) { ctx.fillStyle = gap > 1 ? c.bad : c.soft; ctx.globalAlpha = 0.18; ctx.fillRect(X(lastPkt), H - 80, X(t) - X(lastPkt), 46); ctx.globalAlpha = 1; }
  const l1 = Math.max(lastPkt + 1, t - 4); if (gap > 1) { ctx.strokeStyle = c.bad; ctx.setLineDash([4, 4]); ctx.beginPath(); ctx.moveTo(X(l1), H - 96); ctx.lineTo(X(l1), H - 34); ctx.stroke(); ctx.setLineDash([]); K.text(ctx, '超过 1 s', X(l1) + 4, H - 86, c.bad, '12px "Noto Sans SC", sans-serif', 'left'); }
  K.text(ctx, '最近 4 秒发出的指令（右端是现在）', 10, 16, c.soft, '12px "Noto Sans SC", sans-serif', 'left');
  const modeTxt = mode === 'lost' ? '位置模式（offboard 丢失）' : 'Offboard', tgtTxt = mode === 'lost' ? '原地悬停（PX4 自己的）' : gap > 0.05 ? '最后收到的那条' : '刚收到的';
  if (tl) tl.set({ gap: gap * 1000, mode: modeTxt, tgt: tgtTxt });
  else ro.innerHTML = `<span>距上一条指令 <b>${(gap * 1000).toFixed(0)} ms</b></span><span>模式 <b>${modeTxt}</b></span><span>目标 <b>${tgtTxt}</b></span>`;
});
K.box(d2, 'assume', '<b>这个实验做了哪些简化：</b>只示意逻辑。失效保护只演示“offboard 丢失”这一种，用 v1.18 出厂值 COM_OF_LOSS_T = 1.0 s、COM_OBL_RC_ACT = 0（位置模式）；真机上还和是否接遥控器、有没有可靠的位置估计有关。指令恢复以后，PX4 不会自己切回 offboard，要重新切模式（按“重新切回 Offboard”）。');

K.texAll(el);

K.quiz(el.querySelector('#q6'), 'c6', [
  { q: 'PX4 和 Pixhawk 是什么关系？', o: ['是同一个东西的两个名字', 'PX4 是飞控软件，Pixhawk 是可以运行它的飞控板（硬件）', 'Pixhawk 是 PX4 里的一个模块', 'PX4 是地面站软件'], a: 1,
    e: 'PX4 是开源的飞控软件；Pixhawk 是一类开放标准的飞控板，PX4 跑在它上面（也能跑在 Linux 和仿真里）。地面站软件是 QGroundControl。' },
  { q: 'PX4 里的 ekf2 模块怎么把估计值交给控制器？', o: ['直接调用控制器的函数', '发布到 uORB 话题（如 vehicle_attitude），控制器订阅它', '写到 SD 卡，控制器再读', '通过 MAVLink 发给控制器'], a: 1,
    e: 'uORB 是 PX4 内部的发布 / 订阅机制：发布者把最新结果放到有名字的话题上，订阅者拿最新一条。MAVLink 是和外部（地面站、伴随计算机）通信用的。' },
  { q: 'offboard 模式下发 CTBR（总推力 + 机体角速度）指令，PX4 还在跑哪些？', o: ['位置环到电机分配全部', '速度环、姿态环、角速度环', '只有角速度环和电机分配', '什么都不跑，直接给电机'], a: 2,
    e: '外部控制器替代了位置、速度、姿态三层；PX4 只剩最里面的角速度环和电机分配。所以 MPC_* 的增益此时不起作用，MC_*RATE_* 仍起作用。' },
  { q: '多旋翼的控制环里，哪一个最快？', o: ['位置环', '速度环', '姿态环', '角速度环'], a: 3,
    e: '越往里越快：位置 / 速度环约 100 Hz，姿态环约 200 Hz，角速度环在 Pixhawk 上可到 800 Hz。为什么要这样安排，第二部分讲。' },
  { q: 'offboard 模式下伴随计算机停止发送指令，出厂参数下会发生什么？', o: ['PX4 一直用最后那条指令飞下去', '立刻锁定电机', '超过 COM_OF_LOSS_T（1.0 s）后判定 offboard 丢失，按 COM_OBL_RC_ACT 切到位置模式', '自动降落到原地'], a: 2,
    e: '1 秒以内 PX4 继续用最后一条指令，但不会“一直”用下去；超过 COM_OF_LOSS_T 就进入 offboard 丢失失效保护，出厂动作是切到位置模式（原地悬停），不是锁电机，也不是降落。指令恢复后要重新切回 offboard。' },
  { q: '想用 ROS 2 直接收发 PX4 的话题，用的是什么？', o: ['uXRCE-DDS：PX4 里的客户端 + 伴随计算机上的代理', 'QGroundControl', 'NuttX', 'logger 模块'], a: 0,
    e: 'PX4 v1.14 起用 uXRCE-DDS 连接 ROS 2，话题名形如 /fmu/in/…、/fmu/out/…。另一条路是 MAVLink（MAVSDK、MAVROS）。' },
]);
} });

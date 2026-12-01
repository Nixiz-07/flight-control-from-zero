K.add({ id: 'c0', num: 0, title: '一架自主无人机的全貌', sub: '感知 → 状态估计 → 规划 → 控制 → 电机：每一层做什么、多快', render(el) {
const S = K.S;
/* Numbers of this chapter.
   Loop rates: PX4 v1.18 parameter defaults (release/1.18 yaml files): IMU_GYRO_RATEMAX 400 Hz (rate loop),
   IMU_INTEG_RATE 200 Hz (attitude loop), EKF2_PREDICT_US 10000 us (EKF2 100 Hz, so the position loop that runs on
   every new estimate is 100 Hz), COM_OF_LOSS_T 1.0 s.  Camera / LiDAR / replanning rates are typical values only.
   Walkthrough: same demo aircraft as chapter 3 (m = 2.74 kg, max thrust 4 x 13.1 N = 1.95 x weight); a minimum-jerk
   2 m move in 2 s: peak speed 1.875 m/s at 1 s, peak acceleration 2.887 m/s^2 at 0.423 s -> tilt 16.4 deg, 28.0 N.
   Per-rotor 7.0 N -> about 7210 rpm by the AIR2216II KV920 + T1045 datasheet (4S, interpolated). */
const M = 2.74, G = K.g, W = M * G, TMAX = 4 * 13.1;
const D = 2, T = 2;
const mjx = t => { const u = t / T; return D * (10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5); };
const mjv = t => { const u = t / T; return D / T * (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4); };
const mja = t => { const u = t / T; return D / T / T * (60 * u - 180 * u ** 2 + 120 * u ** 3); };
const tPk = T * (3 - Math.sqrt(3)) / 6, aPk = mja(tPk), thPk = K.deg(Math.atan(aPk / G)), TPk = W / Math.cos(Math.atan(aPk / G));
const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);

/* the five layers (used by the figure, the walkthrough strip and the clickable demo) */
const LAY = [
  { k: 'per', n: '感知', en: 'perception', inp: '相机图像、激光雷达点云', out: '障碍物在哪、地图', hz: '10–30 Hz', hzn: '典型值', where: '伴随计算机', ch: '不在第一部分（本课程以控制为主）', ex: '相机每秒 30 帧，每帧找出前方 3 m 处有一根柱子。' },
  { k: 'est', n: '状态估计', en: 'state estimation', inp: 'IMU、GPS、气压计、磁力计…', out: '位置、速度、姿态、角速度', hz: '100 Hz', hzn: 'PX4 EKF2', where: '飞控板（PX4）', ch: '第 5 章；姿态怎么表示在第 2 章', ex: 'EKF2 每 10 ms 给出一次：“现在在 (0, 0, 2) m，速度 0，机身水平”。' },
  { k: 'pla', n: '规划', en: 'planning', inp: '地图 + 目标 + 当前状态', out: '一条随时间的轨迹', hz: '1–10 Hz', hzn: '重规划，典型值', where: '伴随计算机', ch: '后面的部分（控制方法）', ex: '算出 2 s 内平滑地前进 2 m 的曲线，再每 10 ms 取一个点发下去。' },
  { k: 'ctl', n: '控制', en: 'control', inp: '轨迹上的点 + 当前状态', out: '总推力 + 三个力矩', hz: '100 / 200 / 400', hzn: '位置 / 姿态 / 角速度环', where: '飞控板（PX4）或伴随计算机', ch: '第 3、6 章打基础，第二部分细讲', ex: '要向前加速 2.9 m/s²：前倾 16.4°，总推力 28.0 N。' },
  { k: 'mot', n: '电调 + 电机', en: 'ESC + motor', inp: '每个电机的油门指令', out: '桨的转速 → 推力', hz: '400 Hz', hzn: '指令更新，跟着角速度环', where: '机臂上的电调、电机、桨', ch: '第 1 章（硬件）、第 3 章（推力）、第 4 章（电机延迟）', ex: '每个电机约 7.0 N，按电机数据表约 7200 转/分。' },
];

/* motion helpers (CSS hooks .pop / .draw run when the page opens) */
const pop = (s, d) => `<g class="pop" style="--d:${d}s">${s}</g>`;
const drawA = (s, d) => s.replace(/<(line|polyline|path) /, `<$1 pathLength="1" style="--d:${d}s" `).replace('class="sv-l-', 'class="draw sv-l-');

/* ---------- hook: the five layers in a row, a signal running through them, the loop closing ---------- */
const HX = i => 20 + i * 160, HW = 130;
const HOOKSUB = ['看周围', '我在哪', '怎么走', '出多大力', '转起来'];
const figHook = S.svg(820, 290,
  LAY.map((L, i) => pop(S.text(HX(i) + HW / 2, 30, L.hz, 'sv-n') + S.text(HX(i) + HW / 2, 48, i === 3 ? '位置 / 姿态 / 角速度' : L.hzn, 'sv-s') +
    S.box(HX(i), 64, HW, 70, L.n, HOOKSUB[i], i === 1 || i === 3 ? 'hl' : ''), 0.15 + i * 0.22)).join('') +
  [0, 1, 2, 3].map(i => drawA(S.arrow(HX(i) + HW, 99, HX(i + 1) - 2, 99, { c: 'acc' }), 0.4 + i * 0.22)).join('') +
  pop(`<path d="M${HX(4) + HW / 2} 136 V 226 H ${HX(1) + HW / 2} V 138" class="sv-l-soft" fill="none" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/>` +
    S.text(410, 250, '电机一动，传感器量到新的运动 → 回到状态估计：闭环', 'sv-s'), 1.05) +
  `<circle r="7" class="sv-fill-acc"><animateMotion dur="2.6s" repeatCount="indefinite" path="M${HX(0) + HW / 2} 99 H ${HX(4) + HW / 2}"/></circle>` +
  `<circle r="6" class="sv-fill-b" opacity=".8"><animateMotion dur="2.6s" begin="-1.3s" repeatCount="indefinite" path="M${HX(4) + HW / 2} 136 V 226 H ${HX(1) + HW / 2} V 138"/></circle>` +
  S.text(410, 282, '上面一行：每秒算几次（Hz）。蓝绿色两层跑在飞控板上。', 'sv-s'),
  '五层接力：感知、状态估计、规划、控制、电调和电机，信号一路传下去，再由传感器闭环');

/* ---------- figure 1: the stack, top to bottom (compact: the stage cards carry inputs and outputs) ---------- */
const RY = i => 20 + i * 70, BX = 70, BW = 300, BH = 50;
const figStack = S.svg(420, 380,
  LAY.map((L, i) => `<g class="L${i}">` + S.box(BX, RY(i), BW, BH, L.n, L.hz + ' · ' + L.hzn, i === 1 || i === 3 ? 'hl' : '') + '</g>' +
    (i < 4 ? `<g class="A${i}">` + S.arrow(BX + BW / 2, RY(i) + BH, BX + BW / 2, RY(i + 1) - 2, { c: 'acc' }) + '</g>' : '')).join('') +
  `<g class="loop"><path d="M${BX} ${RY(4) + 25} h-40 V${RY(1) + 25} h36" class="sv-l-soft" fill="none" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/></g>` +
  S.text(BX + BW / 2, 372, '虚线：传感器量到新的运动，回到状态估计（闭环）', 'sv-s'),
  '自主无人机的五层：感知、状态估计、规划、控制、电调和电机');

/* ---------- figure 2: which computer runs what ---------- */
const figWhere = S.svg(820, 300,
  `<g class="G0">` + pop(`<rect x="16" y="40" width="230" height="150" rx="12" class="sv-box b"/>` + S.text(131, 30, '伴随计算机（机载电脑）', 'sv-t') +
    S.box(36, 60, 190, 50, '感知', '', 'b') + S.box(36, 124, 190, 50, '规划', '', 'b'), 0.1) + '</g><g class="G1">' +
  pop(`<rect x="300" y="40" width="250" height="150" rx="12" class="sv-box px"/>` + S.text(425, 30, '飞控板（如 Pixhawk）+ PX4 软件', 'sv-t') +
    S.box(320, 60, 210, 50, '状态估计', 'EKF2', 'hl') + S.box(320, 124, 210, 50, '控制', '位置 → 姿态 → 角速度', 'hl'), 0.45) + '</g><g class="G2">' +
  pop(`<rect x="604" y="40" width="200" height="150" rx="12" class="sv-box"/>` + S.text(704, 30, '机臂上 × 4', 'sv-t') +
    S.box(624, 60, 160, 50, '电调（ESC）', '') + S.box(624, 124, 160, 50, '电机 + 桨', ''), 0.8) + '</g>' +
  '<g class="Lset">' + S.arrow(246, 149, 318, 149, { c: 'b' }) + '</g>' + S.text(272, 210, '设定值（MAVLink / ROS 2）', 'sv-s b') +
  '<g class="Lthr">' + S.arrow(550, 149, 622, 85, { c: 'acc' }) + '</g>' + S.text(586, 98, '油门', 'sv-s acc') + S.arrow(704, 110, 704, 122) +
  pop(S.box(36, 226, 190, 56, '相机 / 激光雷达', '看外面') + S.arrow(131, 226, 131, 192) +
    S.box(320, 226, 210, 56, 'IMU、GPS、气压计…', '量自己（第 5 章）') + S.arrow(425, 226, 425, 192) +
    S.box(624, 226, 160, 56, '遥控器 / 地面站', '人随时可接管', 'dim') + S.path([[624, 254], [580, 254], [580, 200], [552, 186]], { dash: 1 }), 1.2),
  '感知和规划算得重，放在伴随计算机；估计和控制要快且可靠，放在飞控板');

/* ---------- figure 3: rates on a 50 ms time line (ticks pop in, row by row) ---------- */
const TX0 = 200, TX1 = 750, msPx = (TX1 - TX0) / 50;
const tickRow = (y, hz, lab, sub, cls, d0) => {
  let b = S.text(TX0 - 14, y + 4, lab, 'sv-t', 'end') + S.text(TX0 - 14, y + 20, sub, 'sv-s', 'end') + `<line x1="${TX0}" y1="${y}" x2="${TX1}" y2="${y}" class="sv-l-grid"/>`;
  let k = 0;
  for (let t = 0; t < 50 - 1e-9; t += 1000 / hz) b += `<line x1="${(TX0 + t * msPx).toFixed(1)}" y1="${y - 11}" x2="${(TX0 + t * msPx).toFixed(1)}" y2="${y + 11}" class="sv-l-${cls} pop" style="stroke-width:2.5;--d:${(d0 + 0.03 * k++).toFixed(2)}s"/>`;
  return b + pop(S.text(TX1 + 6, y + 4, Math.round(50 * hz / 1000) + ' 次', 'sv-n', 'start'), d0 + 0.6);
};
const figTime = S.svg(820, 270,
  S.text(TX0, 18, '同样 50 毫秒里，每一层各算几次（每条竖线 = 算一次）', 'sv-t', 'start') +
  tickRow(52, 30, '相机', '30 Hz（典型）', 'b', 0.1) +
  tickRow(102, 100, '估计 + 位置环', '100 Hz', 'acc', 0.3) +
  tickRow(152, 200, '姿态环', '200 Hz', 'acc', 0.5) +
  tickRow(202, 400, '角速度环 + 电机指令', '400 Hz', 'warn', 0.7) +
  [0, 10, 20, 30, 40, 50].map(t => S.text(TX0 + t * msPx, 248, t + ' ms', 'sv-s')).join('') +
  `<line x1="${TX0}" y1="30" x2="${TX0}" y2="222" class="sv-l-warn" opacity=".55" style="stroke-width:1.5"><animate attributeName="x1" values="${TX0};${TX1}" dur="3s" repeatCount="indefinite"/><animate attributeName="x2" values="${TX0};${TX1}" dur="3s" repeatCount="indefinite"/></line>`,
  '越靠近电机的层算得越快');

/* ---------- figure 4: chapter map on the stack ---------- */
const MAPROWS = [
  ['感知', 'dim', [['本课程只讲它交给下一层的东西', '']]],
  ['状态估计', 'hl', [['第 2 章 坐标系与姿态', 'c'], ['第 5 章 传感器与估计', 'c'], ['第 6 章 PX4 里的 EKF2', 'c']]],
  ['规划', 'dim', [['后面的部分：轨迹生成', 'p']]],
  ['控制', 'hl', [['第 3 章 推力和力矩', 'c'], ['第 6 章 PX4 的控制环', 'c'], ['第二部分：控制方法', 'p']]],
  ['电调 + 电机', 'hl', [['第 1 章 硬件组成', 'c'], ['第 3 章 为什么能飞', 'c'], ['第 4 章 电机延迟', 'c']]],
  ['飞机本身', '', [['第 4 章 动力学模型：力 → 运动', 'c']]],
];
const figMap = S.svg(820, 6 * 56 + 40,
  S.text(110, 18, '层', 'sv-s') + S.text(520, 18, '在哪一章学', 'sv-s') +
  MAPROWS.map(([n, cls, chips], i) => {
    const y = 30 + i * 56;
    return S.box(20, y, 180, 42, n, '', cls) + chips.map(([t, k], j) => {
      const x = 222 + j * 196, w = chips.length === 1 ? 580 : 186;
      const m = /第 (\d) 章/.exec(t), chip = pop(`<rect x="${x}" y="${y + 4}" width="${w}" height="34" rx="17" class="sv-box ${k === 'c' ? 'hl' : k === 'p' ? 'b' : 'dim'}"/>` + S.text(x + w / 2, y + 26, t, k === 'p' ? 'sv-s b' : 'sv-s'), 0.15 + i * 0.15 + j * 0.08);
      return m ? `<a href="#c${m[1]}" style="cursor:pointer">${chip}</a>` : chip;
    }).join('');
  }).join(''),
  '第一部分各章分别落在哪一层');

/* ---------- walkthrough figures ---------- */
const strip = k => ['目标', '估计', '规划', '位置环', '姿态环', '角速度环', '电机'].map((n, i) =>
  S.box(14 + i * 114, 8, 102, 36, n, '', i === k ? 'hl on' : i < k ? 'hl' : 'dim')).join('') +
  [0, 1, 2, 3, 4, 5].map(i => S.arrow(116 + i * 114, 26, 126 + i * 114, 26, { c: i < k ? 'acc' : 'soft' })).join('');
const lines = (x, y, L) => L.map((l, i) => S.text(x, y + i * 24, l[0], l[1] || 'sv-s', 'start')).join('');
const wsv = (k, body, lab) => S.svg(820, 250, strip(k) + body, lab);
const pts = n => Array.from({ length: n + 1 }, (_, i) => i * T / n);
const trajPlot = S.plot(10, 54, 470, 192, { title: '规划出的轨迹', x: [0, 2], y: [0, 2.2], xu: 's', yt: [0, 1, 2], xt: [0, 0.5, 1, 1.5, 2],
  series: [{ pts: pts(80).map(t => [t, mjx(t)]), c: 'warn', label: '位置 m' }, { pts: pts(80).map(t => [t, mjv(t)]), c: 'b', dash: 1, label: '速度 m/s' }] });
const tri = (() => {
  const ox = 110, oy = 236, k = 14, hx = ox + aPk * k, vy = oy - G * k;
  return `<line x1="${ox}" y1="${oy}" x2="${hx}" y2="${oy}" class="sv-l-warn" marker-end="url(#AH-warn)"/>` +
    `<line x1="${ox}" y1="${oy}" x2="${ox}" y2="${vy}" class="sv-l-b" marker-end="url(#AH-b)"/>` +
    `<line x1="${ox}" y1="${oy}" x2="${hx}" y2="${vy}" class="sv-l-acc" style="stroke-width:3" marker-end="url(#AH-acc)"/>` +
    S.text(ox + 20, oy + 2 - 8, '2.89', 'sv-nw', 'start') + S.text(ox - 8, oy - 64, '9.81', 'sv-nb', 'end') + S.text(hx + 8, vy + 14, '推力', 'sv-n', 'start');
})();

el.innerHTML = `
<div id="hook"></div>
${K.fig(figHook, '<b>Hz（赫兹）</b>= 每秒算几次。400 Hz 就是每秒 400 次，也就是每 2.5 毫秒（ms，千分之一秒）算一次。“环”是“量一次 → 算一次 → 改一次”的循环，下一页讲。')}
<div class="idea"><h3>学完这一章，你能回答</h3><ol>
<li>从“看到”到“电机转”，中间有哪几层？每层吃进什么、吐出什么？</li>
<li>为什么越靠近电机的层算得越快（几十次/秒 → 几百次/秒）？</li>
<li>“飞控”到底指什么？哪些层在飞控板上、哪些在另一台电脑上？</li>
</ol></div>
<p class="try"><b>先修：</b>无，这是第一章。</p>

<h2>五层，各管一件事</h2>
<p class="lead1">像开车：眼睛看路（感知）、知道车在哪条道（状态估计）、想好路线（规划）、手脚微调方向盘和油门（控制）、轮子转（电机）。</p>
<p class="assume"><b>这页的词：</b><b>姿态</b> = 机身朝哪、歪了多少（第 2 章）。<b>轨迹</b> = 不只是一条路线，还规定每个时刻该在哪、多快。<b>力矩</b> = 让机身转起来的“扭劲”（第 3 章）。<b>环</b> = “量 → 算 → 改”反复跑的循环；控制层有三个环，从外到内：位置环、姿态环、角速度环（角速度 = 机身转得多快）。<b>闭环</b> = 电机一动，传感器量到新的运动，再送回状态估计。</p>
<div id="stStack"></div>
${K.more('展开：开车的比方再多说一句', `<p>规划想一次能管好几秒（“前面路口右转”），手脚却每一瞬间都在调。所以规划可以慢，控制必须快。</p>`)}

<h2>飞控 = 板子 + 软件</h2>
<p class="lead1"><span class="term">飞控</span>（flight controller）= 一块飞控板 + 板上跑的飞控软件，负责“状态估计 + 控制”这两层：要快，更要可靠。</p>
<div id="stWhere"></div>
${K.more('展开：PX4 官方原图', `<p>PX4 官方文档里也有一张同样意思的架构图。</p>
<figure class="svgfig"><img src="assets/img/px4_arch_fc_companion.svg" alt="PX4 官方图：飞控与伴随计算机的分工" style="width:100%;max-width:760px;background:#fff;border-radius:8px"><figcaption>PX4 官方的“飞控 + 伴随计算机”架构图。图：PX4 User Guide，CC BY 4.0。</figcaption></figure>`)}

<h2>越靠近电机越快</h2>
<p class="lead1">五层每秒算的次数差很多。先猜一猜，再看答案和原因。</p>
<div id="pTime"></div>
${K.more('展开：快多少才够', `<p>第 6 章和第二部分还会讲这条经验：常说内环要比外环快 3–10 倍。这是经验，不是定理。</p>`)}

<h2>一条指令走一遍</h2>
<p class="lead1">把前几页串起来：跟着一条真实的指令，看每一层算出什么数。点“下一步”往下走。</p>
<div id="walk"></div>

<h2>动手：点一层看看</h2>
<div id="demo"></div>

<h2>后面各章在哪一层</h2>
${K.fig(figMap, '点一个章节去那一章。控制方法从第二部分开始，学习方法在更后面。')}

<h2>在真实系统里</h2>
<p class="lead1">这些频率都是 PX4 里的<b>参数</b>（软件里可以设置的数）：能查，也能改。下面是出厂值。</p>
<div id="tlmPx4"></div>
<ul>
<li><b>IMU_GYRO_RATEMAX = 400</b>：角速度环（和电机输出）每秒最多算 400 次。传感器本身读得更快（常见每秒几千次），先把杂乱的抖动平滑掉（滤波）再送进来。</li>
<li><b>IMU_INTEG_RATE = 200</b>：姿态环跟着这个频率走，200 次/秒。</li>
<li><b>EKF2_PREDICT_US = 10000</b>：EKF2 每 10 ms 更新一次（100 Hz）；位置环每拿到一次新估计就算一次。</li>
<li><b>COM_OF_LOSS_T = 1.0</b>：飞控外面的电脑（比如伴随计算机）发来的指令断了超过 1 s，PX4 就判定失联，进入保护动作（比如原地悬停或降落，第 6 章）。</li>
</ul>
<p class="assume">以上出厂值取自 PX4 v1.18 版本的参数定义文件；具体飞控板和用户可以改。</p>
${K.more(K.ours('', '展开：研究里常见的分层'), K.ours('', '<p>研究里常见的做法：规划层给出一条轨迹，自己写的控制器在伴随计算机上跟踪它，每秒上百次给 PX4 发“总推力 + 三个角速度”（CTBR，第 6 章），PX4 只留最里面的角速度环。</p>'))}

<h2>记住三件事</h2>
<div id="key0"></div>

<h2>小测验</h2><div id="q0"></div>

<h2>延伸阅读</h2>
<ul>
<li>PX4 官方文档：系统架构（Flight Stack Architecture）。https://docs.px4.io/main/en/concept/architecture.html</li>
<li>PX4 官方文档：多旋翼控制器框图（Controller Diagrams）。https://docs.px4.io/main/en/flight_stack/controller_diagrams.html</li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3).</li>
<li>D. Mellinger, V. Kumar, 2011. Minimum Snap Trajectory Generation and Control for Quadrotors. <i>IEEE ICRA</i>.（“规划出平滑轨迹”这一层的经典做法）</li>
</ul>
${K.more('展开：图片与模型来源', `<ul>
<li>3D 机身：PX4 x500 仿真模型（PX4-gazebo-models x500_base），BSD-3-Clause，Copyright (c) 2022, Rudis Laboratories；课程做了格式转换和简化，见 assets/LICENSES.md。</li>
<li>Pixhawk 6C 照片、PX4 飞控 + 伴随计算机架构图：PX4 User Guide，CC BY 4.0。</li>
<li>图标：Tabler Icons，MIT。</li>
</ul>`)}`;

/* ---------- page 0: cover ---------- */
const hk = K.hook(el.querySelector('#hook'), { lead: '自己会飞的无人机，是五层接力：越靠近电机，算得越快。',
  stats: [{ v: 5, unit: '层', label: '分工' }, { v: 400, unit: 'Hz', label: '最里层' }, { v: 2.5, unit: 'ms', dec: 1, label: '算一次' }],
  visual: 'x500', model3d: { arrows: true } });
if (hk.viewer) hk.viewer.set({ thrust: [0.51, 0.51, 0.51, 0.51] });

/* ---------- page 1: the stack, one layer per step ---------- */
K.stage(el.querySelector('#stStack'), { svg: figStack, title: '一层一层往下传', steps: [
  { t: '<b>感知</b>：相机、激光雷达 → 障碍物、地图。10–30 Hz（典型）', on: '.L0', dot: '.A0 line' },
  { t: '<b>状态估计</b>：IMU（测加速度和转动快慢的小芯片）、GPS、气压计（测高度）→ 位置、速度、姿态。PX4 里做这件事的程序叫 EKF2，100 Hz（第 5 章）', on: '.L1', draw: '.A0 line', dot: '.A1 line' },
  { t: '<b>规划</b>：地图 + 目标 → 一条轨迹。重规划 1–10 Hz（典型）', on: '.L2', draw: '.A1 line', dot: '.A2 line' },
  { t: '<b>控制</b>：轨迹 + 状态 → 总推力 + 三个力矩。分三个环：位置环 100 Hz、姿态环 200 Hz、角速度环 400 Hz', on: '.L3', draw: '.A2 line', dot: '.A3 line' },
  { t: '<b>电调 + 电机</b>：电调（电子调速器）把“油门”（0–100% 的出力指令）变成电机电流 → 转速 → 推力。指令 400 Hz', on: '.L4', draw: '.A3 line' },
  { t: '<b>闭环</b>：飞机一动，传感器量到，回到状态估计', on: ['.loop', '.L1', '.L4'], draw: '.loop path', dot: '.loop path' },
] });

/* ---------- page 2: which computer runs what ---------- */
const stW = K.stage(el.querySelector('#stWhere'), { svg: figWhere, title: '谁在哪台电脑上跑', steps: [
  { t: '<b>伴随计算机</b>（companion computer，左边的框）：飞机上另一台小电脑，算力大，跑算得重的感知、规划', on: '.G0' },
  { t: '<b>飞控板 + PX4</b>（中间框）：飞控板是手掌大小的电路板（如 Pixhawk，下面有照片）；PX4 是板上跑的开源飞控软件（第 6 章）。它做估计 + 控制，要快且不能死机', on: '.G1' },
  { t: '<b>两台电脑怎么说话</b>：伴随计算机把<b>设定值</b>（给下一层的目标值，比如“此刻该在 1.0 m 处”）发给飞控。MAVLink、ROS 2 是两种常用的通信“格式”（第 6 章）', on: ['.G0', '.G1', '.Lset'], dot: '.Lset line' },
  { t: '<b>电调 + 电机</b>：收到油门，转起来。最下面：遥控器和地面站（地上电脑里的监控软件）连着飞控，人随时可以接管', on: '.G2', dot: '.Lthr line' },
] });
stW.el.insertAdjacentHTML('afterend', `<div style="display:flex;align-items:center;gap:18px;flex-wrap:wrap"><img src="assets/img/pixhawk6c.png" alt="Pixhawk 6C 飞控板" style="height:150px;width:auto"><p class="assume" style="margin:0;flex:1 1 260px">真实的飞控板：Pixhawk 6C，手掌大小、59.3 g。<br>图：PX4 User Guide，CC BY 4.0。</p></div>`);

/* ---------- page 3: predict, then the 50 ms time line ---------- */
K.predict(el.querySelector('#pTime'), { q: '同样 50 毫秒里，下面哪一层算的次数最多？', options: ['相机（感知）', '状态估计', '姿态环', '角速度环'], answer: 3,
  hint: '越靠近电机，变化越快，要算得越勤。',
  reveal: box => { box.innerHTML = `<p class="lead1">角速度环每 <span class="bignum">2.5 ms</span> 算一次。</p>` + K.fig(figTime, '每条短竖线 = 算一次；一条橙色竖线在时间轴上来回扫。管转动的环算得最勤（PX4 出厂值）。') + `<p><b>为什么？</b>机身歪 1° 只要几毫秒，所以管转动的角速度环每 2.5 ms（400 Hz）就要算一次；飞机的位置变化慢得多，10 ms（100 Hz）算一次就够；周围环境变得更慢。离电机近的叫<b>内层</b>（内环），离得远的叫<b>外层</b>（外环）。内层快、外层慢，外层才能把内层当成“说到就做到”的帮手。</p>`; } });

/* ---------- walkthrough: one command through the stack ---------- */
K.steps(el.querySelector('#walk'), { title: '跟着一条指令走一遍：“悬停中，向前飞 2 m”', steps: [
  { svg: wsv(0, lines(30, 90, [['任务：从悬停开始，2 秒内向前飞 2 m，停稳', 'sv-t'], ['飞机：2.74 kg，四个桨最多合计 52.4 N（约 1.95 倍重量，第 1、3 章）', 'sv-s'], ['悬停时四个桨合计托住 2.74 × 9.81 = 26.9 N', 'sv-n']]), '任务'),
    t: '<b>目标</b>：飞机正悬停着，有人（或上层任务程序）说“向前 2 m”。这句话要一层层变成四个电机的转速。N（牛顿）是力的单位：托起 1 kg 的东西要 9.81 N。' },
  { svg: wsv(1, lines(30, 90, [['EKF2 每 10 ms 报一次（100 Hz）：', 'sv-t'], ['位置 (0, 0, 2) m（东、北、上三个方向，第 2 章讲坐标）', 'sv-n'], ['速度 0，机身水平，角速度 0', 'sv-n'], ['数据来自 IMU、GPS、气压计……（第 5 章）', 'sv-s']]), '状态估计'),
    t: '<b>状态估计</b>：先弄清自己现在在哪、多快、朝哪。没有它，后面每一层都没法算“还差多少”。' },
  { svg: wsv(2, trajPlot + lines(510, 90, [['一条 2 s 的平滑曲线', 'sv-t'], ['1 s 时最快：1.88 m/s', 'sv-n'], ['0.42 s 时加速最猛：2.89 m/s²', 'sv-n'], ['每 10 ms 取一个点发下去', 'sv-s'], ['→ 2 s 共 200 个设定值', 'sv-s']]), '规划出的轨迹'),
    t: '<b>规划</b>：算出一条从 0 平滑走到 2 m 的 S 形曲线：起点和终点速度都是 0，中间先加速、后减速，加速度也不突变（这叫“最小加加速度”曲线，加加速度 = 加速度变化的快慢）。公式是 $x(t)=D\\,(10s^3-15s^4+6s^5)$：$x$ 是走过的距离，$D=2$ m 是总距离，$s=t/T$ 是走过的时间占总时间 $T=2$ s 的比例。结果：1 s 时最快 <b>1.88 m/s</b>，0.42 s 时加速最猛 <b>2.89 m/s²</b>。' },
  { svg: wsv(3, tri + lines(330, 90, [['t = 0.42 s 的设定值：', 'sv-t'], ['位置 0.13 m，速度 0.83 m/s，加速度 2.89 m/s²', 'sv-n'], ['推力只能沿机身向上，要往前加速就得前倾：', 'sv-s'], ['倾角 = arctan(2.89 / 9.81) = 16.4°', 'sv-n'], ['总推力 = 26.9 / cos16.4° = 28.0 N', 'sv-n']]), '位置环'),
    t: '<b>位置环（100 Hz）</b>：比较“该在哪”和“现在在哪”，算出要多大的加速度。跟得正好时，就是轨迹上的 2.89 m/s²。推力只能沿机身朝上，所以要往前加速得先前倾（第 3 章）：倾角 θ 的正切（tan）= 水平加速度 ÷ 重力加速度 g，反过来用 arctan 求角度；倾斜后推力的竖直分量变小，要除以 cosθ 补回来：$\\qc{angle}{warn}{\\theta}=\\arctan\\frac{a}{g}=\\arctan\\frac{2.89}{9.81}=16.4^\\circ$，$\\qc{thrust}{acc}{T}=\\frac{mg}{\\cos\\theta}=\\frac{26.9}{\\cos 16.4^\\circ}=28.0\\,\\text{N}$。' },
  { svg: wsv(4, lines(30, 90, [['姿态环每 5 ms 算一次（200 Hz）', 'sv-t'], ['想要：前倾 16.4°；现在：比如 10°', 'sv-n'], ['→ “往前低头，转快一点”：想要的角速度', 'sv-s'], ['2 s 里一共算 400 次', 'sv-s']]), '姿态环'),
    t: '<b>姿态环（200 Hz）</b>：比较想要的倾角和现在的倾角，差多少就让机身以多快的速度转过去。它的输出是“想要的角速度”。' },
  { svg: wsv(5, S.quad(190, 200, 16, 80, { fl: 58, fr: 48 }) + lines(360, 90, [['角速度环每 2.5 ms 算一次（400 Hz）', 'sv-t'], ['→ 三个力矩 + 总推力 → 分给四个电机', 'sv-s'], ['平均每个桨：28.0 ÷ 4 = 7.0 N', 'sv-n'], ['= 最大 13.1 N 的 53%', 'sv-n'], ['低头的过程中后桨略大、前桨略小', 'sv-s']]), '角速度环'),
    t: '<b>角速度环（400 Hz）</b>：算出要多大的转动力矩，再和总推力一起“分配”给四个电机（第 3 章）。平均每个桨 <b>7.0 N</b>；要低头时后面两个桨多推一点。' },
  { svg: wsv(6, lines(30, 90, [['电调把油门指令变成电机转速', 'sv-t'], ['7.0 N ≈ 714 g → 数据表上约 64% 油门、约 7200 转/分', 'sv-n'], ['电机变转速要一点时间：约十几毫秒（第 4 章）', 'sv-s'], ['2 s 里：位置环 200 次，姿态环 400 次，角速度环 800 次', 'sv-n'], ['飞机动了 → IMU 量到 → EKF2 更新 → 下一轮', 'sv-s']]), '电机'),
    t: '<b>电调 + 电机</b>：每个桨 7.0 N（约等于托起 714 克东西的力），按电机厂家的测试表（数据表）约 <b>64% 油门、7200 转/分</b>（第 1 章）。飞机一动，传感器量到，下一轮又开始。走完这 2 m，各层一共算了上千次。' },
] });

const wk = el.querySelector('#walk .steps');
/* the walkthrough re-renders its text on every step: typeset the $…$ formulas each time it changes */
if (wk && window.MutationObserver) { const stx = wk.querySelector('.steps-text'); new MutationObserver(() => { if (/\$/.test(stx.textContent)) K.texAll(stx); }).observe(stx, { childList: true }); }

/* ---------- demo: clickable stack ---------- */
const d = K.demo(el.querySelector('#demo'), '动手', '点一层，看它的输入、输出和频率', '点图里任一层（或下面的按钮），右边显示它的输入、输出、频率和在哪一章学。');
const holder = K.h('<div class="figrow"></div>'); d.appendChild(holder);
const ctl = K.box(d, 'controls');
const tl = K.telemetry(d, [{ key: 'n', label: '层' }, { key: 'hz', label: '频率' }, { key: 'w', label: '跑在' }]);
let cur = 3;
const draw = () => {
  const b = LAY.map((L, i) => `<g data-k="${i}" style="cursor:pointer">` + S.box(20, 14 + i * 62, 230, 48, L.n, L.hz, i === cur ? 'hl on' : '') + '</g>' +
    (i < 4 ? S.arrow(135, 62 + i * 62, 135, 74 + i * 62, { c: i === cur || i + 1 === cur ? 'acc' : 'soft' }) : '')).join('');
  const L = LAY[cur], R = [['做什么', L.n + '（' + L.en + '）'], ['吃进', L.inp], ['吐出', L.out], ['多快', L.hz + '（' + L.hzn + '）'], ['跑在哪', L.where], ['在哪学', L.ch]];
  const r = R.map((x, i) => S.text(300, 40 + i * 34, x[0], 'sv-s', 'start') + S.text(370, 40 + i * 34, x[1], i === 3 ? 'sv-n' : 'sv-t', 'start')).join('') +
    `<line x1="290" y1="${40 + 5 * 34 + 18}" x2="800" y2="${40 + 5 * 34 + 18}" class="sv-l-grid"/>` + S.text(300, 40 + 6 * 34 + 4, '例子：' + L.ex, 'sv-s acc', 'start');
  holder.innerHTML = K.fig(S.svg(820, 330, b + r, '自主无人机的五层，选中：' + L.n), '');
  holder.querySelectorAll('g[data-k]').forEach(g => g.addEventListener('click', () => seg.set(g.dataset.k)));
  tl.set({ n: L.n, hz: L.hz, w: L.where });
};
const seg = K.seg(ctl, { label: '选一层', options: LAY.map((L, i) => [i, L.n]), value: cur, on: v => { cur = +v; draw(); } });
draw();
K.box(d, 'try', '<b>试一试</b>① 点“状态估计”和“控制”：看“跑在哪”，两者都在飞控板上（控制也可以放到伴随计算机）。② 点“规划”：它每秒只算 1–10 次，为什么这么慢也行？（提示：它管的是几秒以后的事）③ 点“电调 + 电机”：它和最里层的角速度环一样快，400 Hz。');
K.box(d, 'assume', '<b>这些数从哪来：</b>估计 / 位置环 100 Hz、姿态环 200 Hz、角速度环 400 Hz 是 PX4 v1.18 的出厂参数（EKF2_PREDICT_US、IMU_INTEG_RATE、IMU_GYRO_RATEMAX），具体飞控板和用户可以改；感知 10–30 Hz、重规划 1–10 Hz 只是常见量级，随传感器和算法差别很大。例子里的数和上面“一步一步看”相同（2.74 kg 的示例飞机）。真实系统里各层的分工也可以不同，比如位置环也可以放到伴随计算机上（第 6 章的 offboard 模式：由飞控外面的电脑发指令）。');

/* ---------- page 7: the PX4 rate parameters as a readout ---------- */
K.telemetry(el.querySelector('#tlmPx4'), [{ key: 'r', label: '角速度环 IMU_GYRO_RATEMAX', unit: 'Hz' }, { key: 'a', label: '姿态环 IMU_INTEG_RATE', unit: 'Hz' },
  { key: 'e', label: '估计 EKF2_PREDICT_US（换算成频率）', unit: 'Hz' }, { key: 'o', label: '失联判定 COM_OF_LOSS_T', unit: 's' }]).set({ r: 400, a: 200, e: 100, o: 1.0 });

/* ---------- page 8: key points ---------- */
K.tiles(el.querySelector('#key0'), [
  { icon: 'drone', title: '五层接力，再闭环', text: '感知 → 估计 → 规划 → 控制 → 电机，传感器把结果送回估计。' },
  { icon: 'gauge', stat: { v: 400, unit: 'Hz' }, title: '越靠近电机越快', text: '位置 100 · 姿态 200 · 角速度 400（PX4 出厂）。' },
  { icon: 'cpu', title: '飞控 = 板子 + 软件', text: 'Pixhawk + PX4 管估计和控制；感知、规划在伴随计算机。' },
  { icon: 'arrow-right', title: '下一章：拆开这架飞机', text: '电机、电池、飞控板都是什么。', href: '#c1', go: '去第 1 章' },
]);

K.quiz(el.querySelector('#q0'), 'c0', [
  { q: '下面哪一层每秒算得最多次？', o: ['规划', '状态估计', '角速度环', '感知'], a: 2,
    e: '越靠近电机越快。PX4 出厂时角速度环 400 Hz，姿态环 200 Hz，估计和位置环 100 Hz，规划通常每秒几次。状态估计虽然也在飞控板上，但只有 100 Hz，比角速度环慢。' },
  { q: '状态估计这一层<b>输出</b>的是什么？', o: ['四个电机的转速', '位置、速度、姿态、角速度', '一条未来几秒的轨迹', '相机图像'], a: 1,
    e: '状态估计把各种传感器读数合成“现在的状态”，规划和控制都靠它算“还差多少”。“一条轨迹”是规划层的输出，“电机转速”是控制和电机层的事。' },
  { q: '“飞控”通常指什么？', o: ['遥控器', '伴随计算机上的规划程序', '飞控板和上面跑的飞控软件（如 Pixhawk + PX4），负责估计和控制', '电调'], a: 2,
    e: '飞控 = 飞控板 + 飞控软件。伴随计算机是另一台电脑：感知和规划算得重，一般放在它上面，再通过 MAVLink / ROS 2 把设定值发给飞控，所以它不是“飞控”。' },
  { q: '规划层给出的轨迹里，0.42 s 时想要的加速度是 2.89 m/s²。保持高度不变，飞机要前倾大约多少度？', o: ['2.9°', '16.4°', '45°', '不用倾斜，直接加大推力'], a: 1,
    e: '推力只能沿机身方向，水平要 2.89、竖直要托住 9.81，所以 tanθ = 2.89 / 9.81，θ ≈ 16.4°。只加大推力不倾斜，推力还是竖直朝上，只会往上飞，不会往前走。第 3 章会细讲“先倾斜再移动”。' },
]);
K.texAll(el);
} });

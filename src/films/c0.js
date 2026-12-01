/* 第 0 章 · 一架自主无人机的全貌 — film tour (engine: src/film.js; author manual: FILM_GUIDE.md; storyboard: storyboards/c0film.md).
   Content source: src/c0.js (verified numbers, readability-reviewed text, demo, quiz); template: src/films/c3.js.

   Numbers (recomputed in node, see storyboards/c0film.md): loop rates are PX4 v1.18 parameter defaults (IMU_GYRO_RATEMAX 400 Hz,
   IMU_INTEG_RATE 200 Hz, EKF2_PREDICT_US 10000 us = 100 Hz, COM_OF_LOSS_T 1.0 s); camera / LiDAR / replanning rates are typical values.
   Walkthrough = the chapter-3 demo aircraft: m = 2.74 kg, W = 26.88 N, T_max = 4 x 13.1 = 52.4 N; a minimum-jerk 2 m move in 2 s:
   peak speed 1.875 m/s at 1 s, peak acceleration 2.887 m/s^2 at 0.423 s (x = 0.134 m, v = 0.833 m/s) -> tilt 16.4 deg, T = 28.02 N,
   7.00 N per rotor (53 % of 13.1 N), 714 g, datasheet AIR2216II KV920 + T1045 (4S): ~64 % throttle, ~7210 rpm. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro, up = K.film.up;
  const M = 2.74, G = K.g, W = M * G, TMAX = 4 * 13.1, F1 = TMAX / 4, HOV = W / 4;
  const D = 2, T = 2;
  const mjx = t => { const u = t / T; return D * (10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5); };
  const mjv = t => { const u = t / T; return D / T * (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4); };
  const mja = t => { const u = t / T; return D / T / T * (60 * u - 180 * u ** 2 + 120 * u ** 3); };
  const tPk = T * (3 - Math.sqrt(3)) / 6, aPk = mja(tPk), thPk = K.deg(Math.atan(aPk / G)), TPk = W / Math.cos(Math.atan(aPk / G));
  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
  const img = (file, alt, credit, w) => `<figure class="svgfig narrow" style="margin:0"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto${/\.svg$/.test(file) ? ';background:#fff;border-radius:8px' : ''}"><figcaption>${credit}</figcaption></figure>`;
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;

  /* rotor thrust patterns (N): hover; the tilting move (rear pair 2, 4 a little stronger, as in chapter 3: pitch down) */
  const hov4 = { f1: HOV, f2: HOV, f3: HOV, f4: HOV };
  const mean = TPk / 4, DF = 0.5;
  const MOVE4 = { f1: mean - DF, f2: mean + DF, f3: mean - DF, f4: mean + DF };
  /* thrust split into vertical / horizontal parts (from the body up axis) */
  const vertN = s => s.tot * up(s)[2];
  const horzV = s => { const u = up(s); return [u[0], u[1], 0]; };
  const horzN = s => { const u = up(s); return s.tot * Math.hypot(u[0], u[1]); };

  /* ---------------- the five layers (figure, demo) ---------------- */
  const LAY = [
    { k: 'per', n: '感知', en: 'perception', inp: '相机图像、激光雷达点云', out: '障碍物在哪、地图', hz: '10–30 Hz', hzn: '典型值', where: '伴随计算机', ch: '不在第一部分（本课程以控制为主）', ex: '相机每秒 30 帧，每帧找出前方 3 m 处有一根柱子。' },
    { k: 'est', n: '状态估计', en: 'state estimation', inp: 'IMU、GPS、气压计、磁力计…', out: '位置、速度、姿态、角速度', hz: '100 Hz', hzn: 'PX4 EKF2', where: '飞控板（PX4）', ch: '第 5 章；姿态怎么表示在第 2 章', ex: 'EKF2 每 10 ms 给出一次：“现在在 (0, 0, 2) m，速度 0，机身水平”。' },
    { k: 'pla', n: '规划', en: 'planning', inp: '地图 + 目标 + 当前状态', out: '一条随时间的轨迹', hz: '1–10 Hz', hzn: '重规划，典型值', where: '伴随计算机', ch: '后面的部分（控制方法）', ex: '算出 2 s 内平滑地前进 2 m 的曲线，再每 10 ms 取一个点发下去。' },
    { k: 'ctl', n: '控制', en: 'control', inp: '轨迹上的点 + 当前状态', out: '总推力 + 三个力矩', hz: '100 / 200 / 400 Hz', hzn: '位置 / 姿态 / 角速度环', where: '飞控板（PX4）或伴随计算机', ch: '第 3、6 章打基础，第二部分细讲', ex: '要向前加速 2.9 m/s²：前倾 16.4°，总推力 28.0 N。' },
    { k: 'mot', n: '电调 + 电机', en: 'ESC + motor', inp: '每个电机的油门指令', out: '桨的转速 → 推力', hz: '400 Hz', hzn: '指令更新，跟着角速度环', where: '机臂上的电调、电机、桨', ch: '第 1 章（硬件）、第 3 章（推力）、第 4 章（电机延迟）', ex: '每个电机约 7.0 N，按电机数据表约 7200 转/分。' },
  ];

  /* ---------------- figures (K.S diagrams; every addressable part is a <g class>) ---------------- */
  /* the stack, top to bottom (used twice: the overview and the layer-by-layer tour) */
  const RY = i => 20 + i * 70, BX = 70, BW = 300, BH = 50;
  const figStack = S.svg(420, 390,
    LAY.map((L, i) => g('L' + i, S.box(BX, RY(i), BW, BH, L.n, L.hz + ' · ' + L.hzn, i === 1 || i === 3 ? 'hl' : '')) +
      (i < 4 ? g('A' + i, S.arrow(BX + BW / 2, RY(i) + BH, BX + BW / 2, RY(i + 1) - 2, { c: 'acc' })) : '')).join('') +
    g('loop', `<path d="M${BX} ${RY(4) + 25} h-40 V${RY(1) + 25} h36" class="sv-l-soft" fill="none" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/>` + S.text(BX - 52, RY(2) + 36, '闭环', 'sv-t warn', 'middle')) +
    S.text(BX + BW / 2, 380, '虚线：传感器量到新的运动，回到状态估计（闭环）', 'sv-s'),
    '自主无人机的五层：感知、状态估计、规划、控制、电调和电机，传感器再把结果送回状态估计');

  /* which computer runs what (vertical, so it stays readable on a phone) */
  const figWhere = S.svg(560, 440,
    g('Gcam', S.box(6, 50, 138, 54, '相机 / 激光雷达', '看外面') + S.arrow(144, 77, 168, 77, { c: 'b' })) +
    g('G0', `<rect x="170" y="22" width="384" height="110" rx="12" class="sv-box b"/>` + S.text(362, 44, '伴随计算机（机载电脑）', 'sv-t') + S.box(186, 62, 168, 56, '感知', '', 'b') + S.box(370, 62, 168, 56, '规划', '', 'b')) +
    g('Lset', S.arrow(362, 132, 362, 190, { c: 'b' }) + S.text(372, 166, '设定值（MAVLink / ROS 2）', 'sv-s b', 'start')) +
    g('Gimu', S.box(6, 214, 138, 54, 'IMU、GPS、气压计…', '量自己（第 5 章）') + S.arrow(144, 241, 168, 241, { c: 'acc' })) +
    g('G1', `<rect x="170" y="190" width="384" height="110" rx="12" class="sv-box px"/>` + S.text(362, 212, '飞控板（如 Pixhawk）+ PX4 软件', 'sv-t') + S.box(186, 230, 168, 56, '状态估计', 'EKF2', 'hl') + S.box(370, 230, 168, 56, '控制', '位置 → 姿态 → 角速度', 'hl')) +
    g('Lthr', S.arrow(362, 300, 362, 354, { c: 'acc' }) + S.text(372, 334, '油门', 'sv-s acc', 'start')) +
    g('Grc', S.box(6, 312, 138, 54, '遥控器 / 地面站', '人随时可接管', 'dim') + S.path([[144, 330], [158, 330], [158, 290], [168, 290]], { dash: 1 })) +
    g('G2', `<rect x="170" y="354" width="384" height="78" rx="12" class="sv-box"/>` + S.text(362, 374, '机臂上 × 4', 'sv-t') + S.box(186, 384, 168, 40, '电调（ESC）', '') + S.box(370, 384, 168, 40, '电机 + 桨', '')),
    '感知和规划算得重，放在伴随计算机；估计和控制要快且可靠，放在飞控板');

  /* rates on a 50 ms time line: every vertical stroke = one calculation */
  const TX0 = 172, TX1 = 524, msPx = (TX1 - TX0) / 50;
  const tickRow = (cls, y, hz, lab, sub, col) => {
    let b = S.text(TX0 - 14, y + 2, lab, 'sv-t', 'end') + S.text(TX0 - 14, y + 20, sub, 'sv-s', 'end') + `<line x1="${TX0}" y1="${y}" x2="${TX1}" y2="${y}" class="sv-l-grid"/>`, n = 0;
    for (let t = 0; t < 50 - 1e-9; t += 1000 / hz) { b += `<line x1="${(TX0 + t * msPx).toFixed(1)}" y1="${y - 11}" x2="${(TX0 + t * msPx).toFixed(1)}" y2="${y + 11}" class="sv-l-${col}" style="stroke-width:2.5"/>`; n++; }
    return g(cls, b + S.text(TX1 + 10, y + 5, n + ' 次', 'sv-n', 'start'));
  };
  const figTime = S.svg(600, 276,
    S.text(TX0, 18, '同样 50 毫秒里，每一层各算几次（每条竖线 = 算一次）', 'sv-t', 'start') +
    tickRow('R0', 54, 30, '相机', '30 Hz（典型）', 'b') + tickRow('R1', 108, 100, '估计 + 位置环', '100 Hz', 'acc') +
    tickRow('R2', 162, 200, '姿态环', '200 Hz', 'acc') + tickRow('R3', 216, 400, '角速度环 + 电机指令', '400 Hz', 'warn') +
    [0, 10, 20, 30, 40, 50].map(t => S.text(TX0 + t * msPx, 252, t + ' ms', 'sv-s')).join('') + S.text(TX1 + 10, 252, '时间', 'sv-s', 'start'),
    '越靠近电机的层算得越快');

  /* chapter map on the stack */
  const MAPROWS = [
    ['感知', 'dim', [['本课程只讲它交给下一层的东西', '']]],
    ['状态估计', 'hl', [['第 2 章 坐标系与姿态表示', 'c'], ['第 5 章 传感器与状态估计', 'c'], ['第 6 章 PX4 飞控软件（EKF2）', 'c']]],
    ['规划', 'dim', [['后面的部分：轨迹生成', 'p']]],
    ['控制', 'hl', [['第 3 章 推力和力矩', 'c'], ['第 6 章 PX4 的控制环', 'c'], ['第二部分：控制方法', 'p']]],
    ['电调 + 电机', 'hl', [['第 1 章 硬件组成', 'c'], ['第 3 章 四旋翼为什么能飞', 'c'], ['第 4 章 电机延迟（动力学）', 'c']]],
    ['飞机本身', '', [['第 4 章 动力学模型：力 → 运动', 'c']]],
  ];
  let my = 8;
  const figMap = S.svg(560, 440, S.text(70, 4, '', 'sv-s') + MAPROWS.map(([n, cls, chips], i) => {
    const h = chips.length * 30 - 4, y = my; my += h + 14;
    return g('M' + i, S.box(6, y + h / 2 - 22, 128, 44, n, '', cls) + chips.map(([t, k], j) => {
      const yy = y + j * 30, col = k === 'p' ? 'b' : '';
      return `<rect x="150" y="${yy}" width="404" height="26" rx="13" class="sv-box ${k === 'c' ? 'hl' : k === 'p' ? 'b' : 'dim'}"/>` + S.text(352, yy + 18, t, 'sv-s ' + col);
    }).join(''));
  }).join(''), '第一部分各章分别落在哪一层');

  /* the planned trajectory: position and speed of the 2 m move */
  const pts = n => Array.from({ length: n + 1 }, (_, i) => i * T / n);
  const PW = 520, PH = 262, pl = 44, pr = PW - 8, pt = 26, pb = PH - 26;
  const px = t => pl + t / T * (pr - pl), py = v => pb - v / 2.2 * (pb - pt);
  const figPlan = S.svg(PW, PH + 22,
    g('pl', S.plot(0, 0, PW, PH, { title: '规划出的轨迹', x: [0, 2], y: [0, 2.2], xu: ' s', yt: [0, 1, 2], xt: [0, 0.5, 1, 1.5, 2],
      series: [{ pts: pts(80).map(t => [t, mjx(t)]), c: 'warn', label: '位置 m' }, { pts: pts(80).map(t => [t, mjv(t)]), c: 'b', dash: 1, label: '速度 m/s' }] })) +
    g('mv', `<circle cx="${px(1)}" cy="${py(mjv(1))}" r="5" class="sv-fill-b"/>` + S.text(px(1) + 10, py(mjv(1)) - 8, '1 s：最快 1.88 m/s', 'sv-s b', 'start')) +
    g('ma', `<circle cx="${px(tPk)}" cy="${py(mjx(tPk))}" r="5" class="sv-fill-warn"/>` + S.text(px(tPk) + 10, py(mjx(tPk)) - 26, '0.42 s：加速最猛', 'sv-s warn', 'start') + S.text(px(tPk) + 10, py(mjx(tPk)) - 10, '2.89 m/s²', 'sv-s warn', 'start')) +
    S.text(PW / 2 + 20, PH + 14, '时间（s）', 'sv-s'),
    '规划出的轨迹：位置和速度随时间变化');

  /* ---------------- demo: click a layer ---------------- */
  const wrap = (t, n) => { const o = []; for (let i = 0; i < t.length; i += n) o.push(t.slice(i, i + n)); return o; };
  function layers(box, api) {
    const d = K.demo(box, '动手', '点一层，看它的输入、输出和频率', '');
    const ctl = K.box(d, 'controls');
    const tl = K.telemetry(d, [{ key: 'n', label: '层' }, { key: 'hz', label: '频率' }]);
    const holder = K.h('<div class="figrow"></div>'); d.appendChild(holder);
    const seen = new Set([3]);
    let cur = 3;
    const draw = () => {
      const b = LAY.map((L, i) => `<g data-k="${i}" style="cursor:pointer">` + S.box(6, 12 + i * 56, 168, 44, L.n, L.hz, i === cur ? 'hl on' : '') + '</g>' +
        (i < 4 ? S.arrow(90, 56 + i * 56, 90, 66 + i * 56, { c: i === cur || i + 1 === cur ? 'acc' : 'soft' }) : '')).join('');
      const L = LAY[cur], R = [['做什么', L.n + '（' + L.en + '）'], ['吃进', L.inp], ['吐出', L.out], ['多快', [L.hz, '（' + L.hzn + '）']], ['跑在哪', L.where], ['在哪学', L.ch], ['例子', L.ex]];
      let y = 30, r = '';
      R.forEach((x, i) => { const ls = Array.isArray(x[1]) ? x[1] : wrap(x[1], 19); r += S.text(190, y, x[0], 'sv-s ' + (i === 6 ? 'acc' : ''), 'start') + ls.map((l, k) => S.text(246, y + k * 20, l, i === 3 ? 'sv-n' : i === 6 ? 'sv-s acc' : 'sv-t', 'start')).join(''); y += ls.length * 20 + 12; });
      holder.innerHTML = K.fig(S.svg(560, 340, b + r, '自主无人机的五层，选中：' + L.n), '');
      holder.querySelectorAll('g[data-k]').forEach(gg => gg.addEventListener('click', () => seg.set(gg.dataset.k)));
      tl.set({ n: L.n, hz: L.hz });
    };
    const seg = K.seg(ctl, { label: '选一层', options: LAY.map((L, i) => [i, L.n]), value: cur, on: v => { cur = +v; seen.add(cur); draw(); if ([1, 2, 3, 4].every(k => seen.has(k))) api.done('看完了：每一层吃进什么、吐出什么、多快、跑在哪。'); } });
    draw();
    K.box(d, 'assume', '<b>这些数从哪来：</b>估计 / 位置环 100 Hz、姿态环 200 Hz、角速度环 400 Hz 是 PX4 v1.18 的出厂参数（EKF2_PREDICT_US、IMU_INTEG_RATE、IMU_GYRO_RATEMAX），具体飞控板和用户可以改；感知 10–30 Hz、重规划 1–10 Hz 只是常见量级，随传感器和算法差别很大。例子里的数和前面“一条指令走一遍”相同（2.74 kg 的示例飞机）。真实系统里各层的分工也可以不同，比如位置环也可以放到伴随计算机上（第 6 章的 offboard 模式：由飞控外面的电脑发指令）。');
  }

  /* ---------------- the film ---------------- */
  K.film({
    id: 'c0', num: 0, part: 1, title: '一架自主无人机的全貌', sub: '感知 → 状态估计 → 规划 → 控制 → 电机：每一层做什么、多快', minutes: 12,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c1', num: 1, title: '硬件组成' },
    state: { tot: W, totA: 0, wt: 0, comp: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.55, cty: 0.02 },
      sideW: { caz: PI / 2, cel: 0.14, cdist: 3.6, cty: 0.02 }, wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f1(s.tot)} N`, legend: '总推力（粗）' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f1(W)} N`, lpad: 0.07, legend: '重量' },
        { id: 'vert', dir: [0, 0, 1], N: vertN, op: s => s.comp * (horzN(s) > 0.3 ? 0.95 : 0), color: 'b', w: 0.008, label: s => `竖直 ${f1(vertN(s))} N`, lpad: -0.3, loff: [0, -0.2, 0], legend: '竖直分量' },
        { id: 'horz', dir: horzV, N: horzN, op: s => s.comp * (horzN(s) > 0.3 ? 0.95 : 0), color: 'warn', w: 0.008, label: s => `水平 ${f1(horzN(s))} N`, lpad: 0.04, loff: [0, 0, -0.08], legend: '水平分量' },
      ],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', kick: '第 0 章', say: '自己会飞的无人机，是五层接力：越靠近电机，算得越快。', small: 1, toc: '五层接力，越近电机越快',
        sub: '这一章回答三个问题：① 从“看到”到“电机转”，中间有哪几层？每层吃进什么、吐出什么？② 为什么越靠近电机的层算得越快（几十次/秒 → 几百次/秒）？③ “飞控”到底指什么？哪些层在飞控板上、哪些在另一台电脑上？',
        note: '点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：无，这是课程的第一章。',
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 1, flow: 0.5 }, hov4),
        beats: [{ at: 0.2, set: { caz: PI + 1.6, cel: 0.24, cdist: 2.2 }, dur: 9, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: '<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放，电机比真机大一号。青色箭头 = 每个桨的推力，箭头长短表示推力大小，所有力的箭头用同一个比例尺（每牛顿 2.8 cm）。这里是 51% 的悬停推力。机身的动作是示意，不是仿真。</p>' }] },
      { id: 'five', kick: '五层，一条线', say: '五层接力，信号一路传到电机。', toc: '五层接力的全貌',
        fig: figStack, figCap: '从上到下：信号一层层传下去，每个框里写着“每秒算几次”。<b>Hz（赫兹）</b>= 每秒算几次。最后虚线：传感器量到飞机的新运动，再送回状态估计，这叫闭环。蓝绿色两层跑在飞控板上。',
        beats: [{ at: 0.4, on: ['.L0'] }, { at: 0.9, on: ['.L0', '.A0', '.L1'] }, { at: 1.4, on: ['.L0', '.A0', '.L1', '.A1', '.L2'] }, { at: 1.9, on: ['.L0', '.A0', '.L1', '.A1', '.L2', '.A2', '.L3'] },
          { at: 2.4, on: ['.L0', '.A0', '.L1', '.A1', '.L2', '.A2', '.L3', '.A3', '.L4'] }, { at: 3.2, on: ['.L1', '.L4', '.loop'], focus: { t: '.loop', label: '闭环' } }, { at: 4.6, on: null, focus: null }] },
      { kick: '数一数', type: 'count', say: '最里面那层，每秒算 400 次。',
        sub: '400 Hz 就是每秒 400 次，也就是每 2.5 毫秒（ms，千分之一秒）算一次。后面几幕讲：为什么越靠近电机，算得越勤。',
        read: [ro('层数', 5, 0, '层', 'ink'), ro('最里层', 400, 0, 'Hz', 'acc', '每秒算'), ro('算一次', 1000 / 400, 1, 'ms', 'warn', '1000 ms ÷ 400 =')],
        st: { cam: 'hero', caz: PI + 1.0, h: 0, spin: 1, rot: 0.6, flow: 0.5 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.1, show: '.r1' }, { at: 1.9, show: '.r2' }] },

      /* ---------- 五层，各管一件事 ---------- */
      { sec: '五层，各管一件事', kick: '先打个比方', say: '像开车：眼看路、知道在哪、想路线、手脚微调、轮子转。', small: 1, toc: '开车的比方',
        sub: '眼睛看路 = <b>感知</b>；知道车在哪条道 = <b>状态估计</b>；想好路线 = <b>规划</b>；手脚微调方向盘和油门 = <b>控制</b>；轮子转 = <b>电机</b>。自主无人机把这五件事交给五层程序和硬件。',
        st: { cam: 'low', h: 0, spin: 1, rot: 0.3, flow: 0.4 },
        beats: [{ at: 0.2, set: { caz: PI + 1.2, cel: 0.2, cdist: 1.9 }, dur: 8, e: 'io', amb: 1 }],
        more: [{ t: '开车的比方再多说一句', html: '<p>规划想一次能管好几秒（“前面路口右转”），手脚却每一瞬间都在调。所以规划可以慢，控制必须快。</p>' }] },
      { id: 'terms', kick: '几个词先说清', say: '后面反复出现五个词。', toc: '五个词：姿态、轨迹、力矩、环、闭环',
        sub: '<b>环</b>就是“量 → 算 → 改”反复跑的循环。控制这一层有三个环，从外到内：<b>位置环</b>、<b>姿态环</b>、<b>角速度环</b>（角速度 = 机身转得多快）。',
        chipCols: 2, chips: [{ t: '姿态', s: '机身朝哪、歪了多少（第 2 章）' }, { t: '轨迹', s: '不只是路线，还规定每个时刻该在哪、多快' }, { t: '力矩', s: '让机身转起来的“扭劲”（第 3 章）' }, { t: '环', s: '“量 → 算 → 改”反复跑的循环' }, { t: '闭环', s: '电机一动，传感器量到新的运动，再送回状态估计' }],
        st: { cam: 'low', h: 0, spin: 1, rot: 0.3, flow: 0.4 },
        beats: [{ at: 0.4, chip: 0 }, { at: 1.2, chip: 1 }, { at: 2.0, chip: 2 }, { at: 2.8, chip: 3 }, { at: 3.6, chip: 4 }] },
      { id: 'stack', kick: '五层，一层一层', say: '每一层：吃进什么，吐出什么，多快。', toc: '五层逐层看', small: 1,
        fig: figStack, figCap: '五个框从上到下，框里是每秒算几次（Hz）。青绿色框 = 在飞控板上的层。虚线 = 闭环。',
        cap: '像开车。<b>点一下</b>，一层一层看。',
        beats: [
          { click: true, on: ['.L0'], focus: { t: '.L0', label: '感知' }, cap: '<b>感知</b>：相机、激光雷达 → 障碍物、地图。10–30 Hz（典型）。' },
          { click: true, on: ['.L0', '.A0', '.L1'], focus: { t: '.L1', label: '状态估计' }, cap: '<b>状态估计</b>：IMU（测加速度和转动快慢的小芯片）、GPS、气压计（测高度）→ 位置、速度、姿态。PX4 里做这件事的程序叫 EKF2，100 Hz（第 5 章）。' },
          { click: true, on: ['.L1', '.A1', '.L2'], focus: { t: '.L2', label: '规划' }, cap: '<b>规划</b>：地图 + 目标 → 一条轨迹。重规划 1–10 Hz（典型）。' },
          { click: true, on: ['.L2', '.A2', '.L3'], focus: { t: '.L3', label: '控制' }, cap: '<b>控制</b>：轨迹 + 状态 → 总推力 + 三个力矩。分三个环：位置环 100 Hz、姿态环 200 Hz、角速度环 400 Hz。' },
          { click: true, on: ['.L3', '.A3', '.L4'], focus: { t: '.L4', label: '电调 + 电机' }, cap: '<b>电调 + 电机</b>：电调（电子调速器）把“油门”（0–100% 的出力指令）变成电机电流 → 转速 → 推力。指令 400 Hz。' },
          { click: true, on: ['.loop', '.L1', '.L4'], focus: { t: '.loop', label: '闭环' }, cap: '<b>闭环</b>：飞机一动，传感器量到，回到状态估计。' },
          { click: true, on: null, focus: null, cap: '五层接力，再闭环。<b>越靠近电机，算得越快</b>，下面看为什么。' }] },

      /* ---------- 飞控 = 板子 + 软件 ---------- */
      { sec: '飞控 = 板子 + 软件', id: 'rwfc', kick: '一个常见的误会', rw: { from: '飞控 = 飞机上所有的电脑？', to: '飞控 = 一块板子 + 板上的软件，只管“估计 + 控制”。' }, toc: '飞控只管估计和控制',
        sub: '<b>飞控</b>（flight controller）= 一块飞控板 + 板上跑的飞控软件，要快，更要可靠。感知和规划算得重，一般放在另一台电脑上。',
        note: '“控制”也可以放到飞控外面的电脑上（第 6 章的 offboard 模式）；这里讲的是最常见的分工。',
        st: { cam: 'hero', h: 0, spin: 1, rot: 0.3, flow: 0.4 },
        beats: [{ at: 0.9, strike: 1 }, { at: 1.6, type: 1 }, { at: 3.0, show: '.flm-note' }] },
      { id: 'where', kick: '谁在哪台电脑上跑', say: '一架飞机上，其实有两台电脑。', toc: '谁在哪台电脑上跑',
        fig: figWhere, figCap: '从上到下：伴随计算机（蓝）→ 飞控板 + PX4（橙）→ 电调 + 电机。左边的小框是各自吃进的东西，箭头上写着传的是什么。',
        cap: '<b>点一下</b>，一块一块看。',
        beats: [
          { click: true, on: ['.G0', '.Gcam'], focus: { t: '.G0', label: '伴随计算机' }, cap: '<b>伴随计算机</b>（companion computer，上面的框）：飞机上另一台小电脑，算力大，跑算得重的感知、规划。' },
          { click: true, on: ['.G1', '.Gimu'], focus: { t: '.G1', label: '飞控板 + PX4' }, cap: '<b>飞控板 + PX4</b>（中间的框）：飞控板是手掌大小的电路板（如 Pixhawk，下一幕有照片）；PX4 是板上跑的开源飞控软件（第 6 章）。它做估计 + 控制，要快且不能死机。' },
          { click: true, on: ['.G0', '.G1', '.Lset'], focus: { t: '.Lset', label: '设定值' }, cap: '<b>两台电脑怎么说话</b>：伴随计算机把<b>设定值</b>（给下一层的目标值，比如“此刻该在 1.0 m 处”）发给飞控。MAVLink、ROS 2 是两种常用的通信“格式”（第 6 章）。' },
          { click: true, on: ['.G2', '.Lthr', '.Grc'], focus: { t: '.G2', label: '电调 + 电机' }, cap: '<b>电调 + 电机</b>：收到油门，转起来。左下：遥控器和地面站（地上电脑里的监控软件）连着飞控，人随时可以接管。' }] },
      { kick: '真实的飞控板', say: '真实的飞控板，只有手掌大。', toc: '真实的飞控板：Pixhawk 6C',
        fig: img('pixhawk6c.png', 'Pixhawk 6C 飞控板', '图：PX4 User Guide，CC BY 4.0', 360), figCap: 'Pixhawk 6C，手掌大小、59.3 g。',
        sub: '这块板子上跑 PX4：状态估计和控制两层都在上面。',
        st: { cam: 'hero' },
        more: [{ t: 'PX4 官方原图', html: '<p>PX4 官方文档里也有一张同样意思的架构图。</p>' + img('px4_arch_fc_companion.svg', 'PX4 官方图：飞控与伴随计算机的分工', '图：PX4 User Guide，CC BY 4.0（PX4 官方的“飞控 + 伴随计算机”架构图）', 640) }] },

      /* ---------- 越靠近电机越快 ---------- */
      { sec: '越靠近电机越快', id: 'timeq', kick: '停一下，想一想', say: '同样 50 毫秒，哪一层算的次数最多？', cut: 1, type: 'pause', toc: '同样 50 毫秒，谁算得最多',
        sub: '四个选项：相机（感知）、状态估计、姿态环、角速度环。提示：越靠近电机，变化越快，要算得越勤。',
        think: { a: '角速度环：每 2.5 ms 算一次。', why: '它管的是机身“转得多快”，变化最快，所以算得最勤。下一幕画出来。' },
        st: { cam: 'hero', h: 0, spin: 1, rot: 0.3, flow: 0.4 },
        beats: [{ click: true, reveal: 1 }] },
      { id: 'time', kick: '同样的 50 毫秒', say: '角速度环每 2.5 ms 算一次。', toc: '50 毫秒里各层算几次',
        fig: figTime, figCap: '横轴：时间，0 到 50 毫秒。每一行是一层，每条短竖线 = 算一次；右边是 50 ms 里的总次数。橙色最密，是 PX4 出厂的角速度环。',
        cap: '<b>点一下</b>，一行一行看。',
        beats: [
          { click: true, on: ['.R0'], focus: { t: '.R0', label: '相机' }, cap: '<b>相机</b> 30 Hz（典型）：50 ms 里 2 次。' },
          { click: true, on: ['.R1'], focus: { t: '.R1', label: '估计 + 位置环' }, cap: '<b>状态估计 + 位置环</b> 100 Hz：50 ms 里 5 次。' },
          { click: true, on: ['.R2'], focus: { t: '.R2', label: '姿态环' }, cap: '<b>姿态环</b> 200 Hz：50 ms 里 10 次。' },
          { click: true, on: ['.R3'], focus: { t: '.R3', label: '角速度环' }, cap: '<b>角速度环 + 电机指令</b> 400 Hz：50 ms 里 20 次，最勤。' },
          { click: true, on: null, focus: null, cap: '管转动的环算得最勤。数字是 PX4 出厂值。' }] },
      { id: 'period', kick: '为什么？', type: 'count', say: '转得越快的东西，越要算得勤。',
        sub: '机身歪 1° 只要几毫秒，所以管转动的角速度环每 2.5 ms 就要算一次；飞机的位置变化慢得多，10 ms 算一次就够；周围环境变得更慢。离电机近的叫<b>内层</b>（内环），离得远的叫<b>外层</b>（外环）。内层快、外层慢，外层才能把内层当成“说到就做到”的帮手。',
        read: [ro('位置环 100 Hz，隔', 1000 / 100, 1, 'ms', 'acc', '1000 ÷ 100 ='), ro('姿态环 200 Hz，隔', 1000 / 200, 1, 'ms', 'acc', '1000 ÷ 200 ='), ro('角速度环 400 Hz，隔', 1000 / 400, 1, 'ms', 'warn', '1000 ÷ 400 =')],
        st: { cam: 'low', caz: PI + 1.1, h: 0, spin: 1, rot: 0.3, flow: 0.4 },
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.3, show: '.r1' }, { at: 2.1, show: '.r2' }],
        more: [{ t: '快多少才够', html: '<p>第 6 章和第二部分还会讲这条经验：常说内环要比外环快 3–10 倍。这是经验，不是定理。</p>' }] },

      /* ---------- 一条指令走一遍 ---------- */
      { sec: '一条指令走一遍', id: 'goal', kick: '第 1 / 7 步 · 目标', type: 'count', say: '悬停中，2 秒内向前飞 2 m，停稳。', toc: '走一遍 1：目标',
        sub: '把前几幕串起来：跟着这条指令，看每一层算出什么数。这句话要一层层变成四个电机的转速。<b>N</b>（牛顿）是力的单位：托起 1 kg 的东西要 9.81 N。飞机是 2.74 kg 的示例飞机，四个桨最多合计 52.4 N（约 1.95 倍重量，第 1、3 章）。',
        read: [ro('悬停时四个桨托住', W, 1, 'N', 'bad', '2.74 × 9.81 ='), ro('四个桨最多', TMAX, 1, 'N', 'acc', '13.1 N × 4 =')],
        st: Object.assign({ cam: 'hero', caz: PI + 1.25, cel: 0.12, cdist: 3.6, cty: 0, h: 0, spin: 1, rot: 0.3, flow: 0.5, totA: 0, wt: 0, comp: 0, tot: W }, hov4),
        beats: [{ at: 0.5, show: '.r0', set: { wt: 1, totA: 1, tot: W }, dur: 0.8 }, { at: 1.6, show: '.r1' }] },
      { kick: '第 2 / 7 步 · 状态估计', type: 'count', say: '先弄清自己在哪、多快、朝哪。', toc: '走一遍 2：状态估计',
        sub: '<b>EKF2</b>（PX4 里做状态估计的程序）每 10 ms 报一次：位置 (0, 0, 2) m（东、北、上三个方向，第 2 章讲坐标），速度 0，机身水平，角速度 0。数据来自 IMU、GPS、气压计……（第 5 章）。没有它，后面每一层都没法算“还差多少”。',
        read: [ro('每隔', 1000 / 100, 0, 'ms', 'acc', '1000 ÷ 100 ='), ro('此刻速度', 0, 0, 'm/s', 'ink')],
        st: Object.assign({ cam: 'hero', caz: PI + 1.25, cel: 0.12, cdist: 3.6, cty: 0, h: 0, spin: 1, rot: 0.3, flow: 0.5, totA: 1, wt: 1, tot: W }, hov4),
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.2, show: '.r1' }] },
      { id: 'plan', kick: '第 3 / 7 步 · 规划', say: '规划：画一条从 0 平滑走到 2 m 的曲线。', small: 1, toc: '走一遍 3：规划的曲线',
        fig: figPlan, figCap: '横轴：时间（s）。橙色实线：位置（m），从 0 走到 2；蓝色虚线：速度（m/s），先升后降。圆点标出两个关键时刻。',
        cap: '<b>点一下</b>，看曲线上的关键点。',
        beats: [
          { click: true, on: ['.pl', '.mv'], focus: { t: '.mv', label: '最快' }, cap: '起点和终点速度都是 0，中间先加速、后减速：<b>1 s 时最快，1.88 m/s</b>。' },
          { click: true, on: ['.pl', '.ma'], focus: { t: '.ma', label: '加速最猛' }, cap: '加速度也不突变（这条曲线叫“最小加加速度”曲线，<b>加加速度</b> = 加速度变化的快慢）：<b>0.42 s 时加速最猛，2.89 m/s²</b>。' },
          { click: true, on: ['.pl', '.mv', '.ma'], focus: null, cap: '每 10 ms 取曲线上的一个点发下去，叫<b>设定值</b>：2 s 里共 <b>200</b> 个。' }] },
      { id: 'mj', kick: '规划的式子', type: 'formula', say: '走过的距离 = 总距离 × 一条 S 形的比例。', toc: '式子：最小加加速度曲线',
        tex: 'x(t)=\\cwarn{D}\\left(10s^{3}-15s^{4}+6s^{5}\\right),\\qquad s=\\frac{t}{T}',
        sym: [['x(t)', '走过的距离（m）'], ['D', '总距离，这里 2 m'], ['T', '总时间，这里 2 s'], ['s = t / T', '走过的时间占总时间的比例（0 到 1）'], ['s^{3}', 's × s × s，s⁴、s⁵ 同理']],
        sub: '括号里的 10s³ − 15s⁴ + 6s⁵ 从 0 平滑涨到 1，起点和终点都“缓缓的”。比如走到一半时间（s = 0.5），括号里正好是 0.5，所以 x = 0.5 × 2 m = 1 m。',
        st: { cam: 'hero', h: 0, spin: 1, rot: 0.3, flow: 0.4 } },
      { id: 'pos', kick: '第 4 / 7 步 · 位置环', type: 'count', say: '位置环：比较“该在哪”和“现在在哪”。', small: 1, toc: '走一遍 4：位置环',
        sub: '<b>位置环（100 Hz）</b>算出要多大的加速度；跟得正好时，就是轨迹上的数。t = 0.42 s 时轨迹给出：位置 0.13 m，速度 0.83 m/s，加速度 2.89 m/s²。可是推力只能沿机身朝上，所以要往前加速，得先让机身前倾（第 3 章）。前倾多少？下一幕给式子。',
        read: [ro('想要的水平加速度', aPk, 2, 'm/s²', 'warn'), ro('重力加速度 g', G, 2, 'm/s²', 'ink')],
        st: Object.assign({ cam: 'sideW', h: 0, spin: 1, rot: 0.3, flow: 0.4, tot: W, totA: 1, wt: 1, comp: 0, pitch: 0 }, hov4), v2: 'side',
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.3, show: '.r1' }] },
      { id: 'tilt', kick: '第 4 / 7 步 · 位置环的式子', type: 'formula', say: '倾角由加速度和 g 的比值反求；推力 = 重量 ÷ cos 倾角。', small: 1, toc: '式子：倾角和推力',
        tex: ['\\cwarn{\\theta}=\\arctan\\frac{a}{g}=\\arctan\\frac{2.89}{9.81}=16.4^\\circ', '\\cacc{T}=\\frac{m g}{\\cos\\theta}=\\frac{26.9}{\\cos 16.4^\\circ}=28.0\\ \\text{N}'],
        sym: [['\\theta', '倾角（读“西塔”）：机身前倾多少度'], ['a', '想要的水平加速度 2.89 m/s²'], ['g', '重力加速度 9.81 m/s²'], ['m g', '重量 26.9 N（2.74 kg × 9.81）'], ['T', '总推力（N）']],
        sub: '<b>tan</b>（正切）是“水平几份 ÷ 竖直几份”的比值，<b>arctan</b> 反过来由比值求角度。倾斜后推力的竖直分量变小，要除以 <b>cos θ</b> 补回来，才托得住重量。',
        st: { cam: 'sideW', h: 0, spin: 1, rot: 0.3, flow: 0.4, tot: W, totA: 1, wt: 1, comp: 1, pitch: 0 }, v2: 'side',
        beats: [{ at: 0.6, set: { pitch: -thPk, tot: TPk }, dur: 3.2, e: 'io' }] },
      { kick: '第 5 / 7 步 · 姿态环', type: 'count', say: '姿态环：差多少，就让机身以多快的速度转过去。', small: 1, toc: '走一遍 5：姿态环',
        sub: '<b>姿态环（200 Hz）</b>每 5 ms 算一次：比较想要的倾角（16.4°）和现在的倾角（比如 10°），差多少，就让机身以多快的速度转过去。它的输出是“想要的角速度”：往前低头，转快一点。',
        read: [ro('想要的倾角', thPk, 1, '°', 'warn', 'arctan(2.89 ÷ 9.81) ='), ro('现在（举例）', 10, 0, '°', 'ink'), ro('2 s 里一共算', 2 * 200, 0, '次', 'acc', '200 × 2 =')],
        st: { cam: 'sideW', h: 0, spin: 1, rot: 0.3, flow: 0.4, tot: TPk, totA: 1, wt: 1, comp: 1, pitch: -10 }, v2: 'side',
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }, { at: 2.4, set: { pitch: -thPk }, dur: 3, e: 'io' }] },
      { kick: '第 6 / 7 步 · 角速度环', type: 'count', say: '角速度环：算力矩，再分给四个电机。', toc: '走一遍 6：角速度环',
        sub: '<b>角速度环（400 Hz）</b>每 2.5 ms 算一次：算出要多大的转动力矩，再和总推力一起“分配”给四个电机（第 3 章）。低头的过程中后面两个桨多推一点。',
        note: '三维图里各桨的差只是示意。',
        read: [ro('总推力', TPk, 1, 'N', 'acc'), ro('平均每个桨', TPk / 4, 1, 'N', 'acc', '28.0 ÷ 4 ='), ro('占每桨最大 13.1 N 的', TPk / 4 / F1 * 100, 0, '%', 'warn', '7.0 ÷ 13.1 =')],
        st: Object.assign({ cam: 'sideW', h: 0, spin: 1, rot: 1, flow: 0.4, tot: TPk, totA: 0.5, wt: 0, comp: 0, pitch: -thPk }, MOVE4), v2: 'side',
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }, { at: 2.8, show: '.flm-note' }] },
      { kick: '第 7 / 7 步 · 电调 + 电机', type: 'count', say: '每个桨 7.0 N：约 64% 油门，约 7200 转/分。', toc: '走一遍 7：电调和电机',
        sub: '7.0 N 约等于托起 714 克东西的力。按电机厂家的测试表（数据表）：约 <b>64% 油门、7200 转/分</b>（第 1 章）。电机变转速要一点时间：约十几毫秒（第 4 章）。走完这 2 m，各层一共算了上千次；飞机一动，传感器量到，下一轮又开始。',
        read: [ro('位置环，2 s 里', 2 * 100, 0, '次', 'acc', '100 × 2 ='), ro('姿态环，2 s 里', 2 * 200, 0, '次', 'acc', '200 × 2 ='), ro('角速度环，2 s 里', 2 * 400, 0, '次', 'warn', '400 × 2 =')],
        st: Object.assign({ cam: 'sideW', h: 0, spin: 1, rot: 1, flow: 0.6, tot: TPk, totA: 0, wt: 0, comp: 0, pitch: -thPk }, MOVE4), v2: 'side',
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 1.9, show: '.r2' }] },

      /* ---------- 动手 ---------- */
      { sec: '动手：点一层看看', id: 'layers', kick: '动手', type: 'demo', place: 'plate', say: '点一层，看它吃进什么、吐出什么、多快。', toc: '动手：点一层看看',
        task: '<ol><li>点“状态估计”和“控制”：看“跑在哪”，两者都在飞控板上（控制也可以放到伴随计算机）。</li><li>点“规划”：它每秒只算 1–10 次，为什么这么慢也行？（提示：它管的是几秒以后的事）</li><li>点“电调 + 电机”：它和最里层的角速度环一样快，400 Hz。</li></ol>',
        st: { cam: 'hero', h: 0, spin: 1, rot: 0.3 }, mount: layers },

      /* ---------- 后面各章在哪一层 ---------- */
      { sec: '后面各章在哪一层', id: 'map', kick: '课程地图', say: '后面各章，各落在哪一层？', toc: '后面各章在哪一层',
        fig: figMap, figCap: '左：五层（外加“飞机本身”）。右：学这一层的章节；蓝色 = 后面的部分。',
        cap: '<b>点一下</b>，一层一层看。',
        beats: [
          { click: true, on: ['.M0'], focus: { t: '.M0', label: '感知' }, cap: '<b>感知</b>：本课程只讲它交给下一层的东西。' },
          { click: true, on: ['.M1'], focus: { t: '.M1', label: '状态估计' }, cap: '<b>状态估计</b>：第 2 章讲姿态怎么表示，第 5 章讲传感器和估计，第 6 章讲 PX4 里的 EKF2。' },
          { click: true, on: ['.M2'], focus: { t: '.M2', label: '规划' }, cap: '<b>规划</b>：在后面的部分（轨迹生成）。' },
          { click: true, on: ['.M3'], focus: { t: '.M3', label: '控制' }, cap: '<b>控制</b>：第 3 章讲推力和力矩，第 6 章讲 PX4 的控制环，控制方法从第二部分开始。' },
          { click: true, on: ['.M4', '.M5'], focus: { t: '.M4', label: '电调 + 电机' }, cap: '<b>电调 + 电机</b>：第 1 章硬件，第 3 章推力，第 4 章电机延迟；<b>飞机本身</b>：第 4 章动力学模型，力怎样变成运动。' },
          { click: true, on: null, focus: null, cap: '第一部分讲飞机本身、估计和飞控软件；控制方法从第二部分开始，学习方法在更后面。' }] },

      /* ---------- 在真实系统里 ---------- */
      { sec: '在真实系统里', id: 'px4', kick: '真实系统里的数', type: 'count', say: '这些频率，都是 PX4 里能查、能改的参数。', small: 1, toc: '真实系统：PX4 的参数',
        sub: '<b>参数</b>就是飞控软件里可以设置的数。下面是出厂值：角速度环 400 Hz，姿态环 200 Hz，估计和位置环 100 Hz；外面电脑的指令断了超过 1 s，就算失联（然后进入保护动作，第 6 章）。',
        note: '以上出厂值取自 PX4 v1.18 版本的参数定义文件；具体飞控板和用户可以改。',
        read: [ro('角速度环 IMU_GYRO_RATEMAX', 400, 0, 'Hz', 'warn'), ro('姿态环 IMU_INTEG_RATE', 200, 0, 'Hz', 'acc'), ro('估计 EKF2_PREDICT_US = 10000 µs，即', 100, 0, 'Hz', 'acc', '1 000 000 ÷ 10 000 ='), ro('失联判定 COM_OF_LOSS_T', 1, 1, 's', 'ink')],
        st: { cam: 'hero', h: 0, spin: 1, rot: 0.3 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.1, show: '.r1' }, { at: 1.8, show: '.r2' }, { at: 2.5, show: '.r3' }, { at: 3.2, show: '.flm-note' }],
        more: [{ t: '每个参数是什么意思', html: `<ul>
<li><b>IMU_GYRO_RATEMAX = 400</b>：角速度环（和电机输出）每秒最多算 400 次。传感器本身读得更快（常见每秒几千次），先把杂乱的抖动平滑掉（滤波）再送进来。</li>
<li><b>IMU_INTEG_RATE = 200</b>：姿态环跟着这个频率走，200 次/秒。</li>
<li><b>EKF2_PREDICT_US = 10000</b>：EKF2 每 10 ms 更新一次（100 Hz）；位置环每拿到一次新估计就算一次。</li>
<li><b>COM_OF_LOSS_T = 1.0</b>：飞控外面的电脑（比如伴随计算机）发来的指令断了超过 1 s，PX4 就判定失联，进入保护动作（比如原地悬停或降落，第 6 章）。</li></ul>
<p>出厂值取自 PX4 v1.18 版本的参数定义文件（release/1.18）。</p>` },
          { t: K.ours('', '研究里常见的分层'), html: K.ours('', '<p>研究里常见的做法：规划层给出一条轨迹，自己写的控制器在伴随计算机上跟踪它，每秒上百次给 PX4 发“总推力 + 三个角速度”（CTBR，第 6 章），PX4 只留最里面的角速度环。</p>') }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '下面哪一层每秒算得最多次？',
        o: ['规划', '状态估计', '角速度环', '感知'], a: 2,
        e: '越靠近电机越快。PX4 出厂时角速度环 400 Hz，姿态环 200 Hz，估计和位置环 100 Hz，规划通常每秒几次。容易选的“状态估计”虽然也在飞控板上，但只有 100 Hz，比角速度环慢。',
        w: { 0: '规划通常每秒只算 1–10 次，是最慢的几层之一。', 1: '状态估计也在飞控板上，但只有 100 Hz，比角速度环的 400 Hz 慢。', 3: '感知（相机、激光雷达）一般 10–30 Hz，比 400 Hz 慢得多。' },
        h: '越靠近电机越快，翻回@{time}。', st: { cam: 'hero', h: 0, spin: 1, rot: 0.3 } },
      { type: 'quiz', q: '状态估计这一层<b>输出</b>的是什么？',
        o: ['四个电机的转速', '位置、速度、姿态、角速度', '一条未来几秒的轨迹', '相机图像'], a: 1,
        e: '状态估计把各种传感器读数合成“现在的状态”，规划和控制都靠它算“还差多少”。容易选的“一条轨迹”是规划层的输出，“电机转速”是控制和电机层的事。',
        w: { 0: '电机转速是控制和电机层的事，不是状态估计的输出。', 2: '“一条轨迹”是规划层的输出，不是状态估计的。', 3: '相机图像是感知层的输入，状态估计吃进的是 IMU、GPS、气压计等传感器读数。' },
        h: '状态估计回答“现在在哪、多快、朝哪”，翻回@{stack}。', st: { cam: 'hero', h: 0, spin: 1, rot: 0.3 } },
      { type: 'quiz', q: '“飞控”通常指什么？',
        o: ['遥控器', '伴随计算机上的规划程序', '飞控板和上面跑的飞控软件（如 Pixhawk + PX4），负责估计和控制', '电调'], a: 2,
        e: '飞控 = 飞控板 + 飞控软件。容易选的“伴随计算机上的规划程序”不对：伴随计算机是另一台电脑，感知和规划算得重，一般放在它上面，再通过 MAVLink / ROS 2 把设定值发给飞控。',
        w: { 0: '遥控器是人手里的设备，连着飞控，它不是飞控。', 1: '伴随计算机是另一台电脑：感知和规划算得重，放在它上面，不是“飞控”。', 3: '电调是机臂上把油门变成电机转速的部件，在飞控板的下游。' },
        h: '翻回@{rwfc}和@{where}。', st: { cam: 'hero', h: 0, spin: 1, rot: 0.3 } },
      { type: 'quiz', q: '规划层给出的轨迹里，0.42 s 时想要的加速度是 2.89 m/s²。保持高度不变，飞机要前倾大约多少度？',
        o: ['2.9°', '16.4°', '45°', '不用倾斜，直接加大推力'], a: 1,
        e: '推力只能沿机身方向，水平要 2.89、竖直要托住 9.81，所以 tan θ = 2.89 ÷ 9.81，θ ≈ 16.4°。容易选的“直接加大推力”不行：不倾斜，推力还是竖直朝上，只会往上飞，不会往前走。第 3 章会细讲“先倾斜再移动”。',
        w: { 0: '2.9° 是把 2.89 直接当成了角度；倾角要用 tan θ = 2.89 ÷ 9.81 反求。', 2: '45° 时水平加速度等于重力加速度 9.81 m/s²，比 2.89 大得多。', 3: '推力始终沿机身朝上：不倾斜，加大推力只会往上飞，不会往前走。' },
        h: '翻回@{tilt}：tan θ = 水平加速度 ÷ g。', st: { cam: 'sideW', h: 0, spin: 1, rot: 0.3, tot: TPk, totA: 1, wt: 1, comp: 1, pitch: -thPk }, v2: 'side' },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 0 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>五层接力，再闭环</b>：感知 → 估计 → 规划 → 控制 → 电机，传感器把结果送回估计。', '<b>越靠近电机越快</b>：位置 100 · 姿态 200 · 角速度 400 Hz（PX4 出厂）。', '<b>飞控 = 飞控板 + 软件</b>（Pixhawk + PX4），管估计和控制；感知、规划在伴随计算机。'],
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, h: 0, spin: 1, rot: 0.3, flow: 0.4 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>PX4 官方文档：系统架构（Flight Stack Architecture）。<span class="mono">docs.px4.io/main/en/concept/architecture.html</span></li>
<li>PX4 官方文档：多旋翼控制器框图（Controller Diagrams）。<span class="mono">docs.px4.io/main/en/flight_stack/controller_diagrams.html</span></li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3).</li>
<li>D. Mellinger, V. Kumar, 2011. Minimum Snap Trajectory Generation and Control for Quadrotors. <i>IEEE ICRA</i>.（“规划出平滑轨迹”这一层的经典做法）</li></ul>
<p><b>图片与模型来源：</b>X500 三维模型：PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause（课程做了格式转换和简化，见 assets/LICENSES.md）。Pixhawk 6C 照片、PX4 飞控 + 伴随计算机架构图：PX4 User Guide，CC BY 4.0，未修改。</p>` }] },
    ],
  });
})();

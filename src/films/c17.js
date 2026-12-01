/* 第 17 章 · 带机械臂飞行 — film tour (engine: src/film.js; manual: FILM_GUIDE.md; storyboard: storyboards/c17film.md).
   Content source: src/c17.js (readability-reviewed text, fact-checked numbers, demos, quiz, K.more, K.ours) + tests_basics/c13 (numbers).

   Real geometry (X500 + SO-101, MuJoCo model of the project, 2 postures): arm 0.632 kg of 2.745 kg (23 %); whole-vehicle CoM ahead of the
   thrust centre 18.95 mm (stowed) / 41.98 mm (work); tipping torque m g dx = 0.51 / 1.13 N m; rotor pair difference 2.93 / 6.50 N;
   front / rear rotor 7.47 / 6.00 N (stowed), 8.36 / 5.11 N (work, front 64 % of 13.10 N, hover mean 51 %); inertia about the CoM
   Ixx/Iyy/Izz 0.0467/0.0538/0.0518 -> 0.0371/0.0654/0.0731 (-21 / +22 / +41 %); 0.5 N m -> 9.3 -> 7.6 rad/s^2; fingertip 0.4657 m from
   the base: 1 deg = 8.1 mm.  Demo model (2-D): course aircraft 2.74 kg = body 2.108 kg + arm 0.632 kg point mass at 0.2 m; swing +-70 deg
   at 0.7 Hz: mean error after 5 s 4.4 / 2.3 / 1.7 cm (none / observer / feed-forward); arm held at 60 deg: 14.1 cm off. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;
  const f0 = v => Math.round(v), f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const ln = (x1, y1, x2, y2, c, o) => { o = o || {};
    return `<line x1="${(+x1).toFixed(1)}" y1="${(+y1).toFixed(1)}" x2="${(+x2).toFixed(1)}" y2="${(+y2).toFixed(1)}" class="sv-l-${c}" style="${o.w ? 'stroke-width:' + o.w : ''}"${o.dash ? ' stroke-dasharray="5 4"' : ''}${o.head === false ? '' : ` marker-end="url(#AH-${c})"`}/>`; };
  const pl = (pts, c, o) => { o = o || {};
    return `<polyline points="${pts.map(p => p.join(',')).join(' ')}" class="sv-l-${c}" style="fill:none${o.w ? ';stroke-width:' + o.w : ''}"${o.dash ? ' stroke-dasharray="5 4"' : ''}${o.head === false ? '' : ` marker-end="url(#AH-${c})"`}/>`; };

  /* ===== numbers 1: real geometry (body frame FRD here: x forward, z down), metres ===== */
  const G = K.g, MT = 2.745, MA = 0.632, ROT = 0.174, TROT = 13.10, W = MT * G, HOVF = W / 4;
  const POSE = {
    fold: { xa: 0.0823, za: 0.1934, dx: 0.01895, dz: 0.0448, I: [0.0467, 0.0538, 0.0518], ee: [0.288, 0.258], elb: [0.055, 0.25] },
    work: { xa: 0.1823, za: 0.1477, dx: 0.04198, dz: 0.0343, I: [0.0371, 0.0654, 0.0731], ee: [0.452, 0.113], elb: [0.17, 0.225] } };
  const I_X500 = [0.0217, 0.0217, 0.040];
  const der = p => { const tq = W * p.dx, dF = tq / ROT; return { tq, dF, fr: (W + dF) / 4, re: (W - dF) / 4 }; };
  const DF = der(POSE.fold), DW = der(POSE.work);
  const EE_R = 0.4657, EE_DEG = EE_R * PI / 180 * 1000;
  const chg = i => (POSE.work.I[i] / POSE.fold.I[i] - 1) * 100;
  const alF = 0.5 / POSE.fold.I[1], alW = 0.5 / POSE.work.I[1];
  const X5 = 5;                      /* the CoM shift is drawn 5x in 3D */

  /* ===== numbers 2: the 2-D demo model (side view): course aircraft 2.74 kg = body 2.108 kg + arm 0.632 kg at 0.2 m from the joint ===== */
  const mb = 2.74 - MA, ma = MA, la = 0.2, MD = mb + ma, Kp = 3, Kd = 3.5;

  /* ---------------- figures ---------------- */
  function arc(cx, cy, r, a0, a1, c, w) {
    const p = a => [cx + r * Math.cos(K.rad(a)), cy + r * Math.sin(K.rad(a))], [x0, y0] = p(a0), [x1, y1] = p(a1);
    return `<path d="M${x0.toFixed(1)} ${y0.toFixed(1)} A${r} ${r} 0 0 ${a1 > a0 ? 1 : 0} ${x1.toFixed(1)} ${y1.toFixed(1)}" class="sv-l-${c}" style="fill:none;stroke-width:${w || 2.5}" marker-end="url(#AH-${c})"/>`;
  }
  /* side view of X500 + arm at real scale, forward = right.  arm + arm CoM = blue, CoM = cyan, gravity = red, torque = orange */
  function side(p, o) {
    o = o || {}; const s = o.s || 560, cx = o.cx || 150, cy = o.cy || 120, X = x => cx + x * s, Y = z => cy + z * s;
    const d = der(p), tsc = o.tsc || 6;
    const arm = `<polyline points="${X(0)},${Y(0.052)} ${X(p.elb[0])},${Y(p.elb[1])} ${X(p.ee[0])},${Y(p.ee[1])}" class="sv-l-b" style="fill:none;stroke-width:6;stroke-linejoin:round;opacity:.55"/>`;
    let b = g('s-body', S.quad(cx, cy, 0, ROT * s, { fl: d.re * tsc, fr: d.fr * tsc })) + arm +
      `<line x1="${cx}" y1="${cy - 70}" x2="${cx}" y2="${cy + 180}" class="sv-l-grid" stroke-dasharray="4 4"/>` + S.text(cx - 6, cy + 176, '推力中心', 'sv-s', 'end');
    b += g('s-arm', `<circle cx="${X(p.xa)}" cy="${Y(p.za)}" r="9" class="sv-fill-b"/>` + S.text(X(p.xa) + 14, Y(p.za) + 5, `臂质心 ${MA} kg`, 'sv-s b', 'start'));
    const cX = X(p.dx), cY = Y(p.dz), by = cy + 128, ty = F => cy - 0.3 * ROT * s - F * tsc - 8;
    b += g('s-com', `<circle cx="${cX}" cy="${cY}" r="8" class="sv-box" style="stroke-width:2.5"/><line x1="${cX - 8}" y1="${cY}" x2="${cX + 8}" y2="${cY}" class="sv-l-acc" style="stroke-width:2"/><line x1="${cX}" y1="${cY - 8}" x2="${cX}" y2="${cY + 8}" class="sv-l-acc" style="stroke-width:2"/>` +
      `<line x1="${cX}" y1="${cY + 9}" x2="${cX}" y2="${by + 6}" class="sv-l-acc" stroke-dasharray="2 3" style="stroke-width:1.2"/>` +
      `<line x1="${cx}" y1="${by}" x2="${cX}" y2="${by}" class="sv-l-acc" style="stroke-width:2.5"/><line x1="${cx}" y1="${by - 6}" x2="${cx}" y2="${by + 6}" class="sv-l-acc"/><line x1="${cX}" y1="${by - 6}" x2="${cX}" y2="${by + 6}" class="sv-l-acc"/>` +
      S.text(cx - 8, by + 5, `Δx = ${Math.round(p.dx * 1000)} mm`, 'sv-s acc', 'end'));
    b += g('s-g', ln(cX, cY + 10, cX, cY + 90, 'bad', { w: 3 }) + S.text(cX - 10, cY + 84, `m·g = ${f1(W)} N`, 'sv-s bad', 'end'));
    b += g('s-tq', arc(cX, cY, 44, 110, 195, 'warn', 3) + S.text(cX - 52, cY + 34, `${f2(d.tq)} N·m`, 'sv-s warn', 'end') + S.text(cX - 52, cY + 52, '往前栽', 'sv-s warn', 'end'));
    b += g('s-thr', S.text(X(-ROT), ty(d.re), `后 ${f2(d.re)} N`, 'sv-n') + S.text(X(ROT), ty(d.fr), `前 ${f2(d.fr)} N`, 'sv-n'));
    return b;
  }
  const figCoM = S.svg(500, 330, side(POSE.work, { cx: 150, cy: 112, s: 600 }) + S.text(490, 322, '按真实比例画；手臂形状为示意', 'sv-s', 'end'),
    'X500 加 SO-101 机械臂在作业姿态：臂的质量偏在前方，整机质心前移 42 毫米，重力产生低头力矩，前桨要多推');

  /* the single-link arm of the demo model: reaction force and torque on the body */
  const tipOf = (cx, cy, phi, Lp) => [cx + Lp * Math.sin(K.rad(phi)), cy + 8 + Lp * Math.cos(K.rad(phi))];
  function armQuad(cx, cy, phi, s, Lp) {
    const [tx, ty] = tipOf(cx, cy, phi, Lp);
    return S.quad(cx, cy, 0, s, {}) + `<line x1="${cx}" y1="${cy + 8}" x2="${tx.toFixed(1)}" y2="${ty.toFixed(1)}" class="sv-l-warn" style="stroke-width:5"/>` +
      `<circle cx="${tx.toFixed(1)}" cy="${ty.toFixed(1)}" r="10" class="sv-fill-warn"/>`;
  }
  const RX = 200, RY = 96, RL = 150, RPHI = 30, [rtx, rty] = tipOf(RX, RY, RPHI, RL), TG = [Math.cos(K.rad(RPHI)), -Math.sin(K.rad(RPHI))];
  const figReact = S.svg(500, 330,
    (() => { const [gx, gy] = tipOf(RX, RY, -10, RL); return `<g opacity=".25"><line x1="${RX}" y1="${RY + 8}" x2="${gx.toFixed(1)}" y2="${gy.toFixed(1)}" class="sv-l-warn" style="stroke-width:5" stroke-dasharray="6 5"/><circle cx="${gx.toFixed(1)}" cy="${gy.toFixed(1)}" r="10" class="sv-fill-warn"/></g>` + S.text(gx - 14, gy + 6, '刚才', 'sv-s', 'end'); })() +
    armQuad(RX, RY, RPHI, 95, RL) +
    g('r-acc', ln(rtx + 14 * TG[0], rty + 14 * TG[1], rtx + 95 * TG[0], rty + 95 * TG[1], 'warn', { w: 3 }) + S.text(rtx + 100 * TG[0] + 4, rty + 100 * TG[1] + 4, '手臂往前上方加速', 'sv-s warn', 'start')) +
    g('r-F', ln(RX - 6, RY + 2, RX - 6 - 90 * TG[0], RY + 2 - 90 * TG[1], 'bad', { w: 3.5 }) + S.text(112, 168, '机身被往后下方推', 'sv-s bad')) +
    g('r-tq', arc(RX, RY + 8, 40, 125, 70, 'warn') + S.text(RX + 26, RY + 26, '舵机拧手臂', 'sv-s warn', 'start') +
      arc(RX, RY, 66, -150, -95, 'bad', 3) + S.text(RX - 70, RY - 50, '同时反着拧机身', 'sv-s bad', 'end')) +
    g('r-fast', S.text(490, 300, '动得越猛（角加速度越大），这两个越大', 'sv-s', 'end') + S.text(490, 320, '箭头只是示意，长短不按比例', 'sv-s', 'end')),
    '手臂加速时机身受到的反作用力和反扭矩，方向都和手臂的动作相反');

  /* inertia bars: one group per axis */
  function figInertia() {
    const AX = [['滚转 Ixx', 0], ['俯仰 Iyy', 1], ['偏航 Izz', 2]], x0 = 70, gw = 150, bw = 34, base = 220, sc = 2200;
    let b = `<line x1="${x0 - 10}" y1="${base}" x2="${x0 + 3 * gw}" y2="${base}" class="sv-l-ink" style="stroke-width:1.5"/>`;
    [0.02, 0.04, 0.06].forEach(v => { b += `<line x1="${x0 - 10}" y1="${base - v * sc}" x2="${x0 + 3 * gw}" y2="${base - v * sc}" class="sv-l-grid"/>` + S.text(x0 - 14, base - v * sc + 4, v.toFixed(2), 'sv-s', 'end'); });
    AX.forEach(([t, i], k) => {
      const gx = x0 + k * gw + 10, bars = [[I_X500[i], 'soft', '机身'], [POSE.fold.I[i], 'b', '收起'], [POSE.work.I[i], 'acc', '作业']];
      let a = '';
      bars.forEach(([v, c, nm], j) => {
        const x = gx + j * (bw + 6), h = v * sc;
        a += `<rect x="${x}" y="${(base - h).toFixed(1)}" width="${bw}" height="${h.toFixed(1)}" rx="4" class="sv-fill-${c}" opacity="${c === 'soft' ? 0.45 : 0.85}"/>` + S.text(x + bw / 2, base - h - 6, v.toFixed(3), 'sv-s');
      });
      const ch = chg(i);
      a += S.text(gx + 57, base + 20, t, 'sv-t') + S.text(gx + 57, base + 38, `收起 → 作业 ${ch > 0 ? '+' : '−'}${Math.abs(ch).toFixed(0)}%`, ch > 0 ? 'sv-s acc' : 'sv-s', 'middle');
      b += g('ax' + k, `<rect x="${gx - 4}" y="40" width="${3 * (bw + 6) + 8}" height="${base - 40 + 46}" fill="transparent"/>` + a);
    });
    b += S.text(x0 - 40, 24, '转动惯量（kg·m²，绕整机质心）', 'sv-t', 'start') +
      `<rect x="300" y="12" width="12" height="12" class="sv-fill-soft" opacity=".45"/>` + S.text(316, 23, 'X500 机身本体', 'sv-s', 'start') +
      `<rect x="410" y="12" width="12" height="12" class="sv-fill-b"/>` + S.text(426, 23, '带臂·收起', 'sv-s', 'start') +
      `<rect x="496" y="12" width="12" height="12" class="sv-fill-acc"/>` + S.text(512, 23, '带臂·作业', 'sv-s', 'start');
    return S.svg(580, 270, b, '三个轴的转动惯量：X500 机身本体、带臂收起、带臂伸到作业姿态');
  }

  /* block diagram: four ways to deal with the arm */
  const figWays = S.svg(540, 330,
    g('n-ref', S.box(6, 40, 76, 44, '参考', '')) + ln(82, 62, 110, 62, 'soft') +
    g('n-ctl', S.box(112, 32, 112, 60, '控制器', '第 7–12 章', 'hl')) +
    ln(224, 62, 274, 62, 'soft') +
    `<circle cx="290" cy="62" r="13" class="sv-box"/>` + S.text(290, 67, '+', 'sv-t') +
    g('a-u', ln(303, 62, 342, 62, 'soft')) +
    g('n-plant', S.box(344, 32, 122, 60, '飞机', '机身 + 手臂')) +
    ln(466, 62, 532, 62, 'soft') + S.text(506, 54, '位置', 'sv-s') +
    g('a-fb', pl([[498, 62], [498, 122], [168, 122], [168, 94]], 'soft') + S.text(330, 116, '测量', 'sv-s')) +
    g('n-arm', S.box(344, 262, 122, 46, '手臂动作', '自己下的指令', 'px')) +
    g('a-d', ln(405, 262, 405, 95, 'bad', { w: 2.5 }) + S.text(412, 238, '力 + 力矩', 'sv-s bad', 'start')) +
    g('n-est', S.box(112, 150, 142, 46, '扰动估计', '观测器 / INDI / L1', 'b') +
      pl([[330, 122], [330, 186], [256, 186]], 'b') + pl([[254, 162], [284, 162], [284, 76]], 'b') + S.text(118, 212, '第 14、15 章', 'sv-s b', 'start')) +
    g('n-mdl', S.box(112, 232, 142, 46, '臂模型', '算出力和力矩', 'hl') +
      pl([[344, 272], [256, 272]], 'acc') + pl([[254, 248], [296, 248], [296, 76]], 'acc')) +
    g('n-wb', `<rect x="104" y="24" width="128" height="76" rx="10" class="sv-l-acc" stroke-dasharray="6 4" style="fill:none;stroke-width:2"/>` +
      pl([[168, 24], [168, 8], [524, 8], [524, 285], [468, 285]], 'acc', { dash: 1 }) + S.text(250, 23, '全身：同时给关节指令', 'sv-s acc', 'start')),
    '手臂的力从哪里知道：不管、事后估计、事先用模型算、或者把机身和手臂一起控制');

  /* ---------------- the 2-D demo model (offline and live) ---------------- */
  function rng(seed) { let a = seed >>> 0; return () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
  function makeSim(gn) {
    const q = new K.Quad({ m: mb, x: 0, z: 2 }); q.Tmax = 1.95 * 2.74 * K.g; q.I = 0.03 + ma * la * la;
    const s = { q, t: 0, ph: 0, dph: 0, ddph: 0, dx: 0, dz: 0, dM: 0, F: [0, 0], tau: 0 };
    s.reset = () => { q.reset(0, 2); q.T = MD * K.g; Object.assign(s, { t: 0, ph: 0, dph: 0, ddph: 0, dx: 0, dz: 0, dM: 0, F: [0, 0], tau: 0 }); };
    s.step = (h, tgt, mode) => {
      s.t += h;
      s.ddph = 196 * (tgt - s.ph) - 2 * 0.9 * 14 * s.dph; s.dph += s.ddph * h; s.ph += s.dph * h;   /* joint servo: wn 14 rad/s, zeta 0.9 */
      const pw = s.ph - q.th, dpw = s.dph - q.w, sn = Math.sin(pw), co = Math.cos(pw);
      s.F = [-ma * la * (s.ddph * co - dpw * dpw * sn), -ma * la * (s.ddph * sn + dpw * dpw * co)];        /* reaction force on the body */
      s.tau = ma * (la * la * s.ddph + la * (sn * q.az + co * q.ax)) + ma * K.g * la * sn;                /* torque on the body */
      const ex = -q.x, ez = 2 - q.z;
      let Fx = MD * (Kp * ex - Kd * q.vx), Fz = MD * (K.g + Kp * ez - Kd * q.vz), Mff = 0;
      if (mode === 'ff') { Fx -= s.F[0]; Fz -= s.F[1]; Mff = -s.tau; }
      if (mode === 'dob') {
        const al = 1 - Math.exp(-2 * Math.PI * 8 * h);
        const rx = MD * (q.ax + 0.5 * gn()) - q.T * Math.sin(q.th), rz = MD * (q.az + K.g + 0.5 * gn()) - q.T * Math.cos(q.th), rM = q.I * (q.al + 5 * gn()) - q.M;
        s.dx += (rx - s.dx) * al; s.dz += (rz - s.dz) * al; s.dM += (rM - s.dM) * al; Fx -= s.dx; Fz -= s.dz; Mff = -s.dM;
      }
      const [T, thd] = K.geo(q, Fx, Fz, K.rad(45));
      q.step(h, T, K.att(q, thd, 1.5, Mff), s.F, s.tau, MD);
      s.thd = thd; return Math.hypot(ex, ez);
    };
    s.reset(); return s;
  }
  function runOff(mode, swing, angle, dur) {
    const r = rng(1), gn = () => { let u = 0, v = 0; while (!u) u = r(); while (!v) v = r(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };
    const s = makeSim(gn), out = [];
    for (let n = 0; n < dur / 0.002; n++) {
      const e = s.step(0.002, swing ? K.rad(70) * Math.sin(2 * Math.PI * 0.7 * (s.t + 0.002)) : K.rad(angle), mode);
      if (n % 10 === 0) out.push([s.t, e * 100, s.q.x * 100, K.deg(s.q.th), K.deg(s.thd)]);
    }
    return out;
  }
  const SW = { none: runOff('none', 1, 0, 15), ff: runOff('ff', 1, 0, 15), dob: runOff('dob', 1, 0, 15) };
  const avg = k => { const w = SW[k].filter(p => p[0] > 5); return w.reduce((s, p) => s + p[1], 0) / w.length; };
  const still = runOff('none', 0, 60, 8), last = still[still.length - 1];
  const win = k => SW[k].filter(p => p[0] >= 6 && p[0] <= 10).map(p => [p[0], p[1]]);
  const figSwing = S.svg(560, 250, S.plot(0, 0, 560, 250, { title: '位置误差（cm），手臂 ±70°、0.7 Hz 来回挥', x: [6, 10], y: [0, 8], xu: ' s', yt: [0, 2, 4, 6, 8],
    series: [{ pts: win('none'), c: 'bad', label: '不补偿' }, { pts: win('dob'), c: 'b', label: '观测器' }, { pts: win('ff'), c: 'acc', label: '前馈' }] }),
    '演示模型离线跑出的误差曲线');

  /* walkthrough with real dimensions (drawer) */
  function wfig(p, right, o) {
    return S.svg(820, 300, side(p, Object.assign({ cx: 140, cy: 110, s: 520 }, o || {})) +
      right.map((l, i) => S.text(500, 40 + i * 30, l[0], l[1] || 'sv-t', 'start')).join(''), '用真实尺寸逐步计算');
  }
  const mm = v => Math.round(v * 1000);
  const walk = [
    { svg: wfig(POSE.fold, [['收起姿态（3D 模型里的样子）'], [`臂 ${MA} kg，质心在机身中心前 ${mm(POSE.fold.xa)} mm`, 'sv-s'], [`整机质心前移 ${MA} × ${mm(POSE.fold.xa)} ÷ ${MT}`, 'sv-s'], [`= ${f1(POSE.fold.dx * 1000)} mm`, 'sv-nb']]),
      t: `<b>收起</b>：臂 ${MA} kg 的质心在前方 ${mm(POSE.fold.xa)} mm，整机质心前移 <b>${f1(POSE.fold.dx * 1000)} mm</b>，低头力矩 <b>${f2(DF.tq)} N·m</b>。` },
    { svg: wfig(POSE.work, [['伸到作业姿态'], [`臂质心移到前方 ${mm(POSE.work.xa)} mm`, 'sv-s'], [`整机质心前移 ${MA} × ${mm(POSE.work.xa)} ÷ ${MT}`, 'sv-s'], [`= ${f1(POSE.work.dx * 1000)} mm`, 'sv-nb']]),
      t: `<b>伸出去</b>：臂质心到前方 ${mm(POSE.work.xa)} mm，整机质心前移 <b>${f1(POSE.work.dx * 1000)} mm</b>，低头力矩 <b>${f2(DW.tq)} N·m</b>。` },
    { svg: wfig(POSE.work, [['重力 × 力臂 = 力矩（第 3 章）'], [`${MT} kg × 9.81 = ${f1(W)} N`, 'sv-s'], [`${f1(W)} N × ${POSE.work.dx.toFixed(3)} m`, 'sv-s'], [`= ${f2(DW.tq)} N·m，往前栽`, 'sv-nw']]),
      t: `<b>力矩</b>：整机重量 <b>${f1(W)} N</b> 作用在质心，离推力中心 ${f1(POSE.work.dx * 1000)} mm，力矩 <b>${f2(DW.tq)} N·m</b>，想让机头往下栽。` },
    { svg: wfig(POSE.work, [['前后两对桨顶住它（X500 桨距中心 0.174 m）'], [`两对之差 = ${f2(DW.tq)} ÷ 0.174 = ${f2(DW.dF)} N`, 'sv-s'], [`每个前桨 (${f1(W)} + ${f2(DW.dF)}) ÷ 4 = ${f2(DW.fr)} N`, 'sv-n'], [`每个后桨 (${f1(W)} − ${f2(DW.dF)}) ÷ 4 = ${f2(DW.re)} N`, 'sv-n']]),
      t: `<b>前后分担</b>：前后两对推力差 <b>${f2(DW.dF)} N</b>：每个前桨 <b>${f2(DW.fr)} N</b>，后桨 <b>${f2(DW.re)} N</b>（平均 ${f2(HOVF)} N）。` },
    { svg: wfig(POSE.work, [['余量变小'], [`每桨最大 ${TROT} N`, 'sv-s'], [`前桨 ${f2(DW.fr)} ÷ ${TROT} = ${(DW.fr / TROT * 100).toFixed(0)}%（平均悬停 ${(HOVF / TROT * 100).toFixed(0)}%）`, 'sv-n'], ['前桨离满转更近，留给抗风和机动的推力变少', 'sv-s']]),
      t: `<b>余量</b>：前桨用到最大推力的 <b>${(DW.fr / TROT * 100).toFixed(0)}%</b>（平均悬停 ${(HOVF / TROT * 100).toFixed(0)}%），剩给抗风、机动的余量少了。` },
    { svg: wfig(POSE.work, [['惯量也变了（后面的柱状图）'], [`俯仰惯量 ${POSE.fold.I[1]} → ${POSE.work.I[1]} kg·m²`, 'sv-s'], [`同样 0.5 N·m：${f1(alF)} → ${f1(alW)} rad/s²`, 'sv-n'], ['调好的姿态增益，带臂后反应变慢', 'sv-s']]),
      t: `<b>惯量</b>：俯仰惯量多 <b>${chg(1).toFixed(0)}%</b>，同样 0.5 N·m 的角加速度从 ${f1(alF)} 降到 <b>${f1(alW)} rad/s²</b>。` },
  ];

  /* end effector vs base error (work posture), compact so it stays legible on a phone */
  function figEE(eb, thDeg) {
    const s = 330, cx = 70, cy = 92, th = K.rad(thDeg), ex = eb / 1000;
    const p = POSE.work, rot = (x, z) => [x * Math.cos(th) - z * Math.sin(th), x * Math.sin(th) + z * Math.cos(th)];   /* nose-down tilt (screen: clockwise) */
    const [ax, az] = rot(p.ee[0], p.ee[1]), A = [cx + (ex + ax) * s, cy + az * s], R0 = [cx + p.ee[0] * s, cy + p.ee[1] * s];
    const err = Math.hypot(ex + ax - p.ee[0], az - p.ee[1]) * 1000;
    const ghost = `<g opacity=".3">${S.quad(cx, cy, 0, ROT * s, {})}<polyline points="${cx},${cy + 0.052 * s} ${cx + p.elb[0] * s},${cy + p.elb[1] * s} ${R0[0]},${R0[1]}" class="sv-l-warn" style="fill:none;stroke-width:5;stroke-linejoin:round"/></g>`;
    const pts = [[0, 0.052], p.elb, p.ee].map(([x, z]) => { const [a, b] = rot(x, z); return [cx + (ex + a) * s, cy + b * s]; });
    const act = S.quad(cx + ex * s, cy, thDeg, ROT * s, {}) + `<polyline points="${pts.map(q => q.map(v => v.toFixed(1)).join(',')).join(' ')}" class="sv-l-warn" style="fill:none;stroke-width:5;stroke-linejoin:round;opacity:.7"/>`;
    return { err, svg: S.svg(400, 236, ghost + act +
      `<circle cx="${R0[0].toFixed(1)}" cy="${R0[1].toFixed(1)}" r="8" class="sv-l-ink" style="fill:none;stroke-width:2" stroke-dasharray="3 3"/>` + S.text(R0[0] + 12, R0[1] - 12, '末端目标', 'sv-s', 'start') +
      `<circle cx="${A[0].toFixed(1)}" cy="${A[1].toFixed(1)}" r="5" class="sv-fill-warn"/>` +
      g('ee-err', `<line x1="${R0[0].toFixed(1)}" y1="${R0[1].toFixed(1)}" x2="${A[0].toFixed(1)}" y2="${A[1].toFixed(1)}" class="sv-l-bad" style="stroke-width:3"/>` +
        S.text(R0[0] + 12, R0[1] + 30, `末端偏 ${err.toFixed(1)} mm`, 'sv-s bad', 'start')) +
      g('ee-base', `<line x1="${cx}" y1="${cy - 46}" x2="${(cx + ex * s).toFixed(1)}" y2="${cy - 46}" class="sv-l-b" style="stroke-width:4"/><line x1="${cx}" y1="${cy - 52}" x2="${cx}" y2="${cy - 40}" class="sv-l-b"/>` + S.text(cx + ex * s + 10, cy - 42, `机身偏 ${eb.toFixed(0)} mm`, 'sv-s b', 'start')) +
      S.text(10, 206, `末端离机身中心 r = ${EE_R.toFixed(2)} m，机身前倾 θ = ${thDeg.toFixed(1)}°`, 'sv-s', 'start') +
      S.text(10, 226, '虚影 = 参考位姿；按真实比例，臂形状示意', 'sv-s', 'start'), '机身的位置误差和倾角误差传到末端') };
  }

  /* ---------------- demos ---------------- */
  /* three effects on the shared 3D stage */
  function effects(box, api) {
    const d = K.demo(box, '动手', '三种影响：一个一个切着看', '');
    const cap = K.box(d, 'legend', ''), ctl = K.box(d, 'controls');
    const CAP = {
      com: `<b>① 重心偏移</b>：手臂收着，整机质心就已经前移 ${f1(POSE.fold.dx * 1000)} mm（伸出去 ${f1(POSE.work.dx * 1000)} mm）。红箭头 = 重力，青箭头 = 质心前移（放大 ${X5} 倍）；前桨的箭头更长。`,
      react: '<b>② 反作用</b>：手臂往一边加速，机身就被往另一边推、往另一边拧。橙箭头 = 手臂的加速方向，红箭头 = 机身受到的反作用力和反扭矩。',
      inertia: `<b>③ 惯量</b>：手臂伸到作业姿态，俯仰惯量 +${chg(1).toFixed(0)}%，偏航 +${chg(2).toFixed(0)}%，滚转 −${Math.abs(chg(0)).toFixed(0)}%。亮起的是手臂，箭头标出三个轴上的变化。` };
    const seen = {}; let mode = 'com', t = 0, sg = 0;
    const show = k => {
      mode = k; cap.innerHTML = CAP[k]; seen[k] = 1; t = 0; sg = 0;
      const off = { aDx: 0, aG: 0, aTq: 0, aSw: 0, aRf: 0, aRt: 0, aIx: 0, aIy: 0, aIz: 0, pitch: 0, part: '' };
      if (k === 'com') api.set(Object.assign(off, { aDx: 1, aG: 1, aTq: 1, f1: DF.fr, f2: DF.re, f3: DF.fr, f4: DF.re, rot: 1 }));
      else if (k === 'react') api.set(Object.assign(off, { f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF, rot: 0.3 }));
      else api.set(Object.assign(off, { part: 'arm', aIx: 1, aIy: 1, aIz: 1, f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF, rot: 0.3 }));
      if (Object.keys(seen).length === 3) api.done('三种影响都看过了：重心偏移（一直在）、反作用（手臂一动才有）、惯量（换姿态就变）。');
    };
    K.seg(ctl, { label: '看哪一种', options: [['com', '① 重心偏移'], ['react', '② 反作用'], ['inertia', '③ 惯量']], value: 'com', on: show });
    K.box(d, 'assume', '<b>简化：</b>3D 手臂只有“收起”姿态；质心前移画大 5 倍，重力箭头画短；反作用箭头只表示方向；机身晃动是示意。');
    api.loop(dt => {
      if (mode !== 'react') return;
      t += dt;
      const a = -Math.sin(2 * PI * 0.5 * t + 0.4), s = a >= 0 ? 1 : -1;   /* arm acceleration (normalised) */
      const o = { pitch: -4 * a }; if (s !== sg) { sg = s; o.sg = s; o.aSw = 1; o.aRf = 1; o.aRt = 1; }
      api.set(o);
    });
    show('com');
  }

  /* swinging the arm in the side-view model (same equations as the paper chapter) */
  function swing(box, api) {
    const d = K.demo(box, '动手', '悬停时挥动手臂', '');
    const cA = K.canvas(d, 0.26, 140), cB = K.canvas(d, 0.22, 120);
    if (K.glow) K.glow(cB);
    const tl = K.telemetry(d, [
      { key: 'err', label: '最近 5 秒平均误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 4 ? 'bad' : v > 2 ? 'warn' : 'ok' },
      { key: 'th', label: '机身倾角', unit: '°', fmt: v => v.toFixed(1) },
      { key: 'ph', label: '手臂角度', unit: '°', fmt: v => v.toFixed(0) },
      { key: 'F', label: '反作用力', unit: 'N', fmt: v => v.toFixed(2), bar: [0, 4] },
      { key: 'tq', label: '手臂对机身的力矩', unit: 'N·m', fmt: v => v.toFixed(2), bar: [-1.2, 1.2] }]);
    const ctl = K.box(d, 'controls');
    const sP = K.slider(ctl, { id: 'c17-p', label: '手臂角度（0 = 垂直向下）', min: -90, max: 90, step: 1, value: 0, fmt: v => v + '°' });
    const sw = K.seg(ctl, { label: '来回挥动（±70°）', options: [['0', '关'], ['1', '开']], value: '0' });
    const sF = K.slider(ctl, { id: 'c17-f', label: '挥动频率', min: 0.2, max: 1.2, step: 0.05, value: 0.7, fmt: v => v.toFixed(2) + ' Hz' });
    const md = K.seg(ctl, { label: '补偿方式', options: [['none', '不补偿'], ['dob', '扰动观测器'], ['ff', '前馈']], value: 'none' });
    const sim = makeSim(K.randn), hb = K.buf(10), eb = K.buf(5), tried = {}, run = { none: 0, dob: 0, ff: 0 };
    const reset = () => { sim.reset(); hb.clear(); eb.clear(); };
    K.btn(K.box(ctl, 'btnrow'), '重来', reset, 'primary');
    K.box(d, 'legend', '左上：从侧面看的飞机，橙色杆 = 手臂（画长了），红箭头 = 手臂对机身的反作用力，虚线圈 = 悬停目标。下面左图：位置误差（厘米），右图：手臂角度和机身倾角（度）。读数“最近 5 秒平均误差”越小越好。');
    K.box(d, 'assume', '<b>简化：</b>只看侧面（二维）；整机 2.74 kg，其中手臂 0.632 kg 当成离关节 0.2 m 的一个点；关节像一个二阶伺服（14 rad/s，阻尼 0.9）。±70°、0.7 Hz 是故意做快的：峰值角速度约 5 rad/s，超过 SO-101 舵机的 3 rad/s，只为看清效果。前馈用的手臂模型和仿真完全一致（真机会有误差）；观测器用精确推力和带噪声的加速度（8 Hz 低通），没有延迟；姿态控制没有积分项。');
    api.loop(dt => {
      K.sub(Math.min(dt, 0.05), 0.002, h => {
        const tgt = sw.v === '1' ? K.rad(70) * Math.sin(2 * PI * sF.v * (sim.t + h)) : K.rad(sP.v);
        eb.push(sim.t + h, sim.step(h, tgt, md.v));
        const q = sim.q; if (Math.abs(q.th) > 1.6 || Math.abs(q.x) > 6 || q.z <= 0) reset();
        if (sw.v === '1') { run[md.v] += h; if (run[md.v] > 5) tried[md.v] = 1; }
      });
      const q = sim.q;
      hb.push(sim.t, Math.hypot(q.x, q.z - 2) * 100, K.deg(q.th), K.deg(sim.ph));
      const c = K.col(), a = cA.fit(), v = K.view(a.w, a.h, -1.2, 1.2, 1.3, 2.5, 8), ctx = a.ctx;
      K.grid(ctx, v, c, 1);
      ctx.strokeStyle = c.warn; ctx.lineWidth = 1.5; ctx.setLineDash([4, 4]); ctx.beginPath(); ctx.arc(v.X(0), v.Y(2), 10, 0, 7); ctx.stroke(); ctx.setLineDash([]);
      K.drawQuad(ctx, v.X(q.x), v.Y(q.z), q.th, v.s * 1, { arm: { len: la * 1.6, phi: sim.ph }, thrust: [q.T / q.Tmax + q.M / q.L / q.Tmax, q.T / q.Tmax - q.M / q.L / q.Tmax] });
      const Fm = Math.hypot(sim.F[0], sim.F[1]);
      if (Fm > 0.05) K.arrow(ctx, v.X(q.x), v.Y(q.z), v.X(q.x) + sim.F[0] * 14, v.Y(q.z) - sim.F[1] * 14, c.bad, 2.5);
      const b = cB.fit(), Wn = K.win(sim.t, 10);
      K.plot(b.ctx, 0, 0, b.w / 2, b.h, { title: '位置误差', unit: 'cm', x: Wn, y: [0, 15], series: [{ buf: hb, i: 1, color: c.acc, label: '误差' }], xfmt: x => x.toFixed(0) + 's' });
      K.plot(b.ctx, b.w / 2, 0, b.w / 2, b.h, { title: '角度', unit: '°', x: Wn, y: [-80, 80], series: [{ buf: hb, i: 3, color: c.warn, label: '手臂' }, { buf: hb, i: 2, color: c.acc, label: '机身倾角' }], xfmt: x => x.toFixed(0) + 's' });
      const n = eb.d.length || 1, em = eb.d.reduce((s, p) => s + p[1], 0) / n * 100;
      tl.set({ err: em, th: K.deg(q.th), ph: K.deg(sim.ph), F: Fm, tq: sim.tau });
      if (Object.keys(tried).length === 3) api.done(`三种办法都看过 5 秒以上了。离线算出的 5 秒平均误差：不补偿 ${f1(avg('none'))} cm，观测器 ${f1(avg('dob'))} cm，前馈 ${f1(avg('ff'))} cm。`);
    });
  }

  /* end-effector error: base position error + r x tilt */
  function eeDemo(box, api) {
    const d = K.demo(box, '动手', '机身偏一点，末端偏多少', '');
    const fig = K.h(`<figure class="svgfig narrow" style="margin:0">${figEE(10, 1).svg}</figure>`); d.appendChild(fig);
    const out = K.box(d, 'legend', '');
    const ctl = K.box(d, 'controls');
    let eb0 = 10, th0 = 1, okA = false, okB = false;
    const upd = () => {
      const r = figEE(eb0, th0); fig.querySelector('svg').outerHTML = r.svg;
      out.innerHTML = `机身偏 ${eb0} mm、前倾 ${th0.toFixed(1)}° → 末端偏 <b>${r.err.toFixed(1)} mm</b>。倾角每 1° 约 ${EE_DEG.toFixed(1)} mm。`;
      if (eb0 === 0 && th0 >= 1.9 && r.err > 15) okA = true;
      if (th0 === 0 && eb0 >= 19) okB = true;
      if (okA && okB) api.done('看到了：2° 的倾角让末端偏约 16 mm；20 mm 的位置误差只让末端偏 20 mm。倾角被 0.47 m 的杆放大。');
    };
    K.slider(ctl, { id: 'c17-eb', label: '机身位置误差（向前）', min: 0, max: 30, step: 1, value: 10, fmt: v => v + ' mm', on: v => { eb0 = v; upd(); } });
    K.slider(ctl, { id: 'c17-th', label: '机身倾角误差（低头）', min: 0, max: 4, step: 0.1, value: 1, fmt: v => v.toFixed(1) + '°', on: v => { th0 = v; upd(); } });
    K.box(d, 'assume', '<b>简化：</b>只看侧面，手臂固定在作业姿态；末端离机身中心 0.466 m；虚影是目标位置，实体是机身偏了以后的位置。倾角画得和真实一样小，所以要看读数。');
    upd();
  }

  /* ---------------- shared bits ---------------- */
  const hov4 = { f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF };
  const foldT = { f1: DF.fr, f2: DF.re, f3: DF.fr, f4: DF.re }, workT = { f1: DW.fr, f2: DW.re, f3: DW.fr, f4: DW.re };
  const note3d = '3D 模型里的手臂只有“收起”一个姿态；作业姿态的数字来自仓库模型的计算。';
  const refs = `<ul>
<li>F. Ruggiero, V. Lippiello, A. Ollero, 2018. Aerial Manipulation: A Literature Review. <i>IEEE Robotics and Automation Letters</i> 3(3):1957–1964. —— 空中操作综述；集中式 / 分散式控制的分类。</li>
<li>A. Ollero, M. Tognon, A. Suárez, D. Lee, A. Franchi, 2022. Past, Present, and Future of Aerial Robotic Manipulators. <i>IEEE Transactions on Robotics</i> 38(1):626–645. —— 领域全景。</li>
<li>D. Lunni, A. Santamaria-Navarro, R. Rossi, P. Rocco, L. Bascetta, J. Andrade-Cetto, 2017. Nonlinear Model Predictive Control for Aerial Manipulation. <i>ICUAS 2017</i>, pp. 87–93. —— 用非线性 MPC 同时规划机身和手臂。</li>
<li>G. Nava, Q. Sablé, M. Tognon, D. Pucci, A. Franchi, 2020. Direct Force Feedback Control and Online Multi-Task Optimization for Aerial Manipulators. <i>IEEE Robotics and Automation Letters</i> 5(2):331–338. —— 用在线二次规划同时处理力、运动和姿态多个任务。</li>
<li>H. Chen, B. Ye, X. Liang, W. Deng, X. Lyu, 2025. NDOB-based Control of a UAV with Delta-Arm Considering Manipulator Dynamics. arXiv:2501.06122. —— 扰动观测器 + 手臂前馈，指令以推力 + 角速度发给 PX4。</li></ul>`;

  /* ---------------- the film ---------------- */
  K.film({
    id: 'c17', num: 17, part: 2, title: '带机械臂飞行', sub: '手臂一动，重心、反作用力和惯量怎样扰动机身，又怎样补偿', minutes: 22,
    model: 'x500arm',
    next: { id: 'c18', num: 18, title: '论文里的数学物理' },
    phys: { m: MT, twr: 1.95 }, kf: 0.028,
    state: { aDx: 0, aG: 0, aTq: 0, aSw: 0, aRf: 0, aRt: 0, aIx: 0, aIy: 0, aIz: 0, sg: 1 },
    cams: {
      hero: { caz: PI + 0.75, cel: 0.26, cdist: 2.2, cty: -0.05 },
      side: { caz: PI / 2, cel: 0.1, cdist: 1.9, cty: -0.08 },
      wide: { caz: PI + 1.0, cel: 0.2, cdist: 3.1, cty: -0.3 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'dxm', frame: 'body', at: [0, 0, -POSE.fold.dz], dir: [1, 0, 0], len: POSE.fold.dx * X5, op: 'aDx', color: 'acc', w: 0.008, label: `前移 ${f2(POSE.fold.dx * 1000)} mm（×${X5}）`, lpad: 0.03, loff: [0, 0, 0.09], legend: '质心相对推力中心前移（画大 5 倍）' },
        { id: 'gc', frame: 'body', at: [POSE.fold.dx * X5, 0, -POSE.fold.dz], dir: [0, 0, -1], len: 0.28, op: 'aG', color: 'bad', w: 0.009, label: `重力 ${f1(W)} N`, lpad: 0.04, legend: '重力' },
        { id: 'swa', frame: 'body', at: [0.29, 0, -0.26], dir: s => [s.sg, 0, 0], len: 0.16, op: 'aSw', color: 'warn', w: 0.008, label: s => s.sg > 0 ? '手臂往前加速' : '手臂往后加速', lpad: 0.04, loff: [0, 0, -0.1], legend: '手臂的加速方向' },
        { id: 'rfa', frame: 'body', at: [0, 0, -0.05], dir: s => [-s.sg, 0, 0], len: 0.2, op: 'aRf', color: 'bad', w: 0.008, label: '反作用力', lpad: 0.04, loff: [0, 0, 0.07], legend: '机身受到的反作用力 / 反扭矩' },
        { id: 'rta', frame: 'body', at: [0.25, 0, 0.1], dir: s => [0, 0, -s.sg], len: 0.14, op: 'aRt', color: 'bad', w: 0.008, label: s => s.sg > 0 ? '反扭矩：低头' : '反扭矩：抬头', lpad: 0.04, loff: [0, 0, 0.06] },
        { id: 'ix', frame: 'body', at: [0, 0, 0], dir: [-1, 0, 0], len: 0.34, op: 'aIx', color: 'warn', w: 0.008, label: `滚转 −${Math.abs(chg(0)).toFixed(0)}%`, lpad: 0.05 },
        { id: 'iy', frame: 'body', at: [0, 0, 0], dir: [0, -1, 0], len: 0.34, op: 'aIy', color: 'acc', w: 0.008, label: `俯仰 +${chg(1).toFixed(0)}%`, lpad: 0.05 },
        { id: 'iz', frame: 'body', at: [0, 0, 0], dir: [0, 0, -1], len: 0.3, op: 'aIz', color: 'b', w: 0.008, label: `偏航 +${chg(2).toFixed(0)}%`, lpad: 0.05 },
      ],
      lines: [{ id: 'tc', frame: 'body', pts: [[0, 0, -0.35], [0, 0, 0.3]], dash: true, op: 'aDx', color: 'soft', legend: '推力中心（虚线）' }],
      labels: [{ id: 'tqL', frame: 'body', at: [-0.1, 0, 0.3], text: `低头力矩 ${f2(DF.tq)} N·m`, op: 'aTq', color: 'warn' }],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', id: 'cover', kick: '第 17 章', say: '挂上一条手臂，飞机就不再对称了。', toc: '挂上手臂，飞机不再对称',
        sub: '这一章回答三个问题：① 机身下挂一条手臂，会从哪三方面影响飞行？② 手臂伸出去，前后桨要差多少推力？用数字算一遍。③ 补偿手臂：当扰动去估、事先前馈、还是机身手臂一起控？',
        note: '先修：第 3 章（混控）、第 4 章（动力学）、第 14 章（观测器）、第 15 章（INDI、L1）、第 16 章（MPC）。点击任意处（或按 → / 空格）继续。',
        st: { cam: 'hero', h: 'land', spin: 0, rot: 0, lab: 0, part: '' },
        beats: [{ at: 0.2, set: { caz: PI + 1.15, cel: 0.2, cdist: 2.0 }, dur: 7, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。挂在机身下面的机械臂是 SO-101（© TheRobotStudio，Apache-2.0，经装配、减面和格式转换）。所有力的箭头用同一个比例尺（每牛顿 2.8 cm）；机身的动作是示意，不是仿真。</p>` }] },
      { id: 'armmass', kick: '多了什么', say: '手臂 0.632 kg，占起飞质量的 23%。',
        sub: '这条 <b>SO-101 机械臂</b>（几个关节的小机器臂）挂在机身下方。整架飞机起飞质量 2.745 kg，手臂占了近四分之一，而且它不在机身正中，偏在前方。亮起来的就是手臂。',
        read: [ro('手臂质量', MA, 3, 'kg', 'b'), ro('起飞质量', MT, 3, 'kg', 'ink'), ro('手臂占比', MA / MT * 100, 0, '%', 'acc', '0.632 ÷ 2.745 =')],
        st: { cam: 'hero', h: 'land', spin: 0, rot: 0, part: 'arm', caz: PI + 1.0 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }] },
      { id: 'rw1', kick: '第一个直觉', rw: { from: '手臂不动 → 对飞行没有影响？', to: '手臂不动，重心也已经偏了。' }, toc: '手臂不动，重心也偏了',
        sub: '重量不会因为手臂不动就消失：0.632 kg 偏在前方，一直在把机头往下拉。',
        st: { cam: 'hero', h: 0, spin: 1, rot: 0.3, part: '', f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF },
        beats: [{ at: 1.2, strike: 1 }, { at: 2.0, type: 1 }] },
      { id: 'three', kick: '三种影响', say: '手臂从三个方面改变飞机。', toc: '三种影响：重心、反作用、惯量',
        sub: '下面一种一种讲；讲完后你可以自己切换着看一遍。',
        chips: [{ t: '重心偏移', s: '手臂不动也有' }, { t: '反作用力', s: '手臂一动才有' }, { t: '转动惯量', s: '换姿态就变' }], chipCols: 3,
        st: { cam: 'side', h: 0, spin: 1, rot: 0.3, part: '', f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF },
        beats: [
          { at: 0.6, chip: 0, set: { aDx: 1, aG: 1 }, dur: 0.6 },
          { at: 2.2, chip: 1, set: { aDx: 0, aG: 0, aSw: 1, aRf: 1, aRt: 1, sg: 1 }, dur: 0.6 },
          { at: 3.8, chip: 2, set: { aSw: 0, aRf: 0, aRt: 0, aIx: 1, aIy: 1, aIz: 1, part: 'arm' }, dur: 0.6 },
          { at: 5.4, chip: [0, 1, 2], set: { aIx: 0, aIy: 0, aIz: 0, part: '' }, dur: 0.6 }],
        more: [{ t: '三种影响对照表', html: `<div class="tblwrap"><table class="tbl">
<tr><th>影响</th><th>什么时候出现</th><th>对机身的效果</th></tr>
<tr><td><b>重心偏移</b></td><td>手臂偏向一侧，哪怕不动</td><td>整机质心离开推力中心，重力产生持续的“栽倒力矩”；要靠前后（或左右）桨一直差速顶住</td></tr>
<tr><td><b>反作用力 / 反扭矩</b></td><td>手臂加速、减速</td><td>手臂往前甩，机身被往后推（牛顿第三定律）；舵机拧手臂，同时反着拧机身</td></tr>
<tr><td><b>惯量变化</b></td><td>手臂换姿态</td><td>同样的力矩转得快慢不同；按一种姿态调好的增益，换姿态后偏软或偏硬</td></tr>
</table></div><p>第一种慢、持续；第二种随动作快慢而定，猛甩一下就是一次冲击；第三种改变的是“飞机有多难转”。</p>` }] },

      /* ---------- 重心偏移 ---------- */
      { sec: '重心偏移', id: 'comdef', kick: '第一种：重心', say: '手臂在前，整机重心跟着往前挪。', toc: '整机重心前移',
        sub: '<b>质心</b>（重心）= 整机质量的“平均位置”，重力就作用在这一点。<b>推力中心</b>= 四个桨推力的平均位置，在机身正中。机身其余部分前后对称，所以只有手臂能让质心离开中心。',
        read: [ro('手臂质心在前', POSE.fold.xa * 1000, 1, 'mm', 'b'), ro('整机质心前移', POSE.fold.dx * 1000, 2, 'mm', 'acc', f1(MA) + ' × 82.3 ÷ 2.745 =')],
        note: '收起姿态。画面里质心前移放大了 5 倍，重力箭头画短了；伸到作业姿态，前移 41.98 mm（后面看）。',
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0.3, part: '', lab: 0 }, hov4),
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.4, set: { aDx: 1 }, dur: 0.6, show: '.r1' }, { at: 2.6, set: { aG: 1 }, dur: 0.6 }, { at: 3.2, show: '.flm-note' }] },
      { id: 'comfig', kick: '真实尺寸', say: '手臂伸到作业姿态：重心前移 42 mm。', toc: '作业姿态：重心前移 42 mm', small: 1,
        fig: figCoM, figCap: '侧视，机头朝右，按真实比例。蓝 = 手臂（0.632 kg）和它的质心点；青色十字 = 整机质心，青色横线 = 它离推力中心（竖虚线）的距离 Δx；红箭头 = 重力；橙弧 = 低头力矩；机身两侧的数字 = 前后桨的推力。',
        cap: '这是手臂伸到最远（作业姿态）时的侧面图。<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.s-arm'], focus: { t: '.s-arm', label: '手臂' }, cap: `<b>手臂</b> ${MA} kg，它的质心在机身中心前方 ${mm(POSE.work.xa)} mm。` },
          { click: true, on: ['.s-com'], focus: { t: '.s-com', label: '整机质心' }, cap: `<b>整机质心</b>跟着前移 ${f1(POSE.work.dx * 1000)} mm，离开了推力中心。` },
          { click: true, on: ['.s-g', '.s-tq'], focus: { t: '.s-g, .s-tq', label: '重力 → 力矩' }, cap: `<b>重力</b>作用在质心，形成 ${f2(DW.tq)} N·m 的力矩，想让机头往下栽。` },
          { click: true, on: ['.s-thr', '.s-body'], focus: { t: '.s-thr', label: '前后桨' }, cap: `<b>前桨多推、后桨少推</b>：每个前桨 ${f2(DW.fr)} N，后桨 ${f2(DW.re)} N。` }] },
      { id: 'comformula', kick: '重心的式子', type: 'formula', say: '力矩 = 重量 × 质心离推力中心的距离。', toc: '式子：τ = m g · Δx',
        tex: ['\\cwarn{\\tau} = \\cbad{m g}\\cdot\\cacc{\\Delta x}', '\\cacc{\\Delta x} = \\frac{\\cb{m_{\\text{臂}}\\,x_{\\text{臂}}}}{m}'],
        sym: [['\\tau', '重力对推力中心的力矩（N·m；读“套”）'], ['m g', '整机重量：2.745 kg × 9.81 = 26.9 N'], ['\\Delta x', '整机质心在推力中心前方多远（m；Δ 读“德尔塔”）'], ['m_{\\text{臂}}', '手臂质量 0.632 kg'], ['x_{\\text{臂}}', '手臂自己的质心在机身中心前方多远（m）'], ['m', '整机质量 2.745 kg']],
        sub: '力矩就是“拧”的力（第 3 章：力 × 力臂）。这里的力是整机重量，力臂是质心偏离多远。数一遍：收起 0.632 × 82.3 mm ÷ 2.745 = 18.95 mm，力矩 0.51 N·m；伸出去 0.632 × 182.3 mm ÷ 2.745 = 41.98 mm，力矩 1.13 N·m。',
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0.3, aDx: 1, aG: 1, part: '' }, hov4),
        more: [{ t: '数字从哪来', html: `<p>数字来自 PX4 x500 仿真模型和 SO-101 机械臂的 CAD 质量（${K.ours('', '')}作业姿态 = 手臂向前伸、离机身中心最远约 0.47 m）。</p><p>和第 3 章的混控连起来：要产生一个抬头力矩顶住它，混控把前面两个桨加快、后面两个减慢。力矩一直在，桨的差速也就一直在。</p>` }] },
      { id: 'thrust', kick: '桨来顶住它', say: '前桨多推、后桨少推，把机头顶回来。', toc: '前后桨差速顶住',
        sub: '重力想让机头往下栽，第 3 章的混控就让前面两个桨加快、后面两个减慢。力矩一直在，差速也就一直在。<b>点一下</b>，看手臂伸出去以后。',
        read: [ro('前桨（收起）', DF.fr, 2, 'N', 'acc', `(${f1(W)}+${f2(DF.dF)})÷4=`), ro('后桨（收起）', DF.re, 2, 'N', 'acc', `(${f1(W)}−${f2(DF.dF)})÷4=`),
          ro('前桨（伸出）', DW.fr, 2, 'N', 'warn', `(${f1(W)}+${f2(DW.dF)})÷4=`), ro('后桨（伸出）', DW.re, 2, 'N', 'warn', `(${f1(W)}−${f2(DW.dF)})÷4=`)],
        note: note3d,
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 1, part: '', lab: 1, lt: 'num', caz: PI + 0.9 }, hov4),
        beats: [{ at: 0.4, set: foldT, dur: 0.8, show: '.r0, .r1' }, { at: 1.6, show: '.flm-note' },
          { click: true, set: workT, dur: 1.0, show: '.r2, .r3' }] },
      { id: 'margin', kick: '力气还剩多少', say: '伸出手臂后，前桨要用到最大推力的 64%。', toc: '前桨余量变小',
        sub: '每个桨最多推 13.1 N。悬停时平均每个桨只用 51%，手臂伸出去后前桨用了 64%：留给抗风和机动的力气少了。',
        read: [ro('悬停平均', HOVF / TROT * 100, 0, '%', 'acc', `${f2(HOVF)} ÷ 13.1 =`), ro('伸出后的前桨', DW.fr / TROT * 100, 0, '%', 'warn', `${f2(DW.fr)} ÷ 13.1 =`)],
        bar: { v: DW.fr / TROT * 100, labels: [[0, '0'], [HOVF / TROT * 100, '平均 51%'], [DW.fr / TROT * 100, '前桨 64%'], [100, '最大 13.1 N']] },
        st: Object.assign({ cam: 'hero', h: 0, spin: 1, rot: 1, ghost: 1, part: '', caz: PI + 0.9 }, workT),
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.4, show: '.r1, .flm-barw' }],
        more: [{ t: '用真实尺寸走一遍（6 步）', mount: el => { el.innerHTML = '<p>用真实的 X500 + SO-101 尺寸，把手臂从收起伸到作业姿态，一步步算重心、力矩、桨的推力和惯量。</p>'; K.steps(el, { title: `X500 + SO-101（${MT} kg）：手臂从收起伸到作业姿态`, steps: walk }); } }] },

      /* ---------- 手臂一动 ---------- */
      { sec: '手臂一动', id: 'reactq', kick: '停一下，想一想', say: '悬停时，手臂突然往前上方甩出去。机身会怎样？', small: 1, type: 'pause', toc: '手臂往前甩：机身会怎样？',
        sub: '上面讲的是手臂“停着”的影响。现在手臂动起来：橙色箭头是手臂的加速方向。想一想：你推墙的时候，墙对你做了什么？',
        think: { a: '机身被往后推，同时机头往下压。', why: '手臂被舵机推向前，机身就被推向后（牛顿第三定律）；舵机拧手臂的同时，也在反着拧机身。红色箭头 = 机身受到的反作用力和反扭矩。' },
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0.3, part: '', sg: 1 }, hov4),
        beats: [{ at: 0.5, set: { aSw: 1 }, dur: 0.5 }, { click: true, reveal: 1, set: { aRf: 1, aRt: 1, pitch: -5 }, dur: 0.6 }] },
      { id: 'reactfig', kick: '一步一步看', say: '手臂加速的那一下，机身被反着推。', toc: '手臂加速：反作用力和反扭矩', small: 1,
        fig: figReact, figCap: '侧视示意图（演示模型：一条手臂挂在机身下，机头朝右）。橙 = 手臂的加速和舵机的拧动，红 = 机身受到的反作用力和反扭矩。箭头只表示方向，长短不按比例。',
        cap: '<b>反作用力</b> = 手臂被推向哪边，机身就被推向反方向。<b>反扭矩</b> = 舵机拧手臂时，也在反着拧机身。<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.r-acc'], focus: { t: '.r-acc', label: '手臂加速' }, cap: '<b>手臂加速</b>：舵机让手臂往前上方甩。' },
          { click: true, on: ['.r-F'], focus: { t: '.r-F', label: '反作用力' }, cap: '<b>反作用力</b>：手臂被推向前，机身就被推向后。' },
          { click: true, on: ['.r-tq'], focus: { t: '.r-tq', label: '反扭矩' }, cap: '<b>反扭矩</b>：舵机拧手臂的同时，反着拧机身。' },
          { click: true, on: ['.r-fast', '.r-acc', '.r-F', '.r-tq'], focus: { t: '.r-fast', label: '越猛越大' }, cap: '<b>越猛越大</b>：力 ∝ 手臂质量 × 加速度；手臂停下来时方向反过来。' }] },
      { id: 'reactformula', kick: '反作用的式子', type: 'formula', say: '反推的力 = 手臂质量 × 手臂的加速度，方向相反。', small: 1, toc: '式子：F = −m·a',
        tex: ['\\cbad{\\mathbf F_{\\text{反}}} = -\\,m_{\\text{臂}}\\,\\cwarn{\\mathbf a_{\\text{臂}}}', '\\cbad{\\tau_{\\text{反}}} = -\\left(m_{\\text{臂}}\\, l^2\\,\\ddot\\varphi + m_{\\text{臂}}\\, g\\, l\\sin\\varphi\\right)'],
        sym: [['\\mathbf F_{\\text{反}}', '手臂对机身的反作用力（N）'], ['m_{\\text{臂}}', '手臂质量 0.632 kg'], ['\\mathbf a_{\\text{臂}}', '手臂质心的加速度（m/s²）；负号 = 方向相反'], ['\\tau_{\\text{反}}', '手臂对机身的扭矩（N·m）'], ['l', '关节到手臂质心的距离（m）'], ['\\varphi', '手臂离竖直向下的角度（读“发”）'], ['\\ddot\\varphi', '角加速度：角速度每秒变多少（rad/s²）']],
        sub: '加速度 = 速度每秒变多少。摆得越猛，反推越大。扭矩那一行的第二项 m g l sinφ 就是前面讲的重心力矩：手臂摆开，重力的力臂也变了。',
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0.3, part: '', sg: 1, aSw: 1, aRf: 1, aRt: 1, pitch: -5 }, hov4),
        more: [{ t: '举一个数', html: `<p>举个数（演示模型：手臂 0.632 kg 集中在离关节 0.2 m 处）：φ = 30°、角速度 2 rad/s、角加速度 10 rad/s²。切向加速度 0.2 × 10 = 2.0 m/s²，向心加速度 0.2 × 2² = 0.8 m/s²，反作用力约 0.632 × 2.15 = 1.36 N；转动项 0.632 × 0.2² × 10 = 0.25 N·m，重力项 0.632 × 9.81 × 0.2 × sin30° = 0.62 N·m。</p>
<p>机身本身在晃时，手臂的绝对加速度还要加上机身的加速度，演示里的模型算进去了（“动手：悬停时挥手臂”那一幕）。</p>` }] },

      /* ---------- 惯量 + 三种一起看 ---------- */
      { sec: '惯量，和三种影响', id: 'inertia', kick: '第三种：惯量', say: '手臂伸出去，飞机转起来更“沉”。', toc: '转动惯量变了', small: 1,
        fig: figInertia(), figCap: '三组柱子 = 滚转、俯仰、偏航三个轴的转动惯量（kg·m²，绕整机质心）。每组三根：灰 = X500 机身本体，蓝 = 带臂收起，青 = 带臂伸到作业姿态。',
        cap: '<b>转动惯量</b>：转起来有多“沉”。质量离转轴越远，惯量越大（第 4 章讲过）。<b>点一下</b>，一个轴一个轴看。',
        beats: [
          { click: true, on: ['.ax0'], focus: { t: '.ax0', label: `滚转 −${Math.abs(chg(0)).toFixed(0)}%` }, cap: `<b>滚转</b>（绕前后方向的轴）：手臂伸出去后质心往前、往上，离这根轴反而近了，惯量<b>变小 ${Math.abs(chg(0)).toFixed(0)}%</b>。` },
          { click: true, on: ['.ax1'], focus: { t: '.ax1', label: `俯仰 +${chg(1).toFixed(0)}%` }, cap: `<b>俯仰</b>（点头的轴）：手臂离这根轴远了，惯量<b>变大 ${chg(1).toFixed(0)}%</b>。` },
          { click: true, on: ['.ax2'], focus: { t: '.ax2', label: `偏航 +${chg(2).toFixed(0)}%` }, cap: `<b>偏航</b>（转头的轴）：同理，惯量<b>变大 ${chg(2).toFixed(0)}%</b>。` }] },
      { id: 'ialpha', kick: '惯量的式子', type: 'formula', say: '同样的力矩，惯量越大，转得越慢。', toc: '式子：角加速度 = 力矩 ÷ 惯量',
        tex: '\\cacc{\\dot\\omega} = \\frac{\\cwarn{\\tau}}{\\cb{I}}',
        sym: [['\\dot\\omega', '角加速度：角速度每秒变多少（rad/s²）'], ['\\tau', '力矩（N·m）'], ['I', '转动惯量（kg·m²）']],
        sub: '这和“加速度 = 力 ÷ 质量”是一回事，只是换成了转动。数一遍：同样 0.5 N·m 的俯仰力矩，收起时 0.5 ÷ 0.0538 = 9.3 rad/s²，作业姿态 0.5 ÷ 0.0654 = 7.6 rad/s²。调好的姿态增益，带臂后反应变慢。',
        st: { cam: 'side', h: 0, spin: 1, rot: 0.3, part: 'arm', f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF },
        more: [{ t: '为什么滚转反而变小、这对控制器意味着什么', html: `<p>转动惯量看质量离转轴多远。收起时手臂折在机身正下方，离滚转轴（机身前后方向）和俯仰轴都有一段竖直距离；伸到作业姿态后，手臂质心往前移、往上抬（离机身更近一点），所以离滚转轴变近（−21%），离俯仰轴和偏航轴变远（+22%、+41%）。这些数都是绕整机质心算的，包括手臂各连杆自己的惯量。</p>
<p>对控制器的意思：第 8 章的角速度环增益是按一种惯量调的。惯量大 22%，同样的增益下回路变慢、带宽变低；惯量变小则反过来，增益显得偏大。手臂姿态变化不大时，这通常靠鲁棒性扛过去；要更准，就按手臂姿态调整增益，或者用把惯量写进模型的方法（第 12、16 章）。</p>` }] },
      { id: 'effects', kick: '动手', type: 'demo', say: '三种影响，自己切着看。', toc: '动手：三种影响',
        task: '<ol><li>先选<b>① 重心偏移</b>：红箭头是重力，青箭头是质心前移；看四个桨的箭头，前面两个比后面两个长。</li><li>切到<b>② 反作用</b>：橙箭头是手臂的加速方向，红箭头是机身受到的反作用力，方向相反；机身跟着来回点头。</li><li>切到<b>③ 惯量</b>：亮起的是手臂，三个箭头标出三个轴上惯量的变化。三种都看过，这一幕就算完成。</li></ol>',
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 1, lab: 0, part: '' }, hov4), mount: effects },

      /* ---------- 怎么补偿 ---------- */
      { sec: '怎么补偿', id: 'ways', kick: '怎么办', say: '手臂的力，飞机怎样才能“知道”？', toc: '手臂的力从哪里知道', small: 1,
        fig: figWays, figCap: '方框 = 模块，线 = 信号。红箭头 = 手臂给飞机的力和力矩；蓝色框线 = 扰动估计；青色 = 用臂模型的前馈和“全身”这一圈。',
        cap: '最简单的办法是不管：让反馈（第 7 章）慢慢顶回来。想做得更好，就要提前知道、或者事后估出手臂的力。<b>点一下</b>，看四种办法。',
        beats: [
          { click: true, on: ['.n-arm', '.a-d', '.a-fb', '.n-plant'], focus: { t: '.a-d', label: '手臂的力' }, cap: '<b>不管它</b>：手臂的力直接进飞机，先出误差，反馈再顶回来。' },
          { click: true, on: ['.n-est'], focus: { t: '.n-est', label: '扰动估计' }, cap: '<b>当扰动估计</b>（第 14、15 章讲过）：从测量反推“多出来的力”再减掉。不用手臂模型，但晚一拍。' },
          { click: true, on: ['.n-mdl', '.n-arm'], focus: { t: '.n-mdl', label: '前馈' }, cap: '<b>前馈</b>（第 7 章讲过：不等误差出现，按已知的东西提前出力）：手臂动作是自己下的指令，用臂模型事先算出力和力矩，提前抵消。' },
          { click: true, on: ['.n-wb', '.n-ctl', '.n-arm'], focus: { t: '.n-wb', label: '全身控制' }, cap: '<b>全身控制</b>：把机身和手臂当成一个系统，一起算推力、姿态和关节指令（如第 16 章的 MPC）。' }] },
      { id: 'cmp', kick: '三种办法比一比', say: '估计、前馈、全身：各有各的代价。', toc: '三种办法比一比',
        sub: '区别只在一件事：手臂的力，是事后估出来、事先算出来，还是和机身一起规划。',
        chips: [{ t: '当扰动估计', s: '不用手臂模型；但扰动先出现、才估得出，总晚一拍。慢、持续的偏移补得好。' }, { t: '前馈已知动作', s: '手臂怎么动是自己定的：事先算出、提前抵消。要手臂参数，模型不准就补不准。' }, { t: '全身联合控制', s: '机身 + 手臂一个模型一起优化（MPC、二次规划）。最全面，也最复杂、最费算力。' }], chipCols: 3,
        st: { cam: 'hero', h: 0, spin: 1, rot: 0.3, part: 'arm', caz: PI + 1.0, f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF },
        beats: [{ at: 0.8, chip: 0 }, { at: 2.6, chip: 1 }, { at: 4.4, chip: 2 }, { at: 6.0, chip: [0, 1, 2] }],
        more: [{ t: '对照表：要知道什么、什么时候起作用、代价', html: `<div class="tblwrap"><table class="tbl">
<tr><th>办法</th><th>要知道什么</th><th>什么时候起作用</th><th>代价</th><th>例子</th></tr>
<tr><td><b>当扰动估计</b>（第 14 章的观测器、积分器，第 15 章的 INDI、L1）</td><td>不需要手臂模型，只要机身的测量</td><td>扰动先让机身加速，估计器才看见：总晚一拍</td><td>慢动作、常值偏移补得好；快速挥动跟不上，滤波越快越抖</td><td>PX4 自己的积分器就是这一类</td></tr>
<tr><td><b>前馈已知动作</b></td><td>手臂计划的角度、角速度、角加速度（或关节编码器），以及连杆质量、长度</td><td>力还没出现就抵消</td><td>依赖模型：质量、舵机实际动作和指令有偏差，就补不准；常和估计器一起用</td><td>Chen 等 2025：扰动观测器 + 末端加速度前馈</td></tr>
<tr><td><b>全身 / 耦合控制</b></td><td>机身 + 手臂的完整动力学模型</td><td>规划时就把手臂的影响算进去，还能让手臂主动帮忙</td><td>模型复杂、计算量大，同样依赖模型准确</td><td>Lunni 等 2017：非线性 MPC 同时规划机身和手臂；Nava 等 2020：在线二次规划同时处理力、运动、姿态多个任务</td></tr>
</table></div>
<p>综述里常把这些分成两大类（Ruggiero、Lippiello、Ollero 2018）：<b>分散式</b>——机身和手臂各控各的，把对方当扰动（前两种）；<b>集中式</b>——把两者当一个系统一起建模（第三种）。舵机只能做位置控制、不能做力矩控制时，分散式往往更实际。</p>` }] },
      { id: 'swingq', kick: '停一下，想一想', say: '手臂 ±70° 来回挥：不补偿、观测器、前馈，谁的位置误差最小？', small: 1, type: 'pause', toc: '来回挥手臂：谁的误差最小？',
        sub: '<b>观测器</b>（第 14 章讲过）：从测量反推“多出来的力”再减掉。<b>前馈</b>：按手臂的计划动作，提前算出力。先猜一猜，再点一下看答案。',
        think: { a: `前馈最小。5 秒以后的平均误差：不补偿 ${f1(avg('none'))} cm，观测器 ${f1(avg('dob'))} cm，前馈 ${f1(avg('ff'))} cm。`, why: '观测器要等扰动先让机身动起来才估得出，总晚一拍；前馈在力出现之前就知道。前馈也不是 0：推力和姿态改变要时间。' },
        st: { cam: 'side', h: 0, spin: 1, rot: 0.3, part: 'arm', f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF },
        more: [{ t: '三条误差曲线，和“手臂停在 60° 不动”', mount: el => { el.innerHTML = K.fig(figSwing, `演示模型离线跑出的位置误差（厘米，横轴秒）：红 = 不补偿，蓝 = 观测器，青 = 前馈。5 秒以后的平均误差：不补偿 <b>${f1(avg('none'))} cm</b>，观测器 <b>${f1(avg('dob'))} cm</b>，前馈 <b>${f1(avg('ff'))} cm</b>。`) +
          `<p>同一个模型，不补偿、手臂停在 60°：最后机身是水平的，但飞机停在离目标约 <b>${last[2].toFixed(0)} cm</b> 的地方（往手臂那侧偏）。原因：这个实验的姿态控制没有积分项，要顶住 ${f2(ma * K.g * la * Math.sin(K.rad(60)))} N·m 的力矩，“想要的倾角”必须和实际倾角一直差约 ${Math.abs(last[4] - last[3]).toFixed(1)}°；这个倾角指令来自位置环，于是位置误差一直留着。真实飞控（比如 PX4）的角速度环有积分项，能慢慢把它补掉，但要先出现误差、过一段时间。</p>`; } }] },
      { id: 'swing', kick: '动手', type: 'demo', place: 'plate', say: '亲手挥一挥，比较三种补偿。', toc: '动手：悬停时挥手臂',
        task: '<ol><li>补偿方式选“不补偿”，把<b>手臂角度</b>拉到 60° 停住：飞机最后停在离橙圈几厘米的地方，回不去（原因见上一幕的“深入”）。</li><li>打开“来回挥动”，依次切换三种补偿方式，每次等 5 秒，看“最近 5 秒平均误差”：前馈最小。</li><li>把<b>挥动频率</b>拉到 1.2 Hz：挥得越快，观测器越跟不上。</li></ol>',
        st: { cam: 'side', h: 0, spin: 1, rot: 0.3, part: 'arm', f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF }, mount: swing },

      /* ---------- 看末端 ---------- */
      { sec: '看末端，不只看机身', id: 'eerw', kick: '第二个直觉', rw: { from: '机身只歪 1° → 夹爪也只偏一点点？', to: '1° 的倾角，被 0.47 m 的力臂放大成约 8 mm。' }, toc: '机身歪 1°：夹爪偏约 8 mm',
        sub: '任务看的是夹爪（<b>末端</b>）在哪，不是机身在哪。末端离机身中心 0.47 m：杆子越长，转一个小角度，杆头走得越远。',
        note: '画面里的倾角夸大了。',
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0.3, part: 'arm', pitch: 0 }, hov4),
        beats: [{ at: 0.6, set: { pitch: -7 }, dur: 1.4, e: 'io' }, { at: 1.4, strike: 1 }, { at: 2.2, type: 1 }, { at: 3.0, show: '.flm-note' }] },
      { id: 'eeformula', kick: '末端的式子', type: 'formula', say: '末端偏多少 ≈ 机身偏多少 + 离中心的距离 × 倾角。', small: 1, toc: '式子：e末端 ≈ e机身 + r·θ',
        tex: '\\cbad{e_{\\text{末端}}} \\approx \\cb{e_{\\text{机身}}} + \\cink{r}\\,\\theta',
        sym: [['e_{\\text{末端}}', '夹爪偏了多少（mm）'], ['e_{\\text{机身}}', '机身位置偏了多少（mm）'], ['r', '末端离机身中心的距离 0.466 m'], ['\\theta', '机身倾角误差，用弧度（1° = 0.0175 弧度；读“西塔”）']],
        sub: `r θ 就是“转一个小角度，远处的点走多远”：离得越远，走得越多。1° × 0.466 m ≈ ${EE_DEG.toFixed(1)} mm。`,
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0.3, part: 'arm', pitch: -4 }, hov4) },
      { id: 'eedemo', kick: '动手', type: 'demo', place: 'plate', say: '拉动两个滑块，看末端偏多少。', toc: '动手：末端和机身的误差',
        task: '<ol><li>把“机身倾角误差”拉到 2°、“机身位置误差”拉到 0：末端仍偏约 16 mm。</li><li>再把“机身位置误差”拉到 20 mm、“倾角误差”放回 0：末端只偏 20 mm。倾角对末端的影响被 0.47 m 的力臂放大。</li></ol>',
        st: Object.assign({ cam: 'side', h: 0, spin: 1, rot: 0.3, part: 'arm' }, hov4), mount: eeDemo,
        more: [,
          { t: '论文里怎么报末端误差', html: '<p>做空中操作的论文通常同时报<b>机身误差</b>和<b>末端误差</b>。例如 Chen 等 2025 在一架带 delta 臂的四旋翼上，让机身飞小圆、末端保持不动：末端误差远小于机身误差，因为手臂在主动抵消机身的晃动——这正是“全身”思路的好处。反过来，手臂不动时，末端误差通常大于机身误差，因为倾角误差被力臂放大。</p>' }] },

      /* ---------- 和前后章 ---------- */
      { sec: '和前后章的关系', id: 'links', kick: '这一章没有新工具', say: '力矩、混控、估计器、MPC：都是前面学过的。', toc: '和前后章的关系',
        sub: '这一章只是把它们用到了手臂上。点击一下，一张一张看。',
        chips: [{ t: '第 3 章：混控', s: '重心偏了，混控让前后桨一直差速' }, { t: '第 4 章：动力学', s: '手臂改变质心和惯量：同一组方程，参数变了' }, { t: '第 14、15 章：估计器', s: '观测器、INDI 和 L1 把手臂的力当扰动估出来' }, { t: '第 16 章：MPC', s: '全身控制：机身 + 手臂进同一个预测模型' }], chipCols: 2,
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, h: 0, spin: 1, rot: 0.3, part: '', f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.8, chip: 0 }, { at: 1.8, chip: 1 }, { at: 2.8, chip: 2 }, { at: 3.8, chip: 3 }, { at: 4.8, chip: [0, 1, 2, 3] }],
        more: [{ t: '在真实系统里：PX4 自己怎么吃掉手臂的影响', html: `<p>PX4 本身<b>不知道</b>挂了手臂，它靠积分器把手臂的影响当成扰动慢慢吃掉：</p>
<ul>
<li><span class="mono">MC_ROLLRATE_I</span> / <span class="mono">MC_PITCHRATE_I</span>（默认 0.2）：角速度环的积分增益。PX4 参数说明原文就写着可用来补偿“静态推力差或重心偏移”（compensate static thrust difference or gravity center offset）。</li>
<li><span class="mono">MC_RR_INT_LIM</span> / <span class="mono">MC_PR_INT_LIM</span>（默认 0.3）：这个积分器最多能出多少力（归一化力矩）。重心偏得太多，积分顶满也补不完。</li>
<li><span class="mono">MPC_XY_VEL_I_ACC</span>（默认 0.4）、<span class="mono">MPC_Z_VEL_I_ACC</span>（默认 2.0）：速度环的积分，吃掉剩下的位置偏差。</li>
</ul>
<p>要做前馈或全身控制，通常放在机载电脑上（第 6 章）：它知道手臂的指令和关节角，算好推力和姿态（或角速度 + 推力，CTBR）再发给 PX4。真机上还要注意：舵机的实际动作比指令慢，手臂猛停会激起机身晃动；重心偏移让一侧电机长期更累、更热。</p>
<p>以上参数名和默认值核对自 PX4 v1.18 源码（mc_rate_control、mc_pos_control 的参数定义）。</p>` + K.ours('', '') }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '手臂静止地伸向机身前方，对飞行的主要影响是？',
        o: ['没有影响，因为手臂没动', '整机重心前移，产生持续的低头力矩，前桨要一直多推', '机身被往后推', '机身开始偏航'], a: 1,
        e: '这是重心偏移：手臂不动也一直存在。不补偿的话，姿态控制靠误差去顶；有积分项也要先出现误差、过一会儿才补回来。容易选的“没有影响”：手臂不动也有重量，重量偏在前面就产生力矩。',
        w: { 0: '手臂不动也有重量；重量偏在前面，就产生力矩（@{comdef}）。', 2: '“被往后推”是手臂加速时才有的反作用（@{reactfig}），静止时没有。', 3: '偏航是绕竖直轴转头；手臂偏在前方，让机头往下栽，不是转头。' },
        h: '手臂不动，重量还在吗？重量作用在哪一点？（@{comdef}）', st: { cam: 'side', h: 0, spin: 1, rot: 0.3, part: '', aDx: 1, aG: 1, f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF } },
      { type: 'quiz', q: `整机 ${MT} kg，手臂伸出后整机质心前移 42 mm。重力对推力中心的力矩约是？`,
        o: ['0.11 N·m', '1.13 N·m', '11.3 N·m', '0，因为重力竖直向下'], a: 1,
        e: `力矩 = 重量 × 力臂 = ${MT} × 9.81 × 0.042 ≈ 1.13 N·m。容易选的 11.3 是把 42 mm 当成 0.42 m 了。`,
        w: { 0: `0.11 差了一个数量级：${f1(W)} N × 0.042 m = 1.13 N·m。`, 2: '11.3 是把 42 mm 当成了 0.42 m；换成米是 0.042 m。', 3: '重力竖直向下没错，但它作用在质心上；质心离推力中心 42 mm，就有力臂，就有力矩（@{comformula}）。' },
        h: '用 @{comformula} 的式子：重量 26.9 N × 质心前移（先换成米）。', st: { cam: 'side', h: 0, spin: 1, rot: 0.3, part: '', aDx: 1, aG: 1, f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF } },
      { type: 'quiz', q: '手臂在加速时，机身受到的反作用力大小跟什么成正比？',
        o: ['手臂的质量 × 手臂（质心）的加速度', '手臂的速度', '机身的质量', '桨的转速'], a: 0,
        e: '牛顿第三定律：机身推手臂多大的力，手臂就反推机身多大的力；这个力 = 手臂质量 × 手臂的加速度。容易选的“手臂的速度”：力看的是速度变得多快（加速度），不是速度本身；匀速转动时只剩向心那一小部分。',
        w: { 1: '力看的是速度变得多快（加速度），不是速度本身；匀速转动时只剩向心那一小部分。', 2: '机身质量决定机身被推得多快，不决定手臂反推它的力有多大。', 3: '桨的转速只影响推力，和手臂对机身的反推无关。' },
        h: '回看 @{reactformula}：式子里出现了手臂的哪两个量？', st: { cam: 'side', h: 0, spin: 1, rot: 0.3, part: '', sg: 1, aSw: 1, aRf: 1, aRt: 1, f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF } },
      { type: 'quiz', q: '要给手臂的影响做前馈补偿，需要知道什么？',
        o: ['风速', '手臂计划的角度、角速度、角加速度，以及连杆的质量和长度', '电池电压', '什么都不需要'], a: 1,
        e: '手臂的动作是我们自己下的指令，所以运动是已知的；质量、长度要事先测或查 CAD。风速、电池电压是别的扰动，和手臂的力无关。',
        w: { 0: '风是别的扰动，和手臂的力无关。', 2: '电池电压影响推力的大小，不是手臂的力。', 3: '前馈就是“按已知的东西提前出力”，总得知道手臂怎么动、有多重（@{ways}）。' },
        h: '前馈 = 按已知的东西提前出力：手臂的力由什么算出来？（@{ways}）', st: { cam: 'hero', h: 0, spin: 1, rot: 0.3, part: 'arm', f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF } },
      { type: 'quiz', q: '用扰动观测器（第 14 章）补偿手臂，主要缺点是？',
        o: ['完全没用', '扰动要先让机身动起来才估得出，总晚一拍；快速挥动时跟不上', '必须知道手臂的模型', '只能补偿重力'], a: 1,
        e: '它不需要手臂模型，但只能“事后发现”；前馈是“事先知道”。两者常一起用：前馈管已知的大头，观测器管剩下的。容易选的“必须知道手臂的模型”正好反了。',
        w: { 0: '它对慢的、持续的偏移补得很好，只是快速挥动时跟不上（@{swingq}）。', 2: '正好反了：观测器的好处就是不需要手臂模型，需要模型的是前馈。', 3: '它估的是“让机身多出来的加速度”，不管来源，不只重力。' },
        h: '观测器看见扰动，是在机身已经动起来之前，还是之后？（@{swingq}）', st: { cam: 'side', h: 0, spin: 1, rot: 0.3, part: 'arm', f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF } },
      { type: 'quiz', q: '手臂伸在作业姿态，末端离机身中心约 0.47 m。机身低头 1°（位置不变），末端大约偏多少？',
        o: ['约 0.1 mm', '约 8 mm', '约 47 mm', '不会偏'], a: 1,
        e: '0.47 m × 1° 的弧度（0.0175）≈ 8 mm。所以末端误差通常比机身误差大：倾角误差被力臂放大。容易选的 47 mm：把 1° 当成了 0.1 弧度；1° 只有 0.0175 弧度。',
        w: { 0: '差了约 80 倍：0.47 m × 0.0175 ≈ 8 mm，不是 0.1 mm。', 2: '47 mm 是把 1° 当成了 0.1 弧度；1° 只有 0.0175 弧度。', 3: '机身位置没变，但机身一低头，0.47 m 外的末端就跟着转过去（@{eeformula}）。' },
        h: '末端偏 ≈ 距离 × 倾角（弧度）：1° = 0.0175 弧度。（@{eeformula}）', st: { cam: 'side', h: 0, spin: 1, rot: 0.3, part: 'arm', pitch: -4, f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 17 章 · 完', say: '这一章，就这三件事。',
        take: [`<b>重心偏移 = 持续力矩</b>：手臂伸出去，质心前移 ${Math.round(POSE.work.dx * 1000)} mm，${f2(DW.tq)} N·m 的低头力矩一直在，前桨要一直多推。`, '<b>手臂一动就反推机身</b>：反作用力、反扭矩和手臂的加速度成正比、方向相反；惯量也跟着姿态变。', '<b>估计、前馈、全身</b>：估计不用模型但晚一拍；前馈事先抵消但靠模型；全身最全面也最贵。'],
        sub: '下一章是第 18 章 <a href="#c18">论文里的数学物理</a>：把论文里用到、前面没展开的李群、ISS、HJB/MPC 数学、GP/neural ODE、叶素气动和拉格朗日力学补上。',
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, h: 0, spin: 1, rot: 0.3, part: '', lab: 0, f1: HOVF, f2: HOVF, f3: HOVF, f4: HOVF },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: refs + `<p><b>图片与模型来源：</b>3D 模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）与 SO-101 机械臂 CAD（© TheRobotStudio，Apache-2.0，经简化并转为 GLB）。公式排版：KaTeX（MIT）。本章的图都由页面代码现场计算绘制。</p>` }] },
    ],
  });
})();

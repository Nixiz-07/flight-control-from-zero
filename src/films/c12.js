/* 第 12 章 · 几何控制 SE(3) — film tour (engine: src/film.js; manual: FILM_GUIDE.md; storyboard: storyboards/c12film.md).
   Content source: src/c12.js (readability-reviewed, fact-checked text, numbers, demos, quiz, K.more), storyboards/c12.md,
   tests_basics/c9/numbers.js + rot3d.js (the old SE(3) checks).  Every number on screen is recomputed in
   tests_visual/films/c12/numbers_c12.js, which evals the ENGINE block of THIS file.

   Numbers: turnaround of x = 2 sin(2πt/3): a_ref = 2 (2π/3)² = 8.773 m/s²; small-angle tilt a/g = 0.894 rad = 51.24°, thrust m g
   26.88 N -> vertical 16.83 N (62.6 % ≈ 63 %), horizontal 20.96 N, falls 3.67 m/s²; exact: F = (24.04, 26.88) N, |F| = 36.06 N
   (68.8 % of 52.41 N), 41.81°; body at 35°: T = F·b3 = 13.79 + 22.02 = 35.81 N; error 6.81° (0.1188 rad), |e_R| = sin = 0.1185,
   ω = 12 × 0.1185 = 1.42 rad/s; torque form k_R = 0.03 × 37.5 × 12 = 13.5 N·m, k_Ω = 1.125 N·m·s, M = 1.60 N·m.
   Gains K_p = 2.74 × 4 = 10.96 N/m, K_v = 2.74 × 3.2 = 8.77 N·s/m.  sin φ: 10° 0.174, 41.8° 0.667, 90° 1, 135° 0.707, 180° 0.
   K_R = 1 / (4 × 0.9² × 0.05) = 6.17 /s; kr 1 / 2 / 4 -> ζ 0.90 / 0.64 / 0.45, overshoot ≈ 0 / 7 / 20 %.
   Demo (±2 m, 3 s): lowest height small-angle 1.21 m, geometric 1.97 m; 2nd-lap horizontal error 39 vs 23 cm. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro, up = K.film.up;

/*ENGINE*/
/* the chapter's maths (tests_visual/films/c12/numbers_c12.js evals this block).  Course demo aircraft (K.Quad: 2.74 kg,
   max thrust 1.95 × weight, side-view inertia 0.03 kg·m², arm 0.25 m, motor lag 30 ms). */
const M = 2.74, G = K.g, W = M * G, TMAX = 1.95 * W, IY = 0.03;
const D = K.deg, R_ = K.rad;
/* turnaround point of x = 2 sin(2π t / 3): velocity 0, acceleration 2 (2π/3)² */
const A3 = 2 * (2 * Math.PI / 3) ** 2, THL = A3 / G, THE = Math.atan(A3 / G);              /* 51.24° (small-angle) vs 41.81° (exact) */
const FX = M * A3, FZ = W, FN = Math.hypot(FX, FZ);                                          /* 24.04 N, 26.88 N, 36.06 N */
const VL = W * Math.cos(THL), HL = W * Math.sin(THL), AZL = (VL - W) / M, HOLD = 100 * Math.cos(THL);   /* 16.83 N, 20.96 N, -3.67 m/s², 63 % */
const TH35 = R_(35), TP = FX * Math.sin(TH35) + FZ * Math.cos(TH35), DTH = THE - TH35;       /* 35.81 N, 6.81° */
const ER = Math.sin(DTH), KATT = 12, WCMD = KATT * ER;                                       /* 0.1185, 1.42 rad/s */
const KRT = IY * 37.5 * KATT, KWT = IY * 37.5, MT = KRT * ER;                                /* 13.5 N·m, 1.125 N·m·s, 1.60 N·m */
const KPU = 4, KVU = 3.2, KPN = M * KPU, KVN = M * KVU;                                      /* per kg; 10.96 N/m, 8.77 N·s/m */
const TAUW = 0.05, ZETA = 0.9, KR0 = 1 / (4 * ZETA * ZETA * TAUW);                           /* 6.17 /s */
/* the two outer loops of the demo.  Attitude loop ("PX4"): rate command = 12 × error (clamped 7 rad/s), rate loop P 37.5 /s.
   geometric: error = sin(angle difference) (= |e_R| in 2-D); small-angle: the plain angle difference. */
const attGeo = (q, thd) => q.I * 37.5 * (K.clamp(KATT * Math.sin(thd - q.th), -7, 7) - q.w);
const attLin = (q, thd) => q.I * 37.5 * (K.clamp(KATT * (thd - q.th), -7, 7) - q.w);
function geoCmd(q, xr, vr, ar, zr) {
  const Fx = q.m * (ar + KPU * (xr - q.x) + KVU * (vr - q.vx)), Fz = Math.max(0.1 * q.m * G, q.m * (G + KPU * (zr - q.z) - KVU * q.vz));
  const thd = K.clamp(Math.atan2(Fx, Fz), -R_(70), R_(70));
  return [Math.max(0, Fx * Math.sin(q.th) + Fz * Math.cos(q.th)), attGeo(q, thd)];
}
function linCmd(q, xr, vr, ar, zr) {
  const axc = ar + KPU * (xr - q.x) + KVU * (vr - q.vx), azc = KPU * (zr - q.z) - KVU * q.vz;
  return [q.m * (G + azc), attLin(q, K.clamp(axc / G, -1.2, 1.2))];
}
function runPair(per, A) {
  const qg = new K.Quad({ x: 0, z: 2 }), ql = new K.Quad({ x: 0, z: 2 }), w = 2 * Math.PI / per, out = [];
  qg.vx = ql.vx = A * w; let t = 0; const h = 0.002;
  for (let n = 0; n < Math.round(2 * per / h); n++) {
    t += h;
    const xr = A * Math.sin(w * t), vr = A * w * Math.cos(w * t), ar = -A * w * w * Math.sin(w * t);
    let c = geoCmd(qg, xr, vr, ar, 2); qg.step(h, c[0], c[1]); c = linCmd(ql, xr, vr, ar, 2); ql.step(h, c[0], c[1]);
    if (n % 15 === 0) out.push([t, qg.z, ql.z, Math.abs(xr - qg.x) * 100, Math.abs(xr - ql.x) * 100]);
  }
  return out;
}
/* attitude error after a 10° step through a first-order rate loop (τ 50 ms), gain K_R = kr × KR0 */
function krResp(kr) { const KR = kr * KR0, out = []; let e = 10, w = 0; for (let n = 0; n <= 800; n++) { if (n % 8 === 0) out.push([n / 1000, e]); w += (-KR * e - w) / TAUW * 0.001; e += w * 0.001; } return out; }
const krInfo = kr => { const KR = kr * KR0, r = krResp(kr); return { KR, wn: Math.sqrt(KR / TAUW), z: 1 / (2 * Math.sqrt(KR * TAUW)), os: Math.max(0, -Math.min(...r.map(p => p[1]))) / 10 * 100 }; };
/*END ENGINE*/

  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const sub = (b, x) => `${b}<tspan dy="3" font-size="72%">${x}</tspan><tspan dy="-3">​</tspan>`;
  const ZD = sub('z', 'd'), ERs = sub('e', 'R');
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
  const img = (file, alt, credit, w) => `<figure class="svgfig narrow" style="margin:0"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto;background:#fff;border-radius:8px;padding:6px"><figcaption>${credit}</figcaption></figure>`;
  const R3 = runPair(3, 2), zg3 = Math.min(...R3.map(p => p[1])), zl3 = Math.min(...R3.map(p => p[2]));
  const late3 = R3.filter(p => p[0] > 3), eg3 = Math.max(...late3.map(p => p[3])), el3 = Math.max(...late3.map(p => p[4]));
  const KI = [1, 2, 4].map(krInfo);
  /* S.plot with its coordinate maps (same mapping as kit.js S.plot) */
  function plotXY(X0, Y0, Wd, H, o) {
    const l = X0 + 44, r = X0 + Wd - 8, t = Y0 + 26, b = Y0 + H - 26;
    return { b: S.plot(X0, Y0, Wd, H, o), X: v => l + (v - o.x[0]) / (o.x[1] - o.x[0]) * (r - l), Y: v => b - (K.clamp(v, o.y[0], o.y[1]) - o.y[0]) / (o.y[1] - o.y[0]) * (b - t) };
  }

  /* ---------------- stage geometry (author frame [forward, right, up]; the frame is left-handed, so cross products go through FLU) ---------------- */
  const zdOf = s => up({ pitch: -(s.tp || 0), roll: s.tr || 0 });            /* target thrust direction: tilted forward by tp degrees */
  const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const phiOf = s => D(Math.acos(K.clamp(dot3(up(s), zdOf(s)), -1, 1)));      /* angle still to go (°) */
  const axisOf = s => { const a = up(s), b = zdOf(s), A = [a[0], -a[1], a[2]], B = [b[0], -b[1], b[2]];
    const c = [A[1] * B[2] - A[2] * B[1], A[2] * B[0] - A[0] * B[2], A[0] * B[1] - A[1] * B[0]]; return [c[0], -c[1], c[2]]; };  /* rotation axis b3 -> z_d, length sin φ */
  const sinOf = s => Math.hypot(...axisOf(s));
  const vertN = s => s.tot * up(s)[2];
  const horzV = s => { const u = up(s); return [u[0], u[1], 0]; };
  const horzN = s => { const u = up(s); return s.tot * Math.hypot(u[0], u[1]); };
  const tiltOf = s => D(Math.acos(K.clamp(up(s)[2], -1, 1)));

  /* ---------------- figures (≤ 560 units wide) ---------------- */
  /* small-angle formulas vs exact, against the wanted horizontal acceleration (two plots, stacked) */
  const accs = []; for (let a = 0; a <= 10.001; a += 0.25) accs.push(a);
  const figSmall = (() => {
    const P1 = plotXY(0, 0, 520, 220, { title: '倾角（°）', x: [0, 10], y: [0, 60], yt: [0, 20, 40, 60], xt: [0, 2, 4, 6, 8, 10],
      series: [{ pts: accs.map(a => [a, D(a / G)]), c: 'warn', dash: 1, label: '小角度公式' }, { pts: accs.map(a => [a, D(Math.atan(a / G))]), c: 'acc', label: '准确值' }] });
    const P2 = plotXY(0, 236, 520, 220, { title: '推力里托住重量的部分（%）', x: [0, 10], y: [50, 105], yt: [60, 80, 100], xt: [0, 2, 4, 6, 8, 10],
      series: [{ pts: accs.map(a => [a, 100 * Math.cos(a / G)]), c: 'warn', dash: 1, label: '小角度公式' }, { pts: accs.map(a => [a, 100]), c: 'acc', label: '准确值' }] });
    const dot = (x, y, c) => `<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="5" class="sv-fill-${c}"/>`;
    return S.svg(520, 476, g('s1', P1.b) + g('s1d', dot(P1.X(A3), P1.Y(D(THL)), 'warn') + S.text(P1.X(A3) - 10, P1.Y(D(THL)) - 4, f1(D(THL)) + '°', 'sv-s warn', 'end') +
        dot(P1.X(A3), P1.Y(D(THE)), 'acc') + S.text(P1.X(A3) + 2, P1.Y(D(THE)) + 22, f1(D(THE)) + '°', 'sv-s acc', 'middle')) +
      g('s2', P2.b) + g('s2d', dot(P2.X(A3), P2.Y(HOLD), 'warn') + S.text(P2.X(A3) - 10, P2.Y(HOLD) + 4, '只托住 ' + HOLD.toFixed(0) + '%', 'sv-s warn', 'end')) +
      S.text(260, 472, '横轴：想要的水平加速度（m/s²）；圆点 = ' + f2(A3) + ' m/s²（掉头点）', 'sv-s'),
      '小角度公式（橙色虚线）和准确值（青色）随想要的水平加速度变化');
  })();

  /* the three steps */
  const BX = 18, BW = 300, BH = 56, BY = [58, 138, 218, 298];
  const figPipe = S.svg(520, 370,
    g('nin', S.text(BX + BW / 2, 18, '参考轨迹 p, v, a ＋ 当前状态 p, v, R', 'sv-s')) +
    g('ain', S.arrow(BX + BW / 2, 26, BX + BW / 2, BY[0] - 2, { c: 'warn' })) +
    g('n1', S.box(BX, BY[0], BW, BH, '① 想要的力 F', 'm(a参考 + g) + 纠偏项', 'hl')) +
    g('n2', S.box(BX, BY[1], BW, BH, '②a 方向 = F / |F|', '机身 z 轴该指向这里（' + ZD + '）', 'hl')) +
    g('n3', S.box(BX, BY[2], BW, BH, '②b 大小 T = F · b₃', '投影到“现在”的 z 轴', 'hl')) +
    g('n4', S.box(BX, BY[3], BW, BH, '③ 姿态误差', ERs + '：用旋转矩阵算 → 角速度', 'hl')) +
    g('a12', S.arrow(BX + BW / 2, BY[0] + BH, BX + BW / 2, BY[1] - 2, { c: 'acc' })) +
    g('a23', S.arrow(BX + BW / 2, BY[1] + BH, BX + BW / 2, BY[2] - 2, { c: 'acc' })) +
    g('a34', S.arrow(BX + BW / 2, BY[2] + BH, BX + BW / 2, BY[3] - 2, { c: 'acc' })) +
    g('npx', S.box(392, 214, 116, 128, 'PX4', '角速度环 + 混控', 'px')) +
    g('aT', S.path([[BX + BW, BY[2] + 28], [390, BY[2] + 28]], { c: 'warn' }) + S.text(354, BY[2] + 20, '推力 T', 'sv-s warn')) +
    g('aW', S.path([[BX + BW, BY[3] + 28], [390, BY[3] + 28]], { c: 'warn' }) + S.text(354, BY[3] + 20, '角速度', 'sv-s warn')) +
    S.text(392, 70, '一个向量，', 'sv-s', 'start') + S.text(392, 88, '不是两个角度', 'sv-s', 'start') +
    S.text(392, 150, '第 2 章：R 的', 'sv-s', 'start') + S.text(392, 168, '第三列 = 推力方向', 'sv-s', 'start'),
    '几何控制三步走');

  /* step 1: the force vector with a live position error (demo) */
  const FK = 4.6, FOX = 100, FOY = 236;
  function figForce(ep) {
    const pd = KPN * ep, gy = FOY - FZ * FK, ax = FOX + FX * FK, px = ax + pd * FK, Fx = FX + pd, th = Math.atan2(Fx, FZ);
    return S.svg(380, 262, S.quad(FOX, FOY, 0, 40) +
      g('fG', `<line x1="${FOX}" y1="${FOY}" x2="${FOX}" y2="${gy.toFixed(1)}" class="sv-l-ink" style="stroke-width:2.5" marker-end="url(#AH-ink)"/>` + S.text(FOX - 10, (FOY + gy) / 2, 'm·g ' + f1(FZ) + ' N', 'sv-s', 'end')) +
      g('fA', `<line x1="${FOX}" y1="${gy.toFixed(1)}" x2="${ax.toFixed(1)}" y2="${gy.toFixed(1)}" class="sv-l-b" style="stroke-width:2.5" marker-end="url(#AH-b)"/>` + S.text((FOX + ax) / 2, gy - 10, 'm·a参考 ' + f1(FX) + ' N', 'sv-nb')) +
      g('fP', Math.abs(pd) < 0.05 ? '' : `<line x1="${ax.toFixed(1)}" y1="${(gy + 16).toFixed(1)}" x2="${px.toFixed(1)}" y2="${(gy + 16).toFixed(1)}" class="sv-l-soft" style="stroke-width:2.5" marker-end="url(#AH-soft)"/>` + S.text(Math.max(ax, px) + 6, gy + 20, '纠偏 ' + f1(pd) + ' N', 'sv-s', 'start')) +
      g('fF', `<line x1="${FOX}" y1="${FOY}" x2="${(FOX + Fx * FK).toFixed(1)}" y2="${gy.toFixed(1)}" class="sv-l-warn" style="stroke-width:3.5" marker-end="url(#AH-warn)"/>` +
        `<path d="M${FOX} ${FOY - 46} A46 46 0 0 1 ${(FOX + 46 * Math.sin(th)).toFixed(1)} ${(FOY - 46 * Math.cos(th)).toFixed(1)}" class="sv-l-ink" style="stroke-width:1.2"/>` +
        S.text(FOX + 8, FOY - 54, f1(D(th)) + '°', 'sv-s', 'start') +
        S.text(FOX + Fx * FK * 0.55 + 14, FOY - FZ * FK * 0.55 + 18, 'F ' + f1(Math.hypot(Fx, FZ)) + ' N', 'sv-nw', 'start')),
      '把三项力加成一个力向量 F');
  }

  /* step 2: thrust = projection of F on the current body z axis (demo) */
  const PK = 4.8, POX = 150, POY = 220, BL = 190;
  function figProj(thd) {
    const th = R_(thd), d = THE - th, T = Math.max(0, FN * Math.cos(d));
    const bx = Math.sin(th), bz = Math.cos(th), Fxp = POX + FX * PK, Fyp = POY - FZ * PK;
    return S.svg(420, 250, `<line x1="20" y1="${POY + 14}" x2="410" y2="${POY + 14}" class="sv-l-grid"/>` + S.quad(POX, POY, thd, 52) +
      `<line x1="${POX}" y1="${POY}" x2="${(POX + BL * bx).toFixed(1)}" y2="${(POY - BL * bz).toFixed(1)}" class="sv-l-acc" stroke-dasharray="3 4" style="stroke-width:1.2"/>` +
      S.text(POX + (BL + 8) * bx, POY - (BL + 8) * bz + 4, 'b₃', 'sv-s acc', bx > 0.1 ? 'start' : 'middle') +
      (T > 0.05 ? `<line x1="${POX}" y1="${POY}" x2="${(POX + T * PK * bx).toFixed(1)}" y2="${(POY - T * PK * bz).toFixed(1)}" class="sv-l-acc" style="stroke-width:4" marker-end="url(#AH-acc)"/>` : '') +
      `<line x1="${POX}" y1="${POY}" x2="${Fxp.toFixed(1)}" y2="${Fyp.toFixed(1)}" class="sv-l-warn" style="stroke-width:2.5" marker-end="url(#AH-warn)"/>` +
      S.text(Fxp + 8, Fyp - 4, 'F（' + ZD + ' 方向）', 'sv-s warn', 'start') +
      `<line x1="${Fxp.toFixed(1)}" y1="${Fyp.toFixed(1)}" x2="${(POX + FN * Math.cos(d) * PK * bx).toFixed(1)}" y2="${(POY - FN * Math.cos(d) * PK * bz).toFixed(1)}" class="sv-l-soft" stroke-dasharray="2 3"/>`,
      '推力取 F 在当前机身 z 轴上的投影');
  }

  /* attitude error response vs the gain scale kr (demo) */
  const figKr = kr => S.svg(560, 250, S.plot(0, 0, 560, 250, { title: '姿态误差（°），从 10° 开始', x: [0, 0.8], y: [-3, 10], xu: ' s', yt: [-2, 0, 5, 10], xt: [0, 0.2, 0.4, 0.6, 0.8],
    hl: [{ v: 0 }], series: [{ pts: krResp(1), c: 'soft', dash: 1, label: 'kr = 1' }, { pts: krResp(kr), c: 'acc', label: 'kr = ' + kr.toFixed(2) }] }), '姿态误差随时间');

  /* offline run of the demo (drawer): two plots stacked */
  const figRun = () => S.svg(520, 456,
    S.plot(0, 0, 520, 220, { title: '高度（m）', x: [0, 6], y: [1, 2.3], xu: ' s', yt: [1.2, 1.6, 2], hl: [{ v: 2, label: '目标 2 m' }],
      series: [{ pts: R3.map(p => [p[0], p[2]]), c: 'warn', label: '小角度' }, { pts: R3.map(p => [p[0], p[1]]), c: 'acc', label: '几何' }] }) +
    S.plot(0, 236, 520, 220, { title: '水平误差（cm）', x: [0, 6], y: [0, 50], xu: ' s', yt: [0, 20, 40],
      series: [{ pts: R3.map(p => [p[0], p[4]]), c: 'warn', label: '小角度' }, { pts: R3.map(p => [p[0], p[3]]), c: 'acc', label: '几何' }] }), '离线结果');

  /* relation to chapters 8, 11 and 13 */
  const RX = [4, 142, 280, 418], RW = 134;
  const figRel = S.svg(560, 300,
    g('r8', S.text(4, 22, '第 8 章 级联（PX4 的做法）', 'sv-t', 'start') +
      S.box(RX[0], 32, RW, 58, '位置 P + 速度 PID', '合起来 ≈ PID', 'px') + S.box(RX[1], 32, RW, 58, '加速度→推力向量', '先算一个向量', 'px') +
      S.box(RX[2], 32, RW, 58, '机身 z 轴对准它', '推力 = 竖直 ÷ cos', 'px') + S.box(RX[3], 32, RW, 58, '四元数姿态误差', '× 增益 → 角速度', 'px') +
      [0, 1, 2].map(i => S.arrow(RX[i] + RW, 61, RX[i + 1] - 2, 61, { c: 'warn' })).join('')) +
    g('r12', S.text(4, 140, '本章 SE(3)', 'sv-t', 'start') +
      S.box(RX[0], 150, RW, 58, 'PD + 前馈 a参考', '同样的误差项', 'hl') + S.box(RX[1], 150, RW, 58, '力向量 F', '方向 + 大小一起算', 'hl') +
      S.box(RX[2], 150, RW, 58, 'z 轴对准 F', 'T = F · b₃', 'hl') + S.box(RX[3], 150, RW, 58, '旋转矩阵算误差', ERs + ' × K → 角速度', 'hl') +
      [0, 1, 2].map(i => S.arrow(RX[i] + RW, 179, RX[i + 1] - 2, 179, { c: 'acc' })).join('')) +
    g('rv', [0, 1, 2, 3].map(i => `<line x1="${RX[i] + RW / 2}" y1="92" x2="${RX[i] + RW / 2}" y2="106" class="sv-l-grid" stroke-dasharray="3 3"/><line x1="${RX[i] + RW / 2}" y1="128" x2="${RX[i] + RW / 2}" y2="148" class="sv-l-grid" stroke-dasharray="3 3"/>` +
      S.text(RX[i] + RW / 2, 122, ['外环结构相近', '同一个想法', '几乎一样', '误差算法不同'][i], i === 3 ? 'sv-s warn' : 'sv-s')).join('')) +
    g('r13', S.box(RX[0], 240, RW * 2 + 4, 50, '第 13 章：轨迹 p, v, a, jerk', '给出 a参考 和前馈角速度 ' + sub('ω', 'd'), 'b') +
      S.path([[RX[0] + RW / 2, 238], [RX[0] + RW / 2, 210]], { c: 'b' }) + S.path([[RX[1] + RW + 4, 265], [RX[3] + RW / 2, 265], [RX[3] + RW / 2, 210]], { c: 'b' })),
    '和第 8、13 章的对应关系');

  /* ---------------- formulas ---------------- */
  const TX_F = '\\qc{fF}{warn}{\\mathbf F_{des}} = \\qc{fA}{b}{m\\,\\mathbf a_{ref}} + \\qc{fG}{ink}{m g\\,\\mathbf e_3} + \\qc{fP}{soft}{K_p\\,\\mathbf e_p + K_v\\,\\mathbf e_v}';
  const TX_Z = '\\qc{pF}{warn}{\\mathbf z_d} = \\frac{\\mathbf F_{des}}{\\lVert\\mathbf F_{des}\\rVert},\\qquad \\qc{pB}{acc}{T} = \\mathbf F_{des}\\cdot \\cacc{\\mathbf b_3},\\quad \\cacc{\\mathbf b_3} = R\\,\\mathbf e_3';
  const TX_E = '\\cb{\\mathbf e_R} = \\tfrac12\\big(\\cwarn{R_d}^{\\!\\top}\\cacc{R} - \\cacc{R}^{\\top}\\cwarn{R_d}\\big)^{\\vee},\\qquad \\lVert\\cb{\\mathbf e_R}\\rVert = \\sin\\varphi';
  const TX_W = '\\boldsymbol\\omega_{cmd} = \\cacc{R}^{\\top}\\cwarn{R_d}\\,\\boldsymbol\\omega_d \\;-\\; k_r K_R\\,\\cb{\\mathbf e_R}';
  const TX_M = '\\mathbf M = -k_R\\,\\cb{\\mathbf e_R} - k_\\Omega\\,\\mathbf e_\\Omega + \\boldsymbol\\Omega\\times J\\boldsymbol\\Omega - J\\big(\\hat{\\boldsymbol\\Omega} R^{\\top}R_d\\boldsymbol\\Omega_d - R^{\\top}R_d\\dot{\\boldsymbol\\Omega}_d\\big)';

  /* ---------------- demos ---------------- */
  /* step 1: position error slider -> force vector */
  function forceDemo(box, api) {
    const d = K.demo(box, '动手', '第一步：三项力加成 F', '');
    const view = K.box(d, 'lview');
    const tl = K.telemetry(d, [{ key: 'pd', label: '纠偏 Kₚ·eₚ', unit: 'N', fmt: v => v.toFixed(2) }, { key: 'fx', label: 'F 水平', unit: 'N', fmt: v => v.toFixed(1) },
      { key: 'fz', label: 'F 竖直', unit: 'N', fmt: v => v.toFixed(1) }, { key: 'fn', label: '|F|', unit: 'N', fmt: v => v.toFixed(1) },
      { key: 'th', label: '偏离竖直', unit: '°', fmt: v => v.toFixed(1) }, { key: 'pc', label: '占最大推力', unit: '%', fmt: v => v.toFixed(0) }]);
    const seen = new Set();
    const draw = ep => {
      const pd = KPN * ep, Fx = FX + pd, Fn = Math.hypot(Fx, FZ);
      view.innerHTML = K.fig(figForce(ep), `位置误差 eₚ = ${f2(ep)} m：纠偏 = ${f2(KPN)} × ${f2(ep)} = ${f2(pd)} N。`);
      tl.set({ pd, fx: Fx, fz: FZ, fn: Fn, th: D(Math.atan2(Fx, FZ)), pc: 100 * Fn / TMAX });
      if (ep >= 0.45) seen.add('+'); if (ep <= -0.45) seen.add('-');
      if (seen.size === 2) api.done('看到了：落后时纠偏项朝前，F 更往前倾；超前时纠偏项朝后，F 往回收。竖直那截一直是 26.9 N。');
    };
    K.slider(K.box(d, 'controls'), { id: 'c12-ep', label: '位置误差 eₚ（正 = 飞机落后参考）', min: -0.5, max: 0.5, step: 0.05, value: 0.3, fmt: v => v.toFixed(2) + ' m', on: draw });
    draw(0.3);
    K.box(d, 'legend', '此刻在掉头点（a参考 = ' + f2(A3) + ' m/s²）。竖直的 m·g 箭头（和文字同色）= 抵消重力，蓝 = 跟上轨迹要的 m·a参考，灰 = 纠偏，橙 = 三者加起来的 F。弧线上的角 = F 偏离竖直多少度。');
    K.box(d, 'assume', '<b>简化：</b>只看侧面（二维）；速度误差设为 0，只改位置误差；纠偏增益 Kₚ = 2.74 × 4 = ' + f2(KPN) + ' N/m。');
  }
  /* step 2: current tilt slider -> projection */
  function projDemo(box, api) {
    const d = K.demo(box, '动手', '第二步：推力取投影', '');
    const view = K.box(d, 'lview');
    const tl = K.telemetry(d, [{ key: 'tg', label: '目标 z<sub>d</sub> 偏离竖直', unit: '°', fmt: v => v.toFixed(1) }, { key: 'dd', label: '还差', unit: '°', fmt: v => v.toFixed(1) },
      { key: 'T', label: '推力 T = |F| × cos(还差)', unit: 'N', fmt: v => v.toFixed(2), warn: v => v > FN - 0.05 ? 'ok' : '' }]);
    const seen = new Set();
    const draw = th => {
      const dd = D(THE) - th, T = Math.max(0, FN * Math.cos(R_(dd)));
      view.innerHTML = K.fig(figProj(th), `机身现在倾 ${th}°：T = ${f2(FN)} × cos ${f1(Math.abs(dd))}° = ${f2(T)} N。` + (T > FN - 0.05 ? '对准了：推力全部用上。' : '没对准：只推“有用的”那一截。'));
      tl.set({ tg: D(THE), dd, T });
      if (th === 35) seen.add(35); if (Math.abs(dd) < 0.5) seen.add(42); if (th >= 90) seen.add(90);
      if (seen.size === 3) api.done('看到了：越接近 F 的方向，推力越接近 |F| = 36.06 N；偏得越多，推得越少。');
    };
    K.slider(K.box(d, 'controls'), { id: 'c12-th', label: '机身现在的倾角', min: 0, max: 100, step: 1, value: 35, fmt: v => v + '°', on: draw });
    draw(35);
    K.box(d, 'legend', '侧面看。橙色 = 想要的力 F（前倾 ' + f1(D(THE)) + '°，长 ' + f2(FN) + ' N）；青色虚线 = 机身现在的 z 轴 b₃；青色粗箭头 = 实际推力 T，只能沿 b₃；灰色点线 = 从 F 的箭头尖垂直落到 b₃ 上（投影）。');
    K.box(d, 'assume', '<b>简化：</b>只看侧面（二维），F 固定在掉头点的值（水平 ' + f2(FX) + ' N、竖直 ' + f2(FZ) + ' N）。');
  }
  /* gain scale kr -> attitude response */
  function krDemo(box, api) {
    const d = K.demo(box, '动手', '姿态增益比例 kr', '');
    const view = K.box(d, 'lview');
    const tl = K.telemetry(d, [{ key: 'KR', label: 'K<sub>R</sub>', unit: '/s', fmt: v => v.toFixed(2) }, { key: 'wn', label: '自然频率', unit: 'rad/s', fmt: v => v.toFixed(1) },
      { key: 'z', label: '阻尼比', fmt: v => v.toFixed(2), warn: v => v < 0.6 ? 'warn' : 'ok' }, { key: 'os', label: '过冲', unit: '%', fmt: v => v.toFixed(1), warn: v => v > 10 ? 'bad' : v > 2 ? 'warn' : 'ok' }]);
    const seen = new Set();
    const draw = kr => {
      view.innerHTML = K.fig(figKr(kr), '横轴：时间（s）；纵轴：姿态误差（°），从 10° 开始。灰色虚线 = kr = 1，青色 = 现在的 kr。');
      if (K.glow) K.glow(view.querySelector('svg'));
      tl.set(krInfo(kr));
      if (Math.abs(kr - 2) < 0.03) seen.add(2); if (kr >= 3.95) seen.add(4);
      if (seen.size === 2) api.done('看到了：kr 越大，误差回 0 越快，但冲过头更多：kr = 4 时阻尼比只剩约 0.45，过冲约 20%。');
    };
    K.slider(K.box(d, 'controls'), { id: 'c12-kr', label: '姿态增益比例 kr（K<sub>R</sub> = kr × ' + f2(KR0) + ' /s）', min: 0.25, max: 4, step: 0.05, value: 1, fmt: v => v.toFixed(2), on: draw });
    draw(1);
    K.box(d, 'assume', '<b>简化：</b>只看一个轴；PX4 的角速度环当成时间常数 50 ms 的一阶延迟（第 4 章），指令一下就能给到，没有饱和。');
  }
  /* the same trajectory, small-angle vs geometric outer loop (side view) */
  function trackDemo(box, api) {
    const d = K.demo(box, '动手', '同一条轨迹，两种外环', '');
    const cA = K.canvas(d, 0.3, 170);
    const tl = K.telemetry(d, [
      { key: 'zg', label: '几何 高度', unit: 'm', fmt: v => v.toFixed(2) }, { key: 'zl', label: '小角度 高度', unit: 'm', fmt: v => v.toFixed(2), warn: v => v < 1.8 ? 'bad' : v < 1.95 ? 'warn' : '' },
      { key: 'tg', label: '几何 倾角', unit: '°', fmt: v => v.toFixed(0) }, { key: 'tl', label: '小角度 倾角', unit: '°', fmt: v => v.toFixed(0) },
      { key: 'need', label: '需要的最大推力', unit: '%', fmt: v => v.toFixed(0), bar: [0, 120], warn: v => v > 100 ? 'bad' : v > 85 ? 'warn' : 'ok' }]);
    const cB = K.canvas(d, 0.24, 140); if (K.glow) K.glow(cB);
    const ctl = K.box(d, 'controls');
    const qg = new K.Quad({ x: 0, z: 2 }), ql = new K.Quad({ x: 0, z: 2 });
    let t9 = 0, minL = 2; const hb = K.buf(10);
    const sPer = K.slider(ctl, { id: 'c12-p', label: '往返周期（越短越激进）', min: 2.6, max: 10, step: 0.1, value: 6, fmt: v => v.toFixed(1) + ' s', on: reset });
    const sAmp = K.slider(ctl, { id: 'c12-a', label: '往返幅度', min: 0.5, max: 2.5, step: 0.1, value: 2, fmt: v => '±' + v.toFixed(1) + ' m', on: reset });
    const br = K.box(ctl, 'btnrow');
    K.btn(br, '重来', reset, 'primary');
    K.btn(br, '激进：3 s', () => sPer.set(3));
    K.btn(br, '温和：6 s', () => sPer.set(6));
    function reset() { qg.reset(0, 2); ql.reset(0, 2); t9 = 0; minL = 2; hb.clear(); const w = 2 * Math.PI / sPer.v; qg.vx = ql.vx = sAmp.v * w; }
    reset();
    api.loop(dt => {
      const w = 2 * Math.PI / sPer.v, A = sAmp.v;
      K.sub(Math.min(dt, 0.05), 0.002, h => {
        t9 += h;
        const xr = A * Math.sin(w * t9), vr = A * w * Math.cos(w * t9), ar = -A * w * w * Math.sin(w * t9);
        let c = geoCmd(qg, xr, vr, ar, 2); qg.step(h, c[0], c[1]); c = linCmd(ql, xr, vr, ar, 2); ql.step(h, c[0], c[1]);
        [qg, ql].forEach(q => { if (Math.abs(q.th) > 2 || q.z <= 0) { q.reset(xr, 2); q.vx = vr; } });
      });
      minL = Math.min(minL, ql.z);
      const xr = A * Math.sin(w * t9);
      hb.push(t9, qg.z, ql.z, Math.abs(xr - qg.x) * 100, Math.abs(xr - ql.x) * 100);
      const c = K.col(), a = cA.fit(), v = K.view(a.w, a.h, -3.2, 3.2, 0.6, 3.0, 8), ctx = a.ctx;
      K.grid(ctx, v, c, 1);
      ctx.strokeStyle = c.soft; ctx.setLineDash([5, 5]); ctx.lineWidth = 1.2; ctx.beginPath(); ctx.moveTo(v.X(-A), v.Y(2)); ctx.lineTo(v.X(A), v.Y(2)); ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = c.soft; ctx.beginPath(); ctx.arc(v.X(xr), v.Y(2), 5, 0, 7); ctx.fill();
      K.drawQuad(ctx, v.X(ql.x), v.Y(ql.z), ql.th, v.s * 1.3, { color: c.warn });
      K.drawQuad(ctx, v.X(qg.x), v.Y(qg.z), qg.th, v.s * 1.3, { color: c.acc });
      const b = cB.fit(), Wn = K.win(t9, 10);
      K.plot(b.ctx, 0, 0, b.w / 2, b.h, { title: '高度', unit: 'm', x: Wn, y: [1, 2.4], hl: [{ v: 2, color: c.soft, label: '目标' }], series: [{ buf: hb, i: 2, color: c.warn, label: '小角度' }, { buf: hb, i: 1, color: c.acc, label: '几何' }], xfmt: x => x.toFixed(0) + 's' });
      K.plot(b.ctx, b.w / 2, 0, b.w / 2, b.h, { title: '水平误差', unit: 'cm', x: Wn, y: [0, 60], series: [{ buf: hb, i: 4, color: c.warn, label: '小角度' }, { buf: hb, i: 3, color: c.acc, label: '几何' }], xfmt: x => x.toFixed(0) + 's' });
      const amax = A * w * w;
      tl.set({ zg: qg.z, zl: ql.z, tg: D(qg.th), tl: D(ql.th), need: Math.hypot(G, amax) / G * 100 / 1.95 });
      if (sPer.v <= 3.05 && A >= 1.95 && t9 > 3) api.done(`看到了：周期 ${sPer.v.toFixed(1)} s 时，橙色（小角度）每次掉头都往下掉，最低到 ${minL.toFixed(2)} m；青色（几何）几乎保持 2 m。`);
    });
    K.box(d, 'legend', '上：侧面看，灰点 = 参考位置（高度 2 m，左右往返），青色 = 几何控制，橙色 = 小角度公式，格子每格 1 m。下：高度（左）和水平误差（右）随时间，横轴秒。');
    K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只看侧面（二维），示例飞机（2.74 kg，推重比 1.95，电机一阶延迟 30 ms）；两个外环用同样的增益（每 kg 4 /s²、3.2 /s）和同一个姿态内环（误差 × 12 → 角速度，限 7 rad/s），区别只在：小角度版用“倾角 = a/g、推力 = m(g + a<sub>z</sub>)”、误差用角度差；几何版用力向量、投影推力、误差用 sin（二维的 e<sub>R</sub>）。都直接读真实状态，没有噪声和延迟；不计空气阻力；没有积分项。结果只说明“小角度近似在大倾角时出偏差”，不代表两类控制器在真实飞机上的整体优劣（PX4 自己的外环也不是小角度版）。');
  }

  /* ---------------- the film ---------------- */
  const camSide = { caz: PI / 2 + 0.3, cel: 0.14, cdist: 3.6, cty: 0.3 };
  K.film({
    id: 'c12', num: 12, part: 2, title: '几何控制 SE(3)', sub: '先算“推力该朝哪”，再在旋转群上算姿态误差，大角度也不出错', minutes: 25,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c13', num: 13, title: '轨迹生成与微分平坦' },
    state: { tot: W, totA: 0, wt: 0, comp: 0, mgA: 0, maA: 0, FA: 0, b3A: 0, zdA: 0, eRA: 0, tp: THE * 180 / PI, tr: 0, yA: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.55, cty: 0.02 },
      side: camSide, axes: { caz: PI / 2 + 0.75, cel: 0.3, cdist: 2.3, cty: 0.12 },
      wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 }, sideW: { caz: PI / 2 + 0.2, cel: 0.12, cdist: 4.4, cty: 0.1 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f1(s.tot)} N`, legend: '总推力（沿机身 z 轴）' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f1(W)} N`, lpad: 0.07, legend: '重量' },
        { id: 'vert', dir: [0, 0, 1], N: vertN, op: s => s.comp * (tiltOf(s) > 3 ? 0.95 : 0), color: 'b', w: 0.008, label: s => `竖直 ${f1(vertN(s))} N`, lpad: -0.3, loff: [-0.18, 0, 0], legend: '推力的竖直分量' },
        { id: 'horz', dir: horzV, N: horzN, op: s => s.comp * (horzN(s) > 0.3 ? 0.95 : 0), color: 'warn', w: 0.008, label: s => `水平 ${f1(horzN(s))} N`, lpad: 0.04, loff: [0, 0, -0.08], legend: '推力的水平分量' },
        { id: 'mg', dir: [0, 0, 1], N: FZ, op: 'mgA', color: 'ink', w: 0.009, label: `m·g ${f1(FZ)} N`, lpad: -0.4, loff: [-0.2, 0, 0], legend: '抵消重力 m·g' },
        { id: 'ma', at: [0, 0, FZ * 0.028], dir: [1, 0, 0], N: FX, op: 'maA', color: 'b', w: 0.009, label: `m·a ${f1(FX)} N`, lpad: -FX * 0.028 / 2 - 0.05, loff: [0, 0, 0.09], legend: '跟上轨迹 m·a参考' },
        { id: 'F', dir: [FX, 0, FZ], N: FN, op: 'FA', color: 'warn', w: 0.012, label: `F ${f1(FN)} N`, lpad: 0.06, legend: '想要的力 F（它的方向 = 目标方向）' },
        { id: 'b3', frame: 'body', dir: [0, 0, 1], len: 0.62, op: 'b3A', color: 'acc', w: 0.012, label: 'b₃ 现在', lpad: 0.05, legend: '机身现在的 z 轴 b₃（推力方向）' },
        { id: 'zd', dir: zdOf, len: 0.62, op: 'zdA', color: 'warn', w: 0.012, label: '目标方向', lpad: 0.05, legend: '目标方向（z 轴该转到这里）' },
        { id: 'eR', dir: axisOf, len: s => 0.1 + 0.42 * sinOf(s), op: s => s.eRA * (sinOf(s) > 0.02 ? 1 : 0), color: 'b', w: 0.013, label: '误差转轴', lpad: 0.05, legend: '误差转轴（越长 = sin φ 越大）' },
      ],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', id: 'cover', kick: '第 12 章', say: '大角度时，直接算推力该朝哪。', toc: '直接算推力该朝哪', model: K.ours('', 'x500'),
        sub: '这一章回答三个问题：① 为什么要直接算“推力向量该朝哪”，而不是先算两个倾角？② 几何控制的三步（力向量 → 机身 z 轴和推力 → 姿态误差）各算什么？③ 姿态误差 e<sub>R</sub> 这根“转轴”怎么来，增益调大会怎样？',
        note: '点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 2 章（旋转矩阵）、第 3 章（推力垂直于机身）、第 8 章（级联控制）、第 11 章（反算）。',
        st: Object.assign({ pitch: -D(THE), FA: 1, mgA: 1, maA: 1, rot: 0 }, camSide),
        beats: [{ at: 0.2, set: { caz: PI / 2 + 0.6 }, dur: 8, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '出处与三维模型说明', html: `<p>出处：T. Lee, M. Leok, N. H. McClamroch，Geometric tracking control of a quadrotor UAV on SE(3)，IEEE CDC 2010。现在它是四旋翼最常用的基线控制器之一。</p><p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。${K.ours('', '')}箭头用同一个比例尺（每牛顿 2.8 cm）；机身的动作是示意，不是仿真。</p>` }] },
      { id: 'name', kick: '名字的意思', say: 'SE(3) = 位置 + 姿态；几何控制 = 直接用旋转矩阵算误差。', small: 1, toc: 'SO(3)、SE(3)、几何控制',
        sub: '第 2 章讲过：姿态可以用一个<b>旋转矩阵</b> R 表示（一张 3×3 的数表）。所有旋转矩阵组成的集合叫 <b>SO(3)</b>（“三维旋转群”）；再加上位置，就是 <b>SE(3)</b>：一个刚体所有可能的“位置 + 姿态”。<b>几何控制</b>：姿态误差直接用两个旋转矩阵算，不先换成欧拉角（第 2 章的三个转角），也不假设角度小，所以大角度时公式仍然成立，也没有万向锁（第 2 章）。',
        chips: [{ t: 'SO(3)', s: '所有旋转' }, { t: 'SE(3)', s: '位置 + 旋转' }, { t: '几何控制', s: '误差用 R 直接算' }],
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.4, chip: 1 }, { at: 2.2, chip: 2 }, { at: 1.0, set: { yaw: 30, pitch: -15, roll: 10 }, dur: 2.5, e: 'io' }, { at: 3.6, set: { yaw: 0, pitch: 0, roll: 0 }, dur: 1.6, e: 'io' }] },
      { id: 'c11link', kick: '和第 11 章的关系', say: '它就是第 11 章“先定加速度、再反算”的三维完整版。', small: 1, toc: '第 11 章反算的三维版',
        sub: '第 11 章讲过：外环先说“要多少加速度”，再用模型反算推力，倾斜时推力要除以 cos。这一章把同一个想法写成向量：先算一个“想要的力”，再把机身转过去对准它，姿态误差也直接在旋转上算。',
        st: Object.assign({ pitch: 0, rot: 0.3 }, camSide) },

      /* ---------- 小角度公式在大动作时出错 ---------- */
      { sec: '小角度公式在大动作时出错', id: 'traj', kick: '全章的例子', type: 'count', say: '左右往返 ±2 m，周期 3 s。', toc: '例子：±2 m、周期 3 s',
        sub: '参考轨迹 x = 2 sin(2πt/3)：3 秒一个来回。在<b>掉头点</b>（最左、最右那一刻），速度为 0，水平加速度最大。<b>m/s²</b> = 每秒速度变多少。',
        read: [ro('掉头点的水平加速度', A3, 2, 'm/s²', 'b', '2 × (2π/3)² =')],
        note: '画面里的往返是示意，没有按 8.77 m/s² 的真实快慢播放。',
        st: { cam: 'sideW', cfol: 0, x: 0, rot: 0.3 },
        beats: [{ at: 0.3, set: { x: 1.2 }, dur: 1.2, e: 'io' }, { at: 0.8, show: '.r0' }, { at: 1.5, set: { x: -1.2 }, dur: 2.0, e: 'io' }, { at: 3.5, set: { x: 0 }, dur: 1.2, e: 'io' }, { at: 4.2, show: '.flm-note' }] },
      { id: 'rw', kick: '一个直觉', rw: { from: '小角度公式够用？', to: '动作一大（40° 以上）就不够：倾角算大了，推力还托不住重量。' }, toc: '小角度公式够用？',
        sub: '第 10、11 章讲过：<b>小角度公式</b>把 sinθ ≈ θ、cosθ ≈ 1（θ 用弧度），于是“倾角 ≈ 想要的水平加速度 ÷ g，总推力 ≈ m·g”。悬停附近很好用；第 11 章已经看到它在倾斜时掉高度。这一章换一个更激进的例子。',
        st: Object.assign({ rot: 0.3, totA: 1, tot: W, wt: 1 }, camSide),
        beats: [{ at: 0.4, set: { pitch: -D(THL) }, dur: 1.6, e: 'io' }, { at: 1.4, strike: 1 }, { at: 2.1, type: 1 }] },
      { id: 'p1', kick: '停一下，想一想', type: 'pause', say: `掉头点要 ${f2(A3)} m/s²。小角度公式给 ${f1(D(THL))}°、推力 m·g。会怎样？`, small: 1, toc: '小角度公式在掉头点会怎样？',
        sub: '四个选项：A 高度不变，正好跟上；B 往下掉，水平也跟不上；C 往上升；D 原地不动。提示：推力 26.9 N 倾斜 51° 以后，竖直方向那一截还等于 26.9 N 吗？',
        think: { a: 'B：往下掉，水平也跟不上。', why: `竖直那截只剩 ${f1(VL)} N（重量的 ${HOLD.toFixed(0)}%），以 ${f2(-AZL)} m/s² 往下掉；水平那截 ${f2(HL)} N，也比需要的 ${f2(FX)} N 少。` },
        st: Object.assign({ rot: 0.3, totA: 1, tot: W, wt: 1, pitch: -D(THL) }, camSide),
        beats: [{ click: true, reveal: 1, set: { comp: 1 }, dur: 0.6 }] },
      { id: 'lin', kick: '小角度公式算出的', type: 'count', say: `倾 ${f1(D(THL))}°，推力还是 ${f1(W)} N。`, toc: `小角度：${f1(D(THL))}°、只托住 ${HOLD.toFixed(0)}%`,
        sub: `倾角 = ${f2(A3)} ÷ 9.81 = ${THL.toFixed(3)} 弧度 = ${f1(D(THL))}°（1 弧度 ≈ 57.3°）。推力斜了，拆成竖直、水平两截（第 3 章：竖直 = 推力 × cosθ，水平 = 推力 × sinθ）。`,
        read: [ro('倾角', D(THL), 1, '°', 'ink', '8.77 ÷ 9.81 rad =', s => tiltOf(s)), ro(`竖直（只托住重量的 ${HOLD.toFixed(0)}%）`, VL, 1, 'N', 'bad', '', s => vertN(s)), ro(`水平（需要 ${f1(FX)} N）`, HL, 1, 'N', 'warn', '', s => horzN(s)), ro('往下掉', -AZL, 2, 'm/s²', 'bad', '(26.88 − 16.83) ÷ 2.74 =')],
        st: Object.assign({ rot: 0.3, totA: 1, tot: W, wt: 1, comp: 1, pitch: 0 }, camSide),
        beats: [{ at: 0.3, set: { pitch: -D(THL) }, dur: 2.2, e: 'io' }, { at: 0.5, show: '.r0' }, { at: 1.4, show: '.r1' }, { at: 2.2, show: '.r2' }, { at: 3.0, show: '.r3' }] },
      { id: 'geo', kick: '准确答案', type: 'count', say: `准确值：倾 ${f1(D(THE))}°，推力 ${f1(FN)} N。`, toc: `准确：${f1(D(THE))}°、${f1(FN)} N`,
        sub: `要的是：竖直正好托住重量 ${f2(FZ)} N，水平给出 2.74 × 8.77 = ${f2(FX)} N。两截合起来的那根箭头，方向 arctan(${f1(FX)} / ${f1(FZ)}) = ${f1(D(THE))}°（arctan：“tan 等于这个数时，角是多少”），长度 √(${f1(FX)}² + ${f1(FZ)}²) = ${f2(FN)} N，是最大推力的 ${f1(100 * FN / TMAX)}%，做得到。`,
        read: [ro('倾角', D(THE), 1, '°', 'ink', '', s => tiltOf(s)), ro('推力', FN, 1, 'N', 'acc', '', s => s.tot), ro('竖直', FZ, 1, 'N', 'b', '', s => vertN(s)), ro('水平', FX, 1, 'N', 'warn', '', s => horzN(s))],
        st: Object.assign({ rot: 0.3, totA: 1, tot: W, wt: 1, comp: 1, pitch: -D(THL) }, camSide),
        beats: [{ at: 0.3, show: '.r0, .r1, .r2, .r3' }, { at: 0.5, set: { pitch: -D(THE), tot: FN }, dur: 2.4, e: 'io' }] },
      { id: 'small', kick: '错多少', say: '想要的加速度越大，小角度公式错得越多。', small: 1, toc: '加速度越大，错得越多',
        fig: figSmall, figCap: '横轴：想要的水平加速度（m/s²）。上：倾角（°）；下：推力里托住重量的部分（%）。橙色虚线 = 小角度公式，青色 = 准确值。',
        cap: '<b>点一下</b>，上下两张图分别看。', glow: 1,
        beats: [
          { click: true, on: ['.s1', '.s1d'], focus: { t: '.s1d', label: '掉头点' }, cap: `<b>倾角</b>：小角度公式是一条直线，越往右越比准确值大。掉头点 ${f1(D(THL))}° 对 ${f1(D(THE))}°，多歪 ${f1(D(THL - THE))}°。` },
          { click: true, on: ['.s2', '.s2d'], focus: { t: '.s2d', label: `只托住 ${HOLD.toFixed(0)}%` }, cap: `<b>托住重量</b>：准确值永远是 100%；小角度公式推力只给 m·g，倾得越多托得越少，掉头点只剩 ${HOLD.toFixed(0)}%。` }],
        more: [{ t: '小角度线性化为什么还有人用', html: `<p>把 sinθ ≈ θ、cosθ ≈ 1 代进第 4 章的方程，得到“倾角 ≈ 想要的水平加速度 ÷ g，总推力 ≈ m·(g + 想要的竖直加速度)”，这叫小角度线性化（第 10、11 章）。悬停附近很好用：公式简单，可以用第 7、8 章的线性方法分析稳定性。动作越激进，误差越大：倾角算大了（${f2(A3)} m/s² 时算出 ${f1(D(THL))}°，准确值 ${f1(D(THE))}°），推力里只有 ${HOLD.toFixed(0)}% 在托重量。掉下去的高度要等高度误差出现后，由反馈慢慢补回来。</p>` }] },

      /* ---------- 三步走 ---------- */
      { sec: '几何控制三步走', id: 'pipe', kick: '三步走', say: '先算一个想要的力，再把机身转过去对准它。', small: 1, toc: '三步：力 → 对准 → 误差',
        fig: figPipe, figCap: '从上往下读：参考轨迹和当前状态 → ① 力 → ② 方向和大小 → ③ 姿态误差 → 推力和角速度发给 PX4。',
        cap: 'Lee、Leok、McClamroch 2010 年提出：先算想要的力（一个带方向的箭头，叫<b>力向量</b>），再让机身 z 轴对准它。<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.nin', '.ain', '.n1'], focus: { t: '.n1', label: '①' }, cap: '<b>① 力向量</b>：参考加速度 + 抵消重力 + 纠偏，得到 F。' },
          { click: true, on: ['.n1', '.a12', '.n2'], focus: { t: '.n2', label: '②a' }, cap: '<b>②a 方向</b>：机身 z 轴该对准 F 的方向，记作 z<sub>d</sub>（d = desired，想要的）。' },
          { click: true, on: ['.n2', '.a23', '.n3', '.aT', '.npx'], focus: { t: '.n3', label: '②b' }, cap: '<b>②b 大小</b>：推力 T = F 在机身<b>现在</b>的 z 轴 b<sub>3</sub> 上的投影（b<sub>3</sub> 是 R 的第三列，第 2 章）。' },
          { click: true, on: ['.n3', '.a34', '.n4', '.aW', '.npx'], focus: { t: '.n4', label: '③' }, cap: '<b>③ 姿态误差</b>：用现在的姿态 R 和目标姿态 R<sub>d</sub> 算出误差 e<sub>R</sub>，乘增益变成角速度，连同推力交给 PX4（第 6 章的 CTBR：总推力 + 机身角速度）。' }] },

      /* ---------- 第一步 ---------- */
      { sec: '第一步：要一个力', id: 'force', kick: '第一步', type: 'count', say: '跟上轨迹 + 抵消重力 + 纠偏，加成一个力 F。', small: 1, toc: '三项力加成 F',
        sub: '还是掉头点那一刻，先假设飞机正好在参考上（纠偏为 0）。竖直的 m·g 箭头（和文字同色）= 抵消重力，蓝色 = 跟上轨迹要的力，橙色 = 两者首尾相接后的合力 F。',
        read: [ro('抵消重力 m·g', FZ, 2, 'N', 'ink', '2.74 × 9.81 ='), ro('跟上轨迹 m·a参考', FX, 2, 'N', 'b', '2.74 × 8.77 ='), ro('合起来 |F|', FN, 2, 'N', 'warn', '√(24.04² + 26.88²) =')],
        st: Object.assign({ rot: 0, pitch: 0 }, camSide),
        beats: [{ at: 0.4, set: { mgA: 1 }, dur: 0.6, show: '.r0' }, { at: 1.4, set: { maA: 1 }, dur: 0.6, show: '.r1' }, { at: 2.4, set: { FA: 1 }, dur: 0.6, show: '.r2' }] },
      { id: 'fx', kick: '第一步的式子', type: 'formula', say: '想要的力 = 质量 × 参考加速度 + 抵消重力 + 纠偏项。', small: 1, toc: '式子：F = m a + m g e₃ + 纠偏',
        tex: TX_F,
        sym: [['\\mathbf F_{des}', '想要的力（des = desired，N）'], ['\\mathbf a_{ref}', '参考轨迹此刻的加速度（前馈，ref = reference）'], ['m g\\,\\mathbf e_3', `竖直向上 m·g = ${f1(W)} N，抵消重力（e₃ = 竖直向上、长度 1 的箭头）`],
          ['\\mathbf e_p,\\ \\mathbf e_v', '参考位置 − 当前位置；参考速度 − 当前速度'], ['K_p,\\ K_v', `纠偏增益（第 7 章的 PD）：示例 ${f2(KPN)} N/m、${f2(KVN)} N·s/m`]],
        sub: '粗体字母是<b>向量</b>：带方向的箭头，可以首尾相接地加起来。纠偏项就是第 7 章的 PD：差得越远、跑得越偏，推得越多。前馈 m·a<sub>ref</sub> 是“轨迹本来就要这么加速”，不用等误差出现。',
        st: Object.assign({ rot: 0, pitch: 0, mgA: 1, maA: 1, FA: 1 }, camSide),
        more: [{ t: '符号的其他写法', html: '<p>很多代码（包括后面的演示）把 m 提到外面写成 m(a<sub>ref</sub> + g e<sub>3</sub> + k<sub>p</sub>e<sub>p</sub> + k<sub>v</sub>e<sub>v</sub>)，只差一个比例。</p><p>这里 z 轴朝上（第 2 章的 ENU / FLU）。Lee 原文用 z 朝下、误差定义成“当前 − 参考”，所以公式里的正负号和这里相反，意思一样。</p>' }] },
      { id: 'forcedemo', kick: '动手', type: 'demo', place: 'plate', say: '拖位置误差，看纠偏项怎样改变 F。', toc: '动手：纠偏项和 F',
        task: `<ol><li>起点 eₚ = 0.30 m（飞机落后参考 0.3 m）：纠偏 ${f2(KPN * 0.3)} N，F 比 ${f1(FN)} N 更长、更往前倾。</li><li>拖到 +0.50 m：纠偏 ${f2(KPN * 0.5)} N，F 偏离竖直约 ${f1(D(Math.atan2(FX + KPN * 0.5, FZ)))}°。</li><li>拖到 −0.50 m（飞机超前）：纠偏变成负的，F 往回收到约 ${f1(D(Math.atan2(FX - KPN * 0.5, FZ)))}°。竖直那截一直是 ${f1(FZ)} N。</li></ol>`,
        mount: forceDemo },

      /* ---------- 第二步 ---------- */
      { sec: '第二步：对准，取投影', id: 'aim', kick: '第二步 · 方向', say: '机身 z 轴该指向 F 的方向。', small: 1, toc: '机身 z 轴对准 F',
        sub: `第 3 章讲过：推力只能沿机身 z 轴（垂直于机身）。第 2 章讲过：机身 z 轴 b<sub>3</sub> 就是旋转矩阵 R 的第三列。所以把 b<sub>3</sub>（青）转到 F 的方向（橙），推力就朝对了。F 除以自己的长度 |F|，得到长度为 1、只表示方向的 z<sub>d</sub>：前倾 ${f1(D(THE))}°。`,
        st: Object.assign({ rot: 0, pitch: 0, FA: 1, b3A: 1 }, camSide),
        beats: [{ at: 0.8, set: { pitch: -D(THE) }, dur: 2.6, e: 'io' }] },
      { id: 'proj', kick: '第二步 · 大小', type: 'count', say: '还没转到位时，推力只取 F 在 b₃ 上的那一截。', small: 1, toc: `没对准：T = F·b₃ = ${f2(TP)} N`,
        sub: `机身此刻只倾了 35°，还差 ${f2(D(DTH))}°。这时推力取 F 在“现在”的 z 轴上的<b>投影</b>：从 F 的箭头尖往 b<sub>3</sub> 上垂直落下去，落点到起点的那一截。偏出去的那部分不推，免得把飞机往错的方向推。`,
        read: [ro('F 的水平那截 × sin35°', FX * Math.sin(TH35), 2, 'N', 'warn', '24.04 × 0.574 ='), ro('F 的竖直那截 × cos35°', FZ * Math.cos(TH35), 2, 'N', 'ink', '26.88 × 0.819 ='), ro('推力 T = F·b₃', TP, 2, 'N', 'acc', '13.79 + 22.02 =')],
        st: Object.assign({ rot: 0, pitch: -35, FA: 1, totA: 1, tot: TP }, camSide),
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.3, show: '.r1' }, { at: 2.1, show: '.r2' }] },
      { id: 'zx', kick: '第二步的式子', type: 'formula', say: '方向 = F 除以它的长度；推力 = F 点乘现在的 z 轴。', small: 1, toc: '式子：方向 F/|F|，推力 F·b₃',
        tex: TX_Z,
        sym: [['\\lVert\\mathbf F_{des}\\rVert', '箭头 F 的长度（N）'], ['\\mathbf z_d', '长度为 1、只表示方向的箭头：机身 z 轴的目标'], ['\\mathbf b_3 = R\\,\\mathbf e_3', '机身现在的 z 轴（R 的第三列）'], ['T', '总推力（N）']],
        sub: '“·”是<b>点乘</b>：两个箭头的点乘 = 长度 × 长度 × cos(两者夹角)。b<sub>3</sub> 长度是 1，所以 F · b<sub>3</sub> = |F| × cos(夹角)，就是 F 沿 b<sub>3</sub> 方向的那一截。差 90° 以上时投影为负，实际只能取 0：不往反方向推。',
        st: Object.assign({ rot: 0, pitch: -35, FA: 1, totA: 1, tot: TP }, camSide),
        more: [{ t: '为什么用“现在”的 z 轴，PX4 有什么不同', html: `<p>推力只能沿机身 z 轴（第 3 章），它就是旋转矩阵 R 的第三列 b<sub>3</sub>（第 2 章）。机身还在转的时候，用 F·b<sub>3</sub> 做推力，沿 F 的分量正好是想要的，偏出去的那部分推力就不出。差 90° 以上时投影为负，实际只能取 0（或一个最小推力）。</p>
<p>z<sub>d</sub> 只定下了两个方向（往哪边倾）。完整的目标姿态 R<sub>d</sub> 还要一个机头朝向：给定目标偏航角，取 x<sub>d</sub> 垂直于 z<sub>d</sub> 且尽量朝向机头方向，y<sub>d</sub> = z<sub>d</sub> × x<sub>d</sub>，R<sub>d</sub> = [x<sub>d</sub> y<sub>d</sub> z<sub>d</sub>]。PX4 的 ControlMath::bodyzToAttitude 就是这样拼的。</p>
<p>PX4 的位置控制算推力大小的方式略有不同：竖直需要的推力 ÷ cos(目标倾角)，也就是投影到“目标”z 轴，而不是“当前”z 轴。</p>` }] },
      { id: 'projdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖机身现在的倾角，看推力取多少。', toc: '动手：投影',
        task: `<ol><li>起点 35°：推力 ${f2(TP)} N，比 |F| = ${f2(FN)} N 略小。</li><li>拖到 42°（几乎对准 ${f1(D(THE))}°）：推力 ${f2(FN * Math.cos(R_(D(THE) - 42)))} N，几乎全部用上（变绿）。</li><li>拖到 90° 以上：偏得越多，推得越少；90° 时只剩 ${f2(FN * Math.cos(R_(90 - D(THE))))} N。</li></ol>`,
        mount: projDemo },

      /* ---------- 第三步 ---------- */
      { sec: '第三步：误差是一根转轴', id: 'axes', kick: '第三步', say: '现在的 z 轴（青）和目标方向（橙）差了一个角。', small: 1, toc: '现在 vs 目标',
        sub: `还是掉头点：机身水平，b<sub>3</sub> 朝正上方；目标 z<sub>d</sub> 前倾 ${f1(D(THE))}°。两根箭头之间还差的角记作 φ（读“斐”）。拖动画面可以换个角度看。`,
        v2: 'side', st: { cam: 'axes', pitch: 0, rot: 0, tp: D(THE), b3A: 0, zdA: 0 },
        beats: [{ at: 0.4, set: { b3A: 1 }, dur: 0.6, focus: { t: 'arrow:b3', label: '现在' } }, { at: 1.6, set: { zdA: 1 }, dur: 0.6, focus: { t: 'arrow:zd', label: '目标' } }, { at: 3.0, focus: null }] },
      { id: 'axis', kick: '误差转轴', type: 'count', say: '姿态误差是一根转轴：绕它转，就到位。', small: 1, toc: '误差是一根转轴',
        sub: '蓝色箭头 = 该绕着转的那根轴（右手定则：大拇指顺着它，四指弯的方向就是转的方向）。它的长度 = sin φ：差得越多（到 90° 为止），箭头越长。',
        read: [ro('还差 φ', D(THE), 1, '°', 'ink', '', s => phiOf(s)), ro('|e<sub>R</sub>| = sin φ', Math.sin(THE), 3, '', 'b', '', s => sinOf(s))],
        v2: 'side', st: { cam: 'axes', pitch: 0, rot: 0, tp: D(THE), b3A: 1, zdA: 1 },
        beats: [{ at: 0.4, set: { eRA: 1 }, dur: 0.6, show: '.r0, .r1', focus: { t: 'arrow:eR', label: '转轴' } }, { at: 2.6, focus: null }] },
      { id: 'turn', kick: '转过去', type: 'count', say: '绕这根轴转过去：越接近，转得越慢。', small: 1, toc: '绕转轴转到位',
        sub: '角速度指令 ω = −K<sub>R</sub> e<sub>R</sub>（K<sub>R</sub> 是增益，后面讲）：误差大就转得快，误差变小就转得慢，到位时 e<sub>R</sub> = 0，停下。负号的意思是“往减小误差的方向转”。',
        read: [ro('还差 φ', D(THE), 1, '°', 'ink', '', s => phiOf(s)), ro('|e<sub>R</sub>| = sin φ', Math.sin(THE), 3, '', 'b', '', s => sinOf(s))],
        v2: 'side', st: { cam: 'axes', pitch: 0, rot: 0, tp: D(THE), b3A: 1, zdA: 1, eRA: 1 },
        beats: [{ at: 0.3, show: '.r0, .r1' }, { at: 0.8, set: { pitch: -D(THE) }, dur: 3.4, e: 'out' }] },
      { id: 'ex', kick: '第三步的式子', type: 'formula', say: '从两个旋转矩阵里，取出一根误差箭头。', small: 1, toc: '式子：误差箭头，长 sin φ',
        tex: TX_E,
        sym: [['R', '现在的姿态（第 2 章的旋转矩阵）'], ['R_d', '目标姿态：由 z<sub>d</sub> 和目标机头朝向拼成'], ['\\varphi', '两者还差的角度（读“斐”）'], ['\\mathbf e_R', '姿态误差：方向 = 该绕哪根轴转，长度 = sin φ']],
        sub: '读法：公式从 R 和 R<sub>d</sub> 两张数表里取出一根箭头 e<sub>R</sub>。<b>方向 = 该绕哪根轴转，长度 = sin φ</b>。不用会推导，记住这两句就够；小误差时 sin φ ≈ φ（弧度），和“角度差”一样。整个过程不经过欧拉角，所以没有万向锁。',
        v2: 'side', st: { cam: 'axes', pitch: 0, rot: 0, tp: D(THE), b3A: 1, zdA: 1, eRA: 1 },
        more: [{ t: '公式里的 ᵀ、∨ 是什么，为什么是 sin φ', html: `<p>ᵀ 是转置（行列互换）；旋转矩阵的转置就是“转回去”。R<sub>d</sub><sup>T</sup>R 是“从目标姿态到当前姿态还差的那次旋转”，转角记作 φ。它减去自己的转置，只剩一个反对称矩阵；∨（vee）把反对称矩阵里的三个数取出来排成向量。对任何旋转，这样取出来的向量方向就是转轴，长度正好是 sin φ。</p>
<p>按这个定义，e<sub>R</sub> 指向“从目标转回现在”的那根轴，所以指令里带负号 ω = −K<sub>R</sub>e<sub>R</sub>；三维画面里的蓝色箭头画的是要转过去的方向，也就是 −e<sub>R</sub>。</p>
<p>三维画面里的箭头画的是“推力方向”（向上）。PX4 和三维模型用 FRD 机体系（z 朝下，第 2 章），推力沿 −z；公式里用 z 朝上的约定，两者只差一个符号。</p>` }] },
      { id: 'p5', kick: '停一下，想一想', type: 'pause', say: '目标是完全倒扣（差 180°）。误差箭头有多长？', small: 1, toc: '差 180° 时误差多长？',
        sub: '四个选项：A 最大，因为差得最多；B 0；C 3.14（π 弧度）；D 1。提示：e<sub>R</sub> 的长度是 sin φ。sin 180° 等于多少？',
        think: { a: 'B：0。转轴“消失”了。', why: 'sin 180° = 0：控制器看不出该往哪边转（画面里没有蓝色箭头）。“最大”是直觉陷阱：e<sub>R</sub> 的长度是 sin φ，90° 时最大（= 1），之后反而变小；3.14 是 180° 的弧度数，不是 e<sub>R</sub> 的长度。' },
        v2: 'side', st: { cam: 'axes', cdist: 2.6, pitch: 0, rot: 0, tp: 180, b3A: 1, zdA: 1, eRA: 0 },
        beats: [{ click: true, reveal: 1, set: { eRA: 1 }, dur: 0.3 }] },
      { id: 'sin', kick: 'sin φ 的样子', type: 'count', say: 'sin φ：90° 时最长，180° 时变回 0。', small: 1, toc: 'sin φ：90° 最长，180° 为 0',
        sub: '机身不动，只把目标方向越转越远，看蓝色转轴的长度。小误差时 sin φ ≈ φ（弧度），和“角度差”一样；90° 以后反而变短；180° 时为 0：完全倒扣的那一点，控制器“看不见”误差。那一点不稳，一点扰动就会离开，之后误差照样收敛；Lee 等人证明的就是这种“几乎全局”的稳定。',
        read: [ro('还差 φ', 180, 0, '°', 'ink', '', s => phiOf(s)), ro('|e<sub>R</sub>| = sin φ', 0, 3, '', 'b', '', s => sinOf(s))],
        v2: 'side', st: { cam: 'axes', cdist: 2.6, pitch: 0, rot: 0, tp: 10, b3A: 1, zdA: 1, eRA: 1 },
        beats: [{ at: 0.3, show: '.r0, .r1' }, { at: 0.6, set: { tp: 90 }, dur: 2.0, e: 'io' }, { at: 3.0, set: { tp: 135 }, dur: 1.2, e: 'io' }, { at: 4.6, set: { tp: 180 }, dur: 1.2, e: 'io' }],
        more: [{ t: 'sin φ 的数表；180° 附近 PX4 怎么做', html: `<div class="tblwrap"><table class="tbl"><tr><th>φ</th><th>10°</th><th>41.8°</th><th>90°</th><th>135°</th><th>180°</th></tr>
<tr><td>弧度</td><td>0.175</td><td>0.730</td><td>1.571</td><td>2.356</td><td>3.142</td></tr>
<tr><td>|e<sub>R</sub>| = sin φ</td><td>0.174</td><td>0.667</td><td>1.000</td><td>0.707</td><td>0.000</td></tr></table></div>
<p>Lee 等人证明的是“几乎全局”的稳定：除了正好倒扣这种情况，误差都会收敛到 0。PX4 的姿态环用四元数算误差（Brescianini、Hehn、D'Andrea 2013），并且先对准 z 轴、再管偏航（MC_YAW_WEIGHT），180° 附近的行为也不同。</p>` }] },

      /* ---------- 增益 ---------- */
      { sec: '误差乘增益，变成指令', id: 'wx', kick: '指令的式子', type: 'formula', say: '角速度指令 = 轨迹要的前馈 − 增益 × 误差。', small: 1, toc: '式子：角速度 = 前馈 − 增益 × 误差',
        tex: TX_W,
        sym: [['\\boldsymbol\\omega_{cmd}', '发给 PX4 的机身角速度指令（rad/s）'], ['\\boldsymbol\\omega_d', '参考轨迹本身要求的角速度（前馈，第 13 章讲怎么从轨迹算出）'], ['R^{\\top}R_d', '把 ω<sub>d</sub> 换到机身现在的坐标里'], ['K_R', `基础增益：PX4 角速度环约 50 ms 时为 ${f2(KR0)} /s`], ['k_r', '在 K<sub>R</sub> 上面乘的比例（默认 1）']],
        sub: '第二项是<b>纠偏</b>：误差 × 增益，负号表示往减小误差的方向转。第一项是<b>前馈</b>：轨迹本来就要转多快。第 6 章讲过：CTBR 接口（总推力 + 机身角速度）下，角速度环在 PX4 里，外部控制器只输出这个角速度指令。',
        v2: 'side', st: { cam: 'axes', pitch: -D(THE), rot: 0, tp: D(THE), b3A: 1, zdA: 1 },
        more: [{ t: '原论文直接算力矩；基础增益怎么定', mount: el => { el.innerHTML = `${K.tex(TX_M, { display: true })}
<p>Lee 原文第三步输出的是三个<b>力矩</b>（上式）：e<sub>Ω</sub> 是角速度误差，k<sub>R</sub>、k<sub>Ω</sub> 单位是 N·m，后两项抵消陀螺效应（第 4 章）并加上前馈。在 CTBR 接口下，角速度环在 PX4 里，外部控制器只输出角速度指令。两种写法在小误差时是同一件事：示例飞机的侧视模型相当于 k<sub>R</sub> = 0.03 × 37.5 × 12 = ${f1(KRT)} N·m、k<sub>Ω</sub> = 0.03 × 37.5 = ${KWT.toFixed(3)} N·m·s。</p>
<p>K<sub>R</sub> 怎么定：把 PX4 的角速度环近似成时间常数 τ 的一阶延迟（第 4 章），姿态误差就满足 τ·ë + ė + K<sub>R</sub>e = 0，自然频率 √(K<sub>R</sub>/τ)，阻尼比 1/(2√(K<sub>R</sub>τ))。要阻尼比 0.9，就取 K<sub>R</sub> = 1/(4 × 0.9² × τ)；τ = 50 ms 时为 ${f2(KR0)} /s。kr 是在它上面乘的比例：kr = 2 时阻尼比降到 ${f2(KI[1].z)}、过冲约 ${KI[1].os.toFixed(0)}%；kr = 4 时 ${f2(KI[2].z)}、过冲约 ${KI[2].os.toFixed(0)}%。PX4 自己的姿态环增益是 MC_ROLL_P = MC_PITCH_P = 4.0、MC_YAW_P = 2.8（单位都是“每弧度误差给多少 rad/s”）。</p>`; } }] },
      { id: 'gain', kick: '增益不能无限大', type: 'count', say: 'PX4 的角速度环要约 50 ms 才跟上：增益太大就冲过头。', small: 1, toc: '为什么增益不能无限大',
        sub: '第 9 章讲过：回路里有延迟，增益越大越容易晃。这里按“阻尼比 0.9”定基础增益 K<sub>R</sub>：<b>阻尼比</b>（第 9 章）衡量“晃不晃”，1 左右几乎不冲过头，越小晃得越多。<b>自然频率</b>表示响应有多快（越大越快）。',
        read: [ro('角速度环的延迟 τ', 50, 0, 'ms', 'ink'), ro('想要的阻尼比', ZETA, 1, '', 'ink'), ro('K<sub>R</sub> = 1/(4 × 0.9² × 0.05)', KR0, 2, '/s', 'b')],
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }] },
      { id: 'krdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖 kr，看姿态误差怎样回到 0。', toc: '动手：增益比例 kr',
        task: `<ol><li>kr = 1：阻尼比 ${f2(KI[0].z)}，误差平稳地回到 0，几乎不冲过头。</li><li>拖到 2：更快，阻尼比降到 ${f2(KI[1].z)}，过冲约 ${KI[1].os.toFixed(0)}%。</li><li>拖到 4：阻尼比约 ${f2(KI[2].z)}，过冲约 ${KI[2].os.toFixed(0)}%（变红）：转过头再回来。</li></ol>`,
        mount: krDemo },

      /* ---------- 用数字走一遍 ---------- */
      { sec: '用数字走一遍', id: 'walk', kick: '掉头点那一刻', say: '几何控制在掉头点算出的四个数。', small: 1, toc: '掉头点：四个数',
        sub: '把前面三步串起来（机身此刻倾 35°，还没转到位）：',
        list: [`① 力：F = (${f2(FX)}, ${f2(FZ)}) N，长 ${f2(FN)} N`, `②a 方向：z<sub>d</sub> 前倾 ${f1(D(THE))}°（小角度公式会给 ${f1(D(THL))}°）`, `②b 推力：T = F·b<sub>3</sub> = ${f2(TP)} N`, `③ 误差：差 ${f2(D(DTH))}°，|e<sub>R</sub>| = sin ${f2(D(DTH))}° = ${ER.toFixed(4)}`],
        st: Object.assign({ rot: 0, pitch: -35, FA: 1, totA: 1, tot: TP }, camSide),
        beats: [{ at: 0.4, show: '.k0' }, { at: 1.2, show: '.k1' }, { at: 2.0, show: '.k2' }, { at: 2.8, show: '.k3' }] },
      { id: 'cmd', kick: '发给 PX4', type: 'count', say: `发给 PX4：推力 ${f2(TP)} N + 角速度 ${f2(WCMD)} rad/s。`, small: 1, toc: `发给 PX4：${f2(TP)} N + ${f2(WCMD)} rad/s`,
        sub: `误差 ${ER.toFixed(4)} 和弧度 ${DTH.toFixed(4)} 几乎一样：小误差时 sin φ ≈ φ。乘增益 12 得角速度指令（示例模型的角速度环约 27 ms，比 PX4 快，按同一个公式 1/(4 × 0.9² × 0.027) 算出约 12）。`,
        read: [ro('|e<sub>R</sub>|', ER, 4, '', 'b', `sin ${f2(D(DTH))}° =`), ro('角速度指令 ω', WCMD, 2, 'rad/s', 'acc', `12 × ${ER.toFixed(4)} =`), ro('推力 T', TP, 2, 'N', 'acc')],
        st: Object.assign({ rot: 0, pitch: -35, FA: 1, totA: 1, tot: TP }, camSide),
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }, { at: 2.4, set: { pitch: -D(THE), tot: FN }, dur: 2.4, e: 'out' }] },

      /* ---------- 动手：同一条轨迹 ---------- */
      { sec: '动手：同一条轨迹', id: 'p8', kick: '停一下，想一想', type: 'pause', say: '周期 3 s 时，小角度版的高度最低会到多少？（目标 2 m）', small: 1, toc: '小角度版最低掉到多少？',
        sub: '四个选项：A 几乎不掉，约 1.97 m；B 约 1.8 m；C 约 1.2 m；D 摔到地上。提示：每次掉头它只托住约 63% 的重量，要等高度误差积累起来才补。',
        think: { a: `C：约 ${f1(zl3)} m。`, why: `离线算出最低约 ${f2(zl3)} m（掉了 ${((2 - zl3) * 100).toFixed(0)} cm）；几何控制最低 ${f2(zg3)} m。下一幕自己跑一跑。` },
        st: { cam: 'sideW', cfol: 0, rot: 0.3 },
        more: [{ t: '离线跑 6 秒的结果', mount: el => { el.innerHTML = K.fig(figRun(), `±2 m、周期 3 s，同一个模型离线跑。小角度版最低到 <b>${f2(zl3)} m</b>，几何控制最低 <b>${f2(zg3)} m</b>；第二圈水平最大误差 ${el3.toFixed(0)} cm 对 ${eg3.toFixed(0)} cm。`); } }] },
      { id: 'track', kick: '动手', type: 'demo', place: 'plate', say: '同一条轨迹：几何控制对小角度公式。', toc: '动手：两种外环',
        task: `<ol><li>周期 6 s（温和）：两架几乎一样，最多倾约 13°。</li><li>点“激进：3 s”：橙色（小角度）每次掉头都往下掉，最低约 ${f1(zl3)} m；青色（几何）几乎保持 2 m。</li><li>再拖到 2.6 s：“需要的最大推力”约 ${(Math.hypot(G, 2 * (2 * PI / 2.6) ** 2) / G * 100 / 1.95).toFixed(0)}%，还在上限内；橙色这时会一路掉到地上（演示把它放回参考点重来），青色仍在 2 m 附近。</li></ol>`,
        mount: trackDemo },

      /* ---------- 前后章与真实系统 ---------- */
      { sec: '前后章与真实系统', id: 'rel', kick: '和前后章的关系', say: 'SE(3) = 第 8 章的位置环 + 姿态环，换成向量和旋转矩阵来算。', small: 1, toc: '和第 8、13 章的对应',
        fig: figRel, figCap: '上排：第 8 章的级联（PX4 的做法，灰框）。下排：本章（青框）。中间的字 = 两排对应格子的关系。蓝框：第 13 章的轨迹给出 a参考 和前馈角速度。',
        cap: '<b>点一下</b>，一排一排比。',
        beats: [
          { click: true, on: ['.r8'], focus: { t: '.r8', label: '第 8 章' }, cap: '<b>第 8 章的级联</b>：位置 P、速度 PID 算出想要的加速度，换成推力向量，机身 z 轴对准它，再用四元数算姿态误差。' },
          { click: true, on: ['.r12', '.rv'], focus: { t: '.r12', label: '本章' }, cap: '<b>本章</b>：同样的误差项和前馈，一次算出力向量；差别主要在最后一格：误差直接用旋转矩阵算。' },
          { click: true, on: ['.r13', '.r12'], focus: { t: '.r13', label: '第 13 章' }, cap: '<b>第 13 章</b>：轨迹给出 a参考，还用 jerk（加速度的变化率）算出前馈角速度 ω<sub>d</sub>，几何控制才跟得紧。第 14 章：质量、推力不准时，还要积分或估计器来补。' }] },
      { id: 'px4', kick: '在真实飞控里', say: 'PX4 的位置环其实也先算推力向量，再换成姿态目标。', small: 1, toc: 'PX4 里的对应',
        fig: img('px4_mc_control_arch.jpg', 'PX4 多旋翼控制结构', '图：PX4 User Guide，CC BY 4.0', 640), figCap: 'PX4 官方文档里的多旋翼控制结构（英文原图），从左往右读：位置 → 速度 → 加速度/推力向量 → 姿态 → 角速度。',
        sub: 'PX4 的位置环也先算“想要的加速度 + 抵消重力”这个方向，让机身 z 轴对准它，再加上偏航拼成目标姿态：和本章第 ② 步同一个想法。区别在增益结构（P + PID 级联，第 8 章）和姿态误差的算法（四元数）。用 CTBR（第 6 章）时，PX4 的位置环和姿态环都不跑，由外部的几何控制器替它们算。',
        st: { cam: 'hero' },
        more: [{ t: 'PX4 里对应的代码和参数', html: `<ul>
<li><b>推力方向</b>：<span class="mono">mc_pos_control/PositionControl/PositionControl.cpp</span> 的 <span class="mono">_accelerationControl()</span> 用 body_z = normalize(−acc_sp + g)：和本章第 ② 步同一个想法（NED 里写法带负号）。然后用 <span class="mono">ControlMath::bodyzToAttitude</span> 加上偏航，拼成目标姿态。</li>
<li><b>推力大小</b>：竖直需要的推力 ÷ cos(目标倾角)，按悬停推力 MPC_THR_HOVER 换算成 0–1 的比例。</li>
<li><b>倾角上限</b>：MPC_TILTMAX_AIR，默认 45°（${f1(D(THE))}° 在限内；小角度公式的 ${f1(D(THL))}° 会被截掉）。</li>
<li><b>姿态误差</b>：<span class="mono">mc_att_control/AttitudeControl</span> 用四元数误差（Brescianini、Hehn、D'Andrea 2013），先对准 z 轴再管偏航（MC_YAW_WEIGHT，默认 0.4）；增益 MC_ROLL_P、MC_PITCH_P 默认 4.0，MC_YAW_P 默认 2.8；角速度上限 MC_ROLLRATE_MAX / MC_PITCHRATE_MAX 220°/s、MC_YAWRATE_MAX 200°/s。</li>
<li>以上按 PX4 v1.18 源码核对。用 CTBR（第 6 章）时，PX4 的位置环和姿态环都不跑，由外部的几何控制器替它们算。</li></ul>` }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '几何控制第一步算的是什么？',
        o: ['想要的倾角', '想要的力向量 F（含抵消重力的部分）', '四个桨的转速', '欧拉角'], a: 1,
        e: 'F = m(a参考 + g e₃) + K<sub>p</sub>e<sub>p</sub> + K<sub>v</sub>e<sub>v</sub>。然后让机身 z 轴对准 F，推力取 F 在当前 z 轴上的投影。容易选的“想要的倾角”是小角度公式的做法：先算角度，大动作时会算大（51.2° 对 41.8°）。',
        w: { 0: '先算倾角是小角度公式的做法；几何控制先算一个力向量，倾斜方向从它的方向里直接得到。', 2: '四个桨的转速是混控（第 3 章）最后才算的，由 PX4 完成。', 3: '几何控制恰恰不经过欧拉角：姿态误差直接用旋转矩阵算。' },
        h: '回想@{pipe}的第 ① 步。', st: Object.assign({ rot: 0, mgA: 1, maA: 1, FA: 1 }, camSide) },
      { type: 'quiz', q: '小角度线性化的控制器在激进机动时为什么会掉高度？',
        o: ['电机过热', '它以为推力 m·g 就能托住重量，其实倾斜后竖直分量只有 T·cosθ', '传感器延迟', '积分饱和'], a: 1,
        e: 'cosθ ≈ 1 这个近似的代价：倾 51.2° 时 cos ≈ 0.63，只托住 63% 的重量。容易选的“传感器延迟”不对：演示里两种控制器都直接读真实状态、没有延迟，小角度版照样掉。',
        w: { 0: '这里电机没有任何问题：推力只给到 m·g = 26.9 N，远没到 52.4 N 的上限。', 2: '演示里两种控制器都直接读真实状态、没有延迟，小角度版照样掉高度。', 3: '积分饱和说的是积分项（第 7 章）攒得太多；这一章的演示里没有积分项，照样掉高度。' },
        h: '倾斜以后，推力竖直方向那一截还等于 T 吗？（@{lin}）', st: Object.assign({ rot: 0.3, totA: 1, tot: W, wt: 1, comp: 1, pitch: -D(THL) }, camSide) },
      { type: 'quiz', q: `想要的 F 是 ${f2(FN)} N、前倾 ${f1(D(THE))}°，机身此刻只倾了 35°。几何控制给的推力是？`,
        o: [`${f2(FN)} N`, `约 ${f1(TP)} N（F 在当前 z 轴上的投影）`, `${f2(W)} N（m·g）`, '0'], a: 1,
        e: `T = F·b₃ = ${f2(FN)} × cos ${f1(D(DTH))}° ≈ ${f2(TP)} N。没对准的那部分不推，免得把飞机往错的方向推。容易选的 ${f2(FN)} N 是对准以后才给的推力。`,
        w: { 0: `${f2(FN)} N 是对准以后（机身倾到 ${f1(D(THE))}°）才给的推力；现在差 ${f1(D(DTH))}°，只取投影。`, 2: `${f2(W)} N 只是 F 的竖直那一截（抵消重力），不是 F 沿机身 z 轴的那一截。`, 3: `只有差 90° 以上、投影为负时才取 0；现在只差 ${f1(D(DTH))}°。` },
        h: '推力 = F 在机身现在的 z 轴上的投影 = |F| × cos(还差的角)（@{proj}）。', st: Object.assign({ rot: 0, pitch: -35, FA: 1, totA: 1, tot: TP }, camSide) },
      { type: 'quiz', q: '当前姿态和目标差 90°（绕同一根轴），|e<sub>R</sub>| 是多少？',
        o: ['0', '1', '1.57', '3.14'], a: 1,
        e: '|e<sub>R</sub>| = sin φ = sin 90° = 1。小误差时它约等于弧度（sin φ ≈ φ），90° 以后反而变小，180° 时为 0。容易选的 1.57 是 90° 的弧度数，不是 e<sub>R</sub> 的长度。',
        w: { 0: '0 是差 180°（sin 180° = 0）或者已经对准时的值。', 2: '1.57 是 90° 换成弧度的数；e<sub>R</sub> 的长度是 sin φ，不是 φ。', 3: '3.14 是 180° 的弧度数；而且 e<sub>R</sub> 的长度最多是 1。' },
        h: '|e<sub>R</sub>| = sin φ（@{sin}）。', v2: 'side', st: { cam: 'axes', pitch: 0, rot: 0, tp: 90, b3A: 1, zdA: 1, eRA: 1 } },
      { type: 'quiz', q: '把姿态增益比例 kr 从 1 调到 4，姿态响应会怎样？',
        o: ['更快，但过冲明显变大（角速度环有延迟）', '更慢', '完全没影响', '稳态误差变大'], a: 0,
        e: `角速度环像一个约 50 ms 的延迟。K<sub>R</sub> 变 4 倍，自然频率翻倍，阻尼比从 ${f2(KI[0].z)} 降到 ${f2(KI[2].z)}，过冲约 ${KI[2].os.toFixed(0)}%。容易选的“更慢”说反了：增益大，同样的误差给的角速度更大。`,
        w: { 1: '说反了：增益大，同样的误差给的角速度更大，响应更快。', 2: `增益变了，响应就变：阻尼比从 ${f2(KI[0].z)} 降到 ${f2(KI[2].z)}。`, 3: '误差最后都回到 0，不是稳态误差的问题；变的是冲过头多少。' },
        h: '回想@{krdemo}把 kr 拖到 4 时的曲线。', st: { cam: 'hero', rot: 0.3 } },
      { type: 'quiz', q: 'PX4 的位置环和几何控制是什么关系？',
        o: ['完全无关', '都先算一个推力向量，让机身 z 轴对准它，思路相同', 'PX4 用的是 MPC', 'PX4 不控制姿态'], a: 1,
        e: 'PX4 的位置环也先算“想要的加速度 + 抵消重力”这个方向，让机身 z 轴对准它，再拼成目标姿态。区别在增益结构（P + PID 级联）和姿态误差的算法（四元数）。容易选的“完全无关”不对：两者的第 ② 步是同一个想法。',
        w: { 0: 'PX4 的位置环也先算“想要的加速度 + 抵消重力”这个方向，和本章第 ② 步同一个想法。', 2: 'PX4 默认的多旋翼位置控制是 P + PID 的级联（第 8 章），不是 MPC。', 3: 'PX4 有姿态环（用四元数算误差）；只有用 CTBR 时，才由外部控制器代替它。' },
        h: '回想@{px4}。', st: { cam: 'hero' } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 12 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>先要力，再要姿态</b>：F = m(a参考 + g) + 纠偏；机身 z 轴对准 F，推力取 F·b₃。', '<b>误差是一根转轴</b>：e<sub>R</sub> 直接由 R、R<sub>d</sub> 算，长度 sin φ；不经欧拉角，没有万向锁。', `<b>大角度也算得准</b>：掉头点准确倾角 ${f1(D(THE))}°；小角度公式算成 ${f1(D(THL))}°，还只托住 ${HOLD.toFixed(0)}% 的重量。`],
        st: Object.assign({ pitch: -D(THE), FA: 1, rot: 0, lab: 0 }, camSide),
        beats: [{ at: 0.2, set: { caz: PI / 2 + 0.9 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>T. Lee, M. Leok, N. H. McClamroch, 2010. Geometric tracking control of a quadrotor UAV on SE(3). <i>49th IEEE Conference on Decision and Control (CDC)</i>；长版 arXiv:1003.2005。本章的控制器、e<sub>R</sub> 和稳定性证明。</li>
<li>D. Mellinger, V. Kumar, 2011. Minimum snap trajectory generation and control for quadrotors. <i>IEEE ICRA</i>。同样的“力向量 → 姿态”结构，加上微分平坦的轨迹（第 13 章）。</li>
<li>D. Brescianini, M. Hehn, R. D'Andrea, 2013. Nonlinear Quadrocopter Attitude Control. Technical report, ETH Zürich。PX4 姿态环用的四元数误差和“先对准 z 轴”。</li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3)。包含几何控制的入门综述。</li>
<li>PX4 源码：<span class="mono">src/modules/mc_pos_control/PositionControl/</span>（PositionControl.cpp、ControlMath.cpp）和 <span class="mono">src/modules/mc_att_control/AttitudeControl/</span>。</li></ul>
<p><b>图片与模型来源：</b>X500 三维模型：PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。${K.ours('', '')}多旋翼控制结构图：PX4 User Guide，CC BY 4.0，未修改。公式排版：KaTeX（MIT）。其余图都是本课程自己画的。</p>` }] },
    ],
  });
})();

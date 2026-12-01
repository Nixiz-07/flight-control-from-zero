K.add({ id: 'c12', num: 12, title: '几何控制 SE(3)', sub: '先算“推力该朝哪”，再在旋转群上算姿态误差，大角度也不出错', render(el) {
const S = K.S;
/* page-enter motion (shell.html CSS): solid strokes draw themselves in, in document order; pop() fades a group in */
const anim = (svg, d0, step) => { let k = 0; d0 = d0 == null ? 0.2 : d0; step = step || 0.12;
  return svg.replace(/<(line|path|polyline)\b[^>]*>/g, t => {
    if (!/class="sv-l-(acc|warn|bad|b|ink)"/.test(t) || /stroke-dasharray/.test(t)) return t;
    const d = `--d:${(d0 + step * k++).toFixed(2)}s;`;
    t = t.replace('class="sv-l-', 'pathLength="1" class="draw sv-l-');
    return /style="/.test(t) ? t.replace('style="', 'style="' + d) : t.replace(/\/?>$/, m => ` style="${d}"${m}`);
  }); };
const pop = (body, d) => `<g class="pop" style="--d:${d}s">${body}</g>`;
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const tr = s => s.replace(/(<polyline [^>]*class=")(sv-l-(?:acc|warn|b|bad)")/g, '$1trace $2');
const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
const img = (file, alt, credit, w) => `<figure class="svgfig narrow"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto;background:#fff;border-radius:8px;padding:6px"><figcaption>${credit}</figcaption></figure>`;
const sub = (b, x) => `${b}<tspan dy="3" font-size="72%">${x}</tspan><tspan dy="-3">\u200b</tspan>`;
const ZD = sub('z', 'd'), ERs = sub('e', 'R');
const tex = s => K.tex ? K.tex(s, { display: true }) : s;
const glow = r => { if (K.glow) (r.tagName === 'svg' ? [r] : r.querySelectorAll('svg')).forEach(sv => { if (sv.querySelector('.trace')) K.glow(sv); }); };
/* replace the body of a named <g> inside an already rendered K.S.svg (keeps the <g>, so K.link / K.stage classes survive) */
const fill = (svgEl, sel, body) => { const pre = svgEl.querySelector('marker').id.replace(/-\w+$/, ''), gg = svgEl.querySelector(sel); if (gg) gg.innerHTML = body.replace(/#AH-(\w+)/g, (m, c) => '#' + pre + '-' + c); };

/* ---------- numbers of this chapter: the course demo aircraft (K.Quad: 2.74 kg, max thrust 1.95 x weight, side-view I 0.03 kg m^2) ---------- */
const M = 2.74, G = K.g, W = M * G, TMAX = 1.95 * W, IY = 0.03;
const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2), D = K.deg, R_ = K.rad;
/* turnaround point of x = 2 sin(2 pi t / 3): velocity 0, acceleration 2 (2 pi / 3)^2 = 8.77 m/s^2 */
const A3 = 2 * (2 * Math.PI / 3) ** 2, THL = A3 / G, THE = Math.atan(A3 / G);          /* 51.2 deg (small-angle) vs 41.8 deg (exact) */
const FX = M * A3, FZ = W, FN = Math.hypot(FX, FZ);                                       /* 24.04 N, 26.88 N, 36.06 N */
const VL = W * Math.cos(THL), HL = W * Math.sin(THL), AZL = (VL - W) / M;                 /* 16.83 N, 20.96 N, -3.67 m/s^2 */
const TH35 = R_(35), TP = FX * Math.sin(TH35) + FZ * Math.cos(TH35), DTH = THE - TH35;    /* 35.81 N, 6.81 deg */
const ER = Math.sin(DTH), KATT = 12, WCMD = KATT * ER;                                    /* 0.1185, 1.42 rad/s */
const KRT = IY * 37.5 * KATT, KWT = IY * 37.5, MT = KRT * ER;                             /* 13.5 N m, 1.125 N m s, 1.60 N m */
const KPU = 4, KVU = 3.2, KPN = M * KPU, KVN = M * KVU;                                   /* per kg; 10.96 N/m, 8.77 N s/m */
const TAUW = 0.05, ZETA = 0.9, KR0 = 1 / (4 * ZETA * ZETA * TAUW);                         /* 6.17 /s */

/* ---------- the two outer loops used in the walkthrough, the offline figure and the demo ---------- */
/* attitude loop (inside "PX4"): rate command = 12 x error (clamped 7 rad/s), rate loop P 37.5 /s -> torque.
   geometric: error = sin(angle difference) (= |e<sub>R</sub>| of the rotation group, in 2-D); small-angle: the plain angle difference. */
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
const R3 = runPair(3, 2), zg3 = Math.min(...R3.map(p => p[1])), zl3 = Math.min(...R3.map(p => p[2]));
const late3 = R3.filter(p => p[0] > 3), eg3 = Math.max(...late3.map(p => p[3])), el3 = Math.max(...late3.map(p => p[4]));

/* ---------- page 1: small-angle formulas vs exact, against the wanted horizontal acceleration ---------- */
const accs = []; for (let a = 0; a <= 10.001; a += 0.25) accs.push(a);
const pxy = (X0, Y0, Wd, H, xr, yr) => [v => X0 + 44 + (v - xr[0]) / (xr[1] - xr[0]) * (Wd - 52), v => Y0 + H - 26 - (v - yr[0]) / (yr[1] - yr[0]) * (H - 52)];
const [ax1, ay1] = pxy(0, 0, 395, 250, [0, 10], [0, 60]), [ax2, ay2] = pxy(415, 0, 395, 250, [0, 10], [50, 105]);
const HOLD = 100 * Math.cos(THL);
const dot = (x, y, cls) => `<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="4.5" class="sv-fill-${cls}"/>`;
const figSmall = anim(tr(S.svg(810, 272,
  S.plot(0, 0, 395, 250, { title: '倾角（°）', x: [0, 10], y: [0, 60], yt: [0, 20, 40, 60],
    series: [{ pts: accs.map(a => [a, D(a / G)]), c: 'warn', dash: 1, label: '小角度' }, { pts: accs.map(a => [a, D(Math.atan(a / G))]), c: 'acc', label: '准确' }] }) +
  pop(dot(ax1(A3), ay1(D(THL)), 'warn') + S.text(ax1(A3) - 8, ay1(D(THL)) - 6, f1(D(THL)) + '°', 'sv-s warn', 'end') +
    dot(ax1(A3), ay1(D(THE)), 'acc') + S.text(ax1(A3) + 8, ay1(D(THE)) + 18, f1(D(THE)) + '°', 'sv-s acc', 'start'), 1.0) +
  S.plot(415, 0, 395, 250, { title: '推力里托住重量的部分（%）', x: [0, 10], y: [50, 105], yt: [60, 80, 100],
    series: [{ pts: accs.map(a => [a, 100 * Math.cos(a / G)]), c: 'warn', dash: 1, label: '小角度' }, { pts: accs.map(a => [a, 100]), c: 'acc', label: '准确' }] }) +
  pop(dot(ax2(A3), ay2(HOLD), 'warn') + S.text(ax2(A3) - 8, ay2(HOLD) + 4, '只托住 ' + HOLD.toFixed(0) + '%', 'sv-s warn', 'end'), 1.2) +
  S.text(405, 268, '横轴：想要的水平加速度（m/s²）；圆点：' + f2(A3) + ' m/s²（后面例子的掉头点）', 'sv-s'),
  '小角度公式（橙色虚线）和准确值（蓝绿）')), 0.3, 0.2);

/* predict reveal: the two answers at the turnaround, side by side */
const SC = 3.6;   /* px per N */
function tiltFig(ox, oy, th, T, cls, title, lines) {
  const tx = ox + T * SC * Math.sin(th), ty = oy - T * SC * Math.cos(th), vz = T * Math.cos(th);
  return S.quad(ox, oy, D(th), 46) +
    `<line x1="${ox}" y1="${oy}" x2="${tx.toFixed(1)}" y2="${ty.toFixed(1)}" class="sv-l-${cls}" style="stroke-width:3" marker-end="url(#AH-${cls})"/>` +
    `<line x1="${ox}" y1="${oy}" x2="${ox}" y2="${(oy - vz * SC).toFixed(1)}" class="sv-l-${vz < W - 0.5 ? 'bad' : 'b'}" stroke-dasharray="5 4" marker-end="url(#AH-${vz < W - 0.5 ? 'bad' : 'b'})"/>` +
    `<line x1="${ox - 40}" y1="${(oy - W * SC).toFixed(1)}" x2="${ox + 14}" y2="${(oy - W * SC).toFixed(1)}" class="sv-l-soft" stroke-dasharray="2 3"/>` +
    S.text(ox - 44, oy - W * SC + 4, '重量', 'sv-s', 'end') +
    S.text(ox + 110, 24, title, 'sv-t') + lines.map((l, i) => S.text(ox + 110, 200 + i * 20, l[0], l[1])).join('');
}
const figLinGeo = S.svg(820, 262,
  tiltFig(130, 170, THL, W, 'warn', '小角度公式', [['倾 ' + f1(D(THL)) + '°，推力 m·g = ' + f1(W) + ' N', 'sv-s warn'], ['竖直只有 ' + f1(VL) + ' N → 往下掉 ' + f2(-AZL) + ' m/s²', 'sv-s bad']]) +
  tiltFig(530, 170, THE, FN, 'acc', '几何控制', [['倾 ' + f1(D(THE)) + '°，推力 ' + f1(FN) + ' N', 'sv-s acc'], ['竖直正好 ' + f1(W) + ' N，水平 ' + f1(FX) + ' N', 'sv-s']]),
  '掉头点：两种算法给出的倾角和推力');

/* ---------- page 2: the three steps (K.stage) ---------- */
const BX = 18, BW = 300, BH = 56, BY = [58, 138, 218, 298];
const figPipe = S.svg(520, 370,
  g('nin', S.text(BX + BW / 2, 18, '参考轨迹 p, v, a ＋ 当前状态 p, v, R', 'sv-s')) +
  g('ain', S.arrow(BX + BW / 2, 26, BX + BW / 2, BY[0] - 2, { c: 'warn' })) +
  pop(g('n1', S.box(BX, BY[0], BW, BH, '① 想要的力 F', 'm(a参考 + g) + 纠偏项', 'hl')), 0.2) +
  pop(g('n2', S.box(BX, BY[1], BW, BH, '②a 方向 = F / |F|', '机身 z 轴该指向这里（' + ZD + '）', 'hl')), 0.4) +
  pop(g('n3', S.box(BX, BY[2], BW, BH, '②b 大小 T = F · b₃', '投影到“现在”的 z 轴', 'hl')), 0.6) +
  pop(g('n4', S.box(BX, BY[3], BW, BH, '③ 姿态误差', ERs + '：用旋转矩阵算 → 角速度', 'hl')), 0.8) +
  g('a12', S.arrow(BX + BW / 2, BY[0] + BH, BX + BW / 2, BY[1] - 2, { c: 'acc' })) +
  g('a23', S.arrow(BX + BW / 2, BY[1] + BH, BX + BW / 2, BY[2] - 2, { c: 'acc' })) +
  g('a34', S.arrow(BX + BW / 2, BY[2] + BH, BX + BW / 2, BY[3] - 2, { c: 'acc' })) +
  pop(g('npx', S.box(392, 214, 116, 128, 'PX4', '角速度环 + 混控', 'px')), 1.0) +
  g('aT', S.path([[BX + BW, BY[2] + 28], [390, BY[2] + 28]], { c: 'warn' }) + S.text(354, BY[2] + 20, '推力 T', 'sv-s warn')) +
  g('aW', S.path([[BX + BW, BY[3] + 28], [390, BY[3] + 28]], { c: 'warn' }) + S.text(354, BY[3] + 20, '角速度', 'sv-s warn')) +
  S.text(392, 70, '一个向量，', 'sv-s', 'start') + S.text(392, 88, '不是两个角度', 'sv-s', 'start') +
  S.text(392, 150, '第 2 章：R 的', 'sv-s', 'start') + S.text(392, 168, '第三列 = 推力方向', 'sv-s', 'start'),
  '几何控制三步走');

/* ---------- page 3: the force vector, with a live position error ---------- */
const FK = 4.6, FOX = 120, FOY = 236;   /* px per N, origin */
function forceBody(ep, opt) {
  opt = opt || {};
  const pd = KPN * ep, gx = FOX, gy = FOY - FZ * FK, ax = gx + FX * FK, px = ax + pd * FK, Fx = FX + pd, Fn = Math.hypot(Fx, FZ), th = Math.atan2(Fx, FZ);
  return {
    fG: `<line x1="${FOX}" y1="${FOY}" x2="${gx}" y2="${gy.toFixed(1)}" class="sv-l-ink" style="stroke-width:2.5" marker-end="url(#AH-ink)"/>` + S.text(FOX - 10, (FOY + gy) / 2, 'm·g ' + f1(FZ) + ' N', 'sv-s', 'end'),
    fA: `<line x1="${gx}" y1="${gy.toFixed(1)}" x2="${ax.toFixed(1)}" y2="${gy.toFixed(1)}" class="sv-l-b" style="stroke-width:2.5" marker-end="url(#AH-b)"/>` + S.text((gx + ax) / 2, gy - 10, 'm·a参考 ' + f1(FX) + ' N', 'sv-nb'),
    fP: Math.abs(pd) < 0.05 ? '' : `<line x1="${ax.toFixed(1)}" y1="${gy.toFixed(1)}" x2="${px.toFixed(1)}" y2="${gy.toFixed(1)}" class="sv-l-soft" style="stroke-width:2.5" marker-end="url(#AH-soft)"/>` + S.text(px + 6, gy + 4, '纠偏 ' + f1(pd) + ' N', 'sv-s', 'start'),
    fF: `<line x1="${FOX}" y1="${FOY}" x2="${(FOX + Fx * FK).toFixed(1)}" y2="${gy.toFixed(1)}" class="sv-l-warn" style="stroke-width:3.5" marker-end="url(#AH-warn)"/>` +
      `<path d="M${FOX} ${FOY - 46} A46 46 0 0 1 ${(FOX + 46 * Math.sin(th)).toFixed(1)} ${(FOY - 46 * Math.cos(th)).toFixed(1)}" class="sv-l-ink" style="stroke-width:1.2"/>` +
      S.text(FOX + 8, FOY - 54, f1(D(th)) + '°', 'sv-s', 'start') +
      S.text(FOX + Fx * FK * 0.55 + 14, FOY - FZ * FK * 0.55 + 18, 'F ' + f1(Fn) + ' N', 'sv-nw', 'start'),
    info: S.text(470, 60, '位置误差 e' + '\u209a = ' + f2(ep) + ' m（还差这么远）', 'sv-t', 'start') +
      S.text(470, 92, '纠偏 = K\u209a · e\u209a = ' + f2(KPN) + ' × ' + f2(ep) + ' = ' + f2(pd) + ' N', 'sv-s', 'start') +
      S.text(470, 120, 'F 水平 = ' + f1(FX) + ' + ' + f1(pd) + ' = ' + f1(Fx) + ' N', 'sv-n', 'start') +
      S.text(470, 146, 'F 竖直 = ' + f1(FZ) + ' N（抵消重力）', 'sv-n', 'start') +
      S.text(470, 180, '|F| = ' + f1(Fn) + ' N，偏离竖直 ' + f1(D(th)) + '°', 'sv-nw', 'start') +
      S.text(470, 206, '= 最大推力的 ' + (100 * Fn / TMAX).toFixed(0) + '%', 'sv-s', 'start'),
  };
}
const fb0 = forceBody(0.3);
const figForce = S.svg(820, 262, S.quad(FOX, FOY, 0, 40) + g('fG', fb0.fG) + g('fA', fb0.fA) + g('fP', fb0.fP) + g('fF', fb0.fF) + g('fInfo', fb0.info), '把三项力加成一个力向量 F');

/* ---------- page 4: aim the body z axis, thrust = projection on the current z axis ---------- */
const PK = 4.8, POX = 170, POY = 214;
function projBody(thd) {
  const th = R_(thd), d = THE - th, T = Math.max(0, FN * Math.cos(d));
  const bx = Math.sin(th), bz = Math.cos(th), Fxp = POX + FX * PK, Fyp = POY - FZ * PK;
  const footX = POX + T * PK * bx, footY = POY - T * PK * bz;
  return {
    pQ: S.quad(POX, POY, thd, 52),
    pB: `<line x1="${POX}" y1="${POY}" x2="${(POX + 215 * bx).toFixed(1)}" y2="${(POY - 215 * bz).toFixed(1)}" class="sv-l-acc" stroke-dasharray="3 4" style="stroke-width:1.2"/>` +
      S.text(POX + 222 * bx, POY - 222 * bz, 'b₃', 'sv-s acc', bx > 0.1 ? 'start' : 'middle') +
      (T > 0.05 ? `<line x1="${POX}" y1="${POY}" x2="${footX.toFixed(1)}" y2="${footY.toFixed(1)}" class="sv-l-acc" style="stroke-width:4" marker-end="url(#AH-acc)"/>` : ''),
    pF: `<line x1="${POX}" y1="${POY}" x2="${Fxp.toFixed(1)}" y2="${Fyp.toFixed(1)}" class="sv-l-warn" style="stroke-width:2.5" marker-end="url(#AH-warn)"/>` +
      S.text(Fxp + 8, Fyp - 4, 'F（' + ZD + ' 方向）', 'sv-s warn', 'start') +
      `<line x1="${Fxp.toFixed(1)}" y1="${Fyp.toFixed(1)}" x2="${(POX + FN * Math.cos(d) * PK * bx).toFixed(1)}" y2="${(POY - FN * Math.cos(d) * PK * bz).toFixed(1)}" class="sv-l-soft" stroke-dasharray="2 3"/>`,
    pI: S.text(450, 60, '目标 ' + ZD + '：偏离竖直 ' + f1(D(THE)) + '°', 'sv-nw', 'start') +
      S.text(450, 88, '机身现在：' + thd.toFixed(0) + '°，差 ' + f1(D(d)) + '°', 'sv-n', 'start') +
      S.text(450, 124, 'T = F · b₃ = ' + f1(FN) + ' × cos' + f1(Math.abs(D(d))) + '°', 'sv-t', 'start') +
      S.text(450, 152, '= ' + f1(T) + ' N' + (T <= 0.05 ? '（取 0：不往反方向推）' : ''), 'sv-n', 'start') +
      S.text(450, 188, T > FN - 0.05 ? '对准了：推力全部用上' : '没对准：只推“有用的”那一截', 'sv-s ' + (T > FN - 0.05 ? 'acc' : ''), 'start'),
  };
}
const pb0 = projBody(35);
const figProj = S.svg(820, 250, `<line x1="40" y1="${POY + 14}" x2="420" y2="${POY + 14}" class="sv-l-grid"/>` + g('pQ', pb0.pQ) + g('pB', pb0.pB) + g('pF', pb0.pF) + g('pI', pb0.pI), '推力取 F 在当前机身 z 轴上的投影');

/* ---------- page 6: attitude error response through a first-order rate loop, vs the gain scale kr ---------- */
function krResp(kr) { const KR = kr * KR0, out = []; let e = 10, w = 0; for (let n = 0; n <= 800; n++) { if (n % 8 === 0) out.push([n / 1000, e]); w += (-KR * e - w) / TAUW * 0.001; e += w * 0.001; } return out; }
const krInfo = kr => { const KR = kr * KR0, z = 1 / (2 * Math.sqrt(KR * TAUW)), r = krResp(kr); return { KR, wn: Math.sqrt(KR / TAUW), z, os: Math.max(0, -Math.min(...r.map(p => p[1]))) / 10 * 100 }; };
const figKr = kr => tr(S.svg(560, 250, S.plot(0, 0, 560, 250, { title: '姿态误差（°），从 10° 开始', x: [0, 0.8], y: [-3, 10], xu: 's', yt: [-2, 0, 5, 10], xt: [0, 0.2, 0.4, 0.6, 0.8],
  hl: [{ v: 0 }], series: [{ pts: krResp(1), c: 'soft', dash: 1, label: 'kr = 1' }, { pts: krResp(kr), c: 'acc', label: 'kr = ' + kr.toFixed(2) }] }), '姿态误差随时间'));

/* ---------- walkthrough figures (the turnaround point) ---------- */
const trajFig = S.svg(820, 210,
  `<line x1="150" y1="110" x2="660" y2="110" class="sv-l-soft" stroke-dasharray="5 4"/>` + S.text(150, 134, '−2 m', 'sv-s') + S.text(660, 134, '+2 m', 'sv-s') + S.text(405, 134, '参考：左右往返，周期 3 s', 'sv-s') +
  S.quad(150, 80, 0, 40) + `<circle cx="150" cy="110" r="6" class="sv-fill-warn"/>` +
  S.arrow(150, 162, 260, 162, { c: 'b' }) + S.text(272, 167, 'a参考 = +' + f2(A3) + ' m/s²（掉头，加速度最大）', 'sv-nb', 'start') +
  S.text(150, 194, '此刻：x = −2 m，速度 0；假设误差为 0', 'sv-s', 'start'), '参考轨迹的掉头点');
const fw = forceBody(0);
const forceFig = withF => S.svg(820, 262, S.quad(FOX, FOY, 0, 40) + fw.fG + fw.fA + (withF ? fw.fF +
  S.text(470, 80, '方向：arctan(' + f1(FX) + ' / ' + f1(FZ) + ') = ' + f1(D(THE)) + '°', 'sv-t', 'start') +
  S.text(470, 112, '大小：√(' + f1(FX) + '² + ' + f1(FZ) + '²) = ' + f2(FN) + ' N', 'sv-t', 'start') +
  S.text(470, 142, '是最大推力 ' + f1(TMAX) + ' N 的 ' + f1(100 * FN / TMAX) + '%，做得到', 'sv-s', 'start') :
  S.text(470, 90, '水平：m·a = 2.74 × ' + f2(A3) + ' = ' + f2(FX) + ' N', 'sv-nb', 'start') + S.text(470, 120, '竖直：m·g = 2.74 × 9.81 = ' + f2(FZ) + ' N', 'sv-n', 'start')), '力向量');
const linFig = S.svg(820, 262, tiltFig(170, 180, THL, W, 'warn', '小角度公式', []) +
  S.text(450, 80, '倾角 = ' + f2(A3) + ' / 9.81 = ' + THL.toFixed(3) + ' rad = ' + f1(D(THL)) + '°', 'sv-t', 'start') +
  S.text(450, 114, '竖直 ' + f2(VL) + ' N，只托住重量的 ' + HOLD.toFixed(0) + '%', 'sv-s bad', 'start') +
  S.text(450, 140, '水平 ' + f2(HL) + ' N，比需要的 ' + f2(FX) + ' N 少', 'sv-s bad', 'start') +
  S.text(450, 166, '→ 往下掉 ' + f2(-AZL) + ' m/s²', 'sv-s bad', 'start'), '小角度公式的结果');
const projFig = (() => { const p = projBody(35); return S.svg(820, 262, `<line x1="40" y1="${POY + 14}" x2="420" y2="${POY + 14}" class="sv-l-grid"/>` + p.pQ + p.pB + p.pF +
  S.text(450, 70, '机身现在才倾 35°', 'sv-t', 'start') + S.text(450, 100, 'T = F · b₃ = ' + f2(FX) + ' × sin35° + ' + f2(FZ) + ' × cos35°', 'sv-n', 'start') +
  S.text(450, 128, '= ' + f2(FX * Math.sin(TH35)) + ' + ' + f2(FZ * Math.cos(TH35)) + ' = ' + f2(TP) + ' N', 'sv-n', 'start') +
  S.text(450, 160, '比 |F| = ' + f2(FN) + ' N 略小：没对准的部分不推', 'sv-s', 'start'), '投影'); })();
const errFig = (() => {
  const ox = 170, oy = 220, L = 170, a1 = TH35, a2 = THE;
  const pt = (a, r) => [(ox + r * Math.sin(a)).toFixed(1), (oy - r * Math.cos(a)).toFixed(1)];
  return S.svg(820, 262, S.quad(ox, oy, 35, 52) +
    `<line x1="${ox}" y1="${oy}" x2="${pt(a1, L)[0]}" y2="${pt(a1, L)[1]}" class="sv-l-acc" style="stroke-width:3" marker-end="url(#AH-acc)"/>` + S.text(+pt(a1, L)[0] - 8, +pt(a1, L)[1] - 6, 'b₃（35°）', 'sv-s acc', 'end') +
    `<line x1="${ox}" y1="${oy}" x2="${pt(a2, L)[0]}" y2="${pt(a2, L)[1]}" class="sv-l-warn" style="stroke-width:3" marker-end="url(#AH-warn)"/>` + S.text(+pt(a2, L)[0] + 8, +pt(a2, L)[1] + 2, ZD + '（41.8°）', 'sv-s warn', 'start') +
    `<path d="M${pt(a1, 120).join(' ')} A120 120 0 0 1 ${pt(a2, 120).join(' ')}" class="sv-l-b" style="stroke-width:2.5" marker-end="url(#AH-b)"/>` +
    S.text(+pt((a1 + a2) / 2, 134)[0] + 4, +pt((a1 + a2) / 2, 134)[1], f2(D(DTH)) + '°', 'sv-nb', 'start') +
    S.text(450, 56, '|' + ERs + '| = sin ' + f2(D(DTH)) + '° = ' + ER.toFixed(4), 'sv-t', 'start') +
    S.text(450, 84, '（和弧度 ' + DTH.toFixed(4) + ' 几乎一样：小误差时 sin φ ≈ φ）', 'sv-s', 'start') +
    S.text(450, 120, 'CTBR：ω = 12 × ' + ER.toFixed(4) + ' = ' + f2(WCMD) + ' rad/s → PX4', 'sv-nw', 'start') +
    S.text(450, 154, '增益 12：示例模型的角速度环约 27 ms，', 'sv-s', 'start') +
    S.text(450, 176, '按上一页的公式 1/(4 × 0.9² × 0.027) ≈ 12', 'sv-s', 'start'), '姿态误差和指令');
})();
const steps = [
  { svg: trajFig, t: '<b>参考</b>：x = 2 sin(2πt/3)。掉头点速度为 0，加速度最大：2 × (2π/3)² = <b>' + f2(A3) + ' m/s²</b>。先假设飞机正好在参考上，纠偏项为 0。' },
  { svg: forceFig(false), t: '<b>① 力的两个分量</b>：水平 m·a = <b>' + f2(FX) + ' N</b>；竖直托住重量 m·g = <b>' + f2(FZ) + ' N</b>。' },
  { svg: forceFig(true), t: '<b>② 合成 F</b>：长 <b>' + f2(FN) + ' N</b>，偏离竖直 <b>' + f1(D(THE)) + '°</b>。机身 z 轴就该对准这个方向。' },
  { svg: linFig, t: '<b>对比小角度公式</b>：倾角 ' + f1(D(THL)) + '°（多歪 ' + f1(D(THL - THE)) + '°），推力仍是 m·g。竖直只剩 <b>' + f2(VL) + ' N</b>，以 <b>' + f2(-AZL) + ' m/s²</b> 往下掉。' },
  { svg: projFig, t: '<b>③ 还没转到位</b>：机身此刻只倾 35°。推力取 F 在当前 z 轴上的投影 <b>' + f2(TP) + ' N</b>。' },
  { svg: errFig, t: '<b>④ 姿态误差</b>：差 ' + f2(D(DTH)) + '°，|e<sub>R</sub>| = <strong>' + ER.toFixed(4) + '</strong>。乘增益 12（示例模型的角速度环更快，同一个公式算出约 12）得角速度 <strong>' + f2(WCMD) + ' rad/s</strong>，连同推力 ' + f2(TP) + ' N 发给 PX4（第 6 章的 CTBR）。' },
];

/* ---------- page 9: relation to chapters 8 and 10 ---------- */
const RX = [12, 216, 420, 624], RW = 184;
const figRel = S.svg(820, 300,
  S.text(12, 22, '第 8 章 级联（PX4 的做法）', 'sv-t', 'start') +
  pop(S.box(RX[0], 32, RW, 58, '位置 P + 速度 PID', '合起来 ≈ PID', 'px') + S.box(RX[1], 32, RW, 58, '加速度 → 推力向量', '先算一个向量', 'px') +
    S.box(RX[2], 32, RW, 58, '机身 z 轴对准它', '推力 = 竖直 ÷ cos', 'px') + S.box(RX[3], 32, RW, 58, '四元数姿态误差', '× 姿态增益 → 角速度', 'px'), 0.2) +
  [0, 1, 2].map(i => S.arrow(RX[i] + RW, 61, RX[i + 1] - 2, 61, { c: 'warn' })).join('') +
  S.text(12, 140, '本章 SE(3)', 'sv-t', 'start') +
  pop(S.box(RX[0], 150, RW, 58, 'PD + 前馈 a参考', '同样的误差项', 'hl') + S.box(RX[1], 150, RW, 58, '力向量 F', '方向 + 大小一起算', 'hl') +
    S.box(RX[2], 150, RW, 58, 'z 轴对准 F', 'T = F · b₃', 'hl') + S.box(RX[3], 150, RW, 58, '旋转矩阵算误差', ERs + ' × K → 角速度 / 力矩', 'hl'), 0.5) +
  [0, 1, 2].map(i => S.arrow(RX[i] + RW, 179, RX[i + 1] - 2, 179, { c: 'acc' })).join('') +
  [0, 1, 2, 3].map(i => `<line x1="${RX[i] + RW / 2}" y1="92" x2="${RX[i] + RW / 2}" y2="148" class="sv-l-grid" stroke-dasharray="3 3"/>` + S.text(RX[i] + RW / 2 + 6, 124, ['外环结构相近', '同一个想法', '几乎一样', '误差算法不同'][i], 'sv-s', 'start')).join('') +
  pop(S.box(RX[0], 240, RW * 2 + 20, 50, '第 13 章：轨迹 p, v, a, jerk', '给出 a参考 和前馈角速度 ' + sub('ω', 'd'), 'b'), 0.8) +
  S.path([[RX[0] + RW / 2, 238], [RX[0] + RW / 2, 210]], { c: 'b' }) + S.path([[RX[2] + 10, 265], [RX[3] + RW / 2, 265], [RX[3] + RW / 2, 210]], { c: 'b' }),
  '和第 8、13 章的对应关系');

/* ---------- page 7 / formulas ---------- */
const TX_F = '\\qc{fF}{warn}{\\mathbf F_{des}} = \\qc{fA}{b}{m\\,\\mathbf a_{ref}} + \\qc{fG}{ink}{m g\\,\\mathbf e_3} + \\qc{fP}{soft}{K_p\\,\\mathbf e_p + K_v\\,\\mathbf e_v}';
const TX_Z = '\\qc{pF}{warn}{\\mathbf z_d} = \\frac{\\mathbf F_{des}}{\\lVert\\mathbf F_{des}\\rVert},\\qquad \\qc{pB}{acc}{T} = \\mathbf F_{des}\\cdot \\cacc{\\mathbf b_3},\\quad \\cacc{\\mathbf b_3} = R\\,\\mathbf e_3';
const TX_E = '\\cb{\\mathbf e_R} = \\tfrac12\\big(\\cwarn{R_d}^{\\!\\top}\\cacc{R} - \\cacc{R}^{\\top}\\cwarn{R_d}\\big)^{\\vee},\\qquad \\lVert\\cb{\\mathbf e_R}\\rVert = \\sin\\varphi';
const TX_W = '\\boldsymbol\\omega_{cmd} = \\cacc{R}^{\\top}\\cwarn{R_d}\\,\\boldsymbol\\omega_d \\;-\\; k_r K_R\\,\\cb{\\mathbf e_R}';
const TX_M = '\\mathbf M = -k_R\\,\\cb{\\mathbf e_R} - k_\\Omega\\,\\mathbf e_\\Omega + \\boldsymbol\\Omega\\times J\\boldsymbol\\Omega - J\\big(\\hat{\\boldsymbol\\Omega} R^{\\top}R_d\\boldsymbol\\Omega_d - R^{\\top}R_d\\dot{\\boldsymbol\\Omega}_d\\big)';

el.innerHTML = `
<div id="hook"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>为什么要直接算“推力向量该朝哪”，而不是先算两个倾角？</li>
<li>几何控制三步：力向量 → z 轴和推力 → 姿态误差，各算什么？</li>
<li>姿态误差 e<sub>R</sub> 这根“转轴”怎么来，增益调大会怎样？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c2">第 2 章</a> 旋转矩阵 · <a href="#c3">第 3 章</a> 推力垂直于机身 · <a href="#c8">第 8 章</a> 级联控制 · <a href="#c11">第 11 章</a> 反算（动态逆）</p>
<p><b>名字的意思：</b><span class="term">SO(3)</span> 是所有旋转矩阵（<a href="#c2">第 2 章</a>的 R）组成的集合，叫“三维旋转群”；<span class="term">SE(3)</span> 再加上位置，就是一个刚体所有可能的“位置 + 姿态”。<span class="term">几何控制</span>：姿态误差直接用两个旋转矩阵算，不先换成欧拉角，也不假设角度小，所以大角度时公式仍然成立，也没有万向锁（第 2 章）。它就是<a href="#c11">第 11 章</a>“先定加速度、再反算”在三维里的完整版。</p>
${K.more('展开：出处', `<p>出处：T. Lee, M. Leok, N. H. McClamroch，Geometric tracking control of a quadrotor UAV on SE(3)，IEEE CDC 2010。现在它是四旋翼最常用的基线控制器之一。</p>`)}

<h2>回顾：小角度公式在大动作时出错</h2>
<p class="lead1"><a href="#c11">第 11 章</a>看过：按悬停点设计的“线性版”用倾角 ≈ a/g、推力 ≈ m·g，倾斜后托不住重量。这一章换一个更激进的例子。</p>
<p>例子（全章都用它）：参考轨迹左右往返 ±2 m、周期 3 s，即 x = 2 sin(2πt/3)。在<b>掉头点</b>（最左、最右那一刻）速度为 0，水平加速度最大：${f2(A3)} m/s²。</p>
<div id="p1"></div>
${K.fig(figSmall, '加速度越大，小角度公式的倾角算得越大，托住的重量越少。')}
${K.more('展开：小角度线性化为什么还有人用', `<p>把 sinθ ≈ θ、cosθ ≈ 1 代进第 4 章的方程，得到“倾角 ≈ 想要的水平加速度 ÷ g，总推力 ≈ m·(g + 想要的竖直加速度)”，这叫小角度线性化（第 10、11 章）。悬停附近很好用：公式简单，可以用第 7、8 章的线性方法分析稳定性。动作越激进，误差越大：倾角算大了（${f2(A3)} m/s² 时算出 ${f1(D(THL))}°，准确值 ${f1(D(THE))}°），推力里只有 ${HOLD.toFixed(0)}% 在托重量。掉下去的高度要等高度误差出现后，由反馈慢慢补回来。</p>`)}

<h2>几何控制三步走</h2>
<p class="lead1">Lee、Leok、McClamroch 2010 年提出：先算想要的力（一个带方向的箭头，叫<span class="term">力向量</span>），再把机身 z 轴转过去对准它。</p>
<div id="stPipe"></div>

<h2>第一步：要一个力</h2>
<p class="lead1">跟上轨迹的加速度 + 抵消重力 + 纠偏，加成一个力向量 F。</p>
<div id="forceBox"></div>
<div class="formula" id="fxF">${tex(TX_F)}
<div class="where">粗体字母是向量（带方向的箭头）。F<sub>des</sub>：想要的力（des = desired）；a<sub>ref</sub>：参考轨迹此刻的加速度（前馈，ref = reference）；m g e<sub>3</sub>：竖直向上 m·g = ${f1(W)} N，抵消重力（e<sub>3</sub> = 竖直向上、长度 1 的箭头）；e<sub>p</sub> = 参考位置 − 当前位置，e<sub>v</sub> = 参考速度 − 当前速度；K<sub>p</sub>、K<sub>v</sub>：纠偏增益（第 7 章的 PD），示例 K<sub>p</sub> = 2.74 × 4 = ${f2(KPN)} N/m，K<sub>v</sub> = 2.74 × 3.2 = ${f2(KVN)} N·s/m。</div></div>
${K.more('符号的其他写法', `<p>很多代码（包括后面的演示）把 m 提到外面写成 m(a<sub>ref</sub> + g e<sub>3</sub> + k<sub>p</sub>e<sub>p</sub> + k<sub>v</sub>e<sub>v</sub>)，只差一个比例。</p>
<p>这里 z 轴朝上（第 2 章的 ENU / FLU）。Lee 原文用 z 朝下、误差定义成“当前 − 参考”，所以公式里的正负号和这里相反，意思一样。</p>`)}

<h2>第二步：对准，取投影</h2>
<p class="lead1">机身 z 轴该指向 F；还没转到时，推力只取 F 在现在 z 轴上的那一截。</p>
<div id="projBox"></div>
<div class="formula" id="fxZ">${tex(TX_Z)}
<div class="where">‖F‖：箭头 F 的长度；F 除以自己的长度，得到长度为 1、只表示方向的箭头 z<sub>d</sub>。b<sub>3</sub> = R e<sub>3</sub>：机身现在的 z 轴（R 的第三列）。“·”是<span class="term">点乘</span>：F · b<sub>3</sub> = ‖F‖ × cos(两者夹角)，就是 F 沿 b<sub>3</sub> 方向的那一截（投影）。</div></div>
${K.more('展开：为什么用“现在”的 z 轴，PX4 有什么不同', `<p>推力只能沿机身 z 轴（第 3 章），它就是旋转矩阵 R 的第三列 b<sub>3</sub>（第 2 章）。机身还在转的时候，用 F·b<sub>3</sub> 做推力，沿 F 的分量正好是想要的，偏出去的那部分推力就不出。差 90° 以上时投影为负，实际只能取 0（或一个最小推力）。</p>
<p>z<sub>d</sub> 只定下了两个方向（往哪边倾）。完整的目标姿态 R<sub>d</sub> 还要一个机头朝向：给定目标偏航角，取 x<sub>d</sub> 垂直于 z<sub>d</sub> 且尽量朝向机头方向，y<sub>d</sub> = z<sub>d</sub> × x<sub>d</sub>，R<sub>d</sub> = [x<sub>d</sub> y<sub>d</sub> z<sub>d</sub>]。PX4 的 ControlMath::bodyzToAttitude 就是这样拼的。</p>
<p>PX4 的位置控制算推力大小的方式略有不同：竖直需要的推力 ÷ cos(目标倾角)，也就是投影到“目标”z 轴，而不是“当前”z 轴。</p>`)}

<h2>第三步：误差是一根转轴</h2>
<p class="lead1">姿态误差直接用两个旋转矩阵算，得到一根转轴 e<sub>R</sub>：绕它转就到位。</p>
<div id="st3d"></div>
<div class="formula">${tex(TX_E)}
<div class="where">读法：R 现在的姿态，R<sub>d</sub> 目标姿态（第 2 章的旋转矩阵）；φ 是两者还差的角度。公式从两个矩阵里取出一根箭头 e<sub>R</sub>：<b>方向 = 该绕哪根轴转，长度 = sin φ</b>。不用会推导，记住这两句就够；小误差时 sin φ ≈ φ（弧度），和“角度差”一样。</div></div>
<div id="p5"></div>
${K.more('展开：公式里的 ᵀ、∨ 是什么，为什么是 sin φ，180° 怎么办', `<p>ᵀ 是转置（行列互换）；旋转矩阵的转置就是“转回去”。R<sub>d</sub><sup>T</sup>R 是“从目标姿态到当前姿态还差的那次旋转”，转角记作 φ。它减去自己的转置，只剩一个反对称矩阵；∨（vee）把反对称矩阵里的三个数取出来排成向量。对任何旋转，这样取出来的向量方向就是转轴，长度正好是 sin φ。</p>
<div class="tblwrap"><table class="tbl"><tr><th>φ</th><th>10°</th><th>41.8°</th><th>90°</th><th>135°</th><th>180°</th></tr>
<tr><td>弧度</td><td>0.175</td><td>0.730</td><td>1.571</td><td>2.356</td><td>3.142</td></tr>
<tr><td>|e<sub>R</sub>| = sin φ</td><td>0.174</td><td>0.667</td><td>1.000</td><td>0.707</td><td>0.000</td></tr></table></div>
<p>小误差时 sin φ ≈ φ，和“角度差”一样；90° 以后反而变小，180° 时为 0：完全倒扣的那一点控制器“看不见”误差（不稳定的平衡点，一点扰动就会离开）。所以 Lee 等人证明的是“几乎全局”的稳定：除了这种情况，误差都会收敛到 0。PX4 的姿态环用四元数算误差（Brescianini、Hehn、D'Andrea 2013），并且先对准 z 轴、再管偏航（MC_YAW_WEIGHT），180° 附近的行为也不同。</p>
<p>三维图里的箭头画的是“推力方向”（向上）。PX4 和三维模型用 FRD 机体系（z 朝下，第 2 章），推力沿 −z；公式里用 z 朝上的约定，两者只差一个符号。</p>`)}

<h2>误差乘增益变指令</h2>
<p class="lead1">e<sub>R</sub> 乘增益 K<sub>R</sub>，变成角速度指令。增益越大越快，太大就过冲（第 9 章）。</p>
<div class="formula">${tex(TX_W)}
<div class="where">第二项是纠偏：误差 × 增益，负号表示往减小误差的方向转。K<sub>R</sub> 是基础增益：按“阻尼比 0.9”算出，PX4 角速度环约 50 ms 时为 ${f2(KR0)} /s（算法见展开）；k<sub>r</sub> 是在它上面乘的比例（默认 1）。第一项是前馈：参考轨迹本身要求的角速度 ω<sub>d</sub>（第 13 章讲怎么从轨迹算出），R<sup>T</sup>R<sub>d</sub> 把它换到机身现在的坐标里。</div></div>
<p>为什么不能无限加大：PX4 的角速度环要约 50 ms 才跟上指令（像第 9 章的延迟）。下面的读数里，<span class="term">自然频率</span>表示响应有多快（越大越快），阻尼比和过冲是第 9 章讲过的。<b>试一试</b>：把 kr 从 1 拖到 4，阻尼比从 0.90 降到约 0.45，过冲涨到约 20%。</p>
<div id="krBox"></div>
${K.more('展开：原论文直接算力矩；K<sub>R</sub> 怎么定', `<div class="formula">${tex(TX_M)}</div>
<p>Lee 原文第三步输出的是三个<b>力矩</b>（上式）：e<sub>Ω</sub> 是角速度误差，k<sub>R</sub>、k<sub>Ω</sub> 单位是 N·m，后两项抵消陀螺效应（第 4 章）并加上前馈。在 CTBR 接口（第 6 章：总推力 + 三个角速度）下，角速度环在 PX4 里，外部控制器只输出上面那行的角速度指令。两种写法在小误差时是同一件事：示例飞机的侧视模型相当于 k<sub>R</sub> = 0.03 × 37.5 × 12 = ${f1(KRT)} N·m、k<sub>Ω</sub> = 0.03 × 37.5 = ${(KWT).toFixed(3)} N·m·s。</p>
<p>K<sub>R</sub> 怎么定：把 PX4 的角速度环近似成时间常数 τ 的一阶延迟（第 4 章），姿态误差就满足 τ·ë + ė + K<sub>R</sub>e = 0，自然频率 √(K<sub>R</sub>/τ)，阻尼比 1/(2√(K<sub>R</sub>τ))。要阻尼比 0.9，就取 K<sub>R</sub> = 1/(4 × 0.9² × τ)；τ = 50 ms 时为 ${f2(KR0)} /s。kr 是在它上面乘的比例：kr = 2 时阻尼比降到 0.64、过冲约 7%；kr = 4 时 0.45、过冲约 20%。PX4 自己的姿态环增益是 MC_ROLL_P = MC_PITCH_P = 4.0、MC_YAW_P = 2.8（单位都是“每弧度误差给多少 rad/s”）。</p>`)}

<h2>用数字走一遍</h2>
<div id="walk9"></div>

<h2>动手：同一条轨迹</h2>
<div id="p8"></div>
<div id="d9"></div>
${K.more('展开：离线跑 6 秒的结果', K.fig(tr(S.svg(810, 240,
  S.plot(0, 0, 395, 240, { title: '高度（m）', x: [0, 6], y: [1, 2.3], xu: 's', yt: [1.2, 1.6, 2], hl: [{ v: 2, label: '目标 2 m' }],
    series: [{ pts: R3.map(p => [p[0], p[2]]), c: 'warn', label: '小角度' }, { pts: R3.map(p => [p[0], p[1]]), c: 'acc', label: '几何' }] }) +
  S.plot(415, 0, 395, 240, { title: '水平误差（cm）', x: [0, 6], y: [0, 50], xu: 's', yt: [0, 20, 40],
    series: [{ pts: R3.map(p => [p[0], p[4]]), c: 'warn', label: '小角度' }, { pts: R3.map(p => [p[0], p[3]]), c: 'acc', label: '几何' }] }), '离线结果')),
  '±2 m、周期 3 s，同一个模型离线跑。小角度版最低到 <b>' + f2(zl3) + ' m</b>，几何控制最低 <b>' + f2(zg3) + ' m</b>；第二圈水平最大误差 ' + el3.toFixed(0) + ' cm 对 ' + eg3.toFixed(0) + ' cm。'))}

<h2>和前后章的关系</h2>
<p class="lead1">SE(3) 就是第 8 章的位置环 + 姿态环，加上第 11 章的反算，换成用向量和旋转矩阵算。</p>
${K.fig(figRel, '第 13 章的轨迹给出 a参考 和前馈角速度（要用到 jerk）。')}
<div id="tlRel"></div>

<h2>在真实系统里</h2>
<p class="lead1">PX4 的位置环其实也先算推力向量，再换成姿态目标。</p>
${img('px4_mc_control_arch.jpg', 'PX4 多旋翼控制结构', 'PX4 的级联：位置 → 速度 → 加速度/推力向量 → 姿态 → 角速度。图：PX4 User Guide，CC BY 4.0', 720)}
${K.more('展开：PX4 里对应的代码和参数', `<ul>
<li><b>推力方向</b>：<span class="mono">mc_pos_control/PositionControl/PositionControl.cpp</span> 的 <span class="mono">_accelerationControl()</span> 用 body_z = normalize(−acc_sp + g)：和本章第 ② 步同一个想法（NED 里写法带负号）。然后用 <span class="mono">ControlMath::bodyzToAttitude</span> 加上偏航，拼成目标姿态。</li>
<li><b>推力大小</b>：竖直需要的推力 ÷ cos(目标倾角)，按悬停推力 MPC_THR_HOVER 换算成 0–1 的比例。</li>
<li><b>倾角上限</b>：MPC_TILTMAX_AIR，默认 45°（${f1(D(THE))}° 在限内；小角度公式的 ${f1(D(THL))}° 会被截掉）。</li>
<li><b>姿态误差</b>：<span class="mono">mc_att_control/AttitudeControl</span> 用四元数误差（Brescianini、Hehn、D'Andrea 2013），先对准 z 轴再管偏航（MC_YAW_WEIGHT，默认 0.4）；增益 MC_ROLL_P、MC_PITCH_P 默认 4.0，MC_YAW_P 默认 2.8；角速度上限 MC_ROLLRATE_MAX / MC_PITCHRATE_MAX 220°/s、MC_YAWRATE_MAX 200°/s。</li>
<li>以上按 PX4 v1.18 源码核对。用 CTBR（第 6 章）时，PX4 的位置环和姿态环都不跑，由外部的几何控制器替它们算。</li>
</ul>`)}
${K.ours('', '')}

<h2>记住三件事 + 小测验</h2>
<div id="tlKey"></div>
<div id="q9"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>T. Lee, M. Leok, N. H. McClamroch, 2010. Geometric tracking control of a quadrotor UAV on SE(3). <i>49th IEEE Conference on Decision and Control (CDC)</i>；长版 arXiv:1003.2005。—— 本章的控制器、e<sub>R</sub> 和稳定性证明。</li>
<li>D. Mellinger, V. Kumar, 2011. Minimum snap trajectory generation and control for quadrotors. <i>IEEE ICRA</i>。—— 同样的“力向量 → 姿态”结构，加上微分平坦的轨迹（第 13 章）。</li>
<li>D. Brescianini, M. Hehn, R. D'Andrea, 2013. Nonlinear Quadrocopter Attitude Control. Technical report, ETH Zürich。—— PX4 姿态环用的四元数误差和“先对准 z 轴”。</li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3)。—— 包含几何控制的入门综述。</li>
<li>PX4 源码：<span class="mono">src/modules/mc_pos_control/PositionControl/</span>（PositionControl.cpp、ControlMath.cpp）和 <span class="mono">src/modules/mc_att_control/AttitudeControl/</span>。</li>
</ul>
<p class="credits"><b>素材来源：</b>三维模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）${K.ours('', '')}。多旋翼控制结构图：PX4 User Guide，CC BY 4.0，未修改。图标：Tabler Icons（MIT）。公式排版：KaTeX（MIT）。</p>`;
if (K.texAll) K.texAll(el);
glow(el);

/* ---------- page 0: hook — X500 tilted to the exact 41.8 deg, F and its two parts as 3-D arrows ---------- */
const hk = K.hook(el.querySelector('#hook'), { title: '第 12 章 · 几何控制 SE(3)', lead: '大角度时不估角度，直接算推力该朝哪。',
  stats: [{ v: 41.8, unit: '°', label: '准确倾角', dec: 1 }, { v: 51.2, unit: '°', label: '小角度公式算出', dec: 1 }, { v: 63, unit: '%', label: '它只托住的重量' }],
  visual: K.ours('', 'x500'), model3d: { spin: 7, bob: false } });
if (hk.viewer) {
  const v = hk.viewer, s = 0.0075;
  v.set({ pitch: -D(THE) });
  v.arrow('F', { dir: [0, 0, -1], frame: 'body', origin: [0, 0, -0.06], length: FN * s, color: 'warn', label: 'F' });
  v.arrow('ma', { dir: [1, 0, 0], frame: 'world', origin: [0, 0, -0.06 - FZ * s], length: FX * s, color: 'b' });
  v.arrow('mg', { dir: [0, 0, -1], frame: 'world', origin: [0, 0, -0.06], length: FZ * s, color: 'b' });
}

/* ---------- page 1: predict ---------- */
K.predict(el.querySelector('#p1'), { q: '掉头点要 ' + f2(A3) + ' m/s² 的水平加速度。小角度公式给出倾角 ' + f1(D(THL)) + '°、推力 m·g。飞机会怎样？',
  options: ['高度不变，正好跟上', '往下掉，水平也跟不上', '往上升', '原地不动'], answer: 1,
  hint: '推力 m·g 倾斜 51° 以后，竖直方向那一截还等于 m·g 吗？',
  reveal: box => { box.innerHTML = K.fig(figLinGeo, '小角度：竖直只剩 ' + f1(VL) + ' N（63%），往下掉；几何：推力 ' + f1(FN) + ' N 沿 F，竖直正好托住。'); } });

/* ---------- page 2: the pipeline stage ---------- */
K.stage(el.querySelector('#stPipe'), { title: '从轨迹到 PX4', svg: figPipe, steps: [
  { t: '<b>① 力向量</b>：参考加速度 + 抵消重力 + 纠偏，得到 F。', on: ['.nin', '.ain', '.n1'], dot: '.ain line' },
  { t: '<b>②a 方向</b>：机身 z 轴该对准 F 的方向，记作 z<sub>d</sub>（d = desired，想要的）。', on: ['.n1', '.a12', '.n2'], dot: '.a12 line' },
  { t: '<b>②b 大小</b>：推力 T = F 在机身<b>现在</b>的 z 轴 b<sub>3</sub> 上的投影（b<sub>3</sub> 是 R 的第三列，第 2 章）。', on: ['.n2', '.a23', '.n3', '.aT', '.npx'], dot: ['.a23 line', '.aT polyline'] },
  { t: '<b>③ 姿态误差</b>：用现在的姿态 R 和目标姿态 R<sub>d</sub> 算出误差 e<sub>R</sub>，乘增益变成角速度，交给 PX4（第 6 章的 CTBR）。', on: ['.n3', '.a34', '.n4', '.aW', '.npx'], dot: ['.a34 line', '.aW polyline'] },
] });

/* ---------- page 3: force vector with a slider ---------- */
{
  const box = el.querySelector('#forceBox');
  const fig = K.h(K.fig(figForce, '此刻在掉头点（a参考 = ' + f2(A3) + ' m/s²）。竖直箭头 = 抵消重力，蓝 = 跟上轨迹要的力，灰 = 纠偏，橙 = 三者加起来的 F。拖动滑杆：飞机落后参考越多，纠偏项越大，F 越往前倾。')); box.appendChild(fig);
  const sv = fig.querySelector('svg');
  K.slider(K.box(box, 'controls'), { id: 'c12-ep', label: '位置误差 e<sub>p</sub>（飞机落后参考多少）', min: -0.5, max: 0.5, step: 0.05, value: 0.3, fmt: v => v.toFixed(2) + ' m',
    on: v => { const b = forceBody(v); fill(sv, '.fG', b.fG); fill(sv, '.fA', b.fA); fill(sv, '.fP', b.fP); fill(sv, '.fF', b.fF); fill(sv, '.fInfo', b.info); } });
  if (K.link) K.link(el.querySelector('#fxF'), { fF: '.fF', fA: '.fA', fG: '.fG', fP: '.fP' });
}

/* ---------- page 4: projection with a slider ---------- */
{
  const box = el.querySelector('#projBox');
  const fig = K.h(K.fig(figProj, '橙色 = 想要的力 F；青色粗箭头 = 实际推力 T，只能沿机身现在的 z 轴 b₃。拖动滑杆改机身现在的倾角：对准 41.8° 时 T 最大，等于 |F|。')); box.appendChild(fig);
  const sv = fig.querySelector('svg');
  K.slider(K.box(box, 'controls'), { id: 'c12-th', label: '机身现在的倾角', min: 0, max: 100, step: 1, value: 35, fmt: v => v + '°',
    on: v => { const b = projBody(v); fill(sv, '.pQ', b.pQ); fill(sv, '.pB', b.pB); fill(sv, '.pF', b.pF); fill(sv, '.pI', b.pI); } });
  if (K.link) K.link(el.querySelector('#fxZ'), { pF: '.pF', pB: '.pB' });
}

/* ---------- page 5: the attitude error in 3-D (rotation matrices in NED / FRD, as the viewer) ---------- */
const mul = (A, B) => A.map(r => [0, 1, 2].map(j => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
const tp = A => [0, 1, 2].map(i => [0, 1, 2].map(j => A[j][i]));
const mv = (A, v) => A.map(r => r[0] * v[0] + r[1] * v[1] + r[2] * v[2]);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const nrm = v => Math.hypot(v[0], v[1], v[2]);
const I3 = () => [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
/* desired attitude from the wanted "up" (thrust) direction in NED, yaw 0 (PX4 ControlMath::bodyzToAttitude) */
function RdOf(up) { const z = up.map(v => -v); let x = cross([0, 1, 0], z); const n = nrm(x); x = n < 1e-9 ? [1, 0, 0] : x.map(v => v / n); if (z[2] < 0) x = x.map(v => -v); const y = cross(z, x); return [0, 1, 2].map(i => [x[i], y[i], z[i]]); }
const eRof = (R, Rd) => { const E = mul(tp(Rd), R); return [0.5 * (E[2][1] - E[1][2]), 0.5 * (E[0][2] - E[2][0]), 0.5 * (E[1][0] - E[0][1])]; };
const angOf = (R, Rd) => { const E = mul(tp(Rd), R); return D(Math.acos(K.clamp((E[0][0] + E[1][1] + E[2][2] - 1) / 2, -1, 1))); };
const expW = (w, h) => { const a = nrm(w) * h; if (a < 1e-12) return I3(); const k = w.map(v => v / nrm(w)), s = Math.sin(a), c = 1 - Math.cos(a);
  const Kx = [[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]], K2 = mul(Kx, Kx); return [0, 1, 2].map(i => [0, 1, 2].map(j => (i === j ? 1 : 0) + s * Kx[i][j] + c * K2[i][j])); };
const eulOf = R => ({ roll: D(Math.atan2(R[2][1], R[2][2])), pitch: D(Math.asin(K.clamp(-R[2][0], -1, 1))), yaw: D(Math.atan2(R[1][0], R[0][0])) });
const UP41 = [Math.sin(THE), 0, -Math.cos(THE)], UP180 = [0, 0, 1];
let v3 = null;
let s3 = { k: 0, R: I3(), up: UP41, t: 0, lastErr: -1 };
const st3 = K.stage(el.querySelector('#st3d'), { title: '姿态误差：一根转轴', svg: '', steps: [
  { t: '<b>现在的 z 轴</b>（蓝绿）：机身水平，推力朝上。' },
  { t: '<b>目标 z<sub>d</sub></b>（橙）：第二步算出的 F 方向，前倾 41.8°。' },
  { t: '<b>误差转轴 e<sub>R</sub></b>（蓝）：绕它转就能从蓝绿转到橙；长度 sin φ。' },
  { t: '<b>转过去</b>：角速度 ω = −K<sub>R</sub>e<sub>R</sub>（K<sub>R</sub> 是增益，下一页讲），越接近转得越慢。' },
  { t: '<b>倒扣 180°</b>：目标朝下。e<sub>R</sub> = 0，控制器“看不见”这个误差。' },
], onStep: k => { s3 = { k, R: I3(), up: k === 4 ? UP180 : UP41, t: 0, lastErr: -1 }; draw3(true); } });
const fig3 = st3.el.querySelector('.stage-fig');
v3 = K.drone3d(fig3, { model: 'x500', axes: false, world: false, arrows: false, ratio: '16 / 11', view: { az: -1.95, el: 0.3, dist: 1.85 }, hint: '拖动旋转视角',
  hud: () => { const Rd = RdOf(s3.up), e = eRof(s3.R, Rd); return `<span>夹角 φ = ${angOf(s3.R, Rd).toFixed(1)}°</span><span>|e<sub>R</sub>| = sin φ = ${nrm(e).toFixed(3)}</span>`; } });
function draw3(force) {
  if (!v3) return;
  const Rd = RdOf(s3.up), e = eRof(s3.R, Rd), n = nrm(e);
  v3.set(eulOf(s3.R));
  if (force) {
    v3.arrow('cur', { dir: [0, 0, -1], frame: 'body', origin: [0, 0, -0.06], length: 0.34, color: 'acc', label: 'b₃ 现在' });
    v3.arrow('des', s3.k >= 1 ? { dir: s3.up, frame: 'world', origin: [0, 0, -0.06], length: 0.34, color: 'warn', label: '目标方向' } : null);
  }
  if (s3.k >= 2 && (force || Math.abs(n - s3.lastErr) > 0.04)) {
    s3.lastErr = n;
    const ax = mv(s3.R, e.map(x => -x));
    v3.arrow('err', n > 0.02 ? { dir: ax, frame: 'world', origin: [0, 0, -0.06], length: 0.12 + 0.4 * n, color: 'b', label: '误差转轴' } : null);
  } else if (s3.k < 2) v3.arrow('err', null);
}
draw3(true);
K.loop(dt => {
  if (!v3 || !fig3.offsetParent || s3.k < 3) return;
  s3.t += dt;
  if (s3.t > 4) { s3.R = I3(); s3.t = 0; draw3(true); return; }
  if (s3.t < 0.6) return;   /* hold the start pose for a moment */
  const Rd = RdOf(s3.up), e = eRof(s3.R, Rd);
  K.sub(dt, 0.005, h => { s3.R = mul(s3.R, expW(e.map(x => -3 * x), h)); });
  draw3(false);
});
K.predict(el.querySelector('#p5'), { q: '目标和现在差 180°（目标是完全倒扣）。这时 e<sub>R</sub> 的长度是多少？', options: ['最大，因为差得最多', '0', '3.14（π 弧度）', '1'], answer: 1,
  hint: 'e<sub>R</sub> 的长度是 sin φ。sin 180° 等于多少？',
  reveal: '<p>sin 180° = 0：转轴“消失”了，控制器看不出该往哪边转。上面的三维图已经切到第 5 张卡片。“最大”是直觉陷阱：e<sub>R</sub> 的长度是 sin φ，90° 时最大（= 1），之后反而变小；3.14 是 180° 的弧度数，不是 e<sub>R</sub> 的长度。</p>', onReveal: () => st3.go(4) });

/* ---------- page 6: gain scale kr ---------- */
{
  const box = el.querySelector('#krBox');
  const fig = K.h(`<figure class="svgfig narrow">${figKr(1)}<figcaption>角速度环有 50 ms 的延迟（一阶近似）：kr 大了，转过头再回来。</figcaption></figure>`); box.appendChild(fig);
  glow(fig);
  const tl = K.telemetry(box, [{ key: 'KR', label: 'K<sub>R</sub>', unit: '/s', fmt: v => v.toFixed(2) }, { key: 'wn', label: '自然频率', unit: 'rad/s', fmt: v => v.toFixed(1) },
    { key: 'z', label: '阻尼比', fmt: v => v.toFixed(2), warn: v => v < 0.6 ? 'warn' : 'ok' }, { key: 'os', label: '过冲', unit: '%', fmt: v => v.toFixed(1), warn: v => v > 10 ? 'bad' : v > 2 ? 'warn' : 'ok' }]);
  const set = kr => { fig.querySelector('svg').outerHTML = figKr(kr); glow(fig); tl.set(krInfo(kr)); };
  K.slider(K.box(box, 'controls'), { id: 'c12-kr', label: '姿态增益比例 kr（K<sub>R</sub> = kr × ' + f2(KR0) + ' /s）', min: 0.25, max: 4, step: 0.05, value: 1, fmt: v => v.toFixed(2), on: set });
  tl.set(krInfo(1));
}

/* ---------- page 7: walkthrough ---------- */
K.steps(el.querySelector('#walk9'), { title: '±2 m 往返、周期 3 s，在掉头点那一刻', steps });

/* ---------- page 8: demo — the same trajectory, small-angle vs geometric ---------- */
const d = K.demo(el.querySelector('#d9'), '动手', '同一条轨迹，两种外环',
  '蓝绿用几何控制，橙色用小角度公式。把往返周期调短，看谁先掉高度。');
const cA = K.canvas(d, 0.26, 170);
const tl = K.telemetry(d, [
  { key: 'zg', label: '几何 高度', unit: 'm', fmt: v => v.toFixed(2) }, { key: 'zl', label: '小角度 高度', unit: 'm', fmt: v => v.toFixed(2), warn: v => v < 1.8 ? 'bad' : v < 1.95 ? 'warn' : '' },
  { key: 'tg', label: '几何 倾角', unit: '°', fmt: v => v.toFixed(0) }, { key: 'tl', label: '小角度 倾角', unit: '°', fmt: v => v.toFixed(0) },
  { key: 'need', label: '需要的最大推力', unit: '%', fmt: v => v.toFixed(0), bar: [0, 120], warn: v => v > 100 ? 'bad' : v > 85 ? 'warn' : 'ok' }]);
const cB = K.canvas(d, 0.22, 140); if (K.glow) K.glow(cB);
const ctl = K.box(d, 'controls');
const qg = new K.Quad({ x: 0, z: 2 }), ql = new K.Quad({ x: 0, z: 2 });
let t9 = 0; const hb = K.buf(10);
const sPer = K.slider(ctl, { id: 'c12-p', label: '往返周期（越短越激进）', min: 2.6, max: 10, step: 0.1, value: 6, fmt: v => v.toFixed(1) + ' s', on: reset9 });
const sAmp = K.slider(ctl, { id: 'c12-a', label: '往返幅度', min: 0.5, max: 2.5, step: 0.1, value: 2, fmt: v => '±' + v.toFixed(1) + ' m', on: reset9 });
const br = K.box(ctl, 'btnrow');
K.btn(br, '重来', reset9, 'primary');
K.btn(br, '激进：3 s', () => sPer.set(3));
K.btn(br, '温和：6 s', () => sPer.set(6));
K.box(d, 'try', '<b>试一试</b>周期 3 s 时看橙色每次掉头掉多少；再试 2.6 s：需要的推力超过 100%，谁都跟不上。');
function reset9() { qg.reset(0, 2); ql.reset(0, 2); t9 = 0; hb.clear(); const w = 2 * Math.PI / sPer.v; qg.vx = ql.vx = sAmp.v * w; }
reset9();
K.loop(dt => {
  if (!d.offsetParent) return;
  const w = 2 * Math.PI / sPer.v, A = sAmp.v;
  K.sub(Math.min(dt, 0.05), 0.002, h => {
    t9 += h;
    const xr = A * Math.sin(w * t9), vr = A * w * Math.cos(w * t9), ar = -A * w * w * Math.sin(w * t9);
    let c = geoCmd(qg, xr, vr, ar, 2); qg.step(h, c[0], c[1]); c = linCmd(ql, xr, vr, ar, 2); ql.step(h, c[0], c[1]);
    [qg, ql].forEach(q => { if (Math.abs(q.th) > 2 || q.z <= 0) { q.reset(xr, 2); q.vx = vr; } });
  });
  const xr = A * Math.sin(w * t9);
  hb.push(t9, qg.z, ql.z, Math.abs(xr - qg.x) * 100, Math.abs(xr - ql.x) * 100);
  const c = K.col(), a = cA.fit(), v = K.view(a.w, a.h, -3.2, 3.2, 0.6, 3.0, 8), ctx = a.ctx;
  K.grid(ctx, v, c, 1);
  ctx.strokeStyle = c.soft; ctx.setLineDash([5, 5]); ctx.lineWidth = 1.2; ctx.beginPath(); ctx.moveTo(v.X(-A), v.Y(2)); ctx.lineTo(v.X(A), v.Y(2)); ctx.stroke(); ctx.setLineDash([]);
  ctx.fillStyle = c.soft; ctx.beginPath(); ctx.arc(v.X(xr), v.Y(2), 5, 0, 7); ctx.fill();
  K.drawQuad(ctx, v.X(ql.x), v.Y(ql.z), ql.th, v.s * 1.3, { color: c.warn });
  K.drawQuad(ctx, v.X(qg.x), v.Y(qg.z), qg.th, v.s * 1.3, { color: c.acc });
  K.text(ctx, '灰点：参考位置（高度 2 m）   蓝绿：几何   橙：小角度', 10, 18, c.soft);
  const b = cB.fit(), Wn = K.win(t9, 10);
  K.plot(b.ctx, 0, 0, b.w / 2, b.h, { title: '高度', unit: 'm', x: Wn, y: [1, 2.4], hl: [{ v: 2, color: c.soft, label: '目标' }], series: [{ buf: hb, i: 2, color: c.warn, label: '小角度' }, { buf: hb, i: 1, color: c.acc, label: '几何' }], xfmt: x => x.toFixed(0) + 's' });
  K.plot(b.ctx, b.w / 2, 0, b.w / 2, b.h, { title: '水平误差', unit: 'cm', x: Wn, y: [0, 60], series: [{ buf: hb, i: 4, color: c.warn, label: '小角度' }, { buf: hb, i: 3, color: c.acc, label: '几何' }], xfmt: x => x.toFixed(0) + 's' });
  const amax = A * w * w;
  tl.set({ zg: qg.z, zl: ql.z, tg: D(qg.th), tl: D(ql.th), need: Math.hypot(G, amax) / G * 100 / 1.95 });
});
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只看侧面（二维），示例飞机（2.74 kg，推重比 1.95，电机一阶延迟 30 ms）；两个外环用同样的增益（每 kg 4 /s²、3.2 /s）和同一个姿态内环（误差 × 12 → 角速度，限 7 rad/s），区别只在：小角度版用“倾角 = a/g、推力 = m(g + a<sub>z</sub>)”、误差用角度差；几何版用力向量、投影推力、误差用 sin（二维的 e<sub>R</sub>）。都直接读真实状态，没有噪声和延迟；不计空气阻力；没有积分项。结果只说明“小角度近似在大倾角时出偏差”，不代表两类控制器在真实飞机上的整体优劣（PX4 自己的外环也不是小角度版）。');
K.predict(el.querySelector('#p8'), { q: '周期调到 3 s（掉头点要 8.77 m/s²）。小角度版的高度最低会到多少？（目标 2 m）', options: ['几乎不掉，约 1.97 m', '约 1.8 m', '约 1.2 m', '摔到地上'], answer: 2,
  hint: '每次掉头它只托住约 63% 的重量，要等高度误差积累起来才补。',
  reveal: '<p>离线算出最低约 ' + f2(zl3) + ' m（掉了 ' + ((2 - zl3) * 100).toFixed(0) + ' cm）；几何控制最低 ' + f2(zg3) + ' m。下面已经切到 3 s，看橙色怎么掉。</p>', onReveal: () => sPer.set(3) });

/* ---------- page 9: relation tiles ---------- */
K.tiles(el.querySelector('#tlRel'), [
  { title: '第 11 章 反算', text: '先定加速度再算推力；本章是它的三维完整版。', href: '#c11', go: '回顾第 11 章' },
  { title: '第 8 章 级联', text: '位置环、姿态环本来就是这两步；本章换成向量和旋转矩阵。', href: '#c8', go: '回顾第 8 章' },
  { title: '第 13 章 轨迹', text: 'a参考、jerk → 前馈角速度，几何控制才跟得紧。', href: '#c13', go: '看第 13 章' },
  { title: '第 14 章 抗干扰', text: '几何控制仍靠模型：质量、推力不准，要积分或估计器补。', href: '#c14', go: '看第 14 章' },
]);

/* ---------- page 11: key points + quiz ---------- */
K.tiles(el.querySelector('#tlKey'), [
  { icon: 'target', title: '先要力，再要姿态', text: 'F = m(a参考 + g) + 纠偏；机身 z 轴对准 F，推力取 F·b₃。' },
  { icon: 'rotate-360', title: '误差是一根转轴', text: 'e<sub>R</sub> 直接由 R、R<sub>d</sub> 算，长度 sin φ；不经欧拉角，没有万向锁。' },
  { icon: 'gauge', stat: { v: 41.8, unit: '°' }, title: '大角度也算得准', text: '小角度公式算成 51.2°，还只托住 63% 的重量。' },
  { title: '旋转矩阵 R', text: 'R 的第三列就是推力方向 b₃。', href: '#c2', go: '回顾第 2 章' },
]);
K.quiz(el.querySelector('#q9'), 'c12', [
  { q: '几何控制第一步算的是什么？', o: ['想要的倾角', '想要的力向量 F（含抵消重力的部分）', '四个桨的转速', '欧拉角'], a: 1,
    e: 'F = m(a参考 + g e₃) + K<sub>p</sub>e<sub>p</sub> + K<sub>v</sub>e<sub>v</sub>。然后让机身 z 轴对准 F，推力取 F 在当前 z 轴上的投影。' },
  { q: '小角度线性化的控制器在激进机动时为什么会掉高度？', o: ['电机过热', '它以为推力 m·g 就能托住重量，其实倾斜后竖直分量只有 T·cosθ', '传感器延迟', '积分饱和'], a: 1,
    e: 'cosθ ≈ 1 这个近似的代价：倾 51.2° 时 cos ≈ 0.63，只托住 63% 的重量。', h: '倾斜以后，推力竖直方向那一截还等于 T 吗？' },
  { q: '想要的 F 是 36.06 N、前倾 41.8°，机身此刻只倾了 35°。几何控制给的推力是？', o: ['36.06 N', '约 35.8 N（F 在当前 z 轴上的投影）', '26.88 N（m·g）', '0'], a: 1,
    e: 'T = F·b₃ = 36.06 × cos6.8° ≈ 35.81 N。没对准的那部分不推，免得把飞机往错的方向推。' },
  { q: '当前姿态和目标差 90°（绕同一根轴），|e<sub>R</sub>| 是多少？', o: ['0', '1', '1.57', '3.14'], a: 1,
    e: '|e<sub>R</sub>| = sin φ = sin 90° = 1。小误差时它约等于弧度（sin φ ≈ φ），90° 以后反而变小，180° 时为 0。', h: '|e<sub>R</sub>| = sin φ。' },
  { q: '把姿态增益比例 kr 从 1 调到 4，姿态响应会怎样？', o: ['更快，但过冲明显变大（角速度环有延迟）', '更慢', '完全没影响', '稳态误差变大'], a: 0,
    e: '角速度环像一个约 50 ms 的延迟。K<sub>R</sub> 变 4 倍，自然频率翻倍，阻尼比从 0.9 降到 0.45，过冲约 20%。增益大不会更慢；也不是稳态误差的问题。' },
  { q: 'PX4 的位置环和几何控制是什么关系？', o: ['完全无关', '都先算一个推力向量，让机身 z 轴对准它，思路相同', 'PX4 用的是 MPC', 'PX4 不控制姿态'], a: 1,
    e: 'PX4 的位置环也先算“想要的加速度 + 抵消重力”这个方向，让机身 z 轴对准它，再拼成目标姿态（“在真实系统里”一页）。区别在增益结构（P + PID 级联）和姿态误差的算法（四元数）。PX4 默认不用 MPC，也当然控制姿态。' },
]);
} });

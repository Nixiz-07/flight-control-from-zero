K.add({ id: 'c7', num: 7, title: '反馈控制与 PID', sub: '看误差、算动作：比例、积分、微分各管什么', render(el) {
const S = K.S;
/* numbers of this chapter: the course's demo aircraft (m = 2.74 kg, Tmax = 1.95 x weight = 52.41 N, motor lag 30 ms),
   altitude only; every number below is recomputed in tests_basics/c7/numbers.js with this same model */
const M = 2.74, W = M * K.g, TMAX = 1.95 * W, LOAD = 0.5, H = 0.002, IMAX = 3;
const f2 = v => v.toFixed(2);

/* figure helpers (same conventions as Part 1): page-enter hooks (.draw / .pop), named groups for K.stage / K.link */
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const pop = (svg, d) => `<g class="pop" style="--d:${d}s">${svg}</g>`;
const ln = (x1, y1, x2, y2, c, o) => { o = o || {};
  return `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" pathLength="1" class="sv-l-${c}${o.draw === false ? '' : ' draw'}${o.cls ? ' ' + o.cls : ''}" style="--d:${o.d || 0.3}s${o.w ? ';stroke-width:' + o.w : ''}"${o.dash ? ' stroke-dasharray="5 4"' : ''} marker-end="url(#AH-${c})"/>`; };
const pl = (pts, c, o) => { o = o || {};
  return `<polyline points="${pts.map(p => p.join(',')).join(' ')}" pathLength="1" class="sv-l-${c} draw${o.cls ? ' ' + o.cls : ''}" style="fill:none;--d:${o.d || 0.3}s"${o.dash ? ' stroke-dasharray="5 4"' : ''} marker-end="url(#AH-${c})"/>`; };
const OK = 'style="stroke:var(--ok)"', OKF = 'style="fill:var(--ok)"';

/* ---------- the model: one 2 ms step of the altitude-only loop (o: load, ff, aw = integral limit, hold = tied to the ground) ---------- */
function pidStep(st, h, kp, kd, ki, zr, o) {
  const mt = M + (o.load ? LOAD : 0), e = zr - st.z;
  if (ki > 0) { st.I += e * h; if (o.aw !== false) st.I = K.clamp(st.I, -IMAX / ki, IMAX / ki); } else st.I = 0;
  const u = (o.ff === false ? 0 : W) + M * (kp * e + ki * st.I - kd * st.vz);
  st.T += (K.clamp(u, 0, TMAX) - st.T) * Math.min(1, h / 0.03);
  st.vz += (st.T / mt - K.g) * h; st.z += st.vz * h;
  if (st.z < 0) { st.z = 0; if (st.vz < 0) st.vz = 0; }
  if (o.hold) { st.z = 0; st.vz = 0; }
  return u;
}
/* offline run, returns [t, z] every 20 ms; o.loadAt: payload attached after this time; o.hold: tied to the ground until this time */
function sim(kp, kd, ki, z0, zr, dur, o) {
  o = o || {}; const st = { z: z0, vz: 0, T: W, I: 0 }, out = [[0, z0]];
  for (let n = 1; n <= Math.round(dur / H); n++) {
    const t = n * H;
    pidStep(st, H, kp, kd, ki, zr, { load: t > (o.loadAt == null ? 1e9 : o.loadAt), aw: o.aw, ff: o.ff, hold: t <= (o.hold || 0) });
    if (n % 10 === 0) out.push([t, st.z]);
  }
  return out;
}
const peak = s => s.reduce((a, p) => p[1] > a[1] ? p : a, s[0]);
const settle = (s, zr, tol, from) => { let last = from || 0; s.forEach(p => { if (p[0] >= (from || 0) && Math.abs(p[1] - zr) > tol) last = p[0]; }); return last - (from || 0); };

/* glowing response plot (600 x 250): series [{pts, c, dash, label}], annotations drawn by the caller in plot coordinates */
function respSvg(o) {
  const X0 = 44, X1 = 592, Y0 = 26, Y1 = 224;
  const X = t => X0 + (t - o.x[0]) / (o.x[1] - o.x[0]) * (X1 - X0), Y = v => Y1 - (K.clamp(v, o.y[0], o.y[1]) - o.y[0]) / (o.y[1] - o.y[0]) * (Y1 - Y0);
  let b = S.plot(0, 0, 600, 250, { title: o.title + '（纵轴：高度 m）', x: o.x, y: o.y, xu: 's', xt: o.xt, yt: o.yt, series: o.series, hl: [{ v: o.zr, c: 'warn', label: '目标' }] });
  b = b.replace(/<polyline points="([^"]*)" class="sv-l-(acc|b|bad)"\/>/g, '<polyline points="$1" pathLength="1" class="sv-l-$2 trace draw" style="--d:.2s"/>');
  b = b.replace(/<polyline points="([^"]*)" class="sv-l-ok"\/>/g, '<polyline points="$1" pathLength="1" class="sv-l-acc trace draw" style="stroke:var(--ok);--d:.2s"/>')
    .replace(/class="sv-l-ok"/g, 'class="sv-l-acc" style="stroke:var(--ok)"');
  return S.svg(600, 250, b + (o.ann ? o.ann(X, Y) : ''), o.label || o.title);
}
const glow = root => { const s = root.querySelector('svg'); if (s && K.glow) K.glow(s); };

/* ---------- page 1: the feedback loop (K.stage, signal dot) ---------- */
const figLoop = S.svg(580, 262,
  g('n-sp', S.box(6, 38, 112, 54, '目标', '1.5 m', 'px')) + g('a-sp', ln(118, 65, 156, 65, 'warn', { d: 0.2 })) +
  g('n-sum', `<circle cx="174" cy="65" r="17" class="sv-box"/>` + S.text(150, 56, '+', 'sv-t') + S.text(188, 100, '−', 'sv-t')) +
  g('a-e', ln(191, 65, 252, 65, 'acc', { d: 0.4 }) + S.text(221, 54, '误差', 'sv-s acc') + S.text(221, 112, '0.3 m', 'sv-n')) +
  g('n-ctl', S.box(254, 36, 118, 58, '控制器', 'PID', 'hl')) +
  g('a-u', ln(372, 65, 420, 65, 'acc', { d: 0.6 }) + S.text(396, 54, '推力', 'sv-s acc') + S.text(396, 112, '27.98 N', 'sv-n')) +
  g('n-plant', S.box(422, 36, 150, 58, '飞机', '推力 − 重力 → 动起来')) +
  g('a-y', ln(497, 94, 497, 160, 'soft', { d: 0.8 }) + S.text(505, 132, '真实高度', 'sv-s', 'start')) +
  g('n-sen', S.box(392, 162, 180, 54, '传感器 + 估计', '第 5 章', 'b')) +
  g('a-fb', pl([[392, 189], [174, 189], [174, 84]], 'b', { d: 1.0 }) + S.text(283, 181, '测到 1.2 m', 'sv-s b')) +
  S.text(290, 250, '一直重复：测 → 比 → 算 → 推（PX4 位置环约每秒 100 次）', 'sv-s acc'),
  '反馈回路：目标减测量得到误差，控制器把误差变成推力，飞机动了再测');

/* ---------- page 2: what each block looks at (feed-forward, P, I, D) ---------- */
const zig = (x, y0, y1) => { let d = `M${x} ${y0}`; const n = 7, dy = (y1 - y0) / n; for (let i = 1; i <= n; i++) d += ` L${x + (i % 2 ? 9 : -9)} ${(y0 + dy * i - dy / 2).toFixed(1)} L${x} ${(y0 + dy * i).toFixed(1)}`; return `<path d="${d}" class="sv-l-acc" style="stroke-width:1.8"/>`; };
const figTerms = S.svg(840, 236,
  g('t-ff', S.quad(100, 112, 0, 44, {}) + ln(100, 118, 100, 176, 'ink', { w: 2.5, d: 0.2 }) + S.text(110, 170, 'm·g', 'sv-s', 'start') +
    ln(100, 100, 100, 46, 'warn', { w: 3, d: 0.4 }) + S.text(110, 54, 'm·g', 'sv-nw', 'start') +
    S.text(100, 204, '前馈：先托住重量', 'sv-t') + S.text(100, 224, '重力事先知道，直接给', 'sv-s')) +
  g('t-p', `<line x1="232" y1="40" x2="390" y2="40" class="sv-l-warn" stroke-dasharray="6 5"/>` + S.text(236, 32, '目标', 'sv-s warn', 'start') +
    zig(300, 42, 118) + S.quad(300, 132, 0, 40, {}) + `<line x1="362" y1="44" x2="362" y2="126" class="sv-l-soft"/>` + S.text(368, 90, 'e', 'sv-n', 'start') +
    S.text(310, 204, 'P 比例：像弹簧', 'sv-t') + S.text(310, 224, '离得越远，拉得越猛', 'sv-s')) +
  g('t-i', `<line x1="450" y1="150" x2="620" y2="150" class="sv-l-ink" style="stroke-width:1"/><line x1="450" y1="150" x2="450" y2="40" class="sv-l-ink" style="stroke-width:1"/>` +
    `<path d="M450 150 L450 84 C485 86 505 104 540 110 S600 114 620 114 L620 150 Z" ${OKF} opacity=".28"/>` +
    `<path d="M450 84 C485 86 505 104 540 110 S600 114 620 114" ${OK} class="sv-l-acc"/>` +
    S.text(456, 50, '误差 e', 'sv-s', 'start') + `<text x="535" y="138" text-anchor="middle" class="sv-n" ${OKF}>∫e dt = 面积</text>` +
    S.text(535, 204, 'I 积分：像记账', 'sv-t') + S.text(535, 224, '差了多久、差多少都记下', 'sv-s')) +
  g('t-d', S.quad(740, 108, 0, 40, {}) + ln(810, 150, 810, 70, 'soft', { d: 0.6 }) + S.text(816, 100, 'v', 'sv-t', 'start') +
    ln(680, 70, 680, 150, 'b', { w: 3, d: 0.8 }) + S.text(674, 116, '−Kd·v', 'sv-nb', 'end') +
    S.text(745, 204, 'D 微分：像刹车', 'sv-t') + S.text(745, 224, '动得越快，反着推越多', 'sv-s')),
  '前馈托住重量；P 看误差，I 看误差的累计，D 看速度');

/* ---------- walkthrough figures (the old lesson's ledger; controller period 0.01 s) ---------- */
const E = 0.3, V = 0.4, I0 = 0.05, DT = 0.01;
const TERMS = [['P 项', '6 × 0.3', 6 * E, 'acc'], ['I 项', '4 × 0.05', 4 * I0, 'ok'], ['D 项', '−4 × 0.4', -4 * V, 'b'], ['合计', `× 2.74 kg = ${f2(M * (6 * E + 4 * I0 - 4 * V))} N`, 6 * E + 4 * I0 - 4 * V, 'warn']];
const SUMN = M * (6 * E + 4 * I0 - 4 * V), TCMD = W + SUMN;
function scene(load, zq, note, noLab) {
  const y = z => 200 - z * 110;
  return `<line x1="30" y1="${y(0)}" x2="300" y2="${y(0)}" class="sv-l-grid"/>` +
    `<line x1="30" y1="${y(1.5)}" x2="300" y2="${y(1.5)}" class="sv-l-warn" stroke-dasharray="6 5"/>` + S.text(34, y(1.5) - 6, '目标 1.5 m', 'sv-s warn', 'start') +
    S.quad(150, y(zq), 0, 40, {}) + (load ? `<line x1="150" y1="${y(zq) + 6}" x2="150" y2="${y(zq) + 26}" class="sv-l-soft"/><rect x="141" y="${y(zq) + 26}" width="18" height="14" class="sv-fill-warn"/>` : '') +
    (noLab ? '' : S.text(100, y(zq) + 5, zq.toFixed(2) + ' m', 'sv-n', 'end')) + (note || '');
}
const Z0 = 610, SC = 80;
function bars(k) {
  let b = `<line x1="${Z0}" y1="20" x2="${Z0}" y2="200" class="sv-l-ink" style="stroke-width:1"/>` + S.text(Z0, 214, '0', 'sv-s') + S.text(800, 214, '想要的加速度 m/s²', 'sv-s', 'end');
  TERMS.forEach((r, i) => {
    const yy = 30 + i * 44, on = i <= k, x0 = Math.min(Z0, Z0 + r[2] * SC), w = Math.abs(r[2] * SC);
    b += S.text(350, yy + 17, r[0], on ? 'sv-t' : 'sv-s', 'start');
    if (on) b += `<rect x="${x0}" y="${yy}" width="${w}" height="24" rx="3" ${r[3] === 'ok' ? OKF : `class="sv-fill-${r[3]}"`} opacity="${i === k ? 0.9 : 0.5}"/>` +
      S.text(r[2] > 0 ? Z0 + r[2] * SC + 6 : Z0 + r[2] * SC - 6, yy + 17, (r[2] > 0 ? '+' : '') + r[2].toFixed(1), 'sv-n', r[2] > 0 ? 'start' : 'end') +
      S.text(r[2] > 0 ? Z0 - 8 : Z0 + 8, yy + 17, r[1], 'sv-s', r[2] > 0 ? 'end' : 'start');
  });
  return b;
}
const vArrow = S.arrow(215, 100, 215, 60, { c: 'b', label: '0.4 m/s 向上', side: 'right' });
const stepPID = k => S.svg(820, 230, scene(false, 1.2, vArrow) + bars(k), 'PID 各项');
const thrustBar = (parts, note) => {
  const x0 = 60, sc = 700 / TMAX; let x = x0, b = `<rect x="${x0}" y="80" width="700" height="34" rx="5" class="sv-box"/>`;
  parts.forEach(p => { b += `<rect x="${x.toFixed(1)}" y="80" width="${(p[0] * sc).toFixed(1)}" height="34" class="sv-fill-${p[1]}" opacity=".75"/>` + S.text(x + p[0] * sc / 2, p[3] ? 142 : 70, p[2], p[3] ? 'sv-n' : 'sv-t'); x += p[0] * sc; });
  return S.svg(820, 230, b + S.text(760, 142, '最大 52.4 N', 'sv-s', 'end') + S.text(410, 190, note, 'sv-t'), '推力组成');
};
const ffBar = thrustBar([[W, 'warn', `悬停前馈 m·g = ${f2(W)} N`], [SUMN, 'acc', `+${f2(SUMN)} N`, 1]], `合计 ${f2(TCMD)} N，约占最大推力的 ${(TCMD / TMAX * 100).toFixed(0)}%`);
const I1 = I0 + E * DT;
const areaFig = (() => {
  const x0 = 380, y0 = 180, sy = 300;
  return S.svg(820, 230, scene(false, 1.2, vArrow) +
    `<line x1="${x0}" y1="${y0}" x2="790" y2="${y0}" class="sv-l-ink" style="stroke-width:1"/><line x1="${x0}" y1="${y0}" x2="${x0}" y2="30" class="sv-l-ink" style="stroke-width:1"/>` +
    `<path d="M${x0} ${y0} L${x0} ${y0 - 0.45 * sy} C${x0 + 60} ${y0 - 0.42 * sy} ${x0 + 120} ${y0 - 0.33 * sy} ${x0 + 160} ${y0 - 0.3 * sy} L${x0 + 160} ${y0} Z" ${OKF} opacity=".25"/>` +
    `<rect x="${x0 + 160}" y="${y0 - 0.3 * sy}" width="18" height="${0.3 * sy}" class="sv-fill-warn" opacity=".8"/>` +
    S.text(x0 + 80, y0 - 20, '已有 0.05', 'sv-n') + S.text(x0 + 186, y0 - 0.3 * sy + 18, '+ 0.3 × 0.01 = 0.003', 'sv-nw', 'start') +
    S.text(x0 + 6, 42, '误差 e', 'sv-s', 'start') + S.text(790, y0 + 16, '时间', 'sv-s', 'end') + S.text(x0 + 186, y0 - 0.3 * sy + 44, `新累加值 ${I1.toFixed(3)} m·s`, 'sv-t', 'start'),
    '积分更新');
})();
const ePD = LOAD * K.g / (M * 6), iPID = LOAD * K.g / (M * 4), eNoFF = K.g / 6;
const loadPD = S.svg(820, 230, scene(true, 1.2,
  S.arrow(240, 200 - 1.5 * 110, 240, 200 - 1.2 * 110 - 2, { c: 'bad', label: '低 30 cm', side: 'right' })) +
  S.text(380, 60, `多出的重力：0.5 × 9.81 = ${(LOAD * K.g).toFixed(1)} N`, 'sv-t', 'start') + S.text(380, 92, '前馈不知道，只能靠 P 项：', 'sv-s', 'start') +
  S.text(380, 118, `2.74 × 6 × e = ${(LOAD * K.g).toFixed(1)} N`, 'sv-n', 'start') + S.text(380, 146, `e = ${(LOAD * K.g).toFixed(1)} ÷ 16.4 ≈ ${ePD.toFixed(2)} m`, 'sv-n', 'start') +
  S.text(380, 180, '误差不为 0 才有力：永远低一截', 'sv-s bad', 'start'), '挂上 0.5 kg，只用 P + D');
const pidLoad = sim(6, 4, 4, 1.5, 1.5, 6, { loadAt: 0 });
const pidMin = pidLoad.reduce((a, p) => Math.min(a, p[1]), 9), pidT2 = settle(pidLoad, 1.5, 0.02, 0);
const loadPID = S.svg(820, 230, scene(true, 1.5, S.text(150, 120, '稳定后回到 1.50 m', 'sv-n'), 1) +
  S.plot(360, 0, 460, 228, { title: '挂上 0.5 kg 后的高度（PID）', x: [0, 6], y: [1.1, 1.6], xu: 's', yt: [1.2, 1.3, 1.4, 1.5], series: [{ pts: pidLoad, c: 'acc' }], hl: [{ v: 1.5, c: 'warn' }] }) +
  S.text(560, 190, `最低约 ${pidMin.toFixed(2)} m，约 ${pidT2.toFixed(0)} s 回到 2 cm 以内`, 'sv-s', 'start'), '挂上 0.5 kg，PID');
const noFF = S.svg(820, 230,
  `<line x1="30" y1="200" x2="300" y2="200" class="sv-l-grid"/><line x1="30" y1="35" x2="300" y2="35" class="sv-l-warn" stroke-dasharray="6 5"/>` + S.text(34, 29, '目标 1.5 m', 'sv-s warn', 'start') +
  S.quad(150, 192, 0, 40, {}) + S.text(150, 222, '落在地面上', 'sv-s bad') +
  S.arrow(250, 35, 250, 194, { c: 'bad', label: '最大误差 1.5 m', side: 'right' }) +
  S.text(380, 60, `没有前馈：${f2(W)} N 全靠 P 项`, 'sv-t', 'start') + S.text(380, 92, `2.74 × 6 × e = ${f2(W)} N`, 'sv-n', 'start') +
  S.text(380, 120, `e = 9.81 ÷ 6 ≈ ${eNoFF.toFixed(1)} m`, 'sv-n', 'start') + S.text(380, 156, '可目标离地面只有 1.5 m，误差到不了 1.6 m', 'sv-s bad', 'start') +
  S.text(380, 180, '→ 推力永远不够，一直落到地上', 'sv-s bad', 'start'), '关掉前馈');

/* ---------- page 7: three ways tuning goes wrong (offline runs of the same model) ---------- */
const rMild = sim(6, 4, 0, 1.0, 1.5, 4), rHot = sim(40, 1, 0, 1.0, 1.5, 4);
const rPDl = sim(6, 4, 0, 1.5, 1.5, 10, { loadAt: 2 }), rPIDl = sim(6, 4, 4, 1.5, 1.5, 10, { loadAt: 2 });
const rWn = sim(6, 4, 4, 0, 1.5, 10, { hold: 3, aw: false }), rWc = sim(6, 4, 4, 0, 1.5, 10, { hold: 3 });
const hotLo = rHot.filter(p => p[0] >= 2).reduce((a, p) => Math.min(a, p[1]), 9), hotHi = peak(rHot.filter(p => p[0] >= 2))[1];
const HARD = {
  hot: { cap: `<b>调太猛</b>（K<sub>p</sub> 40、K<sub>d</sub> 1）：在 ${hotLo.toFixed(2)}–${hotHi.toFixed(2)} m 之间一直晃。电机慢 30 ms，推力上来时已冲过头。`,
    svg: () => respSvg({ title: '从 1.0 m 飞到 1.5 m', x: [0, 4], y: [0.6, 2.4], xt: [0, 1, 2, 3, 4], yt: [1, 1.5, 2], zr: 1.5,
      series: [{ pts: rMild, c: 'acc', label: '温和 Kp 6 Kd 4' }, { pts: rHot, c: 'bad', label: '调太猛' }] }) },
  ss: { cap: `<b>稳态误差</b>：第 2 秒挂上 0.5 kg。P + D 稳在 ${peak(rPDl.filter(p => p[0] >= 8))[1].toFixed(2)} m，永远低一截；加上 I 才慢慢补回 1.5 m。`,
    svg: () => respSvg({ title: '悬停在 1.5 m，第 2 秒挂上 0.5 kg', x: [0, 10], y: [1.1, 1.6], xt: [0, 2, 4, 6, 8], yt: [1.2, 1.3, 1.4, 1.5], zr: 1.5,
      series: [{ pts: rPDl, c: 'bad', label: 'P + D' }, { pts: rPIDl, c: 'acc', label: 'PID' }] }) },
  wind: { cap: `<b>积分饱和</b>：被拴在地上 3 秒，积分一直在记账。松开后：不设上限冲到 <b>${peak(rWn)[1].toFixed(1)} m</b>；限幅 ±3 m/s² 只到 ${peak(rWc)[1].toFixed(2)} m。`,
    svg: () => respSvg({ title: '目标 1.5 m，前 3 秒被拴在地上（PID）', x: [0, 10], y: [0, 4.6], xt: [0, 3, 6, 9], yt: [0, 1.5, 3, 4.5], zr: 1.5,
      series: [{ pts: rWn, c: 'bad', label: '积分不设上限' }, { pts: rWc, c: 'acc', label: '积分限幅' }],
      ann: (X, Y) => `<rect x="${X(0)}" y="26" width="${X(3) - X(0)}" height="198" class="sv-fill-warnbg" opacity=".6"/>` + S.text((X(0) + X(3)) / 2, 44, '拴住', 'sv-s warn') }) },
};

/* ---------- page 9: how PX4 does the altitude PID (staged) ---------- */
const figPX4 = S.svg(580, 290,
  g('x-sp', S.box(4, 30, 96, 54, '高度目标', 'z_sp', 'px')) + g('x-a1', ln(100, 57, 132, 57, 'warn', { d: 0.2 })) +
  g('x-s1', `<circle cx="148" cy="57" r="15" class="sv-box"/>` + S.text(148, 62, '−', 'sv-t')) +
  g('x-a2', ln(163, 57, 196, 57, 'acc', { d: 0.3 })) +
  g('x-pp', S.box(198, 26, 160, 62, '位置环：只有 P', 'MPC_Z_P = 1.0', 'hl')) +
  g('x-a3', ln(358, 57, 392, 57, 'acc', { d: 0.4 })) +
  g('x-vsp', S.box(394, 30, 180, 54, '速度目标', '= 1.0 × 高度误差')) +
  g('x-a4', pl([[484, 84], [484, 118], [40, 118], [40, 167]], 'acc', { d: 0.5 })) +
  g('x-s2', `<circle cx="40" cy="183" r="15" class="sv-box"/>` + S.text(40, 188, '−', 'sv-t')) +
  g('x-a5', ln(55, 183, 84, 183, 'acc', { d: 0.6 })) +
  g('x-vp', S.box(86, 148, 196, 70, '速度环：PID', 'P 4.0 · I 2.0 · D 0', 'hl') + S.text(184, 210, 'MPC_Z_VEL_*_ACC', 'sv-s acc')) +
  g('x-a6', ln(282, 183, 318, 183, 'acc', { d: 0.7 }) + S.text(300, 172, 'a', 'sv-n')) +
  g('x-ff', S.box(320, 152, 140, 62, '+ 悬停推力', 'MPC_THR_HOVER', 'px')) +
  g('x-a7', ln(460, 183, 500, 183, 'warn', { d: 0.8 })) + S.text(540, 180, '推力', 'sv-t') + S.text(540, 198, '指令', 'sv-t') +
  g('x-est', S.box(150, 248, 270, 36, 'EKF2 测到的高度 z、速度 v（第 5 章）', '', 'b') +
    pl([[150, 266], [12, 266], [12, 100], [148, 100], [148, 74]], 'b', { d: 1.0, cls: 'x-m1', dash: 1 }) +
    pl([[150, 272], [40, 272], [40, 200]], 'b', { d: 1.1, cls: 'x-m2', dash: 1 })),
  'PX4 的高度控制：位置环 P 给出速度目标，速度环 PID 给出加速度，再加上悬停推力');

/* ---------- page 10: one loop now, nested loops next chapter ---------- */
const figNext = S.svg(820, 210,
  S.text(190, 22, '这一章：一个环', 'sv-s acc') + S.text(600, 22, '第 8 章：环套环', 'sv-s') +
  pop(S.box(40, 50, 300, 120, '', '') + S.text(190, 84, '高度误差', 'sv-t') + S.text(190, 110, '→ PID →', 'sv-n') + S.text(190, 136, '总推力', 'sv-t'), 0.2) +
  pop(`<rect x="420" y="36" width="380" height="160" rx="10" class="sv-box"/>` + S.text(610, 58, '位置环', 'sv-t') +
    `<rect x="450" y="70" width="320" height="116" rx="9" class="sv-box"/>` + S.text(610, 92, '姿态环', 'sv-t') +
    `<rect x="480" y="104" width="260" height="72" rx="8" class="sv-box hl"/>` + S.text(610, 134, '角速度环', 'sv-t') + S.text(610, 156, '每个环都是 P 或 PID', 'sv-s'), 0.5) +
  ln(345, 110, 414, 110, 'acc', { d: 0.4 }),
  '一个 PID 管高度；水平运动要先倾斜，于是环套环');

const tex = s => K.tex ? K.tex(s, { display: true }) : s;
const TX_PID = 'T = \\qc{ff}{warn}{m g} + m\\Big(\\qc{p}{acc}{K_p\\, e} + \\qc{i}{ok}{K_i \\textstyle\\int e\\,dt} - \\qc{d}{b}{K_d\\, v}\\Big)';
const TX_PX4 = 'a = \\cacc{K_P}\\,\\Delta v + \\cok{K_I}\\textstyle\\int \\Delta v\\,dt - \\cb{K_D}\\,\\dot v';

el.innerHTML = `
<div id="hook"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>“反馈”是什么？飞控为什么每秒要算上百次？</li>
<li>P、I、D 三项各看什么、各管什么？前馈又是什么？</li>
<li>为什么调参难？PX4 里这些增益叫什么名字？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c3">第 3 章</a> 推力 · <a href="#c4">第 4 章</a> 电机延迟 · <a href="#c5">第 5 章</a> 测量从哪来 · <a href="#c6">第 6 章</a> PX4 的几个环</p>

<h2>反馈：测、比、算、推</h2>
<p class="lead1">不靠事先算准，靠一直盯着误差改。</p>
<p>像开车：不是出发前算好方向盘转多少，而是一路看着车偏了多少、随时修正。这种“测量 → 和目标比 → 修正”的做法叫<span class="term">反馈</span>（也叫闭环）。下面点 ▶ 跟着信号走一圈。</p>
<div id="stLoop"></div>
${K.more('展开：开环和闭环；多快重复一次', `<p><span class="term">开环</span>：事先算好一个油门就不管了，像蒙着眼睛开车，风一吹、电池一掉电就偏。<span class="term">闭环</span>（反馈）：每一刻都拿<b>目标 − 测量 = 误差</b>，按误差改动作，所以不需要模型完全准确。代价是要能测（第 5 章的传感器和状态估计），而且测和改都有延迟。</p>
<p>PX4 里每个环都是一个反馈回路：位置环约每秒 100 次、姿态环约 200 次、角速度环几百到上千次（第 6 章）。这一章只看<b>高度</b>一个量，控制器直接输出总推力。</p>`)}

<h2>一个公式，四块</h2>
<p class="lead1">推力 = 托住重量的前馈 + P、I、D 三项修正。</p>
<div class="formula" id="fxPID">${tex(TX_PID)}</div>
<p>先用话说：<b>推力 = 托住重量的那一份 + 质量 ×（P、I、D 三项算出来的“想要的加速度”）</b>。符号：</p>
<ul>
<li><b>T</b>：电机的总推力（N）；<b>m</b>：质量 2.74 kg；<b>g</b>：重力加速度 9.81 m/s²，m·g = 26.88 N 就是飞机的重量。</li>
<li><b>e</b>：高度<span class="term">误差</span> = 目标 − 测量（m），低于目标时为正；<b>v</b>：上下速度（m/s，向上为正）。</li>
<li><b>∫e dt</b>：读作“e 对时间积分”，意思是<b>把每一小段时间的误差 × 这段时间加起来</b>，就是误差曲线下面的面积（单位 m·s）。差得越久、越多，它越大。</li>
<li><b>K<sub>p</sub>、K<sub>i</sub>、K<sub>d</sub></b>：三个可以调的系数，叫<span class="term">增益</span>（gain）。增益越大，这一项出力越猛。P、I、D 是英文 Proportional（比例）、Integral（积分）、Derivative（微分）的首字母。</li>
<li>括号里三项算的是“想要的加速度”（m/s²），乘质量 m 才变成力（N）。</li></ul>
${K.fig(figTerms, '四块各管一件事：橙色前馈托住重量，P 看现在差多少，I 看过去一共差了多少（绿色面积），D 看现在动得多快。把鼠标停在公式的某一项上，对应的图会亮。')}
${K.more('展开：增益的单位和对照表', `<p>三个增益的单位分别是 1/s²、1/s³、1/s，这样乘上 e（m）、∫e dt（m·s）、v（m/s）以后都是加速度 m/s²。</p>
<div class="tblwrap"><table class="tbl">
<tr><th>项</th><th>它看什么</th><th>类比</th><th>只有它会怎样</th></tr>
<tr><td><b>P</b> 比例</td><td>现在差多少</td><td>弹簧</td><td>来回晃，停不下来（没有东西让它减速；真实飞机的空气阻力会让晃动小一些，但通常代替不了 D）</td></tr>
<tr><td><b>I</b> 积分</td><td>过去一共差了多少</td><td>记账</td><td>反应慢又容易晃，一般和 P、D 一起用</td></tr>
<tr><td><b>D</b> 微分</td><td>现在变得多快</td><td>减震器、刹车</td><td>只会让它慢下来，不会拉回目标</td></tr>
</table></div>
<ul><li>D 本来是“误差变化有多快”。目标高度不动时，误差的变化率正好是 −v，所以写成 −K<sub>d</sub>·v。直接用测量的速度、而不是对误差求导，目标突然跳变时不会产生一下猛冲（PX4 也是这样做的）。</li>
</ul>`)}
<p><b>m·g 不属于 PID</b>，叫<span class="term">前馈</span>：事先知道、能算准的力直接给，不用等出现误差再补；反馈只管不知道的部分。后面每一章都会用到这个原则。</p>

<h2>P：离得越远推得越猛</h2>
<p class="lead1">只用 P，像挂在弹簧上。</p>
<div id="prP"></div>
<div id="figP"></div>
<p class="try" data-chip="试一试">先猜完上面的问题，再拖 K<sub>p</sub>：拖到 2，再拖到 15。看红点（最高点）和晃的快慢怎么变：K<sub>p</sub> 越大冲得越快、晃得越密，但没有哪个值能让它停下来。</p>

<h2>D：快了就踩刹车</h2>
<p class="lead1">D 看速度：冲得越快，反着推得越多。</p>
<p>上一页只用 P 停不下来，是因为到目标时速度还很大，没有东西让它减速。D 项 = −K<sub>d</sub> × 速度：往上冲得越快，往下的力越大，像踩刹车。图里两个词：<span class="term">过冲</span> = 冲过目标的距离；“稳在 2 cm 以内”= 之后再也不离开目标 2 cm 的时刻。</p>
<div id="figD"></div>
<p class="try" data-chip="试一试">把 K<sub>d</sub> 拖到 0、2、4、8，看图下面的过冲和稳定时间：0 时一直晃；4 左右几乎不冲过头、最快稳住；8 时不冲过头，但慢吞吞。</p>
${K.more('展开：D 太大也不好', `<p>K<sub>d</sub> 太大时飞机像泡在糖浆里，走得很慢（K<sub>d</sub> = 8 时没有过冲，但回到 2 cm 以内要约 4 秒，比 K<sub>d</sub> = 4 的约 1.4 秒慢）。真实飞机上速度是估计出来的、带噪声，D 越大，噪声也被放大得越多，电机会“沙沙”地抖，所以 D 前面通常要加<span class="term">低通滤波</span>（把快速的抖动平滑掉、只留下慢变化的处理）。</p>`)}

<h2>I：一直差就一直补</h2>
<p class="lead1">第 2 秒挂上 0.5 kg。只用 P + D 会怎样？</p>
<p>挂上 0.5 kg，就多了 0.5 × 9.81 ≈ 4.9 N 的重量。控制器不知道这件事，前馈还是只给 26.88 N。</p>
<div id="prI"></div>
<div id="figI"></div>
<p>I 项把误差随时间加起来（像记账）：只要还低着，账就越记越多，推力越补越大，直到误差回到 0 才停止增长。所以它能消掉 P 消不掉的“一直差一截”，代价是要花时间攒。</p>
<p class="try" data-chip="试一试">把 K<sub>i</sub> 拖到 0、2、4、8，看图下面“第 10 秒还差多少”：0 时一直差约 30 cm；越大补得越快，太大时会上下晃几下。</p>

<h2>用数字走一遍</h2>
<div id="walk7"></div>

<h2>为什么难调</h2>
<p class="lead1">大了会晃，小了会偏，积分还会“攒过头”。</p>
<div id="hard"></div>
<ul>
<li><b>太猛</b>：电机要约 30 ms 才把指令变成真推力（第 4 章）。增益越大修正越猛，推力到位时已冲过头，于是一直晃。</li>
<li><b>稳态误差</b>：稳下来以后仍然一直差一截的误差。P 要“有误差才出力”，所以靠 I 来消。</li>
<li><b>积分饱和</b>：飞机动不了时误差一直在，积分越攒越多；能动以后要很久才“还”完，冲过头很多。办法：<b>积分限幅</b>，即给积分项设一个上限（这里 ±3 m/s²）。</li></ul>
${K.more('展开：延迟、噪声和积分饱和', `<p><b>延迟</b>：指令要过约 30 ms（第 4 章的电机时间常数）才变成真推力，测量也有延迟。增益越大，每次修正越猛，延迟造成的过冲越大，最后变成持续振荡。<b>噪声</b>：增益越大，传感器噪声被放大得越多。这两样共同限制了增益能调多大。</p>
<p><b>稳态误差</b>：挂上东西、一直有风时，前馈给的推力不够，P 项要靠误差来补，于是稳稳地差一截。I 能消掉它，但要时间（这里约 3 秒）；第 14 章讲更快的办法。</p>
<p><b>积分饱和</b>（windup）：飞机被卡住、推力已经顶到最大时，误差还在，积分照样累加；一旦能动，积攒的量要“还”很久，造成大过冲。这里拴住 3 秒，积分攒到 4 × 4.5 = 18 m/s²，快两倍重力。常见办法：给积分限幅；推力饱和时停止累加；在地上不累加、起飞前清零。PX4 三样都做了（“PX4 里的 PID”一页）。</p>`)}

<h2>动手：PID 调参台</h2>
<div id="prDemo"></div>
<div id="d7"></div>

<h2>PX4 里的 PID</h2>
<p class="lead1">PX4 把高度拆成两个环：位置 P，速度 PID，再加悬停推力。</p>
<p>真实的飞控 PX4 不是用一个 PID 直接从高度误差算推力，而是分两步：先由高度差算“想要的速度”，再由速度差算“想要的加速度”。这种一环套一环的做法叫级联，<a href="#c8">第 8 章</a>专门讲。图里的 <span class="mono">MPC_Z_P</span> 这类名字是 PX4 的参数名（MPC = 多旋翼位置控制，_P / _I / _D 就是 PID 的三个增益），在地面站软件里可以直接改。</p>
<div id="stPX4"></div>
${K.more('展开：PX4 的速度环原理图和出厂参数（v1.18）', `<figure class="svgfig"><img src="assets/img/px4_mc_velocity_diagram.png" alt="PX4 速度环 PID 原理图" style="width:100%;max-width:571px;background:#fff;border-radius:6px;padding:6px"><figcaption>PX4 官方的速度环原理图：P、I 作用在速度误差 Δv 上，D 作用在低通滤波后的速度测量上。Image: PX4 User Guide, CC BY 4.0</figcaption></figure>
<div class="formula">${tex(TX_PX4)}</div>
<div class="tblwrap"><table class="tbl">
<tr><th>参数</th><th>出厂值</th><th>意思</th></tr>
<tr><td><span class="mono">MPC_Z_P</span></td><td>1.0</td><td>高度差 1 m → 要 1 m/s 的速度</td></tr>
<tr><td><span class="mono">MPC_Z_VEL_P_ACC</span></td><td>4.0</td><td>速度差 1 m/s → 要 4 m/s² 的加速度</td></tr>
<tr><td><span class="mono">MPC_Z_VEL_I_ACC</span></td><td>2.0</td><td>速度误差的积分</td></tr>
<tr><td><span class="mono">MPC_Z_VEL_D_ACC</span></td><td>0.0</td><td>竖直方向默认不用 D</td></tr>
<tr><td><span class="mono">MPC_XY_P</span> / <span class="mono">MPC_XY_VEL_P_ACC</span> / <span class="mono">_I_ACC</span> / <span class="mono">_D_ACC</span></td><td>0.95 / 1.8 / 0.4 / 0.2</td><td>水平方向的同一套</td></tr>
<tr><td><span class="mono">MPC_THR_HOVER</span></td><td>0.5</td><td>悬停油门的初值（前馈），飞行中由悬停推力估计器修正</td></tr>
</table></div>
<p>和本章的单环对照：只看 P、D，PX4 的出厂值相当于 1.0 × 4.0 = 4 /s² 乘高度误差、4 /s 乘速度，和本章 K<sub>p</sub> 6、K<sub>d</sub> 4 是同一个量级。同一个时刻（误差 0.3 m，正以 0.4 m/s 上升）：速度目标 0.3 m/s，速度误差 −0.1 m/s，P 部分给 −0.4 m/s²；按悬停油门 0.51 换算成油门约 0.51 × (1 − 0.4/9.81) ≈ 0.489（近似，忽略油门和推力的非线性）。</p>
<p><b>防积分饱和</b>（PositionControl.cpp）：竖直速度积分限制在 ±g 以内；推力顶到上下限时竖直积分停止累加；水平方向用“跟踪式”抗饱和；飞机还没起飞时积分清零（MulticopterPositionControl.cpp）。角速度环（mc_rate_control，第 8 章细讲）也是 PID：<span class="mono">MC_ROLLRATE_P / I / D</span> 出厂 0.15 / 0.2 / 0.003，积分上限 <span class="mono">MC_RR_INT_LIM</span> 0.3，在地上不积分，电机饱和时不往饱和的方向积分。</p>
<p>上式里 Δv 是速度误差（想要的速度 − 测到的速度），v̇ 是速度的变化率（加速度）。以上核对自 PX4 v1.18 源码：mc_pos_control 的参数文件和 PositionControl.cpp，lib/rate_control/rate_control.cpp，mc_rate_control_params.yaml。</p>`)}
${K.ours('', '')}

<h2>下一章：一环套一环</h2>
<p class="lead1">高度用一个 PID 就够；水平要先倾斜，于是环套环。</p>
${K.fig(figNext, '第 8 章：为什么要级联、每个环多快、PX4 每个环用 P 还是 PID。')}
<div id="tlNext"></div>

<h2>记住三件事 + 小测验</h2>
<div id="tlKey"></div>
<div id="q7"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>K. J. Åström, R. M. Murray, 2008（第 2 版 2021）. <i>Feedback Systems: An Introduction for Scientists and Engineers</i>. Princeton University Press. 第 1 章和 PID 一章。作者主页可免费下载。</li>
<li>K. J. Åström, T. Hägglund, 2006. <i>Advanced PID Control</i>. ISA. 积分饱和、微分滤波、调参方法。</li>
<li>PX4 User Guide: Controller Diagrams，<a href="https://docs.px4.io/main/en/flight_stack/controller_diagrams.html" target="_blank" rel="noopener">docs.px4.io</a>。PX4 每个环的原理图。</li>
<li>PX4 User Guide: Multicopter PID Tuning Guide，<a href="https://docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html" target="_blank" rel="noopener">docs.px4.io</a>。真机上怎么一步步调。</li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3):20–32. 四旋翼上的 PID 和级联。</li>
</ul>
<p class="credits"><b>素材来源：</b>封面 3D 模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）。速度环原理图：PX4 User Guide（CC BY 4.0）。图标：Tabler Icons（MIT）。公式排版：KaTeX（MIT）。</p>`;

if (K.texAll) K.texAll(el);

/* ---------- page 0: cover ---------- */
if (K.hook) K.hook(el.querySelector('#hook'), {
  title: '第 7 章 · 反馈控制与 PID',
  lead: '看一眼差多少，改一点，再看一眼。',
  stats: [{ v: 0.3, unit: 'm', label: '误差（例子）', dec: 1 }, { v: +f2(TCMD), unit: 'N', label: '算出的推力', dec: 2 },
    { v: 100, unit: 'Hz', label: 'PX4 位置环每秒算的次数' }, { v: 3, unit: '项', label: 'P · I · D' }],
  visual: 'x500' });

/* ---------- page 1: the loop ---------- */
const stage = (sel, o) => K.stage ? K.stage(el.querySelector(sel), o) : (el.querySelector(sel).innerHTML = K.fig(o.svg, ''));
stage('#stLoop', { title: '一圈反馈', svg: figLoop, steps: [
  { t: '<b>目标</b>：想停在 1.5 m 高。', on: ['.n-sp', '.a-sp'], dot: '.a-sp line' },
  { t: '<b>测</b>：传感器加状态估计说，现在在 1.2 m。', on: ['.n-sen', '.a-fb'], dot: '.a-fb polyline' },
  { t: '<b>比</b>：误差 = 1.5 − 1.2 = 0.3 m。', on: ['.n-sum', '.a-e'], dot: '.a-e line' },
  { t: `<b>算</b>：控制器按一条规则把误差变成推力指令 ${f2(TCMD)} N。这条规则叫 PID，下一页拆开讲。`, on: ['.n-ctl', '.a-u'], dot: '.a-u line' },
  { t: '<b>推，再测</b>：飞机动了，高度变了，马上再来一圈。', on: ['.n-plant', '.a-y', '.n-sen', '.a-fb'], dot: ['.a-y line', '.a-fb polyline'] },
] });

/* ---------- page 2: formula linked to the four panels ---------- */
if (K.link) K.link(el.querySelector('#fxPID'), { ff: '.t-ff', p: '.t-p', i: '.t-i', d: '.t-d' });

/* ---------- live figure with one slider (pages 3, 4, 5) ---------- */
function live(box, o) {
  const fig = K.h(`<figure class="svgfig" style="max-width:760px"><div class="lv"></div><figcaption></figcaption></figure>`);
  box.appendChild(fig);
  const draw = v => { const r = o.draw(v); fig.querySelector('.lv').innerHTML = r.svg; fig.querySelector('figcaption').innerHTML = r.cap; glow(fig); };
  const s = K.slider(K.box(box, 'controls'), { id: o.id, label: o.label, min: o.min, max: o.max, step: o.step, value: o.value, fmt: o.fmt, on: draw });
  draw(o.value);
  return s;
}
/* page 3: P only */
const rP6 = sim(6, 0, 0, 1.0, 1.5, 8);
live(el.querySelector('#figP'), { id: 'c7-kp', label: 'K<sub>p</sub> 比例增益（K<sub>i</sub> = K<sub>d</sub> = 0）', min: 1, max: 20, step: 1, value: 6, fmt: v => v.toFixed(0),
  draw: kp => { const s = sim(kp, 0, 0, 1.0, 1.5, 8), pk = peak(s);
    return { svg: respSvg({ title: '只用 P：从 1.0 m 飞到 1.5 m', x: [0, 8], y: [0, 3.2], xt: [0, 2, 4, 6, 8], yt: [0, 1, 1.5, 2, 3], zr: 1.5,
      series: [{ pts: s, c: 'acc', label: `Kp ${kp}` }],
      ann: (X, Y) => `<circle cx="${X(pk[0]).toFixed(1)}" cy="${Y(pk[1]).toFixed(1)}" r="5" class="sv-fill-bad"/>` + S.text(X(pk[0]) + (pk[0] > 6 ? -8 : 8), Y(pk[1]) + 4, `最高 ${pk[1].toFixed(2)} m`, 'sv-s bad', pk[0] > 6 ? 'end' : 'start') }),
      cap: `K<sub>p</sub> 越大，冲得越快、晃得越凶；任何 K<sub>p</sub> 都停不下来。` }; } });
if (K.predict) K.predict(el.querySelector('#prP'), { q: '只用 P（K<sub>p</sub> = 6），从 1.0 m 飞向 1.5 m，会怎样？',
  options: ['正好停在 1.5 m', '慢慢靠近，不会冲过头', '冲过头，上下晃停不下来', '一直掉到地上'], answer: 2,
  hint: '弹簧把它拉回目标，可到目标时速度还很大，谁来让它减速？',
  reveal: `对：一路冲到 ${peak(rP6)[1].toFixed(2)} m，还越晃越大（电机延迟让它每次都推晚一点）。下面拖 Kp 看看。` });

/* page 4: P + D */
const rP0 = sim(6, 0, 0, 1.0, 1.5, 6);
live(el.querySelector('#figD'), { id: 'c7-kd', label: 'K<sub>d</sub> 微分增益（K<sub>p</sub> = 6）', min: 0, max: 8, step: 0.5, value: 2, fmt: v => v.toFixed(1),
  draw: kd => { const s = sim(6, kd, 0, 1.0, 1.5, 6), pk = peak(s), os = (pk[1] - 1.5) * 100, ts = settle(s, 1.5, 0.02);
    return { svg: respSvg({ title: 'P + D：从 1.0 m 飞到 1.5 m', x: [0, 6], y: [0.6, 2.4], xt: [0, 1, 2, 3, 4, 5, 6], yt: [1, 1.5, 2], zr: 1.5,
      series: [{ pts: rP0, c: 'soft', dash: 1, label: '只用 P' }, { pts: s, c: 'b', label: `Kd ${kd}` }],
      ann: (X, Y) => os > 1 ? `<circle cx="${X(pk[0]).toFixed(1)}" cy="${Y(pk[1]).toFixed(1)}" r="5" class="sv-fill-b"/>` + S.text(X(pk[0]) + 8, Y(pk[1]) - 16, `过冲 ${os.toFixed(0)} cm`, 'sv-nb', 'start') : '' }),
      cap: ts < 5.9 ? `过冲 <b>${Math.max(0, os).toFixed(0)} cm</b>，<b>${ts.toFixed(1)} s</b> 后稳在 2 cm 以内。试试 4 和 8。` : `过冲 <b>${Math.max(0, os).toFixed(0)} cm</b>，6 秒内还没稳住。` }; } });

/* page 5: P + D + I with a payload at 2 s */
const rPD = sim(6, 4, 0, 1.5, 1.5, 10, { loadAt: 2 });
live(el.querySelector('#figI'), { id: 'c7-ki', label: 'K<sub>i</sub> 积分增益（K<sub>p</sub> = 6，K<sub>d</sub> = 4）', min: 0, max: 8, step: 0.5, value: 4, fmt: v => v.toFixed(1),
  draw: ki => { const s = sim(6, 4, ki, 1.5, 1.5, 10, { loadAt: 2 }), end = s[s.length - 1][1];
    return { svg: respSvg({ title: '悬停在 1.5 m，第 2 秒挂上 0.5 kg', x: [0, 10], y: [1.1, 1.6], xt: [0, 2, 4, 6, 8], yt: [1.2, 1.3, 1.4, 1.5], zr: 1.5,
      series: [{ pts: rPD, c: 'soft', dash: 1, label: 'P + D' }, { pts: s, c: 'ok', label: `Ki ${ki}` }],
      ann: (X, Y) => `<line x1="${X(2)}" y1="26" x2="${X(2)}" y2="224" class="sv-l-soft" stroke-dasharray="2 3" style="stroke-width:1"/>` + S.text(X(2) + 4, 216, '挂 0.5 kg', 'sv-s', 'start') }),
      cap: `第 10 秒还差 <b>${Math.abs((1.5 - end) * 100).toFixed(1)} cm</b>。K<sub>i</sub> = 0 就是 P + D；太大又会晃。` }; } });
if (K.predict) K.predict(el.querySelector('#prI'), { q: '只用 P + D（K<sub>p</sub> 6、K<sub>d</sub> 4），挂上 0.5 kg 以后，高度最后会停在哪？',
  options: ['回到 1.5 m', `低约 ${(ePD * 100).toFixed(0)} cm，一直低着`, '一直往下掉到地面', '上下晃停不下来'], answer: 1,
  hint: '稳定以后速度为 0，D 不出力；多出的 4.9 N 只能靠 P，而 P 要有误差才出力。',
  reveal: `对：P 要靠 ${(ePD * 100).toFixed(0)} cm 的误差“挣”出 4.9 N。加上 I（绿色）就能慢慢补回来。` });

/* ---------- page 6: walkthrough ---------- */
K.steps(el.querySelector('#walk7'), { title: '目标 1.5 m，现在 1.2 m，正以 0.4 m/s 上升，累加值 0.05 m·s', steps: [
  { svg: stepPID(-1), t: '用 K<sub>p</sub> 6、K<sub>i</sub> 4、K<sub>d</sub> 4，每 0.01 s 算一次。“累加值 0.05 m·s”是之前攒下的 ∫e dt（误差 × 时间的总和）。先算<b>误差</b>：1.5 − 1.2 = <b>0.3 m</b>。' },
  { svg: stepPID(0), t: '<b>P 项</b>：6 × 0.3 = <b>+1.8 m/s²</b>。离目标还远，往上推。' },
  { svg: stepPID(1), t: '<b>I 项</b>：4 × 0.05 = <b>+0.2 m/s²</b>。过去一直偏低，多补一点。' },
  { svg: stepPID(2), t: '<b>D 项</b>：−4 × 0.4 = <b>−1.6 m/s²</b>。已经在快速上升，提前刹车。' },
  { svg: stepPID(3), t: `<b>相加</b>：1.8 + 0.2 − 1.6 = <b>+0.4 m/s²</b>，乘 2.74 kg 得 <b>+${f2(SUMN)} N</b>。D 抵消了 P 的大部分。为什么乘质量：力 = 质量 × 加速度。` },
  { svg: ffBar, t: `<b>加前馈</b> m·g = ${f2(W)} N，推力指令 <b>${f2(TCMD)} N</b>，约占最大推力的 <b>${(TCMD / TMAX * 100).toFixed(0)}%</b>。` },
  { svg: areaFig, t: `<b>更新累加值</b>：0.05 + 0.3 × 0.01 = <b>${I1.toFixed(3)} m·s</b>。0.01 s 后用新测量再算一遍。` },
  { svg: loadPD, t: `<b>挂上 0.5 kg，只用 P + D</b>：多出的 4.9 N 只能靠 P，e = 4.9 ÷ (2.74 × 6) ≈ <b>${ePD.toFixed(2)} m</b>，一直低一截（<span class="term">稳态误差</span>）。` },
  { svg: loadPID, t: `<b>用 PID</b>：积分攒到 4.9 ÷ (2.74 × 4) ≈ <b>${iPID.toFixed(2)} m·s</b> 时 I 单独补足 4.9 N，误差回到 0。最低约 <b>${pidMin.toFixed(2)} m</b>。` },
  { svg: noFF, t: `<b>关掉前馈</b>：${f2(W)} N 全靠 P，要 e = 9.81 ÷ 6 ≈ <b>${eNoFF.toFixed(1)} m</b>。目标只有 1.5 m 高，所以一直落在地上。` },
] });

/* ---------- page 7: three failure scenarios ---------- */
{
  const box = el.querySelector('#hard');
  const fig = K.h(`<figure class="svgfig" style="max-width:760px"><div class="lv"></div><figcaption></figcaption></figure>`);
  const ctl = K.box(box, 'controls');
  box.appendChild(fig);
  const set = k => { fig.querySelector('.lv').innerHTML = HARD[k].svg(); fig.querySelector('figcaption').innerHTML = HARD[k].cap; glow(fig); };
  K.seg(ctl, { label: '看哪种毛病', options: [['hot', '太猛'], ['ss', '稳态误差'], ['wind', '积分饱和']], value: 'hot', on: set });
  set('hot');
}

/* ---------- page 8: predict, then the PID tuning bench ---------- */
const d = K.demo(el.querySelector('#d7'), '动手', 'PID 调参台：只管高度',
  '依次点“只用 P”“P + D”“PID”，每次都点“挂上 0.5 kg”。再试“调太猛”、关掉前馈、“拴在地上 3 秒”。');
const cv = K.canvas(d, 0.4, 270);
if (K.glow) K.glow(cv);
const tl = K.telemetry ? K.telemetry(d, [
  { key: 'e', label: '高度误差', unit: 'cm', fmt: v => v.toFixed(0), warn: v => Math.abs(v) > 20 ? 'bad' : Math.abs(v) > 5 ? 'warn' : 'ok' },
  { key: 'ff', label: '前馈', unit: 'N', fmt: v => v.toFixed(1) },
  { key: 'p', label: 'P 项', unit: 'N', fmt: v => v.toFixed(1) },
  { key: 'i', label: 'I 项', unit: 'N', fmt: v => v.toFixed(1) },
  { key: 'd', label: 'D 项', unit: 'N', fmt: v => v.toFixed(1) },
  { key: 'T', label: '推力', unit: '%', fmt: v => v.toFixed(0), bar: [0, 100], warn: v => v > 99 ? 'bad' : v > 85 ? 'warn' : 'ok' },
]) : null;
const ro = tl ? null : K.box(d, 'readout');
const ctl = K.box(d, 'controls');
const st = { z: 1.5, vz: 0, T: W, I: 0 };
let t = 0, load = false, holdUntil = -1;
const hb = K.buf(10);
const sKp = K.slider(ctl, { id: 'c7-dkp', label: 'K<sub>p</sub> 比例（看误差）', min: 0, max: 40, step: 0.5, value: 6 });
const sKd = K.slider(ctl, { id: 'c7-dkd', label: 'K<sub>d</sub> 微分（看速度，刹车）', min: 0, max: 12, step: 0.25, value: 0 });
const sKi = K.slider(ctl, { id: 'c7-dki', label: 'K<sub>i</sub> 积分（看累计误差）', min: 0, max: 12, step: 0.5, value: 0 });
const sZ = K.slider(ctl, { id: 'c7-dz', label: '目标高度', min: 0.5, max: 3, step: 0.1, value: 1.5, fmt: v => v.toFixed(1) + ' m' });
const ff = K.seg(ctl, { label: '悬停前馈 m·g', options: [['1', '开'], ['0', '关']], value: '1' });
const aw = K.seg(ctl, { label: '积分限幅 ±3 m/s²', options: [['1', '开'], ['0', '关']], value: '1' });
const pr = K.box(ctl, 'btnrow');
[['只用 P', 6, 0, 0], ['P + D', 6, 4, 0], ['PID', 6, 4, 4], ['调太猛', 40, 1, 0]].forEach(([n, p, dd, i]) => K.btn(pr, n, () => { sKp.set(p); sKd.set(dd); sKi.set(i); st.I = 0; }));
const br = K.box(ctl, 'btnrow');
const bl = K.btn(br, '挂上 0.5 kg', () => { load = !load; bl.textContent = load ? '取下物体' : '挂上 0.5 kg'; }, 'primary');
K.btn(br, '拴在地上 3 秒', () => { holdUntil = t + 3; });
K.btn(br, '重来', () => { Object.assign(st, { z: 1.5, vz: 0, T: W, I: 0 }); t = 0; holdUntil = -1; hb.clear(); });
if (K.predict) K.predict(el.querySelector('#prDemo'), { q: '用 P + D（K<sub>p</sub> 6、K<sub>d</sub> 4），把“悬停前馈 m·g”关掉，飞机会怎样？',
  options: ['照样停在 1.5 m', '低 30 cm 左右', '一直落到地面', '冲上天'], answer: 2,
  hint: '没有前馈，26.88 N 全要靠 P 项：需要多大的误差？',
  reveal: `对：需要 9.81 ÷ 6 ≈ ${eNoFF.toFixed(1)} m 的误差，可目标离地只有 1.5 m。下面的调参台已经设成 P + D、前馈关，看它落下去。`,
  onReveal: () => { sKp.set(6); sKd.set(4); sKi.set(0); ff.set('0'); } });
K.loop(dt => {
  if (!d.offsetParent) return;
  K.sub(Math.min(dt, 0.05), H, h => { pidStep(st, h, sKp.v, sKd.v, sKi.v, sZ.v, { ff: ff.v === '1', load, aw: aw.v === '1', hold: t < holdUntil }); t += h; });
  hb.push(t, st.z, sZ.v, st.T / TMAX * 100);
  const c = K.col(), o = cv.fit(), ctx = o.ctx, wS = Math.round(o.w * 0.3);
  const v = K.view(wS, o.h, -1.1, 1.1, -0.1, 3.6, 10);
  K.grid(ctx, v, c, 1);
  ctx.strokeStyle = c.warn; ctx.setLineDash([6, 5]); ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(v.X(-1.1), v.Y(sZ.v)); ctx.lineTo(v.X(1.1), v.Y(sZ.v)); ctx.stroke(); ctx.setLineDash([]);
  K.text(ctx, '目标', v.X(-1.05), v.Y(sZ.v) - 5, c.warn);
  const zz = Math.min(st.z, 3.5), f = st.T / TMAX;
  if (t < holdUntil) { ctx.strokeStyle = c.bad; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(v.X(0), v.Y(zz)); ctx.lineTo(v.X(0), v.Y(-0.1)); ctx.stroke(); K.text(ctx, '拴住', v.X(0.15), v.Y(0.25), c.bad); }
  K.drawQuad(ctx, v.X(0), v.Y(zz), 0, v.s * 1.4, { thrust: [f, f] });
  if (load) { ctx.strokeStyle = c.soft; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(v.X(0), v.Y(zz) + 6); ctx.lineTo(v.X(0), v.Y(zz) + 30); ctx.stroke(); ctx.fillStyle = c.warn; ctx.fillRect(v.X(0) - 8, v.Y(zz) + 30, 16, 14); }
  const w = K.win(t, 10), pw = o.w - wS;
  K.plot(ctx, wS, 0, pw, o.h * 0.6, { title: '高度', unit: 'm', x: w, y: [0, 3.5], series: [{ buf: hb, i: 2, color: c.warn, dash: [6, 4], label: '目标' }, { buf: hb, i: 1, color: c.acc, label: '实际' }], xfmt: x => x.toFixed(0) + 's' });
  K.plot(ctx, wS, o.h * 0.6, pw, o.h * 0.4, { title: '推力', unit: '占最大值 %', x: w, y: [0, 100], series: [{ buf: hb, i: 3, color: c.b, label: '推力' }], hl: [{ v: 51, color: c.soft, label: '悬停 51%' }], xfmt: x => x.toFixed(0) + 's' });
  const e = sZ.v - st.z, F = ff.v === '1' ? W : 0, P = M * sKp.v * e, I = M * sKi.v * st.I, D = -M * sKd.v * st.vz;
  if (tl) tl.set({ e: e * 100, ff: F, p: P, i: I, d: D, T: st.T / TMAX * 100 });
  else ro.innerHTML = `<span>误差 <b>${(e * 100).toFixed(0)} cm</b></span><span>P <b>${P.toFixed(1)} N</b></span><span>I <b>${I.toFixed(1)} N</b></span><span>D <b>${D.toFixed(1)} N</b></span>`;
});
K.box(d, 'try', '<b>试一试</b>你应该看到：“只用 P”一直上下晃；“P + D”很快停稳；挂上 0.5 kg 后 P + D 低约 30 cm，“PID”约 3 秒补回；“调太猛”一直小幅快速抖；悬停前馈点“关”会落到地上；把“积分限幅”关掉、点 PID 再点“拴在地上 3 秒”，松开后猛冲到 4 m 多。读数栏的前馈、P、I、D 四项加起来就是推力。');
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只有竖直一个方向，机身保持水平；控制器直接读真实高度和速度，没有噪声和测量延迟（真实飞机要靠第 5 章的状态估计）；电机用 30 ms 的一阶延迟近似，推力限制在 0 到 52.4 N；不计空气阻力和地面效应；控制器不知道挂上的 0.5 kg；积分限幅把 K<sub>i</sub>·∫e 限制在 ±3 m/s²；“拴在地上”时高度被强制为 0；为了画面平滑，控制器每 2 ms 算一次（PX4 位置环约 10 ms 一次）。本章的曲线和数字都是用这个模型离线算的。');

/* ---------- page 9: PX4's altitude PID, staged ---------- */
stage('#stPX4', { title: 'PX4 的高度怎么控', svg: figPX4, steps: [
  { t: '<b>位置环只有 P</b>：高度差 1 m → 要 1 m/s 的速度（MPC_Z_P = 1.0）。', on: ['.x-sp', '.x-s1', '.x-pp', '.x-vsp'], dot: ['.x-a1 line', '.x-a2 line', '.x-a3 line'] },
  { t: '<b>速度环是 PID</b>：P 4.0、I 2.0、D 出厂为 0，输出想要的加速度。', on: ['.x-s2', '.x-vp'], dot: ['.x-a4 polyline', '.x-a5 line', '.x-a6 line'] },
  { t: '<b>悬停推力是前馈</b>：和本章的 m·g 一样，飞行中还会自动估计修正。', on: ['.x-ff'], dot: '.x-a7 line' },
  { t: '<b>测量来自 EKF2</b>（PX4 的状态估计模块，把各传感器融合成位置、速度，第 5 章）：高度进位置环，速度进速度环。', on: ['.x-est'], dot: ['.x-m1', '.x-m2'] },
] });

/* ---------- page 10 / 11: tiles ---------- */
if (K.tiles) {
  K.tiles(el.querySelector('#tlNext'), [
    { title: '第 4 章：电机延迟', text: '30 ms 的延迟限制了增益能调多大', href: '#c4', go: '回顾第 4 章' },
    { title: '第 6 章：PX4 的几个环', text: '位置 → 姿态 → 角速度，每个环多快', href: '#c6', go: '回顾第 6 章' },
    { title: '第 8 章：级联控制', text: '一环套一环，每个环怎么调', href: '#c8', go: '去第 8 章' },
  ]);
  K.tiles(el.querySelector('#tlKey'), [
    { icon: 'refresh', title: '反馈 = 测 → 比 → 算 → 推', text: '每秒上百次地盯着误差改。' },
    { icon: 'adjustments', title: 'P 拉，D 刹，I 补', text: 'P 看误差，D 看速度，I 看误差的累计。' },
    { icon: 'weight', stat: { v: +f2(W), unit: 'N' }, title: '已知的力用前馈给', text: '延迟和噪声限制增益；积分要防饱和。' },
  ]);
}

K.quiz(el.querySelector('#q7'), 'c7', [
  { q: '只用 P 的时候，无人机上下一直晃，停不下来。最该加的是哪一项？', o: ['把 P 再调大', 'D：负责刹车', 'I：负责记账', '把目标调低'], a: 1,
    e: 'P 只会把它往目标拉，到了目标附近速度还很大，于是冲过头。D 看速度，冲得快时反着推，相当于刹车。把 P 调大只会拉得更猛、晃得更凶；I 管的是“一直差一截”，不管刹车。', h: '到目标时速度还很大，谁来让它减速？' },
  { q: '用 K<sub>p</sub> = 6、K<sub>d</sub> = 4（不用 I）：误差 0.3 m，正以 0.4 m/s 上升。括号里算出的加速度是多少？', o: ['+3.4 m/s²', '+1.8 m/s²', '+0.2 m/s²', '−1.6 m/s²'], a: 2,
    e: 'P 项 6 × 0.3 = 1.8，D 项 −4 × 0.4 = −1.6，相加 +0.2 m/s²。+3.4 是把 D 的符号弄反了：D 是反着速度推的，正在上升时它往下。再乘质量、加上前馈 m·g，才是推力指令。', h: 'P 项和 D 项分别算出来，注意 D 的符号。' },
  { q: '挂上物体以后，高度一直比目标低一截。靠哪一项把它消掉？', o: ['P', 'D', 'I', '把目标设低一点'], a: 2,
    e: '误差一直在，积分就一直累加，推力越补越多，直到误差归零。代价是需要时间（这里约 3 秒）。P 不行：P 要有误差才出力，所以总留一截；D 只看速度，稳住后速度为 0，D 不出力。' },
  { q: '为什么要单独加一个“悬停推力 m·g”的前馈？', o: ['重力事先就知道，没必要等出现误差再去补', '为了让电机少发热', '为了让 D 项更大', '没什么用，P 会自己补上'], a: 0,
    e: '关掉前馈，P 要靠 9.81 ÷ 6 ≈ 1.6 m 的误差来“挣”这份推力，飞机会一直落到地上。“P 会自己补上”听起来对，但 P 要有误差才出力，而 1.5 m 高的目标给不出 1.6 m 的误差。事先知道又能算准的力，用前馈直接给。' },
  { q: '把 K<sub>p</sub> 调到 40，反而晃得更厉害。根本原因是什么？', o: ['传感器坏了', '电机有延迟，推力上来时已经冲过头', '重力变大了', '积分太大'], a: 1,
    e: '指令要过约 30 ms 才变成真推力。增益越大，每次修正越猛，延迟造成的过冲越大，于是一直晃。延迟和噪声是限制增益的主要原因。“积分太大”不对：这一题没有用 I（K<sub>i</sub> = 0）。' },
  { q: '飞机被拴在地上 3 秒，松开后猛冲到 4 米多。这叫什么？怎么防？', o: ['D 太小；把 D 调大', '积分饱和；给积分限幅、推力顶到头或在地上时停止积分', '前馈太大；关掉前馈', 'P 太小；把 P 调大'], a: 1,
    e: '被卡住时误差一直在，积分照样累加（这里攒到 18 m/s²），松开后要很久才“还”完。PX4 的做法：竖直积分限在 ±g，推力饱和时停止积分，起飞前清零。D 太小只会让它冲过头一点，不会冲到 4 米多。' },
]);
} });

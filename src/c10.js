K.add({ id: 'c10', num: 10, title: '状态反馈与 LQR', sub: '把该看的量排成一列，用“误差 + 力气”的账一次算出全部增益', render(el) {
const S = K.S;

/*ENGINE*/
/* The chapter's maths (tests_basics/c10b/numbers.js evals this block, so the page shows exactly what node checked).
   Hover axis (vertical): state x = [e, v] with e = height - target (m), v = vertical speed (m/s); input u = extra
   acceleration on top of the m g feed-forward (m/s^2).  Model e' = v, v' = u (double integrator).
   LQR with cost J = integral of (q1 e^2 + q2 v^2 + r u^2) dt: the Riccati equation has a closed form for this model. */
const GR = 9.81, MASS = 2.74, WT = MASS * GR, TMX = 1.95 * WT;
function lqr2(q1, q2, r) {
  const p2 = Math.sqrt(q1 * r), p3 = Math.sqrt(r * (q2 + 2 * p2)), p1 = p2 * p3 / r;
  return { P: [[p1, p2], [p2, p3]], K: [p2 / r, p3 / r] };
}
/* exact integrals for the closed loop e'' = -a e - b e' from (e0, 0): Lyapunov equation of the 2x2 loop with
   weight [[w11, w12], [w12, w22]] -> integral of x' W x dt = X11 e0^2 */
function lyap(a, b, w11, w12, w22) {
  const x12 = w11 / (2 * a), x22 = (2 * x12 + w22) / (2 * b);
  return a * x22 + b * x12 - w12;
}
/* the three bills for gain k = [a, b] from an error e0: integral e^2, integral u^2, total J with weights q1, q2, r */
function bills(k, q1, q2, r, e0) {
  const [a, b] = k, E = lyap(a, b, 1, 0, 0) * e0 * e0, U = lyap(a, b, a * a, a * b, b * b) * e0 * e0;
  const J = lyap(a, b, q1 + r * a * a, r * a * b, q2 + r * b * b) * e0 * e0;
  return { E, U, J };
}
/* time response (RK2, step h): [[t, e, v, u], ...] every `every` steps */
function resp(k, e0, v0, T, h, every) {
  let e = e0, v = v0; const out = [];
  for (let n = 0; n <= Math.round(T / h); n++) {
    const u = -(k[0] * e + k[1] * v);
    if (n % every === 0) out.push([n * h, e, v, u]);
    const em = e + v * h / 2, vm = v + u * h / 2, um = -(k[0] * em + k[1] * vm);
    e += vm * h; v += um * h;
  }
  return out;
}
/* horizontal axis, 3 states [x, v, theta], u = pitch rate (CTBR).  LQR gain with Bryson weights 0.1 m, 0.5 m/s, 0.2 rad, 1 rad/s
   (solved in tests_basics/c10b/numbers.js by integrating the Riccati equation to steady state). */
const K3 = [10.0, 5.193, 11.264];
/* step of `dist` m with K3: linear model (a = g theta, no limits) vs the real vehicle (a = T sin(theta)/m with T = m g / cos(theta)
   capped at 52.4 N, so the altitude sags when the cap is hit; pitch rate capped at 220 deg/s, PX4's MC_PITCHRATE_MAX) */
function bigMove(dist, nonlin, T, h) {
  T = T || 3; h = h || 0.001;
  let x = -dist, v = 0, th = 0, z = 0, vz = 0, thMax = 0, zMin = 0, flip = null; const out = [];
  const WM = 220 * Math.PI / 180;
  for (let n = 0; n <= Math.round(T / h); n++) {
    let u = -(K3[0] * x + K3[1] * v + K3[2] * th), ax, az = 0;
    if (nonlin) {
      u = Math.max(-WM, Math.min(WM, u));
      const c = Math.cos(th), Tt = c > 0 ? Math.min(WT / Math.max(c, 1e-6), TMX) : 0;
      ax = Tt * Math.sin(th) / MASS; az = Tt * c / MASS - GR;
    } else ax = GR * th;
    if (n % 10 === 0) out.push([n * h, th * 180 / Math.PI, z]);
    x += v * h; v += ax * h; th += u * h; z += vz * h; vz += az * h;
    thMax = Math.max(thMax, Math.abs(th)); zMin = Math.min(zMin, z);
    if (nonlin && Math.abs(th) > Math.PI / 2) { flip = (n + 1) * h; out.push([(n + 1) * h, th * 180 / Math.PI, z]); break; }
  }
  return { out, thMax: thMax * 180 / Math.PI, zLoss: -zMin, flip };
}
/*END ENGINE*/

const f = (v, d) => (+v).toFixed(d == null ? 2 : d);
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const pop = (svg, d) => `<g class="pop" style="--d:${d}s">${svg}</g>`;
const ln = (x1, y1, x2, y2, c, o) => { o = o || {};
  return `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" pathLength="1" class="sv-l-${c}${o.draw === false ? '' : ' draw'}${o.cls ? ' ' + o.cls : ''}" style="--d:${o.d || 0.3}s${o.w ? ';stroke-width:' + o.w : ''}"${o.dash ? ' stroke-dasharray="5 4"' : ''}${o.noHead ? '' : ` marker-end="url(#AH-${c})"`}/>`; };
const pl = (pts, c, o) => { o = o || {};
  return `<polyline points="${pts.map(p => p.join(',')).join(' ')}" pathLength="1" class="sv-l-${c} draw${o.cls ? ' ' + o.cls : ''}" style="fill:none;--d:${o.d || 0.3}s"${o.dash ? ' stroke-dasharray="5 4"' : ''} marker-end="url(#AH-${c})"/>`; };
const tex = s => K.tex ? K.tex(s, { display: true }) : s;
/* S.plot with its coordinate maps (same mapping as kit.js S.plot) */
function plotXY(X0, Y0, W, H, o) {
  const l = X0 + 44, r = X0 + W - 8, t = Y0 + 26, b = Y0 + H - 26;
  const X = v => l + (v - o.x[0]) / (o.x[1] - o.x[0]) * (r - l), Y = v => b - (K.clamp(v, o.y[0], o.y[1]) - o.y[0]) / (o.y[1] - o.y[0]) * (b - t);
  return { b: S.plot(X0, Y0, W, H, o), X, Y, l, r, t, b2: b };
}
const ptsOf = (arr, i, sc, off) => arr.map(p => [p[0], (off || 0) + p[i] * (sc || 1)]);
const glow = root => { const s = root && root.querySelector ? root.querySelector('svg') : null; if (s && K.glow) K.glow(s); };

/* ---------- reference numbers ---------- */
const C7 = lqr2(36, 4, 1);                         /* = chapter 7's PD: K = [6, 4] */
const BRY = lqr2(1 / 0.01, 1 / 0.25, 1 / 9);         /* Bryson: 0.1 m, 0.5 m/s, 3 m/s^2 */
const RS = [[0.1, '激进'], [1, '第 7 章的 PD'], [10, '省力']];
const RK = RS.map(([r]) => ({ r, L: lqr2(36, 4, r) }));
const thrPct = u => MASS * (GR + u) / TMX * 100;

/* ---------- page 1: what a state is (two drones at the same height) ---------- */
function figState(rev) {
  const y = z => 196 - (z - 0.9) * 300;
  const drone = (cx, vz, lab) => S.quad(cx, y(1.2), 0, 38, {}) +
    ln(cx + 58, y(1.2), cx + 58, y(1.2) - vz * 120, 'b', { w: 2.5, d: 0.3 }) + S.text(cx + 66, y(1.2) - vz * 60 + 4, `${vz > 0 ? '+' : '−'}0.4 m/s`, 'sv-nb', 'start') +
    S.text(cx, 22, lab, 'sv-t');
  const ghost = (cx, z, c) => rev ? `<g opacity=".45">${S.quad(cx, y(z), 0, 38, {})}</g>` +
    `<line x1="${cx}" y1="${y(1.2)}" x2="${cx}" y2="${y(z)}" class="sv-l-${c}" stroke-dasharray="4 4"/>` + S.text(cx - 50, y(z) + 5, `0.5 s 后 ${f(z)} m`, `sv-s ${c}`, 'end')
    : S.text(cx - 50, y(z) + 5, '0.5 s 后？', 'sv-s', 'end');
  let b = `<line x1="40" y1="${y(1.2)}" x2="600" y2="${y(1.2)}" class="sv-l-grid" stroke-dasharray="3 5"/>` + S.text(44, y(1.2) - 8, '都在 1.2 m', 'sv-s', 'start');
  [1.0, 1.4].forEach(z => { b += `<line x1="40" y1="${y(z)}" x2="600" y2="${y(z)}" class="sv-l-grid"/>` + S.text(36, y(z) + 4, f(z, 1) + ' m', 'sv-s', 'end'); });
  b += drone(220, 0.4, '飞机甲：往上走') + ghost(220, 1.4, 'acc') + drone(470, -0.4, '飞机乙：往下走') + ghost(470, 1.0, 'acc');
  return S.svg(640, 214, b, '两架飞机此刻高度相同、速度相反，0.5 秒后一个在 1.4 m、一个在 1.0 m');
}

/* ---------- page 2: the model as a chain of two integrators ---------- */
const figChain = S.svg(640, 140,
  pop(S.box(6, 10, 120, 62, '动作 u', '额外加速度 m/s²', 'px'), 0.1) +
  g('c-r2', ln(126, 41, 176, 41, 'b', { d: 0.3 }) + pop(S.box(178, 10, 110, 62, '积分 ∫', '加速度 → 速度', 'b'), 0.35) + ln(288, 41, 336, 41, 'b', { d: 0.5 })) +
  pop(S.box(338, 16, 70, 50, 'v', '速度', 'hl'), 0.55) +
  g('c-r1', ln(408, 41, 446, 41, 'acc', { d: 0.6 }) + pop(S.box(448, 10, 110, 62, '积分 ∫', '速度 → 位置', ''), 0.7) + ln(558, 41, 584, 41, 'acc', { d: 0.8 })) +
  pop(S.box(586, 16, 50, 50, 'e', '位置', 'hl'), 0.9) +
  S.text(233, 98, '第二行：v 的变化率 = u', 'sv-s b') + S.text(503, 98, '第一行：e 的变化率 = v', 'sv-s acc') +
  S.text(320, 130, '两次“累加”：所以叫双积分器', 'sv-s'),
  '动作 u 累加成速度 v，速度累加成位置 e');
const TX_MODEL = '\\underbrace{\\begin{bmatrix} \\dot e \\\\ \\dot v \\end{bmatrix}}_{\\dot x} = \\underbrace{\\begin{bmatrix} 0 & 1 \\\\ 0 & 0 \\end{bmatrix}}_{A} \\begin{bmatrix} e \\\\ v \\end{bmatrix} + \\underbrace{\\begin{bmatrix} 0 \\\\ 1 \\end{bmatrix}}_{B} u \\quad\\Longleftrightarrow\\quad \\qc{r1}{acc}{\\dot e = v}, \\;\\; \\qc{r2}{b}{\\dot v = u}';

/* ---------- page 3: PD = u = -Kx (staged loop) ---------- */
const figLoop = S.svg(460, 270,
  g('n-x', S.box(10, 20, 180, 64, '状态 x', 'e = −0.3 m · v = 0.4 m/s', 'hl')) +
  g('a-x', ln(190, 52, 246, 52, 'acc', { d: 0.2 })) +
  g('n-k', S.box(248, 14, 202, 76, '乘增益表 K = [6, 4]', '6×(−0.3) + 4×0.4 = −0.2', 'hl')) +
  g('a-u', ln(349, 90, 349, 160, 'acc', { d: 0.4 }) + S.text(341, 122, '取负：u = +0.2 m/s²', 'sv-s acc', 'end')) +
  g('n-plant', S.box(248, 162, 202, 64, '飞机（双积分）', '+ 前馈 m·g（第 7 章）')) +
  g('a-fb', pl([[248, 194], [100, 194], [100, 86]], 'b', { d: 0.6 }) + S.text(108, 182, '测出新的 e、v', 'sv-s b', 'start') + S.text(108, 214, '（第 5 章）', 'sv-s b', 'start')) +
  S.text(230, 258, '两个数各乘一个增益，加起来，取负', 'sv-s acc'),
  '状态反馈回路：状态乘增益表 K 取负得到动作 u，飞机动了再测出新状态');
const TX_U = 'u = -\\qc{k}{acc}{K}\\,x = -\\begin{bmatrix} \\qc{kp}{acc}{k_p} & \\qc{kd}{b}{k_d} \\end{bmatrix} \\begin{bmatrix} e \\\\ v \\end{bmatrix} = -(\\qc{kp}{acc}{k_p\\,e} + \\qc{kd}{b}{k_d\\,v})';

/* ---------- page 4: tilt -> acceleration (small angle) ---------- */
function figTilt(deg) {
  const th = deg * Math.PI / 180, cx = 130, cy = 116, Lt = 86;
  const tx = cx + Lt * Math.sin(th), ty = cy - Lt * Math.cos(th), aR = GR * Math.tan(th), aL = GR * th, err = deg > 0 ? (aR - aL) / aR * 100 : 0;
  let b = S.quad(cx, cy, deg, 46, {}) +
    g('tA', ln(cx, cy, tx, ty, 'acc', { w: 3, draw: false }) + S.text(tx + 8, ty, '推力', 'sv-s acc', 'start')) +
    g('tG', ln(cx, cy, cx, cy + 66, 'warn', { w: 2.5, draw: false }) + S.text(cx + 8, cy + 62, '重力', 'sv-s warn', 'start')) +
    g('tX', ln(cx - 40, cy + 92, cx - 40 + Math.max(4, Math.min(150, aR * 9)), cy + 92, 'b', { w: 3, draw: false }) + S.text(cx, cy + 116, `水平加速度 ${f(aR, 2)} m/s²`, 'sv-s b')) +
    S.text(cx, 20, `倾角 θ = ${deg}°`, 'sv-t');
  const P = plotXY(270, 0, 390, 250, { title: 'm/s²', x: [0, 60], y: [0, 17], xu: '°', xt: [0, 15, 30, 45, 60], yt: [0, 5, 10, 15],
    series: [{ pts: Array.from({ length: 61 }, (_, i) => [i, GR * Math.tan(i * Math.PI / 180)]), c: 'acc', label: '真实 g·tanθ' },
      { pts: Array.from({ length: 61 }, (_, i) => [i, GR * i * Math.PI / 180]), c: 'warn', dash: 1, label: '线性 g·θ' }] });
  b += P.b + `<line x1="${P.X(deg)}" y1="${P.t}" x2="${P.X(deg)}" y2="${P.b2}" class="sv-l-soft" stroke-dasharray="2 3"/>` +
    `<circle cx="${P.X(deg)}" cy="${P.Y(aR)}" r="4.5" class="sv-fill-acc"/><circle cx="${P.X(deg)}" cy="${P.Y(aL)}" r="4.5" class="sv-fill-warn"/>` +
    S.text(P.r - 8, P.b2 - 12, `θ = ${deg}°：线性模型少算 ${f(err, 1)}%`, err > 10 ? 'sv-s bad' : 'sv-s', 'end');
  return S.svg(660, 250, b, '倾斜 θ 时推力的水平分量带来加速度 g·tanθ；小角度时约等于 g·θ');
}
const TX_TILT = '\\dot v = \\qc{tx}{b}{g\\,\\tan\\theta} \\;\\approx\\; \\qc{tl}{warn}{g\\,\\theta} \\quad(\\theta\\ \\text{用弧度，小角度时})';

/* ---------- page 5: the cost J and its two bills ---------- */
const TX_J = 'J = \\int_0^{\\infty} \\Big( \\qc{qe}{warn}{q_1 e^2 + q_2 v^2} + \\qc{ru}{b}{r\\,u^2} \\Big)\\,dt';
function figBills() {
  const tr = resp(C7.K, -0.5, 0, 4, 0.002, 10);
  const A = plotXY(0, 0, 320, 230, { title: '误差 e（m）', x: [0, 4], y: [-0.5, 0.1], xu: 's', xt: [0, 1, 2, 3, 4], yt: [-0.5, -0.25, 0], series: [{ pts: ptsOf(tr, 1), c: 'warn' }] });
  const B = plotXY(320, 0, 320, 230, { title: '动作 u（m/s²）', x: [0, 4], y: [-1, 3.2], xu: 's', xt: [0, 1, 2, 3, 4], yt: [-1, 0, 1, 2, 3], series: [{ pts: ptsOf(tr, 3), c: 'b' }] });
  const area = (P, i, cls) => `<path d="M${P.X(0)} ${P.Y(0)} ` + tr.map(p => `L${P.X(p[0]).toFixed(1)} ${P.Y(p[i]).toFixed(1)}`).join(' ') + ` L${P.X(4)} ${P.Y(0)} Z" class="${cls}" opacity=".18"/>`;
  const bl = bills(C7.K, 36, 4, 1, -0.5);
  return S.svg(640, 262, area(A, 1, 'sv-fill-warn') + A.b + area(B, 3, 'sv-fill-b') + B.b +
    S.text(160, 254, `误差账 ∫e²dt = ${f(bl.E, 3)} m²·s`, 'sv-s warn') + S.text(480, 254, `力气账 ∫u²dt = ${f(bl.U, 2)}（m/s²）²·s`, 'sv-s b'),
    '从低 0.5 m 出发，用第 7 章的 PD：误差很快变小，开头的动作最大');
}
function figThree() {
  let b = '';
  RK.forEach((o, i) => {
    const x0 = i * 214, tr = resp(o.L.K, -0.5, 0, 4, 0.002, 10), bl = bills(o.L.K, 36, 4, o.r, -0.5);
    const P = plotXY(x0, 0, 210, 150, { title: `r = ${o.r}`, x: [0, 4], y: [-0.5, 0.05], xt: [0, 2, 4], xu: 's', yt: [-0.5, 0], series: [{ pts: ptsOf(tr, 1), c: i === 1 ? 'acc' : i === 0 ? 'bad' : 'b' }] });
    const bar = (y, v, mx, cls, lab) => `<rect x="${x0 + 44}" y="${y}" width="${Math.min(150, v / mx * 150).toFixed(1)}" height="14" rx="3" class="${cls}" opacity=".75"/>` + S.text(x0 + 40, y + 12, lab, 'sv-s', 'end') + S.text(x0 + 48 + Math.min(150, v / mx * 150), y + 12, f(v, v < 1 ? 2 : 1), 'sv-s', 'start');
    b += P.b + S.text(x0 + 110, 168, `K = [${f(o.L.K[0])}, ${f(o.L.K[1])}]`, 'sv-n') +
      bar(180, bl.E, 0.25, 'sv-fill-warn', '误差') + bar(202, bl.U, 6, 'sv-fill-b', '力气') + S.text(x0 + 110, 238, RS[i][1], 'sv-s');
  });
  return S.svg(640, 246, b, '力气权重 r 从 0.1 到 10：增益变小，误差账变大，力气账变小');
}

/* ---------- page 6: the cost map (cost-to-go x'Px) ---------- */
const PP = C7.P, PH = { x: [-0.6, 0.6], y: [-1.2, 1.2] };
figMap.n = 0;
function figMap(start) {
  const W = 640, H = 330, l = 60, r = 470, t = 20, b = 300;
  const X = e => l + (e - PH.x[0]) / (PH.x[1] - PH.x[0]) * (r - l), Y = v => b - (v - PH.y[0]) / (PH.y[1] - PH.y[0]) * (b - t);
  const cid = 'c10clip' + (++figMap.n);
  let s = `<defs><clipPath id="${cid}"><rect x="${l}" y="${t}" width="${r - l}" height="${b - t}"/></clipPath></defs><rect x="${l}" y="${t}" width="${r - l}" height="${b - t}" class="sv-box"/>`;
  let cl = '';
  [-0.6, -0.3, 0, 0.3, 0.6].forEach(e => { s += `<line x1="${X(e)}" y1="${t}" x2="${X(e)}" y2="${b}" class="sv-l-grid"/>` + S.text(X(e), b + 16, f(e, 1), 'sv-s'); });
  [-1, -0.5, 0, 0.5, 1].forEach(v => { s += `<line x1="${l}" y1="${Y(v)}" x2="${r}" y2="${Y(v)}" class="sv-l-grid"/>` + S.text(l - 6, Y(v) + 4, f(v, 1), 'sv-s', 'end'); });
  s += S.text(r, t - 6, '横轴：位置误差 e（m） · 竖轴：速度 v（m/s）', 'sv-s', 'end');
  [0.5, 1.5, 3, 6, 10].forEach((c, i) => {
    const pts = []; for (let k = 0; k <= 72; k++) { const a = k / 72 * 2 * Math.PI, d = [Math.cos(a), Math.sin(a)], q = PP[0][0] * d[0] * d[0] + 2 * PP[0][1] * d[0] * d[1] + PP[1][1] * d[1] * d[1], rr = Math.sqrt(c / q); pts.push([X(rr * d[0]).toFixed(1), Y(rr * d[1]).toFixed(1)]); }
    cl += `<polyline points="${pts.map(p => p.join(',')).join(' ')}" class="sv-l-warn" style="fill:none;stroke-width:${i === 3 ? 1.8 : 1};opacity:${0.35 + i * 0.12}"/>`;
    const q = PP[1][1], rr = Math.sqrt(c / q); if (Y(rr) > t + 8) cl += S.text(X(0) + 4, Y(rr) - 3, String(c), 'sv-s warn', 'start');
  });
  s += `<g clip-path="url(#${cid})">${cl}</g>`;
  s += `<circle cx="${X(0)}" cy="${Y(0)}" r="5" class="sv-fill-acc"/>` + S.text(X(0) + 8, Y(0) + 16, '目标：分数 0', 'sv-s acc', 'start');
  const tr = resp(C7.K, start[0], start[1], 6, 0.002, 5), J0 = PP[0][0] * start[0] ** 2 + 2 * PP[0][1] * start[0] * start[1] + PP[1][1] * start[1] ** 2;
  s += `<polyline points="${tr.map(p => X(K.clamp(p[1], -0.7, 0.7)).toFixed(1) + ',' + Y(K.clamp(p[2], -1.3, 1.3)).toFixed(1)).join(' ')}" class="sv-l-acc trace" style="fill:none;stroke-width:2.5"/>` +
    `<circle cx="${X(start[0])}" cy="${Y(start[1])}" r="6" class="sv-fill-acc"/>`;
  /* side panel */
  s += S.text(490, 50, '从你点的地方出发', 'sv-t', 'start') + S.text(490, 76, `e = ${f(start[0])} m`, 'sv-n', 'start') + S.text(490, 98, `v = ${f(start[1])} m/s`, 'sv-n', 'start') +
    S.text(490, 132, '剩下的最小总分', 'sv-s', 'start') + S.text(490, 160, `xᵀPx = ${f(J0, 2)}`, 'sv-nw', 'start') +
    S.text(490, 200, '橙色圈 = 等分线', 'sv-s warn', 'start') + S.text(490, 220, '（同一圈上分数相同）', 'sv-s', 'start') +
    S.text(490, 252, '青色 = 按 u = −Kx 飞', 'sv-s acc', 'start') + S.text(490, 272, '一路往低分走', 'sv-s', 'start');
  return S.svg(W, H, s, '代价地图：每个状态还要付的最小总分画成一圈圈等高线，按 LQR 飞的轨迹一路下山到目标');
}
const TX_P = 'V(x) = x^{\\top} \\qc{pm}{warn}{P}\\, x, \\qquad \\qc{kk}{acc}{K} = r^{-1} B^{\\top} \\qc{pm}{warn}{P}';

/* ---------- page 7: Bryson walkthrough figures ---------- */
function figBry(k) {
  const cols = [['位置误差 e', '0.1 m', 'q₁ = 1/0.1² = 100'], ['速度 v', '0.5 m/s', 'q₂ = 1/0.5² = 4'], ['动作 u', '3 m/s²', 'r = 1/3² = 0.111']];
  let b = S.text(20, 46, '能容忍', 'sv-t', 'start') + S.text(20, 100, '权重', 'sv-t', 'start');
  cols.forEach((c, i) => {
    const x = 150 + i * 165, cls = i === 2 ? 'b' : 'px';
    b += S.text(x + 70, 16, c[0], 'sv-s') + S.box(x, 24, 140, 36, c[1], '', cls);
    b += k >= 1 ? S.box(x, 78, 140, 36, '', '', cls) + S.text(x + 70, 101, c[2], 'sv-n') : `<rect x="${x}" y="78" width="140" height="36" rx="8" class="sv-box dim" stroke-dasharray="4 4"/>` + S.text(x + 70, 101, '?', 'sv-s');
  });
  const ph = (y, txt) => `<rect x="150" y="${y}" width="470" height="40" rx="8" class="sv-box dim" stroke-dasharray="4 4"/>` + S.text(385, y + 25, txt, 'sv-s');
  if (k < 2) b += ph(134, '解方程：等第 3 步') + S.text(20, 159, '解方程', 'sv-s', 'start');
  if (k < 3) b += ph(186, '增益 K：等第 4 步') + S.text(20, 211, '增益', 'sv-s', 'start');
  if (k >= 2) b += S.box(150, 134, 470, 40, '', '', 'hl') + S.text(385, 159, 'Riccati：p₂ = √(q₁ r) = 3.33，p₃ = √(r (q₂ + 2p₂)) = 1.089', 'sv-n');
  if (k >= 3) b += S.box(150, 186, 470, 40, '', '', 'hl') + S.text(385, 211, `K = [p₂, p₃] ÷ r = [${f(BRY.K[0], 1)}, ${f(BRY.K[1], 2)}]`, 'sv-nw');
  if (k >= 2) b += S.text(20, 159, '解方程', 'sv-t', 'start');
  if (k >= 3) b += S.text(20, 211, '增益', 'sv-t', 'start');
  return S.svg(640, 236, b, 'Bryson 法则：能容忍多少 → 权重 → Riccati → 增益');
}
const figBryThrust = (() => {
  const sc = 560 / TMX, T = MASS * (GR + 3);
  return S.svg(640, 200, `<rect x="40" y="70" width="560" height="36" rx="5" class="sv-box"/>` +
    `<rect x="40" y="70" width="${(WT * sc).toFixed(1)}" height="36" class="sv-fill-warn" opacity=".7"/>` +
    `<rect x="${(40 + WT * sc).toFixed(1)}" y="70" width="${(MASS * 3 * sc).toFixed(1)}" height="36" class="sv-fill-acc" opacity=".8"/>` +
    S.text(40 + WT * sc / 2, 60, `前馈 m·g = ${f(WT)} N`, 'sv-s warn') + S.text(40 + WT * sc + MASS * 3 * sc / 2, 60, `+ 2.74 × 3 = ${f(MASS * 3, 1)} N`, 'sv-s acc') +
    S.text(600, 128, '最大 52.4 N', 'sv-s', 'end') + S.text(320, 160, `合计 ${f(T, 1)} N，占最大推力 ${f(T / TMX * 100, 0)}%：还有余量`, 'sv-t') +
    S.text(320, 186, '误差 0.1 m（正好是“能容忍”的值）→ 动作正好 3 m/s²（也是“能容忍”的值）', 'sv-s'), '推力检查');
})();
const BRYR = resp(BRY.K, -0.1, 0, 2, 0.001, 5);
const bryT2 = (() => { let t2 = 0; BRYR.forEach(p => { if (Math.abs(p[1]) > 0.002) t2 = p[0]; }); return t2; })();
const bryOS = Math.max(...BRYR.map(p => p[1])) * 1000;
const figBryResp = (() => {
  const P = plotXY(0, 0, 640, 220, { title: '从低 0.1 m 出发（Bryson 增益）', x: [0, 2], y: [-0.11, 0.02], xu: 's', xt: [0, 0.5, 1, 1.5, 2], yt: [-0.1, -0.05, 0], series: [{ pts: ptsOf(BRYR, 1), c: 'acc', label: '误差 e（m）' }], hl: [{ v: 0, c: 'warn', label: '目标' }] });
  return S.svg(640, 224, P.b + `<line x1="${P.X(bryT2)}" y1="${P.t}" x2="${P.X(bryT2)}" y2="${P.b2}" class="sv-l-soft" stroke-dasharray="3 3"/>` + S.text(P.X(bryT2) + 6, P.Y(-0.06), `${f(bryT2)} s：进入 ±2 mm`, 'sv-s', 'start'), 'Bryson 增益的响应');
})();

/* ---------- page 9: big moves (3-state LQR on the linear model vs the real vehicle) ---------- */
function figBig(dist) {
  const Ls = bigMove(dist, false), Ns = bigMove(dist, true);
  const P = plotXY(0, 0, 640, 250, { title: `往前挪 ${f(dist, 1)} m：机身倾角（°）`, x: [0, 3], y: [-90, 180], xu: 's', xt: [0, 0.5, 1, 1.5, 2, 2.5, 3], yt: [-90, -45, 0, 45, 90, 135, 180],
    series: [{ pts: ptsOf(Ls.out, 1), c: 'warn', dash: 1, label: '线性模型以为' }, { pts: ptsOf(Ns.out, 1), c: Ns.flip ? 'bad' : 'acc', label: '真飞机' }] });
  let b = P.b + `<line x1="${P.l}" y1="${P.Y(90)}" x2="${P.r}" y2="${P.Y(90)}" class="sv-l-bad" stroke-dasharray="6 4" style="stroke-width:1.2"/>` + S.text(P.r - 6, P.Y(90) - 5, '90°：侧过来了，推力不再托住重量', 'sv-s bad', 'end');
  if (Ns.flip) { const p = Ns.out[Ns.out.length - 1]; b += `<circle cx="${P.X(p[0])}" cy="${P.Y(Math.min(p[1], 180))}" r="6" class="sv-fill-bad"/>` + S.text(P.X(p[0]) + 10, P.Y(Math.min(p[1], 170)) + 22, `${f(Ns.flip)} s 翻过 90°`, 'sv-s bad', 'start'); }
  return { svg: S.svg(640, 254, b, '线性模型和真飞机的倾角对比'), Ls, Ns };
}

/* ---------- page 10: LQR vs MPC ---------- */
const figMPC = S.svg(660, 250,
  pop(`<rect x="6" y="20" width="310" height="214" rx="10" class="sv-box"/>`, 0.1) + S.text(161, 46, 'LQR（这一章）', 'sv-t') +
  ln(30, 92, 296, 92, 'acc', { d: 0.3 }) + S.text(30, 82, '现在', 'sv-s', 'start') + S.text(292, 82, '一直到无穷远', 'sv-s', 'end') +
  S.text(161, 126, '没有约束：推力、倾角随便要', 'sv-s') + S.text(161, 150, '离线解一次 Riccati', 'sv-s') + S.text(161, 174, '→ 一张固定的 K', 'sv-n') +
  S.text(161, 210, '每拍只做 u = −Kx（一次乘法）', 'sv-s acc') +
  pop(`<rect x="344" y="20" width="310" height="214" rx="10" class="sv-box hl"/>`, 0.4) + S.text(499, 46, 'MPC（第 16 章）', 'sv-t') +
  ln(368, 92, 560, 92, 'acc', { d: 0.6, noHead: true }) + [0, 1, 2, 3, 4, 5, 6].map(i => `<circle cx="${368 + i * 32}" cy="92" r="3.5" class="sv-fill-acc"/>`).join('') +
  S.text(368, 82, '现在', 'sv-s', 'start') + S.text(560, 82, '1 s 后', 'sv-s', 'end') +
  `<path d="M570 74 Q 600 120 630 74" class="sv-l-warn" style="fill:none;stroke-width:2"/>` + S.text(600, 128, '终点代价', 'sv-s warn') + S.text(600, 144, '= LQR 的 xᵀPx', 'sv-s warn') +
  `<rect x="368" y="160" width="192" height="12" class="sv-fill-bad" opacity=".25"/>` + S.text(464, 188, '约束：推力 0–52.4 N、倾角上限、墙', 'sv-s bad') +
  S.text(499, 214, '每一拍重新解一遍', 'sv-s acc'),
  'LQR：无穷长、无约束、离线一次；MPC：有限视界、带约束、每拍重解，终点用 LQR 的代价');

/* ---------- page 11: PX4's cascade is a K too ---------- */
const CASK = [1.2 * 3 * 8 / GR, 3 * 8 / GR, 8];
const figReal = S.svg(660, 220,
  S.text(165, 22, '级联（第 8 章的课程增益）', 'sv-t') + S.text(495, 22, 'LQR（Bryson 权重）', 'sv-t') +
  ['位置 x', '速度 v', '倾角 θ'].map((n, i) => S.text(14, 70 + i * 44, n, 'sv-s', 'start')).join('') +
  CASK.map((v, i) => S.box(90, 50 + i * 44, 150, 34, f(v, 2), '', 'px')).join('') +
  K3.map((v, i) => S.box(420, 50 + i * 44, 150, 34, f(v, 2), '', 'hl')).join('') +
  S.text(165, 200, '位置、速度、姿态 3 个环各调各的，拼出 K', 'sv-s') + S.text(495, 200, '写下“能容忍多少”，一次算出整张 K', 'sv-s'),
  '级联和 LQR 都是 u = −Kx，只是 K 的来历不同');

el.innerHTML = `
<div id="hook"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>“状态”是什么？为什么第 7 章的 PD 就是 u = −Kx？</li>
<li>LQR（线性二次调节器）怎么用“误差的账”和“力气的账”一次算出所有增益？两本账的价格怎么定？</li>
<li>LQR 什么时候靠得住、什么时候不行？它和 MPC（模型预测控制，第 16 章）是什么关系？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c4">第 4 章</a> 模型与仿真 · <a href="#c7">第 7 章</a> PID · <a href="#c8">第 8 章</a> 级联与倾角 · <a href="#c9">第 9 章</a> 稳定性</p>

<h2>状态：预测未来的最少信息</h2>
<p class="lead1">要说出飞机下一刻在哪，只知道“现在在哪”够吗？</p>
<div id="prState"></div>
<div id="figState">${K.fig(figState(false), '两架飞机此刻都在 1.2 m 高。蓝色箭头是速度。')}</div>
<div class="formula">${tex('x = \\begin{bmatrix} \\text{位置} \\\\ \\text{速度} \\end{bmatrix} = \\begin{bmatrix} 1.2\\ \\text{m} \\\\ 0.4\\ \\text{m/s} \\end{bmatrix}')}</div>
<p>能算出未来所需的最少几个数，叫<span class="term">状态</span>，记作 x。几个数排成一列，叫<span class="term">向量</span>。<a href="#c4">第 4 章</a>的仿真器每一步就是拿位置、速度往前推。</p>
${K.more('展开：为什么不用加速度？其他轴呢？', `<p>加速度不用放进状态：它由此刻的推力（动作）决定，不是“记忆”。位置和速度是“攒”出来的：速度攒成位置，加速度攒成速度，所以要记住它们。</p>
<p>整架飞机的状态更多：3 个位置、3 个速度、姿态（<a href="#c2">第 2 章</a>）、3 个角速度，共 12 个数（姿态用 3 个角时）。这一章先看一个方向的两个数，后面再加一个倾角。</p>`)}

<h2>状态怎么往前走</h2>
<p class="lead1">一个公式写出“状态的变化率 = 现在的状态 + 动作”。</p>
<div class="formula" id="fxModel">${tex(TX_MODEL)}</div>
${K.fig(figChain, '把鼠标停在公式右边的两行上，对应的那段链会亮。')}
<p>字母上的一点（ė、v̇）读作“变化率”：每秒变多少。e = 高度 − 目标，u = 前馈 m·g 之外多要的加速度（<a href="#c7">第 7 章</a>）。</p>
<p>方括号里的数表叫<span class="term">矩阵</span>。矩阵乘一列数：表的每一行和这列数逐个相乘再相加。A 的第一行 [0, 1] 乘 [e, v] 得 0·e + 1·v = v，第二行 [0, 0] 得 0；再加上 B·u = [0, u]。合起来就是右边两行：位置的变化率 = 速度，速度的变化率 = u。所以表 A 说“状态自己怎么变”，表 B 说“动作推哪一格”。</p>
<p>每一项都只是“某个数 × 某个量”（没有平方、sin 这些），这样的模型叫<span class="term">线性模型</span>。</p>
${K.more('展开：用数字推一步', `<p>用<a href="#c4">第 4 章</a>的欧拉法推 0.01 s：现在高 1.2 m、速度 0.4 m/s、u = 0.2 m/s²，则高度 1.2 + 0.4 × 0.01 = 1.204 m，速度 0.4 + 0.2 × 0.01 = 0.402 m/s。</p>
<p>真实飞机不完全是线性的（见“想平移先倾斜”一页和<a href="#c11">第 11 章</a>）。</p>`)}

<h2>PD 就是 u = −Kx</h2>
<p class="lead1">状态反馈：把状态的每一格乘一个增益，加起来，取负。</p>
<div class="formula" id="fxU">${tex(TX_U)}</div>
<div id="stLoop"></div>
<p>为什么取负：这里 e = 高度 − 目标，飞低了 e 为负，这时要往上推（u 为正），所以 u 和 e 反号。<a href="#c7">第 7 章</a>的误差写成“目标 − 测量”，正好差一个负号，结果完全一样。K 这一行数叫<span class="term">增益矩阵</span>（这里只有一行两格）。</p>
${K.more('展开：级联也是一张 K', `
<p><a href="#c8">第 8 章</a>的级联（位置 P → 速度 P → 姿态 P）展开以后，也是“每个状态乘一个数再相加”，只是这些数由几个环的增益相乘拼出来（见“在真实系统里”一页）。状态反馈的意思就是：<b>动作只看当前状态</b>。</p>`)}

<h2>想平移先倾斜：三个状态</h2>
<p class="lead1">水平方向要先歪机身才能走（第 8 章），状态里就得加上倾角 θ。</p>
<div class="formula" id="fxTilt">${tex(TX_TILT)}</div>
<div id="tilt"></div>
<p>为什么是 g·tanθ：机身倾斜 θ，推力的竖直部分托住重量（T·cosθ = m·g），水平部分 T·sinθ 就推出 g·tanθ 的加速度（<a href="#c3">第 3 章</a>）。θ 用<span class="term">弧度</span>：180° = π ≈ 3.14 弧度，1 弧度 ≈ 57.3°。</p>
<p>把弯曲线 g·tanθ 在 θ = 0 附近换成直线 g·θ，叫<span class="term">线性化</span>：只在<b>悬停附近、倾角小</b>时准。10° 时少算 1.0%，30° 时 9.3%，45° 时 21.5%（拖滑块看）。于是水平方向的状态 x = [位置, 速度, 倾角]，动作 u = 机身转动的角速度（<a href="#c6">第 6 章</a>的 CTBR：总推力 + 机身角速度指令）。</p>
${K.more('展开：三个状态的 A、B', `<div class="formula">${tex('\\begin{bmatrix} \\dot x \\\\ \\dot v \\\\ \\dot \\theta \\end{bmatrix} = \\begin{bmatrix} 0 & 1 & 0 \\\\ 0 & 0 & g \\\\ 0 & 0 & 0 \\end{bmatrix} \\begin{bmatrix} x \\\\ v \\\\ \\theta \\end{bmatrix} + \\begin{bmatrix} 0 \\\\ 0 \\\\ 1 \\end{bmatrix} u')}</div>
<p>线性化的误差：10° 时少算 1.0%，20° 时 4.1%，30° 时 9.3%，45° 时 21.5%。这里还假设高度不变（推力自动加到 m·g ÷ cosθ）、PX4 的角速度环说到就到。</p>
<p>这正是<a href="#c8">第 8 章</a>那条“力矩 → 角速度 → 倾角 → 加速度 → 速度 → 位置”的链，只是从角速度开始。第 8 章说只看位置的 PD 稳不住这条链；把倾角也放进状态一起反馈，就能稳住。</p>`)}

<h2>选 K：误差和力气的账</h2>
<p class="lead1">K 越大回得越快，但动作越猛。LQR 让你给两本账定价，再算出最省的 K。</p>
<div class="formula" id="fxJ">${tex(TX_J)}</div>
<p>J 是总分，越小越好：从现在起一直加到很久以后（∫ 读作“积分”，意思是随时间累加；下标 0 = 现在，上标 ∞ = 无穷远），每一刻的误差平方乘价格 q，动作平方乘价格 r，全加起来。q<sub>1</sub>、q<sub>2</sub> 合起来叫 <b>Q</b>（误差的价格表），r 叫 <b>R</b>（力气的价格）。</p>
<p>给定价格，找出让 J 最小的 K，这就是 <span class="term">LQR</span>（Linear Quadratic Regulator，线性二次调节器）：<b>线性</b>模型 + <b>二次</b>（平方）代价 + 把状态<b>调节</b>回目标。</p>
${K.fig(figBills(), '从低 0.5 m 出发，用第 7 章的 PD。橙色面积 ≈ 误差账，蓝色面积 ≈ 力气账。')}
<div id="prR"></div>
${K.more('展开：为什么用平方；LQR 的来历', `<p>LQR 1960 年由 Kalman 提出。∫…dt 就是<a href="#c7">第 7 章</a>积分项那块面积。用平方是因为：正负误差一样坏；大误差比小误差坏得多（误差翻倍，账翻四倍）；平方让数学上能求出精确解。</p>
<p>只有比值要紧：Q、R 一起乘 10，K 不变。</p>`)}

<h2>Riccati：一张代价地图</h2>
<p class="lead1">把“从这里出发，最少还要付多少分”画成地图，K 就是一路下山的推法。</p>
<div id="map"></div>
<div class="formula" id="fxP">${tex(TX_P)}</div>
<p>V(x) 读作“从状态 x 出发，以后最少还要付多少分”。P 是一张 2×2 的数表 [[p₁, p₂], [p₂, p₃]]，xᵀPx 展开就是 p₁e² + 2p₂ev + p₃v²（ᵀ 叫转置：把竖着的一列数横过来写）。</p>
<p>P 由 <span class="term">Riccati 方程</span>（以数学家 Riccati 命名）解出：给定 A、B 和价格，它算出 P，具体形式见下面的展开。r⁻¹ 就是 1/r；B 只推速度那一格，所以 K = r⁻¹BᵀP 在这里就是“P 的第二行 ÷ r”。</p>
<p>例子：第 7 章的 PD 对应 P = [[24, 6], [6, 4]]，K = [6, 4]；从低 0.5 m 出发最少总分 24 × 0.5² = <b>6.00</b>。</p>
${K.more('展开：Riccati 方程和两状态的解（想深入的同学）', `<div class="formula">${tex('A^{\\top}P + PA - P B R^{-1} B^{\\top} P + Q = 0')}</div>
<p>直觉：“现在的分数下降速度”= “这一瞬间要付的账”。把这句话对所有状态都成立写出来，就是上面的方程。对这一章的两状态模型，写开是三个普通方程：</p>
<p>−p<sub>2</sub>² / r + q<sub>1</sub> = 0，p<sub>1</sub> − p<sub>2</sub> p<sub>3</sub> / r = 0，2p<sub>2</sub> − p<sub>3</sub>² / r + q<sub>2</sub> = 0</p>
<p>所以 p<sub>2</sub> = √(q<sub>1</sub> r)，p<sub>3</sub> = √(r (q<sub>2</sub> + 2p<sub>2</sub>))，p<sub>1</sub> = p<sub>2</sub> p<sub>3</sub> / r，K = [p<sub>2</sub>, p<sub>3</sub>] / r。代入 q<sub>1</sub> = 36、q<sub>2</sub> = 4、r = 1：p<sub>2</sub> = 6，p<sub>3</sub> = 4，K = [6, 4]，正是第 7 章的 PD；也就是说，第 7 章手调的 PD 恰好是这组价格下“最省”的。</p>
<p>只罚位置（q<sub>2</sub> = 0）时，k<sub>d</sub> = √(2k<sub>p</sub>)，闭环的<span class="term">阻尼比</span>（衡量“晃不晃”的数，<a href="#c9">第 9 章</a>）总是 0.707，不论 q<sub>1</sub>、r 多大。</p>
<p>状态多了就没有现成公式，用数值方法解（MATLAB 的 lqr、Python 的 scipy.linalg.solve_continuous_are）。一种直观的解法：从“终点不再付账”（P = 0）开始，一步一步往回推，P 会收敛到一个固定值，这就是“无穷长时间”的解；第 16 章的 MPC 只往回推有限几步。</p>`)}

<h2>用数字走一遍：Bryson 法则</h2>
<p class="lead1">价格怎么定？先问自己每样能容忍多少。</p>
<div id="walk"></div>
${K.more('展开：Bryson 法则', `<p><span class="term">Bryson 法则</span>（Bryson &amp; Ho 1975）：每个状态、每个动作的权重取 1 ÷（能容忍的最大值）²。这样每一项在“刚好到容忍值”时都贡献 1 分，单位不同的量（米、米每秒、米每二次方秒）被换算到同一把尺子上。它只是一个起点：算出来以后看响应，再按需要把某一项的容忍值改小（更在乎）或改大。</p>`)}

<h2>动手：Q / R 调参台</h2>
<div id="d10"></div>

<h2>大动作：保证失效</h2>
<p class="lead1">LQR 对线性模型保证稳定（推开后一定回得来）。真飞机离悬停太远，保证就不算数了。</p>
<div id="prBig"></div>
<div id="big"></div>
<p>拖滑块从 0.5 m 慢慢加到 5 m，看虚线（线性模型）和实线（真飞机）什么时候分开。原因：线性模型里一切成比例，离得越远就要求倾得越多，倾多少都行。真飞机不行：最大推力只有 52.4 N，倾角超过约 59° 就托不住重量；推力沿机身，倾过 90° 就开始往下推。</p>
${K.more('展开：保证的是什么；为什么会失效', `<p><b>保证</b>：对线性模型、状态测得准、没有延迟时，只要模型“能被控制”、R 大于 0，LQR 闭环一定<span class="term">稳定</span>（被推开后会回到目标，<a href="#c9">第 9 章</a>）。它还自带余量：增益放大任意倍、缩小到一半，相位多滞后 60°（第 9 章的相位裕度）都还稳。</p>
<p><b>失效的原因</b>（上面说了 ①②）：① tanθ ≠ θ，大倾角时线性模型算错；② 推力有上限（52.4 N）：倾角超过约 59° 就托不住重量，开始掉高；③ 角速度有上限（PX4 出厂 MC_PITCHRATE_MAX = 220°/s）；④ 真实系统有延迟（<a href="#c4">第 4 章</a>电机约 30 ms）和测量噪声。实际做法：给参考轨迹限速限倾角（<a href="#c13">第 13 章</a>）；先把非线性抵消掉再用线性控制（<a href="#c11">第 11 章</a> NDI）；或者直接在旋转上设计（<a href="#c12">第 12 章</a> SE(3)）。</p>
<p>这一页的模型：三个状态的 LQR（Bryson 权重：0.1 m、0.5 m/s、0.2 rad、1 rad/s，K = [10.0, 5.19, 11.26]）；真飞机 = 水平加速度用 推力·sinθ ÷ m，推力 = m·g ÷ cosθ 但不超过 52.4 N，角速度不超过 220°/s。</p>`)}

<h2>MPC = LQR + 约束 + 有限视界</h2>
<p class="lead1">LQR 不知道电机有上限。MPC（Model Predictive Control，模型预测控制）把上限写进问题，只往前看一段时间（叫<span class="term">视界</span>），每拍重算。</p>
<p>“上限”在控制里叫<span class="term">约束</span>：推力 0–52.4 N、倾角不超过某个值、不能撞墙……。“每拍”= 控制器每算一次（比如每 20 ms）。</p>
${K.fig(figMPC, '左：一次算好、永远用同一张 K。右：只往前看 1 s，带约束，每拍重解；终点之后的事交给 LQR 的代价地图。')}
<div id="tlNext"></div>
${K.more('展开：两者到底差在哪', `<ul><li><b>有限视界</b>（预测时域）：只往前看一段（比如 1 s），所以每拍都要重新算。终点代价用 LQR 的 x<sup>T</sup>Px，替“视界之后”打分，让短视界也不短视。</li>
<li><b>约束</b>：推力、倾角、角速度的上下限，甚至“不能撞墙”。没有约束时，MPC 每拍做的就是一次有限步的 Riccati 反推，结果接近 LQR。</li>
<li><b>代价</b>：MPC 每拍要解一个优化问题，比一次矩阵乘法贵得多；<a href="#c16">第 16 章</a>细讲。</li></ul>`)}

<h2>在真实系统里</h2>
<p class="lead1">PX4 不用 LQR，用的是级联 P / PID；但它展开后也是一张 K。</p>
${K.fig(figReal, '同一个三状态模型（u = 角速度指令）：级联的 K 由第 8 章的增益 1.2、3、8 拼出；LQR 的 K 由权重算出。')}
<p>把第 8 章三个环的公式一层层代进去，得到 u = −(2.94 x + 2.45 v + 8 θ)：也是“每个状态乘一个数再相加”。两者的区别只在 K 从哪来：级联一环一环手调，LQR 写下“能容忍多少”一次算出。</p>
${K.more('展开：怎么从级联算出这张 K', `<p>第 8 章的课程级联：速度目标 = 1.2 × (−x)，加速度 = 3 × (速度目标 − v)，倾角目标 ≈ 加速度 ÷ g，角速度指令 = 8 × (倾角目标 − θ)。全部展开：u = −(1.2·3·8/g · x + 3·8/g · v + 8 · θ) = −(2.94 x + 2.45 v + 8 θ)。</p>
<p>级联的好处是每个环能单独调、单独限幅（<a href="#c8">第 8 章</a>）；LQR 的好处是所有增益一起算、自带稳定保证。研究里常把 LQR 用在悬停附近的四旋翼上（如 Bouabdallah 等 2004 把 PID 和 LQ 在同一架小四旋翼上对比）。</p>`)}
${K.ours('', '')}

<h2>记住三件事 + 小测验</h2>
<div id="tlKey"></div>
<div id="q10"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>R. E. Kalman, 1960. Contributions to the theory of optimal control. <i>Boletín de la Sociedad Matemática Mexicana</i> 5:102–119. LQR 的出处。</li>
<li>B. D. O. Anderson, J. B. Moore, 1990. <i>Optimal Control: Linear Quadratic Methods</i>. Prentice Hall（Dover 2007 重印）。LQR、Riccati 方程和稳定余量的标准教材。</li>
<li>A. E. Bryson, Y.-C. Ho, 1975. <i>Applied Optimal Control</i>. Hemisphere. Bryson 法则的出处。</li>
<li>K. J. Åström, R. M. Murray, 2008（第 2 版 2021）. <i>Feedback Systems</i>. Princeton University Press. “状态反馈”一章从零讲 u = −Kx 和 LQR，作者主页可免费下载。</li>
<li>S. Bouabdallah, A. Noth, R. Siegwart, 2004. PID vs LQ control techniques applied to an indoor micro quadrotor. <i>IEEE/RSJ IROS</i>. 同一架四旋翼上 PID 和 LQ 的对比。</li>
</ul>
<p class="credits"><b>素材来源：</b>封面 3D 模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）。图标：Tabler Icons（MIT）。公式排版：KaTeX（MIT）。</p>`;

if (K.texAll) K.texAll(el);

/* ---------- page 0: cover ---------- */
if (K.hook) K.hook(el.querySelector('#hook'), {
  title: '第 10 章 · 状态反馈与 LQR',
  lead: '把该看的量排成一列，乘一张增益表。',
  stats: [{ v: 2, unit: '个数', label: '一个方向的状态' }, { v: 2, unit: '个增益', label: 'K = [kp, kd]' },
    { v: 3, unit: '个价格', label: 'q₁、q₂、r' }, { v: 1, unit: '个方程', label: 'Riccati 解出 K' }],
  visual: 'x500' });

/* ---------- page 1: predict, then the reveal figure ---------- */
if (K.predict) K.predict(el.querySelector('#prState'), { q: '两架飞机此刻都在 1.2 m 高。只知道这一点，能说出 0.5 秒后它们各在哪吗？',
  options: ['能：都还在 1.2 m', '能：都会上升到 1.4 m', '不能：还要知道它们的速度', '不能：还要知道电池电压'], answer: 2,
  hint: '一个往上走、一个往下走，高度相同，下一刻会一样吗？',
  reveal: '<p>对：甲以 +0.4 m/s 上升，0.5 s 后约 1.2 + 0.2 = 1.40 m；乙在 1.00 m。位置相同、速度不同，未来就不同；电池电压影响的是推力上限，不是“下一刻在哪”。</p>',
  onReveal: () => { el.querySelector('#figState').innerHTML = K.fig(figState(true), '位置 + 速度：两个数就能推出未来（假设这 0.5 s 里不加速）。'); } });

/* ---------- page 2: model formula linked to the chain ---------- */
if (K.link) K.link(el.querySelector('#fxModel'), { r1: '.c-r1', r2: '.c-r2' });

/* ---------- page 3: the loop, staged ---------- */
const stage = (sel, o) => K.stage ? K.stage(el.querySelector(sel), o) : (el.querySelector(sel).innerHTML = K.fig(o.svg, ''));
stage('#stLoop', { title: '第 7 章的那一刻，用状态反馈再算一遍', svg: figLoop, steps: [
  { t: '<b>状态</b>：目标 1.5 m，现在 1.2 m，所以 e = 1.2 − 1.5 = −0.3 m；正以 0.4 m/s 上升。', on: ['.n-x'] },
  { t: '<b>乘增益表</b>：K = [6, 4]（第 7 章的 K<sub>p</sub>、K<sub>d</sub>）。6 × (−0.3) + 4 × 0.4 = −0.2。', on: ['.n-k', '.a-x'], dot: '.a-x line' },
  { t: '<b>取负</b>：u = +0.2 m/s²。和第 7 章一步步算的 P 项 +1.8、D 项 −1.6 之和完全一样。', on: ['.a-u', '.n-plant'], dot: '.a-u line' },
  { t: '<b>再测</b>：飞机动了，状态变了，下一拍再乘同一张 K。', on: ['.a-fb', '.n-x'], dot: '.a-fb polyline' },
] });
if (K.link) K.link(el.querySelector('#fxU'), { k: '.n-k', kp: '.n-k', kd: '.n-k' });

/* ---------- page 4: tilt slider ---------- */
{
  const box = el.querySelector('#tilt');
  const fig = K.h(`<figure class="svgfig"><div class="lv">${figTilt(20)}</div><figcaption>拖滑块改倾角。青色是真实的 g·tanθ，橙色虚线是线性模型的 g·θ：角度越大，差得越多。</figcaption></figure>`);
  box.appendChild(fig);
  let lnk = null;
  const lk = () => { if (lnk && lnk.clear) lnk.clear(); lnk = K.link ? K.link(el.querySelector('#fxTilt'), { tx: '.tX', tl: '.tX' }) : null; };
  lk();
  K.slider(K.box(box, 'controls'), { id: 'c10-tilt', label: '倾角 θ', min: 0, max: 60, step: 1, value: 20, fmt: v => v + '°',
    on: v => { fig.querySelector('.lv').innerHTML = figTilt(v); glow(fig); lk(); } });
  glow(fig);
}

/* ---------- page 5: predict R x10 ---------- */
if (K.predict) K.predict(el.querySelector('#prR'), { q: '把力气的价格 r 从 1 提到 10（更在乎省力），算出来的 K 会怎样？',
  options: ['K 变大，回得更快', 'K 变小，回得更慢、动作更轻', 'K 不变，价格只影响分数', 'K 变成负数'], answer: 1,
  hint: '力气变贵了，最省钱的做法是多用力还是少用力？',
  reveal: box => { box.innerHTML = K.fig(figThree(), `r = 10：K 从 [6, 4] 变成 [${f(RK[2].L.K[0])}, ${f(RK[2].L.K[1])}]，力气账从 ${f(bills(C7.K, 36, 4, 1, -0.5).U, 2)} 降到 ${f(bills(RK[2].L.K, 36, 4, 10, -0.5).U, 2)}，误差账变大。K 不会变成负数：那样会往反方向推。`); glow(box); } });

/* ---------- page 6: clickable cost map ---------- */
{
  const box = el.querySelector('#map');
  const fig = K.h(`<figure class="svgfig"><div class="lv"></div><figcaption>点图里任意一点当作起点：横轴是位置误差，竖轴是速度。</figcaption></figure>`);
  box.appendChild(fig);
  let lnk = null;
  const draw = st => {
    fig.querySelector('.lv').innerHTML = figMap(st); glow(fig);
    if (lnk && lnk.clear) lnk.clear();
    lnk = K.link ? K.link(el.querySelector('#fxP'), { pm: '.lv polyline.sv-l-warn', kk: '.lv polyline.sv-l-acc' }, box) : null;
    const svg = fig.querySelector('svg'); svg.style.cursor = 'crosshair';
    svg.addEventListener('click', ev => {
      const p = svg.createSVGPoint(); p.x = ev.clientX; p.y = ev.clientY; const m = svg.getScreenCTM(); if (!m) return;
      const q = p.matrixTransform(m.inverse()); if (q.x < 60 || q.x > 470 || q.y < 20 || q.y > 300) return;
      draw([+(PH.x[0] + (q.x - 60) / 410 * 1.2).toFixed(2), +(PH.y[0] + (300 - q.y) / 280 * 2.4).toFixed(2)]);
    });
  };
  draw([-0.5, 0]);
}

/* ---------- page 7: Bryson walkthrough ---------- */
K.steps(el.querySelector('#walk'), { title: '悬停高度轴：从“能容忍多少”到 K', steps: [
  { svg: figBry(0), t: '先问能容忍多少：位置差 <b>0.1 m</b>、速度 <b>0.5 m/s</b>、额外加速度 <b>3 m/s²</b>（挑的温和值）。' },
  { svg: figBry(1), t: 'Bryson 法则：权重 = 1 ÷ 容忍值²，得 q₁ = <b>100</b>、q₂ = <b>4</b>、r = <b>0.111</b>。' },
  { svg: figBry(2), t: `解 Riccati（两个状态有现成公式，见上一页的展开；不看推导也行）：p₂ = <b>${f(BRY.P[0][1])}</b>，p₃ = <b>${f(BRY.P[1][1], 3)}</b>。` },
  { svg: figBry(3), t: `增益 K = [p₂, p₃] ÷ r = [<b>${f(BRY.K[0], 1)}</b>, <b>${f(BRY.K[1], 2)}</b>]：一个 k<sub>p</sub> = 30、k<sub>d</sub> = 9.8 的 PD。` },
  { svg: figBryThrust, t: `检查：差 0.1 m 时 u = 30 × 0.1 = <b>3.0 m/s²</b>，推力 <b>${f(MASS * (GR + 3), 1)} N</b>，占最大 <b>${f(MASS * (GR + 3) / TMX * 100, 0)}%</b>。` },
  { svg: figBryResp, t: `结果：从低 0.1 m 出发，<b>${f(bryT2)} s</b> 回到 2 mm 以内，最多冲过 <b>${f(bryOS)} mm</b>，几乎不过冲。` },
] });

/* ---------- page 8: the Q / R bench ---------- */
const d = K.demo(el.querySelector('#d10'), '动手', 'Q / R 调参台：从低 0.5 m 回到目标',
  '先点“第 7 章的 PD”，再把“力气价格 r”往右拉到 10、往左拉到 0.1，看 K、两本账和推力怎么变；最后拖“把 K 乘一个系数”，看总分 J 是不是在 1 倍时最小。');
const figBox = K.box(d, 'lv');
const tl = K.telemetry ? K.telemetry(d, [
  { key: 'k1', label: '位置增益 kp', unit: '/s²', fmt: v => v.toFixed(2) },
  { key: 'k2', label: '速度增益 kd', unit: '/s', fmt: v => v.toFixed(2) },
  { key: 'J', label: '总分 J', unit: '', fmt: v => v.toFixed(2) },
  { key: 'T', label: '最大推力', unit: '%', fmt: v => v.toFixed(0), bar: [0, 150], warn: v => v > 100 ? 'bad' : v > 85 ? 'warn' : 'ok' },
  { key: 't2', label: '进入 ±2 cm', unit: 's', fmt: v => isFinite(v) ? v.toFixed(2) : '> 8' },
]) : null;
const ctl = K.box(d, 'controls');
const lg = v => Math.pow(10, v), fq = v => { const x = lg(v); return x >= 10 ? x.toFixed(0) : x >= 1 ? x.toFixed(1) : x.toFixed(2); };
let busy = false;
const sQ1 = K.slider(ctl, { id: 'c10-q1', label: '误差价格 q₁（位置）', min: -1, max: 3, step: 0.001, value: Math.log10(36), fmt: fq, on: () => redraw() });
const sQ2 = K.slider(ctl, { id: 'c10-q2', label: '误差价格 q₂（速度）', min: 0, max: 50, step: 0.5, value: 4, fmt: v => v.toFixed(1), on: () => redraw() });
const sR = K.slider(ctl, { id: 'c10-r', label: '力气价格 r', min: -2, max: 2, step: 0.001, value: 0, fmt: fq, on: () => redraw() });
const sKap = K.slider(ctl, { id: 'c10-kap', label: '把 K 乘一个系数（1 = LQR 算出的）', min: -0.5, max: 0.5, step: 0.01, value: 0, fmt: v => '× ' + lg(v).toFixed(2), on: () => redraw() });
const pr = K.box(ctl, 'btnrow');
const preset = (q1, q2, r) => { busy = true; sQ1.set(Math.log10(q1)); sQ2.set(q2); sR.set(Math.log10(r)); sKap.set(0); busy = false; redraw(); };
K.btn(pr, '第 7 章的 PD', () => preset(36, 4, 1), 'primary');
K.btn(pr, '省力 r = 10', () => preset(36, 4, 10));
K.btn(pr, '激进 r = 0.1', () => preset(36, 4, 0.1));
K.btn(pr, 'Bryson（上一页那组）', () => preset(100, 4, 1 / 9));
const KAPS = Array.from({ length: 41 }, (_, i) => -0.5 + i * 0.025);
function redraw() {
  if (busy) return;
  const q1 = lg(sQ1.v), q2 = sQ2.v, r = lg(sR.v), kap = lg(sKap.v), L = lqr2(q1, q2, r), k = [L.K[0] * kap, L.K[1] * kap];
  const tr = resp(k, -0.5, 0, 8, 0.002, 10), bl = bills(k, q1, q2, r, -0.5), opt = bills(L.K, q1, q2, r, -0.5);
  const Tmax = Math.max(...tr.map(p => thrPct(p[3])));
  let t2 = 0; tr.forEach(p => { if (Math.abs(p[1]) > 0.02) t2 = p[0]; }); if (Math.abs(tr[tr.length - 1][1]) > 0.02) t2 = Infinity;
  const ref = resp(C7.K, -0.5, 0, 6, 0.002, 10), tr6 = tr.filter(p => p[0] <= 6);
  const A = plotXY(0, 0, 380, 230, { title: '高度（m）', x: [0, 6], y: [0.9, 1.7], xu: 's', xt: [0, 2, 4, 6], yt: [1, 1.25, 1.5],
    series: [{ pts: ptsOf(ref, 1, 1, 1.5), c: 'soft', dash: 1, label: '第 7 章' }, { pts: ptsOf(tr6, 1, 1, 1.5), c: 'acc', label: '现在' }], hl: [{ v: 1.5, c: 'warn', label: '目标' }] });
  const B = plotXY(380, 0, 380, 230, { title: '推力（占最大值 %）', x: [0, 6], y: [0, 160], xu: 's', xt: [0, 2, 4, 6], yt: [0, 51, 100, 150],
    series: [{ pts: tr6.map(p => [p[0], thrPct(p[3])]), c: Tmax > 100 ? 'bad' : 'b' }], hl: [{ v: 100, c: 'bad', label: '电机上限' }] });
  /* bills on a log axis + J(kappa) */
  const LX = v => 120 + (Math.log10(K.clamp(v, 1e-3, 1e3)) + 3) / 6 * 230;
  const bar = (y, v, cls, lab) => `<rect x="120" y="${y}" width="${(LX(v) - 120).toFixed(1)}" height="16" rx="3" class="${cls}" opacity=".75"/>` + S.text(114, y + 13, lab, 'sv-s', 'end') + S.text(LX(v) + 5, y + 13, v < 0.01 ? v.toExponential(1) : f(v, v < 10 ? 3 : 1), 'sv-n', 'start');
  let C = S.text(10, 16, '两本账（对数刻度：每格 ×10）', 'sv-t', 'start') +
    [-3, -2, -1, 0, 1, 2, 3].map(e => `<line x1="${LX(lg(e))}" y1="26" x2="${LX(lg(e))}" y2="112" class="sv-l-grid"/>` + S.text(LX(lg(e)), 126, e === 0 ? '1' : '10' + (e < 0 ? '⁻' : '') + '⁰¹²³'[Math.abs(e)], 'sv-s')).join('') +
    bar(34, bl.E, 'sv-fill-warn', '误差 ∫e²dt') + bar(62, bl.U, 'sv-fill-b', '力气 ∫u²dt') + bar(90, bl.J, 'sv-fill-acc', '总分 J');
  const Js = KAPS.map(e => [e, bills([L.K[0] * lg(e), L.K[1] * lg(e)], q1, q2, r, -0.5).J / opt.J]);
  const Pk = plotXY(380, 0, 380, 150, { title: '总分 J ÷ 最小值（横轴：K 乘的系数）', x: [-0.5, 0.5], y: [0.9, 2], xt: [], yt: [1, 1.5, 2], series: [{ pts: Js, c: 'acc' }] });
  C += Pk.b + [[-0.5, '×0.32', 'start'], [0, '×1', 'middle'], [0.5, '×3.2', 'end']].map(([e, t, an]) => S.text(Pk.X(e), Pk.b2 + 15, t, 'sv-s', an)).join('') +
    `<circle cx="${Pk.X(sKap.v)}" cy="${Pk.Y(bl.J / opt.J)}" r="5" class="sv-fill-warn"/>` + S.text(Pk.X(0), Pk.t + 14, '最低点在 ×1', 'sv-s acc');
  figBox.innerHTML = S.svg(760, 230, A.b + B.b, '高度和推力响应') + S.svg(760, 150, C, '两本账和总分');
  figBox.querySelectorAll('svg').forEach(s => K.glow && K.glow(s));
  if (tl) tl.set({ k1: k[0], k2: k[1], J: bl.J, T: Tmax, t2 });
}
redraw();
d.appendChild(K.h('<p class="try" data-chip="试一试">你应该看到：① r 拉到 10，两个增益都变小，推力峰值变低，回得慢（误差账大、力气账小）；② r 拉到 0.1，回得快，但推力峰值超过 100%（变红）；③ 系数拖离 ×1（往左或往右），右下的总分 J 都变大：LQR 的 K 正是总分最低的那一张。</p>'));
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只有竖直一个方向，模型是线性的双积分器（e 的变化率 = v，v 的变化率 = u），m·g 由前馈托住；控制器读到的是准确的状态，没有噪声和延迟；电机说到就到，<b>推力没有上限</b>（超过 100% 的部分是线性模型“以为”能做到的，真飞机做不到）；起点低 0.5 m、静止。两本账和总分 J 用闭环的精确公式算出（不是数值累加），曲线用 2 ms 一步离散仿真。');

/* ---------- page 9: big moves ---------- */
{
  const box = el.querySelector('#big');
  const fig = K.h(`<figure class="svgfig"><div class="lv"></div><figcaption></figcaption></figure>`);
  box.appendChild(fig);
  const set = v => {
    const r = figBig(v); fig.querySelector('.lv').innerHTML = r.svg; glow(fig);
    fig.querySelector('figcaption').innerHTML = `线性模型以为最多倾 <b>${f(r.Ls.thMax, 0)}°</b>；真飞机` + (r.Ns.flip ? `<b class="bad">在 ${f(r.Ns.flip)} s 翻过 90°，失控</b>。` : `最多倾 <b>${f(r.Ns.thMax, 0)}°</b>` + (r.Ns.zLoss > 0.01 ? `，推力顶到上限，<b>掉高 ${f(r.Ns.zLoss, 1)} m</b>。` : '，和线性模型几乎一样。'));
  };
  const sD = K.slider(K.box(box, 'controls'), { id: 'c10-big', label: '往前挪多远（同一张 K）', min: 0.2, max: 5, step: 0.1, value: 0.5, fmt: v => v.toFixed(1) + ' m', on: set });
  set(0.5);
  if (K.predict) K.predict(el.querySelector('#prBig'), { q: '同一张 K：往前挪 0.5 m 时最多倾 17°。挪 5 m（10 倍远）会怎样？',
    options: ['还是 17°，K 没变', '线性模型说要倾约 170°；真飞机照做也没事', '线性模型说要倾约 170°；真飞机做不到，会翻', '会自动限制在 45°'], answer: 2,
    hint: '线性模型里一切都成比例：距离 ×10，倾角也 ×10。真飞机倾过 90° 会怎样？',
    reveal: `<p>对：线性模型里倾角和距离成正比，算出约 170°。真飞机在 ${f(bigMove(5, true).flip)} s 就翻过 90°。“自动限在 45°”是 PX4 位置控制里额外加的限幅（第 8 章），LQR 本身没有。下面拖滑块从 0.5 m 慢慢加到 5 m。</p>`,
    onReveal: () => sD.set(5) });
}

/* ---------- page 10 / 12: tiles ---------- */
if (K.tiles) {
  K.tiles(el.querySelector('#tlNext'), [
    { title: '第 11 章：反馈线性化与 NDI', text: '先把 tanθ 这类非线性抵消掉，再用线性控制', href: '#c11', go: '去第 11 章' },
    { title: '第 12 章：几何控制 SE(3)', text: '不做小角度近似，大倾角也成立', href: '#c12', go: '去第 12 章' },
    { title: '第 16 章：模型预测控制', text: 'LQR + 约束 + 有限视界，每拍重解', href: '#c16', go: '去第 16 章' },
  ]);
  K.tiles(el.querySelector('#tlKey'), [
    { icon: 'list-check', title: '状态 + u = −Kx', text: '状态 = 推出未来的最少几个数；PD 就是 K = [kp, kd]。' },
    { icon: 'scale', title: '给两本账定价，Riccati 算出 K', text: 'Q 管误差，R 管力气；Bryson：权重 = 1 ÷ 容忍值²。' },
    { icon: 'alert-triangle', title: '保证只对线性模型', text: '倾到 90° 附近模型全错、会翻；MPC 加约束（第 16 章），反算和几何控制管非线性（第 11、12 章）。' },
  ]);
}

K.quiz(el.querySelector('#q10'), 'c10', [
  { q: '对一个方向（比如高度），“状态”最少要包含哪些量？', o: ['只要位置', '位置和速度', '位置、速度和电池电压', '只要速度'], a: 1,
    e: '高度相同、速度不同的两架飞机，0.5 s 后一个在 1.4 m、一个在 1.0 m，所以只有位置不够。加速度由此刻的动作决定，电池电压影响推力上限，都不是“推出下一刻在哪”必需的。', h: '回想“状态”那一页的两架飞机。' },
  { q: 'K = [6, 4]，状态 e = −0.3 m（低于目标）、v = 0.4 m/s。u = −Kx 等于多少？', o: ['+0.2 m/s²', '−0.2 m/s²', '+3.4 m/s²', '−3.4 m/s²'], a: 0,
    e: '6 × (−0.3) + 4 × 0.4 = −1.8 + 1.6 = −0.2，再取负得 +0.2 m/s²。忘了取负会得 −0.2；把两项都当正数相加会得 3.4。', h: '先算 6×(−0.3) + 4×0.4，最后别忘了负号。' },
  { q: '把力气价格 r 调大（更在乎省力），LQR 算出的 K 会怎样？', o: ['K 变小：回得更慢、动作更轻', 'K 变大：回得更快', 'K 不变', '闭环变得不稳定'], a: 0,
    e: 'r 从 1 到 10，K 从 [6, 4] 变成 [1.90, 2.05]，力气账变小、误差账变大。LQR 对任何正的 r 都给出稳定的 K（对线性模型），所以不会变得不稳定。', h: '力气变贵了，最省的做法是少用力。' },
  { q: '按 Bryson 法则，位置误差能容忍 0.1 m，位置权重 q₁ 取多少？', o: ['0.1', '10', '100', '0.01'], a: 2,
    e: '权重 = 1 ÷ 容忍值² = 1 ÷ 0.01 = 100。取 1 ÷ 0.1 = 10 是忘了平方；0.01 是把除法做反了。', h: '1 ÷（容忍值的平方）。' },
  { q: 'LQR 保证闭环稳定，这个保证在什么时候会失效？', o: ['从来不会失效', '离开悬停太远、模型不再线性时（大倾角、推力或角速度顶到上限）', '只要 Q 足够大就不会失效', '只要 r 足够大就不会失效'], a: 1,
    e: '保证只针对线性模型。往前挪 5 m 时线性模型要倾约 170°，真飞机推力托不住、在 0.4 s 翻过 90°。调大 Q 或 r 只改变 K，改变不了“模型不准”这件事。', h: '回想“大动作”那一页。' },
  { q: 'MPC 和 LQR 是什么关系？', o: ['两者没关系', 'MPC ≈ LQR + 约束 + 有限视界，每拍重算；终点常用 LQR 的代价', 'MPC 是 PID 的一种', 'LQR 是带约束的 MPC'], a: 1,
    e: '两者用同一种“误差 + 力气”的代价。LQR 看无穷远、没有约束、离线算一次 K；MPC 只看有限一段、把推力等上限写进去，所以每拍要重解。约束在 MPC 那边，不在 LQR 这边。', h: '谁知道电机有上限？' },
]);
} });

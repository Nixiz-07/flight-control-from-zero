/* 第 10 章 · 状态反馈与 LQR — film tour (engine: src/film.js; author manual: FILM_GUIDE.md; storyboard: storyboards/c10film.md).
   Content source: src/c10.js (readability-reviewed, fact-checked text, numbers, demos, quiz, K.more), storyboards/c10.md,
   tests_basics/c10b/numbers.js.  The ENGINE block below is copied verbatim from src/c10.js, so the film shows exactly the
   numbers node checked (tests_visual/films/c10/numbers_c10.js evals the block from THIS file).

   Numbers (recomputed in node, see storyboards/c10film.md): W 26.88 N, Tmax 52.41 N; u = −(6 × (−0.3) + 4 × 0.4) = +0.2 m/s²;
   LQR(q1 36, q2 4, r 1) = K [6, 4], P [[24, 6], [6, 4]] (chapter 7's PD); from 0.5 m low: J* = 6.00, ∫e² 0.115, ∫u² 1.125;
   r 0.1 / 1 / 10 -> K [18.97, 8.83] / [6, 4] / [1.90, 2.05], peak thrust 101 / 67 / 56 %, ±2 cm after 1.16 / 1.46 / 2.30 s;
   Bryson 0.1 m, 0.5 m/s, 3 m/s² -> q1 100, q2 4, r 0.111 -> p2 3.33, p3 1.089 -> K [30, 9.80]; 3 m/s² = 35.1 N = 67 %;
   0.84 s to ±2 mm, overshoot 0.19 mm; Bryson from 0.5 m -> 130 %; tanθ vs θ: 1.0 / 4.1 / 9.3 / 21.5 % at 10 / 20 / 30 / 45°;
   3-state K [10.0, 5.19, 11.26]; move 0.5 m -> 17° / 17°; 3 m -> linear 102°, real 75° and 1.7 m altitude loss; 5 m -> linear 170°,
   real flips past 90° after 0.41 s; cascade as K = [2.94, 2.45, 8]. */
(function () {
  const PI = Math.PI, ro = K.film.ro, up = K.film.up;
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

  const f = (v, d) => (+v).toFixed(d == null ? 2 : d), mn = s => String(s).replace(/^-/, '−');
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const ln = (x1, y1, x2, y2, c, w, dash) => `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" class="sv-l-${c}"${dash ? ' stroke-dasharray="5 4"' : ''}${w ? ` style="stroke-width:${w}"` : ''} marker-end="url(#AH-${c})"/>`;
  /* S.plot with its coordinate maps (same mapping as kit.js S.plot) */
  function plotXY(X0, Y0, W, H, o) {
    const l = X0 + 44, r = X0 + W - 8, t = Y0 + 26, b = Y0 + H - 26;
    const X = v => l + (v - o.x[0]) / (o.x[1] - o.x[0]) * (r - l), Y = v => b - (K.clamp(v, o.y[0], o.y[1]) - o.y[0]) / (o.y[1] - o.y[0]) * (b - t);
    return { b: S.plot(X0, Y0, W, H, o), X, Y, l, r, t, b2: b };
  }
  const ptsOf = (arr, i, sc, off) => arr.map(p => [p[0], (off || 0) + p[i] * (sc || 1)]);

  /* ---------------- reference numbers ---------------- */
  const C7 = lqr2(36, 4, 1);                               /* = chapter 7's PD: K = [6, 4] */
  const BRY = lqr2(1 / 0.01, 1 / 0.25, 1 / 9);              /* Bryson: 0.1 m, 0.5 m/s, 3 m/s² */
  const RS = [[0.1, '激进'], [1, '第 7 章的 PD'], [10, '省力']];
  const RK = RS.map(([r]) => ({ r, L: lqr2(36, 4, r) }));
  const thrPct = u => MASS * (GR + u) / TMX * 100;
  const BL7 = bills(C7.K, 36, 4, 1, -0.5), BL10 = bills(RK[2].L.K, 36, 4, 10, -0.5);
  const J05 = C7.P[0][0] * 0.25, J34 = C7.P[0][0] * 0.09 - 2 * C7.P[0][1] * 0.12 + C7.P[1][1] * 0.16;
  const BRYR = resp(BRY.K, -0.1, 0, 2, 0.001, 5);
  const bryT2 = (() => { let t2 = 0; BRYR.forEach(p => { if (Math.abs(p[1]) > 0.002) t2 = p[0]; }); return t2; })();
  const bryOS = Math.max(...BRYR.map(p => p[1])) * 1000;
  const BRYT = MASS * (GR + 3), BRYPCT = BRYT / TMX * 100;
  const peakT = k => Math.max(...resp(k, -0.5, 0, 8, 0.002, 10).map(p => thrPct(p[3])));
  const t2cm = k => { let t2 = 0; resp(k, -0.5, 0, 8, 0.002, 10).forEach(p => { if (Math.abs(p[1]) > 0.02) t2 = p[0]; }); return t2; };
  const BIG05 = bigMove(0.5, false), BIG05N = bigMove(0.5, true), BIG3 = bigMove(3, false), BIG3N = bigMove(3, true), BIG5 = bigMove(5, false), BIG5N = bigMove(5, true);
  const CASK = [1.2 * 3 * 8 / GR, 3 * 8 / GR, 8];
  const under = d => { const r = d * PI / 180; return (Math.tan(r) - r) / Math.tan(r) * 100; };
  const T20 = WT / Math.cos(K.rad(20)), A20 = GR * Math.tan(K.rad(20)), TH59 = K.deg(Math.acos(1 / 1.95));
  const vertN = s => s.tot * up(s)[2];
  const horzV = s => { const u = up(s); return [u[0], u[1], 0]; };
  const horzN = s => { const u = up(s); return s.tot * Math.hypot(u[0], u[1]); };

  /* ---------------- figures (all ≤ 560 units wide) ---------------- */
  /* two drones at the same height, opposite speeds (rev: show where they are 0.5 s later) */
  function figState(rev) {
    const y = z => 196 - (z - 0.9) * 300;
    const drone = (cx, vz, lab) => S.quad(cx, y(1.2), 0, 38, {}) +
      ln(cx + 58, y(1.2), cx + 58, y(1.2) - vz * 120, 'b', 2.5) + S.text(cx + 66, y(1.2) - vz * 60 + 4, `${vz > 0 ? '+' : '−'}0.4 m/s`, 'sv-nb', 'start') +
      S.text(cx, 22, lab, 'sv-t');
    const ghost = (cx, z) => rev ? `<g opacity=".45">${S.quad(cx, y(z), 0, 38, {})}</g>` +
      `<line x1="${cx}" y1="${y(1.2)}" x2="${cx}" y2="${y(z)}" class="sv-l-acc" stroke-dasharray="4 4"/>` + S.text(cx - 48, y(z) + 5, `0.5 s 后 ${f(z)} m`, 'sv-s acc', 'end')
      : S.text(cx - 48, y(z) + 5, '0.5 s 后？', 'sv-s', 'end');
    let b = `<line x1="40" y1="${y(1.2)}" x2="540" y2="${y(1.2)}" class="sv-l-grid" stroke-dasharray="3 5"/>` + S.text(44, y(1.2) - 8, '都在 1.2 m', 'sv-s', 'start');
    [1.0, 1.4].forEach(z => { b += `<line x1="40" y1="${y(z)}" x2="540" y2="${y(z)}" class="sv-l-grid"/>` + S.text(36, y(z) + 4, f(z, 1) + ' m', 'sv-s', 'end'); });
    b += drone(200, 0.4, '飞机甲：往上走') + ghost(200, 1.4) + drone(420, -0.4, '飞机乙：往下走') + ghost(420, 1.0);
    return S.svg(560, 214, b, '两架飞机此刻高度相同、速度相反，0.5 秒后一个在 1.4 m、一个在 1.0 m');
  }

  /* the model as a chain of two integrators */
  const figChain = S.svg(560, 140,
    S.box(4, 10, 110, 62, '动作 u', '额外加速度', 'px') +
    g('c-r2', ln(114, 41, 150, 41, 'b') + S.box(152, 10, 100, 62, '积分 ∫', '加速度→速度', 'b') + ln(252, 41, 286, 41, 'b') + S.text(202, 98, '第二行：v̇ = u', 'sv-s b')) +
    S.box(288, 16, 60, 50, 'v', '速度', 'hl') +
    g('c-r1', ln(348, 41, 378, 41, 'acc') + S.box(380, 10, 100, 62, '积分 ∫', '速度→位置', '') + ln(480, 41, 500, 41, 'acc') + S.text(430, 98, '第一行：ė = v', 'sv-s acc')) +
    S.box(502, 16, 54, 50, 'e', '位置', 'hl') +
    S.text(280, 130, '两次“累加”：所以叫双积分器', 'sv-s'),
    '动作 u 累加成速度 v，速度累加成位置 e');
  const TX_MODEL = ['\\begin{bmatrix} \\dot e \\\\ \\dot v \\end{bmatrix} = \\underbrace{\\begin{bmatrix} 0 & 1 \\\\ 0 & 0 \\end{bmatrix}}_{A} \\begin{bmatrix} e \\\\ v \\end{bmatrix} + \\underbrace{\\begin{bmatrix} 0 \\\\ 1 \\end{bmatrix}}_{B} u', '\\Longleftrightarrow\\quad \\cacc{\\dot e = v}, \\;\\; \\cb{\\dot v = u}'];

  /* PD = u = -Kx (state -> x K -> u -> plant -> measure) */
  const figLoop = S.svg(460, 270,
    g('n-x', S.box(10, 20, 180, 64, '状态 x', 'e = −0.3 m · v = 0.4 m/s', 'hl')) +
    g('a-x', ln(190, 52, 246, 52, 'acc')) +
    g('n-k', S.box(248, 14, 202, 76, '乘增益表 K = [6, 4]', '6×(−0.3) + 4×0.4 = −0.2', 'hl')) +
    g('a-u', ln(349, 90, 349, 160, 'acc') + S.text(341, 122, '取负：u = +0.2 m/s²', 'sv-s acc', 'end')) +
    g('n-plant', S.box(248, 162, 202, 64, '飞机（双积分）', '+ 前馈 m·g（第 7 章）')) +
    g('a-fb', S.path([[248, 194], [100, 194], [100, 86]], { c: 'b' }) + S.text(108, 182, '测出新的 e、v', 'sv-s b', 'start') + S.text(108, 214, '（第 5 章）', 'sv-s b', 'start')) +
    S.text(230, 258, '两个数各乘一个增益，加起来，取负', 'sv-s acc'),
    '状态反馈回路：状态乘增益表 K 取负得到动作 u，飞机动了再测出新状态');
  const TX_U = ['u = -\\cacc{K}\\,x = -\\begin{bmatrix} \\cacc{k_p} & \\cb{k_d} \\end{bmatrix} \\begin{bmatrix} e \\\\ v \\end{bmatrix}', '= -(\\cacc{k_p\\,e} + \\cb{k_d\\,v})'];

  /* tilt -> acceleration (small angle): the vehicle on the left, tanθ vs θ on the right */
  function figTilt(deg) {
    const th = deg * PI / 180, cx = 110, cy = 112, Lt = 80;
    const tx = cx + Lt * Math.sin(th), ty = cy - Lt * Math.cos(th), aR = GR * Math.tan(th), aL = GR * th, err = deg > 0 ? (aR - aL) / aR * 100 : 0;
    let b = S.quad(cx, cy, deg, 44, {}) + ln(cx, cy, tx, ty, 'acc', 3) + S.text(tx + 8, ty, '推力', 'sv-s acc', 'start') +
      ln(cx, cy, cx, cy + 62, 'warn', 2.5) + S.text(cx + 8, cy + 58, '重力', 'sv-s warn', 'start') +
      `<line x1="${cx - 60}" y1="${cy + 92}" x2="${cx - 60 + Math.max(4, Math.min(150, aR * 9))}" y2="${cy + 92}" class="sv-l-b" style="stroke-width:3" marker-end="url(#AH-b)"/>` +
      S.text(cx, cy + 118, `水平加速度 ${f(aR, 2)} m/s²`, 'sv-s b') + S.text(cx, 20, `倾角 θ = ${deg}°`, 'sv-t');
    const P = plotXY(220, 0, 340, 250, { title: 'm/s²', x: [0, 60], y: [0, 17], xu: '°', xt: [0, 15, 30, 45, 60], yt: [0, 5, 10, 15],
      series: [{ pts: Array.from({ length: 61 }, (_, i) => [i, GR * Math.tan(i * PI / 180)]), c: 'acc', label: '真实 g·tanθ' },
        { pts: Array.from({ length: 61 }, (_, i) => [i, GR * i * PI / 180]), c: 'warn', dash: 1, label: '线性 g·θ' }] });
    b += P.b + `<line x1="${P.X(deg)}" y1="${P.t}" x2="${P.X(deg)}" y2="${P.b2}" class="sv-l-soft" stroke-dasharray="2 3"/>` +
      `<circle cx="${P.X(deg)}" cy="${P.Y(aR)}" r="4.5" class="sv-fill-acc"/><circle cx="${P.X(deg)}" cy="${P.Y(aL)}" r="4.5" class="sv-fill-warn"/>` +
      S.text(P.r - 6, P.b2 - 10, `θ = ${deg}°：线性少算 ${f(err, 1)}%`, err > 10 ? 'sv-s bad' : 'sv-s', 'end');
    return S.svg(560, 250, b, '倾斜 θ 时推力的水平分量带来加速度 g·tanθ；小角度时约等于 g·θ');
  }
  const TX_TILT = '\\dot v = \\cacc{g\\,\\tan\\theta} \\;\\approx\\; \\cwarn{g\\,\\theta}';
  const TX_3 = '\\begin{bmatrix} \\dot x \\\\ \\dot v \\\\ \\dot \\theta \\end{bmatrix} = \\begin{bmatrix} 0 & 1 & 0 \\\\ 0 & 0 & g \\\\ 0 & 0 & 0 \\end{bmatrix} \\begin{bmatrix} x \\\\ v \\\\ \\theta \\end{bmatrix} + \\begin{bmatrix} 0 \\\\ 0 \\\\ 1 \\end{bmatrix} u';

  /* the cost J and its two bills (chapter 7's PD from 0.5 m low) */
  const TX_J = 'J = \\int_0^{\\infty} \\Big( \\cwarn{q_1 e^2 + q_2 v^2} + \\cb{r\\,u^2} \\Big)\\,dt';
  const figBills = (() => {
    const tr = resp(C7.K, -0.5, 0, 4, 0.002, 10);
    const A = plotXY(0, 0, 280, 230, { title: '误差 e（m）', x: [0, 4], y: [-0.5, 0.1], xu: 's', xt: [0, 1, 2, 3, 4], yt: [-0.5, -0.25, 0], series: [{ pts: ptsOf(tr, 1), c: 'warn' }] });
    const B = plotXY(280, 0, 280, 230, { title: '动作 u（m/s²）', x: [0, 4], y: [-1, 3.2], xu: 's', xt: [0, 1, 2, 3, 4], yt: [-1, 0, 1, 2, 3], series: [{ pts: ptsOf(tr, 3), c: 'b' }] });
    const area = (P, i, cls) => `<path d="M${P.X(0)} ${P.Y(0)} ` + tr.map(p => `L${P.X(p[0]).toFixed(1)} ${P.Y(p[i]).toFixed(1)}`).join(' ') + ` L${P.X(4)} ${P.Y(0)} Z" class="${cls}" opacity=".22"/>`;
    return S.svg(560, 262, g('bE', area(A, 1, 'sv-fill-warn') + A.b + S.text(140, 254, `误差账 ∫e²dt = ${f(BL7.E, 3)} m²·s`, 'sv-s warn')) +
      g('bU', area(B, 3, 'sv-fill-b') + B.b + S.text(420, 254, `力气账 ∫u²dt = ${f(BL7.U, 2)}（m/s²）²·s`, 'sv-s b')),
      '从低 0.5 m 出发，用第 7 章的 PD：误差很快变小，开头的动作最大');
  })();
  /* three prices r = 0.1 / 1 / 10 */
  const figThree = (() => {
    let b = '';
    RK.forEach((o, i) => {
      const x0 = i * 187, tr = resp(o.L.K, -0.5, 0, 4, 0.002, 10), bl = bills(o.L.K, 36, 4, o.r, -0.5);
      const P = plotXY(x0, 0, 185, 150, { title: `r = ${o.r}`, x: [0, 4], y: [-0.5, 0.05], xt: [0, 2, 4], xu: 's', yt: [-0.5, 0], series: [{ pts: ptsOf(tr, 1), c: i === 1 ? 'acc' : i === 0 ? 'bad' : 'b' }] });
      const bar = (y, v, mx, cls, lab) => `<rect x="${x0 + 44}" y="${y}" width="${Math.min(100, v / mx * 100).toFixed(1)}" height="14" rx="3" class="${cls}" opacity=".75"/>` + S.text(x0 + 40, y + 12, lab, 'sv-s', 'end') + S.text(x0 + 48 + Math.min(100, v / mx * 100), y + 12, f(v, v < 1 ? 2 : 1), 'sv-s', 'start');
      b += g('p' + i, P.b + S.text(x0 + 100, 168, `K = [${f(o.L.K[0])}, ${f(o.L.K[1])}]`, 'sv-n') +
        bar(180, bl.E, 0.25, 'sv-fill-warn', '误差') + bar(202, bl.U, 6, 'sv-fill-b', '力气') + S.text(x0 + 100, 238, RS[i][1], 'sv-s'));
    });
    return S.svg(560, 246, b, '力气价格 r 从 0.1 到 10：增益变小，误差账变大，力气账变小');
  })();

  /* the cost map: cost-to-go x'Px of chapter 7's PD, and the trajectory from `start` */
  const PP = C7.P, PH = { x: [-0.6, 0.6], y: [-1.2, 1.2] }, MAP = { l: 52, r: 392, t: 24, b: 300 };
  let mapN = 0;
  function figMap(start) {
    const { l, r, t, b } = MAP;
    const X = e => l + (e - PH.x[0]) / (PH.x[1] - PH.x[0]) * (r - l), Y = v => b - (v - PH.y[0]) / (PH.y[1] - PH.y[0]) * (b - t);
    const cid = 'c10map' + (++mapN);
    let s = `<defs><clipPath id="${cid}"><rect x="${l}" y="${t}" width="${r - l}" height="${b - t}"/></clipPath></defs><rect x="${l}" y="${t}" width="${r - l}" height="${b - t}" class="sv-box"/>`;
    let cl = '';
    [-0.6, -0.3, 0, 0.3, 0.6].forEach(e => { s += `<line x1="${X(e)}" y1="${t}" x2="${X(e)}" y2="${b}" class="sv-l-grid"/>` + S.text(X(e), b + 16, f(e, 1), 'sv-s'); });
    [-1, -0.5, 0, 0.5, 1].forEach(v => { s += `<line x1="${l}" y1="${Y(v)}" x2="${r}" y2="${Y(v)}" class="sv-l-grid"/>` + S.text(l - 6, Y(v) + 4, f(v, 1), 'sv-s', 'end'); });
    s += S.text(r, t - 8, '横轴：位置误差 e（m） · 竖轴：速度 v（m/s）', 'sv-s', 'end');
    [0.5, 1.5, 3, 6, 10].forEach((c, i) => {
      const pts = []; for (let k = 0; k <= 72; k++) { const a = k / 72 * 2 * PI, d = [Math.cos(a), Math.sin(a)], q = PP[0][0] * d[0] * d[0] + 2 * PP[0][1] * d[0] * d[1] + PP[1][1] * d[1] * d[1], rr = Math.sqrt(c / q); pts.push([X(rr * d[0]).toFixed(1), Y(rr * d[1]).toFixed(1)]); }
      cl += `<polyline points="${pts.map(p => p.join(',')).join(' ')}" class="sv-l-warn" style="fill:none;stroke-width:${i === 3 ? 1.8 : 1};opacity:${0.35 + i * 0.12}"/>`;
      const rr = Math.sqrt(c / PP[1][1]); if (Y(rr) > t + 8) cl += S.text(X(0) + 4, Y(rr) - 3, String(c), 'sv-s warn', 'start');
    });
    s += g('mc', `<g clip-path="url(#${cid})">${cl}</g>`);
    s += g('mg', `<circle cx="${X(0)}" cy="${Y(0)}" r="5" class="sv-fill-acc"/>` + S.text(X(0) + 8, Y(0) + 16, '目标：分数 0', 'sv-s acc', 'start'));
    const tr = resp(C7.K, start[0], start[1], 6, 0.002, 5), J0 = PP[0][0] * start[0] ** 2 + 2 * PP[0][1] * start[0] * start[1] + PP[1][1] * start[1] ** 2;
    s += g('mt', `<polyline points="${tr.map(p => X(K.clamp(p[1], -0.7, 0.7)).toFixed(1) + ',' + Y(K.clamp(p[2], -1.3, 1.3)).toFixed(1)).join(' ')}" class="sv-l-acc" style="fill:none;stroke-width:2.5"/>` +
      `<circle cx="${X(start[0])}" cy="${Y(start[1])}" r="6" class="sv-fill-acc"/>`);
    s += g('ms', S.text(404, 50, '从这一点出发', 'sv-t', 'start') + S.text(404, 76, `e = ${mn(f(start[0]))} m`, 'sv-n', 'start') + S.text(404, 98, `v = ${mn(f(start[1]))} m/s`, 'sv-n', 'start') +
      S.text(404, 132, '剩下的最小总分', 'sv-s', 'start') + S.text(404, 160, `xᵀPx = ${f(J0, 2)}`, 'sv-nw', 'start')) +
      S.text(404, 200, '橙色圈 = 等分线', 'sv-s warn', 'start') + S.text(404, 220, '（同一圈上分数相同）', 'sv-s', 'start') +
      S.text(404, 252, '青色 = 按 u = −Kx 飞', 'sv-s acc', 'start') + S.text(404, 272, '一路往低分走', 'sv-s', 'start');
    return S.svg(560, 330, s, '代价地图：每个状态还要付的最小总分画成一圈圈等高线，按 LQR 飞的轨迹一路下山到目标');
  }
  const TX_P = 'V(x) = x^{\\top} \\cwarn{P}\\, x, \\qquad \\cacc{K} = r^{-1} B^{\\top} \\cwarn{P}';

  /* Bryson walk-through: tolerances -> weights -> Riccati -> K, one row per click */
  const figBry = (() => {
    const cols = [['位置误差 e', '0.1 m', 'q₁ = 1/0.1² = 100'], ['速度 v', '0.5 m/s', 'q₂ = 1/0.5² = 4'], ['动作 u', '3 m/s²', 'r = 1/3² = 0.111']];
    let b0 = S.text(14, 47, '能容忍', 'sv-t', 'start'), b1 = S.text(14, 101, '权重', 'sv-t', 'start');
    cols.forEach((c, i) => {
      const x = 92 + i * 156, cls = i === 2 ? 'b' : 'px';
      b0 += S.text(x + 74, 16, c[0], 'sv-s') + S.box(x, 24, 148, 36, c[1], '', cls);
      b1 += S.box(x, 78, 148, 36, '', '', cls) + S.text(x + 74, 101, c[2], 'sv-s');
    });
    return S.svg(560, 236, g('y0', b0) + g('y1', b1) +
      g('y2', S.text(14, 159, '解方程', 'sv-t', 'start') + S.box(92, 134, 460, 40, '', '', 'hl') + S.text(204, 159, `p₂ = √(q₁ r) = ${f(BRY.P[0][1])}`, 'sv-n') + S.text(436, 159, `p₃ = √(r(q₂ + 2p₂)) = ${f(BRY.P[1][1], 3)}`, 'sv-n')) +
      g('y3', S.text(14, 211, '增益', 'sv-t', 'start') + S.box(92, 186, 460, 40, '', '', 'hl') + S.text(322, 211, `K = [p₂, p₃] ÷ r = [${f(BRY.K[0], 1)}, ${f(BRY.K[1], 2)}]`, 'sv-nw')),
      'Bryson 法则：能容忍多少 → 权重 → Riccati → 增益');
  })();
  const figBryThrust = (() => {
    const sc = 500 / TMX;
    return S.svg(560, 200, `<rect x="30" y="70" width="500" height="36" rx="5" class="sv-box"/>` +
      `<rect x="30" y="70" width="${(WT * sc).toFixed(1)}" height="36" class="sv-fill-warn" opacity=".7"/>` +
      `<rect x="${(30 + WT * sc).toFixed(1)}" y="70" width="${(MASS * 3 * sc).toFixed(1)}" height="36" class="sv-fill-acc" opacity=".8"/>` +
      S.text(30 + WT * sc / 2, 60, `前馈 m·g = ${f(WT)} N`, 'sv-s warn') + S.text(30 + WT * sc + MASS * 3 * sc / 2 + 20, 60, `+ 2.74 × 3 = ${f(MASS * 3, 1)} N`, 'sv-s acc') +
      S.text(530, 128, '最大 52.4 N', 'sv-s', 'end') + S.text(280, 158, `合计 ${f(BRYT, 1)} N，占最大推力 ${f(BRYPCT, 0)}%：还有余量`, 'sv-t') +
      S.text(280, 186, '误差 0.1 m（能容忍的值）→ 动作正好 3 m/s²（也是能容忍的值）', 'sv-s'), '推力检查');
  })();
  const figBryResp = (() => {
    const P = plotXY(0, 0, 560, 220, { title: '从低 0.1 m 出发（Bryson 增益）', x: [0, 2], y: [-0.11, 0.02], xu: 's', xt: [0, 0.5, 1, 1.5, 2], yt: [-0.1, -0.05, 0], series: [{ pts: ptsOf(BRYR, 1), c: 'acc', label: '误差 e（m）' }], hl: [{ v: 0, c: 'warn', label: '目标' }] });
    return S.svg(560, 224, P.b + g('bt', `<line x1="${P.X(bryT2)}" y1="${P.t}" x2="${P.X(bryT2)}" y2="${P.b2}" class="sv-l-soft" stroke-dasharray="3 3"/>` + S.text(P.X(bryT2) + 6, P.Y(-0.06), `${f(bryT2)} s：进入 ±2 mm`, 'sv-s', 'start')), 'Bryson 增益的响应');
  })();

  /* big moves: 3-state LQR on the linear model vs the real vehicle */
  function figBig(dist) {
    const Ls = bigMove(dist, false), Ns = bigMove(dist, true);
    const P = plotXY(0, 0, 560, 250, { title: `往前挪 ${f(dist, 1)} m：机身倾角（°）`, x: [0, 3], y: [-90, 180], xu: 's', xt: [0, 0.5, 1, 1.5, 2, 2.5, 3], yt: [-90, -45, 0, 45, 90, 135, 180],
      series: [{ pts: ptsOf(Ls.out, 1), c: 'warn', dash: 1, label: '线性模型以为' }, { pts: ptsOf(Ns.out, 1), c: Ns.flip ? 'bad' : 'acc', label: '真飞机' }] });
    let b = P.b + `<line x1="${P.l}" y1="${P.Y(90)}" x2="${P.r}" y2="${P.Y(90)}" class="sv-l-bad" stroke-dasharray="6 4" style="stroke-width:1.2"/>` + S.text(P.r - 6, P.Y(90) - 5, '90°：侧过来了，推力不再托住重量', 'sv-s bad', 'end');
    if (Ns.flip) { const p = Ns.out[Ns.out.length - 1]; b += `<circle cx="${P.X(p[0])}" cy="${P.Y(Math.min(p[1], 180))}" r="6" class="sv-fill-bad"/>` + S.text(P.X(p[0]) + 10, P.Y(Math.min(p[1], 170)) + 22, `${f(Ns.flip)} s 翻过 90°`, 'sv-s bad', 'start'); }
    return { svg: S.svg(560, 254, b, '线性模型和真飞机的倾角对比'), Ls, Ns };
  }

  /* LQR vs MPC */
  const figMPC = S.svg(560, 250,
    g('lq', `<rect x="4" y="20" width="270" height="214" rx="10" class="sv-box"/>` + S.text(139, 46, 'LQR（这一章）', 'sv-t') +
      ln(24, 92, 254, 92, 'acc') + S.text(24, 82, '现在', 'sv-s', 'start') + S.text(250, 82, '一直到无穷远', 'sv-s', 'end') +
      S.text(139, 126, '没有约束：推力、倾角随便要', 'sv-s') + S.text(139, 150, '离线解一次 Riccati', 'sv-s') + S.text(139, 174, '→ 一张固定的 K', 'sv-n') +
      S.text(139, 210, '每拍只做 u = −Kx（一次乘法）', 'sv-s acc')) +
    g('mp', `<rect x="286" y="20" width="270" height="214" rx="10" class="sv-box hl"/>` + S.text(421, 46, 'MPC（第 16 章）', 'sv-t') +
      `<line x1="304" y1="92" x2="464" y2="92" class="sv-l-acc"/>` + [0, 1, 2, 3, 4, 5].map(i => `<circle cx="${304 + i * 32}" cy="92" r="3.5" class="sv-fill-acc"/>`).join('') +
      S.text(304, 82, '现在', 'sv-s', 'start') + S.text(464, 82, '1 s 后', 'sv-s', 'end') +
      `<path d="M474 76 Q 504 118 534 76" class="sv-l-warn" style="fill:none;stroke-width:2"/>` + S.text(504, 124, '终点代价', 'sv-s warn') + S.text(504, 140, '= LQR 的 xᵀPx', 'sv-s warn') +
      `<rect x="304" y="156" width="160" height="10" class="sv-fill-bad" opacity=".25"/>` + S.text(421, 186, '约束：推力 0–52.4 N、倾角上限、墙', 'sv-s bad') +
      S.text(421, 212, '每一拍重新解一遍', 'sv-s acc')),
    'LQR：无穷长、无约束、离线一次；MPC：有限视界、带约束、每拍重解，终点用 LQR 的代价');

  /* PX4's cascade is a K too */
  const figReal = S.svg(540, 230,
    S.text(150, 22, '级联（第 8 章的课程增益）', 'sv-t') + S.text(410, 22, 'LQR（Bryson 权重）', 'sv-t') +
    ['位置 x', '速度 v', '倾角 θ'].map((n, i) => S.text(10, 72 + i * 44, n, 'sv-s', 'start')).join('') +
    g('kc', CASK.map((v, i) => S.box(85, 50 + i * 44, 130, 34, f(v, 2), '', 'px')).join('') + S.text(150, 196, '3 个环各调各的，', 'sv-s') + S.text(150, 216, '相乘拼出 K', 'sv-s')) +
    g('kl', K3.map((v, i) => S.box(345, 50 + i * 44, 130, 34, f(v, 2), '', 'hl')).join('') + S.text(410, 196, '写下“能容忍多少”，', 'sv-s') + S.text(410, 216, '一次算出整张 K', 'sv-s')),
    '级联和 LQR 都是 u = −Kx，只是 K 的来历不同');

  /* ---------------- demos ---------------- */
  const grid2 = el => { el.style.cssText = 'display:grid;grid-template-columns:repeat(auto-fit,minmax(250px,1fr));gap:6px'; return el; };
  /* tilt slider: tanθ vs θ */
  function tiltDemo(box, api) {
    const d = K.demo(box, '动手', '线性化：g·tanθ 和 g·θ 差多少', '');
    const view = K.box(d, 'lview'), seen = new Set();
    const draw = v => { view.innerHTML = K.fig(figTilt(v), `θ = ${v}°：真实 ${f(GR * Math.tan(v * PI / 180), 2)} m/s²，线性模型算 ${f(GR * v * PI / 180, 2)} m/s²。`); if (K.glow) K.glow(view.querySelector('svg')); seen.add(v);
      if ([...seen].some(x => x <= 10) && [...seen].some(x => x >= 45)) api.done(`看到了：10° 时只少算 ${f(under(10), 1)}%，45° 时少算 ${f(under(45), 1)}%。线性化只在悬停附近、倾角小时准。`); };
    K.slider(K.box(d, 'controls'), { id: 'c10-tilt', label: '倾角 θ', min: 0, max: 60, step: 1, value: 20, fmt: v => v + '°', on: draw });
    draw(20);
    K.box(d, 'legend', '左：机身倾斜 θ，青色 = 推力，橙色 = 重力，蓝色 = 推出来的水平加速度。右：横轴倾角（度），纵轴水平加速度（m/s²）；青色实线 = 真实的 g·tanθ，橙色虚线 = 线性模型的 g·θ。');
    K.box(d, 'assume', '<b>简化：</b>假设高度保持不变（推力自动加到 m·g ÷ cosθ），所以水平加速度 = g·tanθ（第 3 章）。');
  }
  /* clickable cost map */
  function mapDemo(box, api) {
    const d = K.demo(box, '动手', '代价地图：点一个起点', '');
    const view = K.box(d, 'lview'); let clicks = 0;
    const draw = st => {
      view.innerHTML = K.fig(figMap(st), '点图里任意一点当作起点：横轴是位置误差，竖轴是速度。');
      const svg = view.querySelector('svg'); if (K.glow) K.glow(svg); svg.style.cursor = 'crosshair';
      svg.addEventListener('click', ev => {
        const p = svg.createSVGPoint(); p.x = ev.clientX; p.y = ev.clientY; const m = svg.getScreenCTM(); if (!m) return;
        const q = p.matrixTransform(m.inverse()); if (q.x < MAP.l || q.x > MAP.r || q.y < MAP.t || q.y > MAP.b) return;
        ev.stopPropagation();
        draw([+(PH.x[0] + (q.x - MAP.l) / (MAP.r - MAP.l) * 1.2).toFixed(2), +(PH.y[0] + (MAP.b - q.y) / (MAP.b - MAP.t) * 2.4).toFixed(2)]);
        if (++clicks >= 2) api.done('看到了：离目标越远（越靠外圈），剩下的最小总分越大；青色轨迹一路往低分的圈里走，最后停在目标。');
      });
    };
    draw([-0.5, 0]);
    K.box(d, 'legend', '橙色圈 = 等分线：同一圈上的状态，“以后最少还要付的总分”相同，越往外分越高（数字是分数）。青色线 = 从你点的点出发、按 u = −Kx（K = [6, 4]）飞出来的轨迹。右边读数 xᵀPx = 这个起点的最小总分。');
    K.box(d, 'assume', '<b>简化：</b>只有竖直一个方向的线性模型（双积分器），价格 q₁ = 36、q₂ = 4、r = 1（第 7 章的 PD）；状态测得准，没有延迟，推力没有上限。');
  }
  /* the Q / R tuning bench */
  function bench(box, api) {
    const d = K.demo(box, '动手', 'Q / R 调参台：从低 0.5 m 回到目标', '');
    const figBox = grid2(K.box(d, 'lv'));
    const tl = K.telemetry(d, [
      { key: 'k1', label: '位置增益 kp', unit: '/s²', fmt: v => v.toFixed(2) },
      { key: 'k2', label: '速度增益 kd', unit: '/s', fmt: v => v.toFixed(2) },
      { key: 'J', label: '总分 J', unit: '', fmt: v => v.toFixed(2) },
      { key: 'T', label: '最大推力', unit: '%', fmt: v => v.toFixed(0), bar: [0, 150], warn: v => v > 100 ? 'bad' : v > 85 ? 'warn' : 'ok' },
      { key: 't2', label: '进入 ±2 cm', unit: 's', fmt: v => isFinite(v) ? v.toFixed(2) : '> 8' }]);
    const ctl = K.box(d, 'controls');
    const lg = v => Math.pow(10, v), fq = v => { const x = lg(v); return x >= 10 ? x.toFixed(0) : x >= 1 ? x.toFixed(1) : x.toFixed(2); };
    let busy = false, seenHi = false, seenLo = false, seenK = false;
    const sQ1 = K.slider(ctl, { id: 'c10-q1', label: '误差价格 q₁（位置）', min: -1, max: 3, step: 0.001, value: Math.log10(36), fmt: fq, on: () => redraw() });
    const sQ2 = K.slider(ctl, { id: 'c10-q2', label: '误差价格 q₂（速度）', min: 0, max: 50, step: 0.5, value: 4, fmt: v => v.toFixed(1), on: () => redraw() });
    const sR = K.slider(ctl, { id: 'c10-r', label: '力气价格 r', min: -2, max: 2, step: 0.001, value: 0, fmt: fq, on: () => redraw() });
    const sKap = K.slider(ctl, { id: 'c10-kap', label: '把 K 乘一个系数（1 = LQR 算出的）', min: -0.5, max: 0.5, step: 0.01, value: 0, fmt: v => '× ' + lg(v).toFixed(2), on: () => redraw() });
    const pr = K.box(ctl, 'btnrow');
    const preset = (q1, q2, r) => { busy = true; sQ1.set(Math.log10(q1)); sQ2.set(q2); sR.set(Math.log10(r)); sKap.set(0); busy = false; redraw(); };
    K.btn(pr, '第 7 章的 PD', () => preset(36, 4, 1), 'primary');
    K.btn(pr, '省力 r = 10', () => preset(36, 4, 10));
    K.btn(pr, '激进 r = 0.1', () => preset(36, 4, 0.1));
    K.btn(pr, 'Bryson 那组', () => preset(100, 4, 1 / 9));
    const KAPS = Array.from({ length: 41 }, (_, i) => -0.5 + i * 0.025);
    const ref = resp(C7.K, -0.5, 0, 6, 0.002, 10);
    function redraw() {
      if (busy) return;
      const q1 = lg(sQ1.v), q2 = sQ2.v, r = lg(sR.v), kap = lg(sKap.v), L = lqr2(q1, q2, r), k = [L.K[0] * kap, L.K[1] * kap];
      const tr = resp(k, -0.5, 0, 8, 0.002, 10), bl = bills(k, q1, q2, r, -0.5), opt = bills(L.K, q1, q2, r, -0.5);
      const Tmax = Math.max(...tr.map(p => thrPct(p[3])));
      let t2 = 0; tr.forEach(p => { if (Math.abs(p[1]) > 0.02) t2 = p[0]; }); if (Math.abs(tr[tr.length - 1][1]) > 0.02) t2 = Infinity;
      const tr6 = tr.filter(p => p[0] <= 6);
      const A = plotXY(0, 0, 380, 230, { title: '高度（m）', x: [0, 6], y: [0.9, 1.7], xu: 's', xt: [0, 2, 4, 6], yt: [1, 1.25, 1.5],
        series: [{ pts: ptsOf(ref, 1, 1, 1.5), c: 'soft', dash: 1, label: '第 7 章' }, { pts: ptsOf(tr6, 1, 1, 1.5), c: 'acc', label: '现在' }], hl: [{ v: 1.5, c: 'warn', label: '目标' }] });
      const B = plotXY(0, 0, 380, 230, { title: '推力（占最大值 %）', x: [0, 6], y: [0, 160], xu: 's', xt: [0, 2, 4, 6], yt: [0, 51, 100, 150],
        series: [{ pts: tr6.map(p => [p[0], thrPct(p[3])]), c: Tmax > 100 ? 'bad' : 'b' }], hl: [{ v: 100, c: 'bad', label: '电机上限' }] });
      const LX = v => 120 + (Math.log10(K.clamp(v, 1e-3, 1e3)) + 3) / 6 * 200;
      const bar = (y, v, cls, lab) => `<rect x="120" y="${y}" width="${(LX(v) - 120).toFixed(1)}" height="16" rx="3" class="${cls}" opacity=".75"/>` + S.text(114, y + 13, lab, 'sv-s', 'end') + S.text(LX(v) + 5, y + 13, v < 0.01 ? v.toExponential(1) : f(v, v < 10 ? 3 : 1), 'sv-n', 'start');
      const C = S.text(10, 16, '两本账（对数刻度：每格 ×10）', 'sv-t', 'start') +
        [-3, -2, -1, 0, 1, 2, 3].map(e => `<line x1="${LX(lg(e))}" y1="26" x2="${LX(lg(e))}" y2="112" class="sv-l-grid"/>` + S.text(LX(lg(e)), 126, e === 0 ? '1' : '10' + (e < 0 ? '⁻' : '') + '⁰¹²³'[Math.abs(e)], 'sv-s')).join('') +
        bar(34, bl.E, 'sv-fill-warn', '误差 ∫e²dt') + bar(62, bl.U, 'sv-fill-b', '力气 ∫u²dt') + bar(90, bl.J, 'sv-fill-acc', '总分 J');
      const Js = KAPS.map(e => [e, bills([L.K[0] * lg(e), L.K[1] * lg(e)], q1, q2, r, -0.5).J / opt.J]);
      const Pk = plotXY(0, 0, 380, 150, { title: '总分 J ÷ 最小值（横轴：K 乘的系数）', x: [-0.5, 0.5], y: [0.9, 2], xt: [], yt: [1, 1.5, 2], series: [{ pts: Js, c: 'acc' }] });
      const D = Pk.b + [[-0.5, '×0.32', 'start'], [0, '×1', 'middle'], [0.5, '×3.2', 'end']].map(([e, t, an]) => S.text(Pk.X(e), Pk.b2 + 15, t, 'sv-s', an)).join('') +
        `<circle cx="${Pk.X(sKap.v)}" cy="${Pk.Y(bl.J / opt.J)}" r="5" class="sv-fill-warn"/>` + S.text(Pk.X(0), Pk.t + 14, '最低点在 ×1', 'sv-s acc');
      figBox.innerHTML = S.svg(380, 230, A.b, '高度响应') + S.svg(380, 230, B.b, '推力响应') + S.svg(380, 150, C, '两本账') + S.svg(380, 150, D, '总分随 K 的系数');
      figBox.querySelectorAll('svg').forEach(s => K.glow && K.glow(s));
      tl.set({ k1: k[0], k2: k[1], J: bl.J, T: Tmax, t2 });
      if (r >= 9.9) seenHi = true; if (r <= 0.101) seenLo = true; if (Math.abs(sKap.v) >= 0.1) seenK = true;
      if (seenHi && seenLo && seenK) api.done('看到了：r 大 → K 小、推力低、回得慢；r 小 → 回得快、推力超过 100%；K 一离开 ×1，总分 J 就变大。');
    }
    redraw();
    K.box(d, 'legend', '左上：高度随时间（横轴秒），青色 = 现在这组 K，灰色虚线 = 第 7 章的 PD，橙色虚线 = 目标 1.5 m。右上：推力占最大推力的百分比，红色虚线 = 电机上限 100%。左下：两本账和总分（对数刻度，每格 ×10）。右下：把 K 乘一个系数后的总分 ÷ 最小总分，橙点 = 现在的系数。');
    K.box(d, 'assume', '<b>简化：</b>只有竖直一个方向，模型是线性的双积分器（e 的变化率 = v，v 的变化率 = u），m·g 由前馈托住；控制器读到的是准确的状态，没有噪声和延迟；电机说到就到，<b>推力没有上限</b>（超过 100% 的部分是线性模型“以为”能做到的，真飞机做不到）；起点低 0.5 m、静止。两本账和总分 J 用闭环的精确公式算出（不是数值累加），曲线用 2 ms 一步离散仿真。');
  }
  /* big moves: one slider, linear model vs real vehicle */
  function bigDemo(box, api) {
    const d = K.demo(box, '动手', '大动作：同一张 K，越挪越远', '');
    const view = K.box(d, 'lview'); let small = false;
    const draw = v => {
      const r = figBig(v);
      view.innerHTML = K.fig(r.svg, `线性模型以为最多倾 <b>${f(r.Ls.thMax, 0)}°</b>；真飞机` + (r.Ns.flip ? `<b class="bad">在 ${f(r.Ns.flip)} s 翻过 90°，失控</b>。` : `最多倾 <b>${f(r.Ns.thMax, 0)}°</b>` + (r.Ns.zLoss > 0.01 ? `，推力顶到上限，<b>掉高 ${f(r.Ns.zLoss, 1)} m</b>。` : '，和线性模型几乎一样。')));
      if (K.glow) K.glow(view.querySelector('svg'));
      if (v <= 1) small = true;
      if (small && r.Ns.flip) api.done(`看到了：0.5 m 时两条线重合；挪得越远，线性模型要的倾角越离谱，5 m 时真飞机 ${f(BIG5N.flip)} s 就翻过 90°。`);
    };
    K.slider(K.box(d, 'controls'), { id: 'c10-big', label: '往前挪多远（同一张 K）', min: 0.2, max: 5, step: 0.1, value: 0.5, fmt: v => v.toFixed(1) + ' m', on: draw });
    draw(0.5);
    K.box(d, 'legend', '横轴：时间（s）；纵轴：机身倾角（°）。橙色虚线 = 线性模型算出的倾角，青色（翻了就变红）= 真飞机的倾角，红色虚线 = 90°。');
    K.box(d, 'assume', `<b>简化：</b>三个状态的 LQR（Bryson 权重：0.1 m、0.5 m/s、0.2 rad、1 rad/s，K = [${f(K3[0], 1)}, ${f(K3[1])}, ${f(K3[2])}]）；真飞机 = 水平加速度用 推力·sinθ ÷ m，推力 = m·g ÷ cosθ 但不超过 52.4 N，角速度不超过 220°/s（PX4 出厂 MC_PITCHRATE_MAX）；没有延迟和噪声。`);
  }

  /* ---------------- the film ---------------- */
  K.film({
    id: 'c10', num: 10, part: 2, title: '状态反馈与 LQR', sub: '把该看的量排成一列，用“误差 + 力气”的账一次算出全部增益', minutes: 25,
    model: 'x500',
    phys: { m: MASS, twr: 1.95 }, kf: 0.028,
    next: { id: 'c11', num: 11, title: '反馈线性化与 NDI' },
    state: { tot: WT, totA: 0, wt: 0, comp: 0, tgtA: 0, erA: 0, vA: 0, vl: 0.3 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.55, cty: 0.02 },
      side: { caz: PI + 0.5, cel: 0.12, cdist: 2.5, cty: 0 }, rearW: { caz: PI, cel: 0.14, cdist: 3.6, cty: 0.02 },
      wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f(s.tot, 1)} N`, legend: '总推力' },
        { id: 'wt', dir: [0, 0, -1], N: WT, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f(WT, 1)} N`, lpad: 0.07, legend: '重量' },
        { id: 'vert', dir: [0, 0, 1], N: vertN, op: s => s.comp * (Math.abs(s.roll) > 3 ? 0.95 : 0), color: 'b', w: 0.008, label: s => `竖直 ${f(vertN(s), 1)} N`, lpad: -0.3, loff: [0, -0.2, 0], legend: '竖直分量' },
        { id: 'horz', dir: horzV, N: horzN, op: s => s.comp * (horzN(s) > 0.3 ? 0.95 : 0), color: 'warn', w: 0.008, label: s => `水平 ${f(horzN(s), 1)} N`, lpad: 0.04, loff: [0, 0, -0.08], legend: '水平分量' },
        { id: 'err', at: [0.34, 0, 0], dir: [0, 0, 1], len: s => Math.max(0.01, -s.h), op: 'erA', color: 'warn', w: 0.008, label: s => `e = ${mn(f(s.h))} m`, lpad: 0.04, loff: [0, 0.3, 0], legend: '位置误差 e = 高度 − 目标' },
        { id: 'vel', at: [0, -0.34, 0], dir: [0, 0, 1], len: s => Math.max(0.01, s.vl), op: 'vA', color: 'b', w: 0.008, label: 'v = 0.4 m/s', lpad: 0.03, loff: [0, -0.1, 0], legend: '速度 v（向上）' },
      ],
      lines: [{ id: 'tgt', pts: [[-0.6, 0, 0], [0.6, 0, 0]], dash: true, op: 'tgtA', color: 'warn', legend: '目标高度（虚线）' }],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', kick: '第 10 章', say: '把该看的量排成一列，乘一张增益表。', toc: '把该看的量排成一列', model: K.ours('', 'x500'),
        sub: '这一章回答三个问题：① “状态”是什么？为什么第 7 章的 PD 就是 u = −Kx？② <b>LQR</b>（线性二次调节器，后面拆开讲）怎么用“误差的账”和“力气的账”一次算出所有增益？两本账的价格怎么定？③ LQR 什么时候靠得住、什么时候不行？它和 MPC（模型预测控制，第 16 章）是什么关系？',
        note: '点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 4 章（模型与仿真）、第 7 章（PID）、第 8 章（级联与倾角）、第 9 章（稳定性）。',
        st: { cam: 'low', h: 'land', spin: 0, rot: 0, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.05, cel: 0.2, cdist: 1.75 }, dur: 7, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。${K.ours('', '')}画面里的高度、箭头只是示意，不是仿真；本章的曲线和数字用的是只管一个方向的简化模型（每个实验都会说明简化了什么）。</p>` }] },
      { id: 'recap', kick: '从第 7 章说起', say: '第 7 章的 PD：Kp = 6、Kd = 4，是一点点试出来的。', small: 1, toc: '第 7 章的 PD 是试出来的',
        sub: '第 7 章讲过：P 看“差多少”（误差），D 看“动多快”（速度），两项各乘一个<b>增益</b>（可调的系数）。这两个数是看着曲线一点点调的。这一章问：能不能把它们<b>算</b>出来？按什么算？',
        read: [ro('Kp（看误差）', 6, 0, '/s²', 'acc'), ro('Kd（看速度）', 4, 0, '/s', 'b')],
        st: { cam: 'side', cfol: 0, h: -0.3, tgtA: 1, rot: 0.3, spin: 1 },
        beats: [{ at: 0.5, set: { erA: 1 }, dur: 0.6, show: '.r0' }, { at: 1.4, set: { vA: 1 }, dur: 0.6, show: '.r1' }] },

      /* ---------- 状态 ---------- */
      { sec: '状态：预测未来的最少信息', id: 'stq', kick: '停一下，想一想', type: 'pause', say: '两架飞机都在 1.2 m 高。0.5 秒后，它们各在哪？', small: 1, toc: '只知道高度，够吗？',
        fig: figState(false), figCap: '两架飞机此刻都在 1.2 m 高。蓝色箭头 = 速度：甲向上 0.4 m/s，乙向下 0.4 m/s。',
        sub: '四个选项：A 都还在 1.2 m；B 都升到 1.4 m；C 说不出来，还要知道速度；D 说不出来，还要知道电池电压。',
        think: { a: 'C：还要知道速度。', why: '甲以 +0.4 m/s 上升，0.5 s 后约 1.2 + 0.2 = 1.40 m；乙在 1.00 m。位置相同、速度不同，未来就不同。电池电压影响的是推力上限，不是“下一刻在哪”。' } },
      { id: 'state', kick: '状态', say: '位置 + 速度：两个数，就能推出下一刻。', toc: '状态 = 推出未来的最少几个数',
        fig: figState(true), figCap: '虚线和半透明的飞机 = 0.5 s 后的位置（假设这 0.5 s 里不加速）。',
        sub: '能算出未来所需的最少几个数，叫<b>状态</b>，记作 x。第 4 章的仿真器每一步就是拿位置、速度往前推。',
        more: [{ t: '为什么不用加速度？其他方向呢？', html: '<p>加速度不用放进状态：它由此刻的推力（动作）决定，不是“记忆”。位置和速度是“攒”出来的：速度攒成位置，加速度攒成速度，所以要记住它们。</p><p>整架飞机的状态更多：3 个位置、3 个速度、姿态（第 2 章）、3 个角速度，共 12 个数（姿态用 3 个角时）。这一章先看一个方向的两个数，后面再加一个倾角。</p>' }] },
      { id: 'xvec', kick: '写成一列', type: 'formula', say: '把这两个数竖着排成一列，就是状态 x。', toc: '状态写成一列数（向量）',
        tex: 'x = \\begin{bmatrix} \\cacc{e} \\\\ \\cb{v} \\end{bmatrix} = \\begin{bmatrix} -0.3\\ \\text{m} \\\\ 0.4\\ \\text{m/s} \\end{bmatrix}',
        sym: [['x', '状态（这一章只看竖直方向）'], ['e', '位置误差 = 高度 − 目标（m）。例：目标 1.5 m，现在 1.2 m，e = −0.3 m'], ['v', '竖直速度（m/s），向上为正']],
        sub: '几个数排成一列，叫<b>向量</b>。这里的“位置”量的是<b>离目标多远</b>：e = 0 就是正好在目标上。飞低了 e 为负。',
        st: { cam: 'side', cfol: 0, h: -0.3, tgtA: 1, erA: 1, vA: 1, rot: 0.3, spin: 1 } },

      /* ---------- 状态怎么往前走 ---------- */
      { sec: '状态怎么往前走', id: 'chain', kick: '状态怎么变', say: '动作 u 攒成速度，速度攒成位置。', toc: '双积分器：u → v → e',
        fig: figChain, figCap: '方框 = 一次“累加”（积分 ∫：把每一小段时间的量加起来）。从左往右读：动作 u 累加成速度 v，速度累加成位置 e。',
        cap: '<b>u</b> = 在托住重量的 m·g（第 7 章的前馈）之外，额外要的加速度（m/s²）。<b>点一下</b>，一段一段看。', glow: 1,
        beats: [
          { click: true, on: ['.c-r2'], focus: { t: '.c-r2', label: 'v̇ = u' }, cap: '<b>第一次累加</b>：速度每秒变多少 = u。字母上的一点读作“变化率”：v̇ = 速度每秒变多少。' },
          { click: true, on: ['.c-r1'], focus: { t: '.c-r1', label: 'ė = v' }, cap: '<b>第二次累加</b>：位置每秒变多少 = 速度，ė = v。' },
          { click: true, on: null, focus: null, cap: '两次累加，所以这个模型叫<b>双积分器</b>。下一幕把它写成一个式子。' }] },
      { id: 'model', kick: '模型的式子', type: 'formula', say: '状态的变化率 = 表 A × 状态 + 表 B × 动作。', small: 1, toc: '式子：ẋ = Ax + Bu',
        tex: TX_MODEL,
        sym: [['\\dot e,\\ \\dot v', '位置、速度的变化率（每秒变多少）'], ['A', '表 A：状态自己怎么变'], ['B', '表 B：动作推哪一格'], ['u', '额外加速度（m/s²）']],
        sub: '方括号里的数表叫<b>矩阵</b>。矩阵乘一列数：表的每一行和这列数逐个相乘再相加。A 的第一行 [0, 1] 乘 [e, v] 得 v；第二行 [0, 0] 得 0；再加上 B·u = [0, u]。合起来就是右边两行。',
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 },
        more: [{ t: '用数字推一步', html: '<p>用第 4 章的欧拉法推 0.01 s：现在高 1.2 m、速度 0.4 m/s、u = 0.2 m/s²，则高度 1.2 + 0.4 × 0.01 = 1.204 m，速度 0.4 + 0.2 × 0.01 = 0.402 m/s。</p>' }] },
      { id: 'linear', kick: '线性模型', say: '每一项都只是“某个数 × 某个量”：这叫线性模型。', small: 1, toc: '线性模型',
        sub: '式子里没有平方、没有 sin 这些，只有“数 × 量”再相加，这样的模型叫<b>线性模型</b>。好处：所有东西都成比例，能用现成的数学一次算出最好的增益。真实飞机不完全是线性的，@{tiltwhy}和@{bigq}会看到它在哪儿不准。',
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 } },

      /* ---------- PD 就是 u = −Kx ---------- */
      { sec: 'PD 就是 u = −Kx', id: 'ukx', kick: '状态反馈', type: 'formula', say: '状态的每一格乘一个增益，加起来，取负。', toc: '式子：u = −Kx',
        tex: TX_U,
        sym: [['K', '增益矩阵：这里只有一行两格 [k<sub>p</sub>, k<sub>d</sub>]'], ['k_p', '位置增益（第 7 章的 Kp）'], ['k_d', '速度增益（第 7 章的 Kd）']],
        sub: '这叫<b>状态反馈</b>：动作只看当前状态。为什么取负：飞低了 e 为负，这时要往上推（u 为正），所以 u 和 e 反号。第 7 章的误差写成“目标 − 测量”，正好差一个负号，结果完全一样。',
        st: { cam: 'side', cfol: 0, h: -0.3, tgtA: 1, erA: 1, vA: 1, rot: 0.3, spin: 1 } },
      { id: 'loop', kick: '用数字走一遍', say: '第 7 章那一刻，用 u = −Kx 再算一遍。', toc: '第 7 章那一刻：u = +0.2 m/s²',
        fig: figLoop, figCap: '方框 = 做事的部分，箭头 = 数字流动的方向。青色 = 状态到动作，蓝色 = 测量绕回来。',
        cap: '<b>点一下</b>，一步一步算。', glow: 1,
        beats: [
          { click: true, on: ['.n-x'], focus: { t: '.n-x', label: '状态' }, cap: '<b>状态</b>：目标 1.5 m，现在 1.2 m，所以 e = 1.2 − 1.5 = −0.3 m；正以 0.4 m/s 上升。' },
          { click: true, on: ['.n-k', '.a-x'], focus: { t: '.n-k', label: '乘增益' }, cap: '<b>乘增益表</b>：K = [6, 4]（第 7 章的 Kp、Kd）。6 × (−0.3) + 4 × 0.4 = −0.2。' },
          { click: true, on: ['.a-u', '.n-plant'], focus: { t: '.a-u', label: '取负' }, cap: '<b>取负</b>：u = +0.2 m/s²。和第 7 章一步步算的 P 项 +1.8、D 项 −1.6 之和完全一样。' },
          { click: true, on: ['.a-fb', '.n-x'], focus: null, cap: '<b>再测</b>：飞机动了，状态变了，下一拍再乘同一张 K。' }],
        more: [{ t: '级联也是一张 K', html: '<p>第 8 章的级联（位置 P → 速度 P → 姿态 P）展开以后，也是“每个状态乘一个数再相加”，只是这些数由几个环的增益相乘拼出来（@{real}）。状态反馈的意思就是：<b>动作只看当前状态</b>。</p>' }] },

      /* ---------- 三个状态 ---------- */
      { sec: '想平移先倾斜：三个状态', id: 'tiltwhy', kick: '换个方向', say: '水平方向要先歪才能走，状态里得加上倾角。', small: 1, toc: '水平方向：要先歪',
        sub: '第 3、8 章讲过：推力只能沿机身朝上，想水平移动，先倾斜。倾斜 θ 时，推力的竖直部分托住重量，水平部分推出 <b>g·tanθ</b> 的加速度：倾 20° 约 3.57 m/s²。θ 读“西塔”。',
        read: [ro('倾角 θ', 20, 0, '°', 'ink', '', s => s.roll), ro('水平加速度', A20, 2, 'm/s²', 'warn', '9.81 × tan θ =', s => GR * Math.tan(K.rad(s.roll)))],
        link: s => { s.tot = WT / Math.cos(K.rad(s.roll)); },
        st: { cam: 'rearW', rot: 0.3, spin: 1, totA: 1, tot: WT, comp: 1, wt: 1 },
        beats: [{ at: 0.3, show: '.r0, .r1' }, { at: 0.6, set: { roll: 20 }, dur: 3, e: 'io' }] },
      { id: 'tilt', kick: '线性化', type: 'formula', say: '小角度时，g·tanθ ≈ g·θ：把弯线换成直线。', small: 1, toc: '线性化：tanθ ≈ θ',
        tex: TX_TILT,
        sym: [['\\dot v', '水平速度的变化率 = 水平加速度（m/s²）'], ['g', '重力加速度 9.81 m/s²'], ['\\theta', '倾角，用弧度（180° = π ≈ 3.14 弧度，1 弧度 ≈ 57.3°）']],
        sub: '把弯曲线 g·tanθ 在 θ = 0 附近换成直线 g·θ，叫<b>线性化</b>。它只在<b>悬停附近、倾角小</b>时准：10° 时少算 1.0%，30° 时 9.3%，45° 时 21.5%。下一幕拖滑块看。',
        fig: figTilt(30), figCap: '左：倾 30° 时的推力（青）和重力（橙）。右：横轴倾角（°），纵轴水平加速度（m/s²）；青色 = 真实 g·tanθ，橙色虚线 = 线性 g·θ。' },
      { id: 'tiltdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖倾角，看直线和弯线什么时候分开。', toc: '动手：线性化差多少',
        task: '<ol><li>把倾角拖到 10°：两个点几乎重合，线性模型只少算 1.0%。</li><li>拖到 30°：少算 9.3%。</li><li>拖到 45°：少算 21.5%（变红）。角度越大，线性模型越不准。</li></ol>',
        mount: tiltDemo },
      { id: 'three', kick: '水平方向的模型', type: 'formula', say: '水平方向的状态：位置、速度、倾角三个数。', toc: '三个状态：x、v、θ',
        tex: TX_3,
        sym: [['x', '水平位置误差（m）'], ['v', '水平速度（m/s）'], ['\\theta', '倾角（弧度）'], ['u', '机身转动的角速度指令（rad/s）']],
        sub: '读法同前：第二行 v̇ = g·θ（线性化后的倾斜 → 加速度），第三行 θ̇ = u。动作 u 是角速度指令，就是第 6 章的 <b>CTBR</b>（总推力 + 机身角速度指令）。这里假设高度不变、PX4 的角速度环说到就到。',
        st: { cam: 'rearW', rot: 0.3, spin: 1, totA: 1, tot: T20, comp: 1, wt: 1, roll: 20 },
        more: [{ t: '这就是第 8 章那条链', html: `<p>这正是第 8 章那条“力矩 → 角速度 → 倾角 → 加速度 → 速度 → 位置”的链，只是从角速度开始。第 8 章说只看位置的 PD 稳不住这条链；把倾角也放进状态一起反馈，就能稳住。</p><p>线性化的误差：10° 时少算 ${f(under(10), 1)}%，20° 时 ${f(under(20), 1)}%，30° 时 ${f(under(30), 1)}%，45° 时 ${f(under(45), 1)}%。</p>` }] },

      /* ---------- 选 K：两本账 ---------- */
      { sec: '选 K：误差和力气的账', id: 'tradeoff', kick: '怎么选 K', say: 'K 越大回得越快，但动作越猛。', toc: 'K 大：快但猛',
        sub: '增益大，同样的误差要的推力就多：回得快，可推力可能顶到上限、电机也费劲。增益小，省力但慢吞吞。要在<b>误差</b>和<b>力气</b>之间取个平衡。LQR 的做法：给两样东西各定一个价格，再算出总价最低的 K。',
        st: { cam: 'side', cfol: 0, h: -0.3, tgtA: 1, erA: 1, rot: 0.3, spin: 1 },
        beats: [{ at: 0.6, set: { h: -0.02 }, dur: 1.2, e: 'io' }, { at: 2.2, set: { h: -0.3 }, dur: 0.6 }, { at: 3.0, set: { h: -0.02 }, dur: 3.0, e: 'io' }] },
      { id: 'J', kick: '总分', type: 'formula', say: '总分 J = 每一刻（误差² × 价格 q + 动作² × 价格 r），一直加下去。', small: 1, toc: '式子：总分 J',
        tex: TX_J,
        sym: [['J', '总分，越小越好'], ['\\int_0^{\\infty} \\ldots dt', '积分：随时间累加。下标 0 = 现在，上标 ∞ = 无穷远'], ['q_1,\\ q_2', '误差的价格：位置、速度各一个（合起来叫 Q）'], ['r', '力气的价格（也叫 R）']],
        sub: '像记两本账：<b>误差账</b>（橙）记“离目标多远、多久”，<b>力气账</b>（蓝）记“用了多大的动作”。用平方：正负误差一样坏，误差翻倍，账翻四倍。',
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 },
        more: [{ t: '为什么用平方；只有比值要紧', html: '<p>用平方是因为：正负误差一样坏；大误差比小误差坏得多（误差翻倍，账翻四倍）；平方让数学上能求出精确解。∫…dt 就是第 7 章积分项那块面积。</p><p>只有比值要紧：Q、R 一起乘 10，K 不变。</p>' }] },
      { id: 'bills', kick: '两本账', say: '同一次飞行，两本账：误差账和力气账。', toc: '两本账的面积',
        fig: figBills, figCap: '从低 0.5 m 出发，用第 7 章的 PD（K = [6, 4]）。左：误差 e 随时间（横轴秒）；右：动作 u 随时间。橙色、蓝色面积 ≈ 两本账（平方后的面积）。',
        cap: '<b>点一下</b>，一本一本看。', glow: 1,
        beats: [
          { click: true, on: ['.bE'], focus: { t: '.bE', label: '误差账' }, cap: `<b>误差账</b>：一开始差 0.5 m，很快变小。平方后累加：∫e²dt = ${f(BL7.E, 3)} m²·s。` },
          { click: true, on: ['.bU'], focus: { t: '.bU', label: '力气账' }, cap: `<b>力气账</b>：开头动作最大（6 × 0.5 = 3 m/s²），后面越来越小。∫u²dt = ${f(BL7.U, 2)}。` }] },
      { id: 'lqr', kick: 'LQR', say: '给定价格，找出总分最小的 K：这就是 LQR。', toc: 'LQR = 价格 → 最省的 K',
        sub: '<b>LQR</b>（Linear Quadratic Regulator，线性二次调节器）：<b>线性</b>模型 + <b>二次</b>（平方）代价 + 把状态<b>调节</b>回目标。你只写下价格 Q、R，K 由数学算出来。',
        chips: [{ t: '线性', s: '模型：数 × 量' }, { t: '二次', s: '代价：平方' }, { t: '调节', s: '回到目标' }],
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.4, chip: 1 }, { at: 2.2, chip: 2 }],
        more: [{ t: 'LQR 的来历', html: '<p>LQR 1960 年由 Kalman 提出（R. E. Kalman, Contributions to the theory of optimal control）。它是“最优控制”里最基础、用得最多的一种：线性模型加平方代价，正好能求出精确解。</p>' }] },
      { id: 'rq', kick: '停一下，想一想', type: 'pause', say: '把力气的价格 r 从 1 提到 10，算出的 K 会怎样？', small: 1, toc: 'r 提到 10，K 会怎样？',
        sub: '四个选项：A K 变大，回得更快；B K 变小，回得更慢、动作更轻；C K 不变，价格只影响分数；D K 变成负数。提示：力气变贵了，最省钱的做法是多用力还是少用力？',
        think: { a: 'B：K 变小，回得更慢、动作更轻。', why: `r = 10：K 从 [6, 4] 变成 [${f(RK[2].L.K[0])}, ${f(RK[2].L.K[1])}]，力气账从 ${f(BL7.U, 2)} 降到 ${f(BL10.U, 2)}，误差账变大。K 不会变成负数：那样会往反方向推。` },
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 } },
      { id: 'threer', kick: '三种价格', say: 'r 越大，K 越小：误差账涨，力气账跌。', toc: 'r = 0.1 / 1 / 10',
        fig: figThree, figCap: '三组价格，都从低 0.5 m 出发（横轴秒，纵轴误差 m）。下面两根条：误差账（橙）和力气账（蓝）。',
        cap: '<b>点一下</b>，从激进看到省力。', glow: 1,
        beats: [
          { click: true, on: ['.p0'], focus: { t: '.p0', label: 'r = 0.1' }, cap: `<b>r = 0.1</b>（力气便宜）：K = [${f(RK[0].L.K[0])}, ${f(RK[0].L.K[1])}]，回得最快，力气账最大。` },
          { click: true, on: ['.p1'], focus: { t: '.p1', label: 'r = 1' }, cap: '<b>r = 1</b>：K = [6, 4]，正是第 7 章的 PD。' },
          { click: true, on: ['.p2'], focus: { t: '.p2', label: 'r = 10' }, cap: `<b>r = 10</b>（力气贵）：K = [${f(RK[2].L.K[0])}, ${f(RK[2].L.K[1])}]，回得慢，力气账最小。` }] },

      /* ---------- Riccati：一张代价地图 ---------- */
      { sec: 'Riccati：一张代价地图', id: 'map', kick: '代价地图', say: '从每个状态出发，最少还要付多少分？画成地图。', small: 1, toc: '代价地图',
        fig: figMap([-0.5, 0]), figCap: '横轴：位置误差 e（m）；竖轴：速度 v（m/s）。橙色圈 = 等分线（同一圈上分数相同，数字是分数）；青色 = 从低 0.5 m、静止出发，按 LQR 飞的轨迹。',
        cap: '像地形图：目标在谷底（分数 0），越往外越高。<b>点一下</b>，看地图上的东西。', glow: 1,
        beats: [
          { click: true, on: ['.mc', '.mg'], focus: { t: '.mg', label: '谷底' }, cap: '<b>等分线</b>：一圈一圈，越往外分数越高。目标点分数 0。' },
          { click: true, on: ['.mt', '.mc'], focus: { t: '.mt', label: '下山' }, cap: '<b>LQR 的轨迹</b>：从 e = −0.5 m 出发，一路穿过等分线往里走，像下山。' },
          { click: true, on: ['.ms'], focus: { t: '.ms', label: '最小总分' }, cap: `<b>这个起点的最小总分</b>：${f(J05)}。用别的 K，总分只会更大。` }] },
      { id: 'P', kick: '地图的式子', type: 'formula', say: '地图 = xᵀPx；K 就是“一路下山”的推法。', small: 1, toc: '式子：V = xᵀPx，K = r⁻¹BᵀP',
        tex: TX_P,
        sym: [['V(x)', '从状态 x 出发，以后最少还要付多少分'], ['P', '一张 2×2 的数表 [[p₁, p₂], [p₂, p₃]]'], ['x^{\\top}', '转置：把竖着的一列数横过来写'], ['r^{-1}', '就是 1/r']],
        sub: 'xᵀPx 展开就是 p₁e² + 2p₂ev + p₃v²。P 由 <b>Riccati 方程</b>（以数学家 Riccati 命名，读“里卡蒂”）解出：给定 A、B 和价格，它算出 P。B 只推速度那一格，所以 K = r⁻¹BᵀP 在这里就是“P 的第二行 ÷ r”。',
        more: [{ t: 'Riccati 方程和两状态的解（想深入的同学）', mount: el => { el.innerHTML = `${K.tex('A^{\\top}P + PA - P B R^{-1} B^{\\top} P + Q = 0', { display: true })}
<p>直觉：“现在的分数下降速度”= “这一瞬间要付的账”。把这句话对所有状态都成立写出来，就是上面的方程。对这一章的两状态模型，写开是三个普通方程：</p>
<p>−p<sub>2</sub>² / r + q<sub>1</sub> = 0，p<sub>1</sub> − p<sub>2</sub> p<sub>3</sub> / r = 0，2p<sub>2</sub> − p<sub>3</sub>² / r + q<sub>2</sub> = 0</p>
<p>所以 p<sub>2</sub> = √(q<sub>1</sub> r)，p<sub>3</sub> = √(r (q<sub>2</sub> + 2p<sub>2</sub>))，p<sub>1</sub> = p<sub>2</sub> p<sub>3</sub> / r，K = [p<sub>2</sub>, p<sub>3</sub>] / r。</p>
<p>只罚位置（q<sub>2</sub> = 0）时，k<sub>d</sub> = √(2k<sub>p</sub>)，闭环的<b>阻尼比</b>（衡量“晃不晃”的数，第 9 章）总是 0.707，不论 q<sub>1</sub>、r 多大。</p>
<p>状态多了就没有现成公式，用数值方法解（MATLAB 的 lqr、Python 的 scipy.linalg.solve_continuous_are）。一种直观的解法：从“终点不再付账”（P = 0）开始，一步一步往回推，P 会收敛到一个固定值，这就是“无穷长时间”的解；第 16 章的 MPC 只往回推有限几步。</p>`; } }] },
      { id: 'pdopt', kick: '第二个直觉', rw: { from: 'PD 是凭感觉调的，和“最优”没关系？', to: 'K = [6, 4] 正好是价格 q₁ = 36、q₂ = 4、r = 1 时 LQR 算出的最优解。' }, toc: '第 7 章的 PD 其实是最优的',
        sub: '代入公式：p₂ = √(36 × 1) = 6，p₃ = √(1 × (4 + 2 × 6)) = 4，K = [6, 4] ÷ 1 = [6, 4]。也就是说，第 7 章手调的 PD 恰好是这组价格下“最省”的。P = [[24, 6], [6, 4]]。',
        read: [ro('p₂ = √(q₁ r)', C7.P[0][1], 0, '', 'acc'), ro('p₃ = √(r(q₂ + 2p₂))', C7.P[1][1], 0, '', 'b'), ro('从低 0.5 m 出发的最小总分', J05, 2, '', 'warn', '24 × 0.5² =')],
        st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 },
        beats: [{ at: 0.6, strike: 1 }, { at: 1.3, type: 1 }, { at: 2.6, show: '.r0' }, { at: 3.2, show: '.r1' }, { at: 3.8, show: '.r2' }] },
      { id: 'mapdemo', kick: '动手', type: 'demo', place: 'plate', say: '在地图上点几个起点，看最小总分和轨迹。', toc: '动手：点代价地图',
        task: `<ol><li>点目标附近（中间）的一点：分数很小，轨迹很短。</li><li>点 e = −0.3 m、v = 0.4 m/s 附近（左上方）：这是第 7 章那一刻，最小总分约 ${f(J34, 2)}。</li><li>点最外圈的一点：分数很大；轨迹总是穿过一圈圈等分线往里走。</li></ol>`,
        mount: mapDemo },

      /* ---------- Bryson ---------- */
      { sec: '价格怎么定：Bryson 法则', id: 'bry', kick: '用数字走一遍', say: '价格怎么定？先问自己：每样能容忍多少。', small: 1, toc: 'Bryson：容忍值 → 权重 → K',
        fig: figBry, figCap: '悬停高度轴。从上往下：能容忍多少 → 权重 → 解 Riccati → 增益 K。橙色 = 误差的量，蓝色 = 动作。',
        cap: '<b>Bryson 法则</b>（Bryson 和 Ho，1975）：每一项的权重 = 1 ÷（能容忍的最大值）²。这样每一项在“刚好到容忍值”时都贡献 1 分。<b>点一下</b>，一行一行算。', glow: 1,
        beats: [
          { click: true, on: ['.y0'], cap: '先问能容忍多少：位置差 <b>0.1 m</b>、速度 <b>0.5 m/s</b>、额外加速度 <b>3 m/s²</b>（挑的温和值）。' },
          { click: true, on: ['.y0', '.y1'], cap: '权重 = 1 ÷ 容忍值²：q₁ = <b>100</b>、q₂ = <b>4</b>、r = <b>0.111</b>。米、米每秒、米每二次方秒被换算到同一把尺子上。' },
          { click: true, on: ['.y0', '.y1', '.y2'], cap: `解 Riccati（两个状态有现成公式，见@{P}的“深入”；不看推导也行）：p₂ = <b>${f(BRY.P[0][1])}</b>，p₃ = <b>${f(BRY.P[1][1], 3)}</b>。` },
          { click: true, on: ['.y0', '.y1', '.y2', '.y3'], cap: `增益 K = [p₂, p₃] ÷ r = [<b>${f(BRY.K[0], 1)}</b>, <b>${f(BRY.K[1], 2)}</b>]：一个 k<sub>p</sub> = 30、k<sub>d</sub> = 9.8 的 PD。` }],
        more: [{ t: 'Bryson 法则只是起点', html: '<p><b>Bryson 法则</b>（Bryson &amp; Ho 1975）：每个状态、每个动作的权重取 1 ÷（能容忍的最大值）²。这样每一项在“刚好到容忍值”时都贡献 1 分，单位不同的量（米、米每秒、米每二次方秒）被换算到同一把尺子上。它只是一个起点：算出来以后看响应，再按需要把某一项的容忍值改小（更在乎）或改大。</p>' }] },
      { id: 'bryT', kick: '检查推力', say: `差 0.1 m 时要 3 m/s²：推力 ${f(BRYT, 1)} N，占 ${f(BRYPCT, 0)}%。`, small: 1, toc: '检查：推力够不够',
        fig: figBryThrust, figCap: '一根横条 = 0 到最大推力 52.4 N。橙 = 托住重量的前馈，青 = 动作 3 m/s² 要多出的推力（2.74 kg × 3 m/s²）。',
        sub: `u = 30 × 0.1 = <b>3.0 m/s²</b>，推力 = 2.74 × (9.81 + 3) = <b>${f(BRYT, 1)} N</b>，没超过 52.4 N。误差正好到容忍值时，动作也正好到容忍值。` },
      { id: 'bryR', kick: '结果', say: `${f(bryT2)} s 回到 2 mm 以内，几乎不冲过头。`, toc: 'Bryson 的响应',
        fig: figBryResp, figCap: '横轴：时间（s）；纵轴：误差 e（m）。从低 0.1 m 出发，橙色虚线 = 目标，竖虚线 = 进入 ±2 mm 的时刻。',
        sub: `最多冲过 <b>${f(bryOS)} mm</b>。注意：这组 K 从低 0.5 m 出发时，推力峰值要 130%，超过上限（@{bench}里点“Bryson”看）。“能容忍 0.1 m”是按小误差定的。`,
        beats: [{ at: 0.8, on: ['.bt'], focus: { t: '.bt', label: `${f(bryT2)} s` } }] },

      /* ---------- 调参台 ---------- */
      { sec: '动手：Q / R 调参台', id: 'bench', kick: '动手', type: 'demo', place: 'plate', say: '改价格，看 K、两本账和推力怎么变。', toc: '动手：Q / R 调参台',
        task: `<ol><li>点“第 7 章的 PD”：K = [6, 4]，总分 J = 6.00，推力最高 ${f(peakT(C7.K), 0)}%。</li><li>点“省力 r = 10”：K 变成 [${f(RK[2].L.K[0])}, ${f(RK[2].L.K[1])}]，推力峰值降到 ${f(peakT(RK[2].L.K), 0)}%，回得慢（${f(t2cm(RK[2].L.K))} s 进入 ±2 cm）。</li><li>点“激进 r = 0.1”：${f(t2cm(RK[0].L.K))} s 就进入 ±2 cm，但推力峰值 ${f(peakT(RK[0].L.K), 0)}%，超过上限（变红）。</li><li>点回“第 7 章的 PD”，把“把 K 乘一个系数”往左或往右拖：右下的总分 J 都变大，最低点在 ×1。LQR 的 K 正是总分最低的那一张。</li></ol>`,
        mount: bench },

      /* ---------- 大动作 ---------- */
      { sec: '大动作：保证失效', id: 'bigq', kick: '停一下，想一想', type: 'pause', say: `同一张 K：挪 0.5 m 时最多倾 ${f(BIG05.thMax, 0)}°。挪 5 m 会怎样？`, small: 1, toc: '挪 10 倍远会怎样？',
        sub: `这里用水平方向的三状态 LQR（Bryson 权重，K = [${f(K3[0], 1)}, ${f(K3[1])}, ${f(K3[2])}]）。四个选项：A 还是 ${f(BIG05.thMax, 0)}°，K 没变；B 线性模型说要倾约 170°，真飞机照做也没事；C 线性模型说要倾约 170°，真飞机做不到，会翻；D 会自动限制在 45°。`,
        think: { a: 'C：线性模型要约 170°，真飞机会翻。', why: `线性模型里倾角和距离成正比：距离 ×10，倾角也 ×10，算出约 ${f(BIG5.thMax, 0)}°。真飞机在 ${f(BIG5N.flip)} s 就翻过 90°。“自动限在 45°”是 PX4 位置控制里额外加的限幅（第 8 章），LQR 本身没有。` },
        st: { cam: 'rearW', rot: 0.3, spin: 1, totA: 1, tot: WT / Math.cos(K.rad(17)), comp: 1, wt: 1, roll: 17 } },
      { id: 'bigwhy', kick: '为什么会翻', say: '线性模型里一切成比例；真飞机的推力有上限。', small: 1, toc: '推力有上限：倾太多就托不住',
        sub: '推力开满 52.4 N，竖直那截还得托住 26.9 N 的重量，所以倾角超过约 <b>59°</b> 就托不住、开始掉高（第 3 章）；倾过 90°，推力就开始往下推。线性模型不知道这些。',
        read: [ro('倾角 θ', 75, 0, '°', 'ink', '', s => s.roll), ro('推力（最多 52.4 N）', TMX, 1, 'N', 'acc', '', s => s.tot), ro('竖直分量', TMX * Math.cos(K.rad(75)), 1, 'N', 'b', '', s => vertN(s))],
        link: s => { s.tot = Math.min(WT / Math.max(Math.cos(K.rad(s.roll)), 1e-6), TMX); },
        st: { cam: 'rearW', cdist: 6.2, cty: 0.2, rot: 0.3, spin: 1, totA: 1, tot: WT, comp: 1, wt: 1 },
        beats: [{ at: 0.3, show: '.r0, .r1, .r2' }, { at: 0.6, set: { roll: TH59 }, dur: 2.6, e: 'io' }, { at: 3.4, set: { roll: 75 }, dur: 1.6, e: 'io' }],
        more: [{ t: '保证的是什么；为什么会失效', html: `<p><b>保证</b>：对线性模型、状态测得准、没有延迟时，只要模型“能被控制”、R 大于 0，LQR 闭环一定<b>稳定</b>（被推开后会回到目标，第 9 章）。它还自带余量：增益放大任意倍、缩小到一半，相位多滞后 60°（第 9 章的相位裕度）都还稳。</p>
<p><b>失效的原因</b>：① tanθ ≠ θ，大倾角时线性模型算错；② 推力有上限（52.4 N）：倾角超过约 59° 就托不住重量，开始掉高；③ 角速度有上限（PX4 出厂 MC_PITCHRATE_MAX = 220°/s）；④ 真实系统有延迟（第 4 章电机约 30 ms）和测量噪声。实际做法：给参考轨迹限速限倾角（第 13 章）；先把非线性抵消掉再用线性控制（第 11 章 NDI）；或者直接在旋转上设计（第 12 章 SE(3)）。</p>
<p>这一节的模型：三个状态的 LQR（Bryson 权重：0.1 m、0.5 m/s、0.2 rad、1 rad/s，K = [${f(K3[0], 1)}, ${f(K3[1])}, ${f(K3[2])}]）；真飞机 = 水平加速度用 推力·sinθ ÷ m，推力 = m·g ÷ cosθ 但不超过 52.4 N，角速度不超过 220°/s。</p>` }] },
      { id: 'bigdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖“挪多远”，看虚线和实线什么时候分开。', toc: '动手：挪多远会翻',
        task: `<ol><li>0.5 m：两条线几乎重合，最多倾约 ${f(BIG05N.thMax, 0)}°。</li><li>拖到 3 m：线性模型以为要倾 ${f(BIG3.thMax, 0)}°，真飞机最多 ${f(BIG3N.thMax, 0)}°，推力顶到上限，掉高 ${f(BIG3N.zLoss, 1)} m。</li><li>拖到 5 m：线性模型要约 ${f(BIG5.thMax, 0)}°，真飞机在 ${f(BIG5N.flip)} s 翻过 90°（变红）。</li></ol>`,
        mount: bigDemo },
      { id: 'guar', kick: '第三个直觉', rw: { from: 'LQR 保证稳定 → 什么情况都稳？', to: '保证只对线性模型：离悬停太远、推力或角速度顶到上限，就不算数了。' }, toc: '保证只对线性模型',
        sub: '对策在后面几章：给参考轨迹限速限倾角（第 13 章）；先把非线性抵消掉再用线性控制（第 11 章 NDI）；直接在旋转上设计，大角度也成立（第 12 章 SE(3)）。',
        st: { cam: 'rearW', rot: 0.3, spin: 1, totA: 1, tot: WT, comp: 1, wt: 1 },
        beats: [{ at: 0.3, set: { roll: 45 }, dur: 1.2, e: 'io' }, { at: 1.0, strike: 1 }, { at: 1.7, type: 1 }, { at: 2.2, set: { roll: 0 }, dur: 1.2, e: 'io' }] },

      /* ---------- MPC ---------- */
      { sec: 'MPC = LQR + 约束 + 有限视界', id: 'mpc', kick: 'LQR 和 MPC', say: 'LQR 不知道电机有上限；MPC 把上限写进问题。', small: 1, toc: 'LQR 和 MPC 的区别',
        fig: figMPC, figCap: '左：一次算好、永远用同一张 K。右：只往前看 1 s，带约束，每拍重解；终点之后的事交给 LQR 的代价地图。',
        cap: '<b>MPC</b>（Model Predictive Control，模型预测控制）：只往前看一段时间（叫<b>视界</b>），把上限（叫<b>约束</b>：推力 0–52.4 N、倾角上限、不能撞墙……）写进去，每拍重算。“每拍”= 控制器每算一次（比如每 20 ms）。<b>点一下</b>，左右对比。', glow: 1,
        beats: [
          { click: true, on: ['.lq'], focus: { t: '.lq', label: 'LQR' }, cap: '<b>LQR</b>：看到无穷远，没有约束，离线解一次 Riccati，得到一张固定的 K；每拍只做一次乘法。' },
          { click: true, on: ['.mp'], focus: { t: '.mp', label: 'MPC' }, cap: '<b>MPC</b>：只看 1 s，带约束，每拍重新解一遍；视界之后用 LQR 的 xᵀPx 打分，让短视界也不短视。第 16 章细讲。' }],
        more: [{ t: '两者到底差在哪', html: '<ul><li><b>有限视界</b>（预测时域）：只往前看一段（比如 1 s），所以每拍都要重新算。终点代价用 LQR 的 x<sup>T</sup>Px，替“视界之后”打分，让短视界也不短视。</li><li><b>约束</b>：推力、倾角、角速度的上下限，甚至“不能撞墙”。没有约束时，MPC 每拍做的就是一次有限步的 Riccati 反推，结果接近 LQR。</li><li><b>代价</b>：MPC 每拍要解一个优化问题，比一次矩阵乘法贵得多；第 16 章细讲。</li></ul>' }] },

      /* ---------- 在真实系统里 ---------- */
      { sec: '在真实系统里', id: 'real', kick: '在真实飞控里', say: 'PX4 用级联，不用 LQR；但级联展开也是一张 K。', small: 1, toc: '级联也是一张 K',
        fig: figReal, figCap: '同一个三状态模型（动作 = 角速度指令）。左：第 8 章的课程增益 1.2、3、8 拼出的 K；右：LQR 用 Bryson 权重算出的 K。',
        sub: '把第 8 章三个环的公式一层层代进去，得到 u = −(2.94 x + 2.45 v + 8 θ)：也是“每个状态乘一个数再相加”。区别只在 K 从哪来：级联一环一环手调，LQR 写下“能容忍多少”一次算出。',
        beats: [{ at: 0.8, on: ['.kc'], focus: { t: '.kc', label: '级联' } }, { at: 2.6, on: ['.kl'], focus: { t: '.kl', label: 'LQR' } }, { at: 4.4, on: null, focus: null }],
        more: [{ t: '怎么从级联算出这张 K', html: '<p>第 8 章的课程级联：速度目标 = 1.2 × (−x)，加速度 = 3 × (速度目标 − v)，倾角目标 ≈ 加速度 ÷ g，角速度指令 = 8 × (倾角目标 − θ)。全部展开：u = −(1.2·3·8/g · x + 3·8/g · v + 8 · θ) = −(2.94 x + 2.45 v + 8 θ)。</p><p>级联的好处是每个环能单独调、单独限幅（第 8 章）；LQR 的好处是所有增益一起算、自带稳定保证。研究里常把 LQR 用在悬停附近的四旋翼上（如 Bouabdallah 等 2004 把 PID 和 LQ 在同一架小四旋翼上对比）。</p>' }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '对一个方向（比如高度），“状态”最少要包含哪些量？',
        o: ['只要位置', '位置和速度', '位置、速度和电池电压', '只要速度'], a: 1,
        e: '高度相同、速度不同的两架飞机，0.5 s 后一个在 1.4 m、一个在 1.0 m，所以只有位置不够，还要速度。容易选的“再加电池电压”不对：电池电压影响推力上限，不是“推出下一刻在哪”必需的；加速度由此刻的动作决定，也不用放进去。',
        w: { 0: '高度相同、速度不同的两架飞机，0.5 s 后一个在 1.4 m、一个在 1.0 m：只知道位置，说不出下一刻。', 2: '电池电压影响的是推力上限，不是“推出下一刻在哪”必需的。', 3: '只知道速度、不知道现在在哪，也说不出下一刻的位置。' },
        h: '回想@{stq}的两架飞机。', st: { cam: 'side', cfol: 0, h: -0.3, tgtA: 1, rot: 0.3, spin: 1 } },
      { type: 'quiz', q: 'K = [6, 4]，状态 e = −0.3 m（低于目标）、v = 0.4 m/s。u = −Kx 等于多少？',
        o: ['+0.2 m/s²', '−0.2 m/s²', '+3.4 m/s²', '−3.4 m/s²'], a: 0,
        e: '6 × (−0.3) + 4 × 0.4 = −1.8 + 1.6 = −0.2，再取负得 +0.2 m/s²。容易选的 −0.2 是忘了取负；把两项都当正数相加会得 3.4。',
        w: { 1: '忘了取负：6 × (−0.3) + 4 × 0.4 = −0.2，再取负才是 +0.2。', 2: '把 −0.3 当成 +0.3 了：6 × (−0.3) = −1.8，不是 +1.8。', 3: '同样把 −0.3 当成了 +0.3；正确的和是 −1.8 + 1.6 = −0.2，取负得 +0.2。' },
        h: '先算 6×(−0.3) + 4×0.4，最后别忘了负号（@{loop}）。', st: { cam: 'side', cfol: 0, h: -0.3, tgtA: 1, erA: 1, vA: 1, rot: 0.3, spin: 1 } },
      { type: 'quiz', q: '把力气价格 r 调大（更在乎省力），LQR 算出的 K 会怎样？',
        o: ['K 变小：回得更慢、动作更轻', 'K 变大：回得更快', 'K 不变', '闭环变得不稳定'], a: 0,
        e: `r 从 1 到 10，K 从 [6, 4] 变成 [${f(RK[2].L.K[0])}, ${f(RK[2].L.K[1])}]，力气账变小、误差账变大。容易选的“变得不稳定”不对：LQR 对任何正的 r 都给出稳定的 K（对线性模型）。`,
        w: { 1: `K 变大是 r 变小（力气便宜）时的情况：r = 0.1 时 K = [${f(RK[0].L.K[0])}, ${f(RK[0].L.K[1])}]。`, 2: `价格变了，最省的 K 也跟着变：r = 10 时 K = [${f(RK[2].L.K[0])}, ${f(RK[2].L.K[1])}]。`, 3: '对线性模型，LQR 对任何正的 r 都给出稳定的 K，只是更慢。' },
        h: '力气变贵了，最省的做法是少用力（@{threer}）。', st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 } },
      { type: 'quiz', q: '按 Bryson 法则，位置误差能容忍 0.1 m，位置权重 q₁ 取多少？',
        o: ['0.1', '10', '100', '0.01'], a: 2,
        e: '权重 = 1 ÷ 容忍值² = 1 ÷ 0.01 = 100。容易选的 10 是忘了平方（1 ÷ 0.1）；0.01 是把除法做反了。',
        w: { 0: '0.1 是容忍值本身，不是权重。', 1: '1 ÷ 0.1 = 10 是忘了平方：要除以 0.1² = 0.01。', 3: '0.01 是容忍值的平方，还要用 1 去除它。' },
        h: '1 ÷（容忍值的平方）（@{bry}）。', st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 } },
      { type: 'quiz', q: 'LQR 保证闭环稳定，这个保证在什么时候会失效？',
        o: ['从来不会失效', '离开悬停太远、模型不再线性时（大倾角、推力或角速度顶到上限）', '只要 Q 足够大就不会失效', '只要 r 足够大就不会失效'], a: 1,
        e: `保证只针对线性模型。往前挪 5 m 时线性模型要倾约 170°，真飞机推力托不住、在 ${f(BIG5N.flip, 1)} s 翻过 90°。容易选的“Q 足够大”不对：调大 Q 或 r 只改变 K，改变不了“模型不准”这件事。`,
        w: { 0: `保证只针对线性模型：往前挪 5 m 时，真飞机 ${f(BIG5N.flip, 1)} s 就翻过 90°。`, 2: '调大 Q 只改变 K，改变不了“模型不准”这件事。', 3: '调大 r 也只改变 K；tanθ ≠ θ、推力上限都还在。' },
        h: '回想@{bigdemo}拖到 5 m 时发生了什么。', st: { cam: 'rearW', cdist: 4.7, cty: 0.3, rot: 0.3, spin: 1, totA: 1, tot: WT / Math.cos(K.rad(45)), comp: 1, wt: 1, roll: 45 } },
      { type: 'quiz', q: 'MPC 和 LQR 是什么关系？',
        o: ['两者没关系', 'MPC ≈ LQR + 约束 + 有限视界，每拍重算；终点常用 LQR 的代价', 'MPC 是 PID 的一种', 'LQR 是带约束的 MPC'], a: 1,
        e: '两者用同一种“误差 + 力气”的代价。LQR 看无穷远、没有约束、离线算一次 K；MPC 只看有限一段、把推力等上限写进去，所以每拍要重解。容易选的“LQR 是带约束的 MPC”说反了：约束在 MPC 那边，不在 LQR 这边。',
        w: { 0: '两者用同一种“误差 + 力气”的代价，MPC 的终点代价还常用 LQR 的 xᵀPx。', 2: 'PID 只看误差，不预测未来，也没有代价函数。', 3: '说反了：约束在 MPC 那边，LQR 没有约束。' },
        h: '谁知道电机有上限（@{mpc}）？', st: { cam: 'hero', h: 0, rot: 0.3, spin: 1 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 10 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>状态</b> = 推出未来的最少几个数；状态反馈 u = −Kx，第 7 章的 PD 就是 K = [kp, kd]。', '给两本账定价（Q 管误差，R 管力气），Riccati 一次算出最省的 K（<b>LQR</b>）；Bryson：权重 = 1 ÷ 容忍值²。', '保证只对线性模型：倾到 90° 附近模型全错、会翻；MPC 加约束（第 16 章），反算和几何控制管非线性（第 11、12 章）。'],
        st: { cam: 'hero', caz: PI + 0.6, cdist: 2.4, lab: 0, rot: 0.3, spin: 1 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与模型来源', html: `<ul>
<li>R. E. Kalman, 1960. Contributions to the theory of optimal control. <i>Boletín de la Sociedad Matemática Mexicana</i> 5:102–119. LQR 的出处。</li>
<li>B. D. O. Anderson, J. B. Moore, 1990. <i>Optimal Control: Linear Quadratic Methods</i>. Prentice Hall（Dover 2007 重印）。LQR、Riccati 方程和稳定余量的标准教材。</li>
<li>A. E. Bryson, Y.-C. Ho, 1975. <i>Applied Optimal Control</i>. Hemisphere. Bryson 法则的出处。</li>
<li>K. J. Åström, R. M. Murray, 2008（第 2 版 2021）. <i>Feedback Systems</i>. Princeton University Press. “状态反馈”一章从零讲 u = −Kx 和 LQR，作者主页可免费下载。</li>
<li>S. Bouabdallah, A. Noth, R. Siegwart, 2004. PID vs LQ control techniques applied to an indoor micro quadrotor. <i>IEEE/RSJ IROS</i>. 同一架四旋翼上 PID 和 LQ 的对比。</li></ul>
<p><b>模型来源：</b>X500 三维模型：PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。${K.ours('', '')}公式排版：KaTeX（MIT）。图都是本课程自己画的。</p>` }] },
    ],
  });
})();

K.add({ id: 'c13', num: 13, title: '轨迹生成与微分平坦', sub: '参考轨迹为什么要平滑，为什么只规划位置就够，航点之间怎么连', render(el) {
const S = K.S;
/* numbers of this chapter: the course's demo aircraft (K.Quad side view: m = 2.74 kg, Tmax = 1.95 x weight = 52.4 N,
   pitch inertia 0.03 kg m^2, lever arm 0.25 m) and PX4 v1.18 defaults (MPC_TILTMAX_AIR 45 deg).  Recomputed in
   tests_basics/c13/numbers.js, sim.js and solver.js. */
const M = 2.74, G = K.g, W = M * G, TMAX = 1.95 * W, IY = 0.03, ARM = 0.25, TILT = K.rad(45);
const LD = 2, DUR = 2;                              /* the running example: 2 m in 2 s, rest to rest (as in chapter 0) */
const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2), f3 = v => v.toFixed(3);
const RM = () => (K.RM ? K.RM() : false);
const glow = n => { if (K.glow && n) K.glow(n); };
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const pop = (body, d) => `<g class="pop" style="--d:${d}s">${body}</g>`;
const ln = (x1, y1, x2, y2, c, o) => { o = o || {};
  return `<line x1="${(+x1).toFixed(1)}" y1="${(+y1).toFixed(1)}" x2="${(+x2).toFixed(1)}" y2="${(+y2).toFixed(1)}" pathLength="1" class="sv-l-${c}${o.draw === false ? '' : ' draw'}${o.cls ? ' ' + o.cls : ''}" style="--d:${o.d || 0.3}s${o.w ? ';stroke-width:' + o.w : ''}"${o.head === false ? '' : ` marker-end="url(#AH-${c})"`}/>`; };
const poly = (pts, c, o) => { o = o || {};
  return `<polyline points="${pts.map(p => p[0].toFixed(1) + ',' + p[1].toFixed(1)).join(' ')}" pathLength="1" class="sv-l-${c}${o.draw ? ' draw' : ''}${o.cls ? ' ' + o.cls : ''}" style="fill:none;--d:${o.d || 0.3}s${o.w ? ';stroke-width:' + o.w : ''}"${o.dash ? ' stroke-dasharray="6 4"' : ''}/>`; };
/* plot-area mapping identical to K.S.plot's (for markers drawn on top of a K.S.plot) */
const pmap = (X0, Y0, Wd, H, xr, yr) => { const pl = X0 + 44, pr = X0 + Wd - 8, pt = Y0 + 26, pb = Y0 + H - 26;
  return { X: v => pl + (v - xr[0]) / (xr[1] - xr[0]) * (pr - pl), Y: v => pb - (Math.max(yr[0], Math.min(yr[1], v)) - yr[0]) / (yr[1] - yr[0]) * (pb - pt), pl, pr, pt, pb }; };

/* ---------- rest-to-rest profiles over LD metres in DUR seconds (s = t / D) ---------- */
const COEF = { mj: [0, 0, 0, 10, -15, 6], ms: [0, 0, 0, 0, 35, -84, 70, -20] };   /* minimum jerk: 5th order; minimum snap: 7th order */
const fac = (j, k) => { let f = 1; for (let i = 0; i < k; i++) f *= (j - i); return f; };
const der = (c, s, k) => { let v = 0; for (let j = k; j < c.length; j++) v += c[j] * fac(j, k) * Math.pow(s, j - k); return v; };
/* value of derivative k of profile typ at time t; side -1 / +1 picks the one-sided limit at a jump */
function prof(typ, k, t, side, Ld, D) {
  Ld = Ld || LD; D = D || DUR;
  const before = t < 0 || (t === 0 && side < 0), after = t > D || (t === D && side > 0);
  if (typ === 'step') return k === 0 ? (before ? 0 : Ld) : 0;
  if (before) return 0;
  if (after) return k === 0 ? Ld : 0;
  if (typ === 'ramp') return k === 0 ? Ld * t / D : k === 1 ? Ld / D : 0;
  return Ld * der(COEF[typ], t / D, k) / Math.pow(D, k);
}
/* peak values (sampled) */
function peaks(typ, Ld, D) {
  Ld = Ld || LD; D = D || DUR; const o = { v: 0, tv: 0, a: 0, ta: 0, j: 0, tj: 0 };
  for (let i = 0; i <= 4000; i++) { const t = D * i / 4000;
    [['v', 1], ['a', 2], ['j', 3]].forEach(([n, k]) => { const x = prof(typ, k, t, 1, Ld, D); if (Math.abs(x) > Math.abs(o[n]) + 1e-12) { o[n] = x; o['t' + n] = t; } }); }
  return o;
}
const PK = { mj: peaks('mj'), ms: peaks('ms') };
/* side-view flatness: tilt = atan2(ax, az + g); pitch rate = ((az+g) jx - ax jz) / ((az+g)^2 + ax^2); level flight: g j / (g^2 + a^2) */
const rateOf = (a, j) => G * j / (G * G + a * a);

/*SOLVER*/
/* piecewise polynomial through waypoints, rest at both ends; r = 3: minimum jerk (5th order), r = 4: minimum snap (7th order).
   The optimum of min ∫|d^r p|^2 is the order-(2r-1) spline with C^(2r-2) continuity at the interior waypoints,
   so a square linear system (2 r n rows) gives it directly. Local time u = t / T_i per segment. */
function polyTraj(wps, Ts, r) {
  const n = Ts.length, N = 2 * r, M = n * N, dim = wps[0].length;
  const fac = (j, k) => { let f = 1; for (let i = 0; i < k; i++) f *= (j - i); return f; };
  const row = (seg, u, k, T) => { const a = new Float64Array(M); for (let j = k; j < N; j++) a[seg * N + j] = fac(j, k) * Math.pow(u, j - k) / Math.pow(T, k); return a; };
  const A = [], rhs = [];
  const add = (a, b) => { A.push(a); rhs.push(b); };
  for (let k = 0; k < r; k++) add(row(0, 0, k, Ts[0]), k ? wps.map(() => 0).slice(0, dim).fill(0) : wps[0].slice());
  for (let k = 0; k < r; k++) add(row(n - 1, 1, k, Ts[n - 1]), k ? new Array(dim).fill(0) : wps[n].slice());
  for (let i = 1; i < n; i++) {
    add(row(i - 1, 1, 0, Ts[i - 1]), wps[i].slice()); add(row(i, 0, 0, Ts[i]), wps[i].slice());
    for (let k = 1; k <= 2 * r - 2; k++) { const a = row(i - 1, 1, k, Ts[i - 1]), b = row(i, 0, k, Ts[i]); for (let j = 0; j < M; j++) a[j] -= b[j]; add(a, new Array(dim).fill(0)); }
  }
  /* Gaussian elimination with partial pivoting, all axes at once */
  const B = rhs.map(b => b.slice());
  for (let c = 0; c < M; c++) {
    let p = c; for (let i = c + 1; i < M; i++) if (Math.abs(A[i][c]) > Math.abs(A[p][c])) p = i;
    [A[c], A[p]] = [A[p], A[c]]; [B[c], B[p]] = [B[p], B[c]];
    for (let i = c + 1; i < M; i++) { const f = A[i][c] / A[c][c]; if (!f) continue; for (let j = c; j < M; j++) A[i][j] -= f * A[c][j]; for (let d = 0; d < dim; d++) B[i][d] -= f * B[c][d]; }
  }
  const X = new Array(M);
  for (let i = M - 1; i >= 0; i--) { const x = B[i].slice(); for (let j = i + 1; j < M; j++) for (let d = 0; d < dim; d++) x[d] -= A[i][j] * X[j][d]; X[i] = x.map(v => v / A[i][i]); }
  const t0 = [0]; Ts.forEach((T, i) => t0.push(t0[i] + T));
  /* ev(t, k): the k-th derivative at time t (held at the ends) */
  const ev = (t, k) => {
    t = Math.max(0, Math.min(t0[n], t)); let s = 0; while (s < n - 1 && t > t0[s + 1]) s++;
    const T = Ts[s], u = (t - t0[s]) / T, out = new Array(dim).fill(0);
    if ((t <= 0 || t >= t0[n]) && k > 0) return out;
    for (let j = k; j < N; j++) { const f = fac(j, k) * Math.pow(u, j - k) / Math.pow(T, k); for (let d = 0; d < dim; d++) out[d] += f * X[s * N + j][d]; }
    return out;
  };
  return { ev, t0, T: t0[n], n };
}
/* time allocation: total time split in proportion to segment length ('dist') or equally ('equal') */
function allocate(wps, Ttot, mode) {
  const d = []; for (let i = 1; i < wps.length; i++) d.push(Math.hypot(wps[i][0] - wps[i - 1][0], wps[i][1] - wps[i - 1][1]));
  const w = mode === 'equal' ? d.map(() => 1) : d, s = w.reduce((a, b) => a + b, 0);
  return w.map(x => Ttot * x / s);
}
/* feasibility of a side-view (x, z) trajectory for the course aircraft: thrust = m |a + g z^|, tilt = atan2(ax, az + g) */
function check(tr, m, Tmax, tiltMax, g) {
  let worstT = 0, worstTilt = 0, worstRate = 0, vmax = 0; const bad = [];
  for (let i = 0; i <= 400; i++) {
    const t = tr.T * i / 400, v = tr.ev(t, 1), a = tr.ev(t, 2), j = tr.ev(t, 3), fz = a[1] + g;
    const T = m * Math.hypot(a[0], fz), tilt = Math.atan2(a[0], fz), rate = (fz * j[0] - a[0] * j[1]) / (a[0] * a[0] + fz * fz);
    vmax = Math.max(vmax, Math.hypot(v[0], v[1])); worstT = Math.max(worstT, T); worstTilt = Math.max(worstTilt, Math.abs(tilt)); worstRate = Math.max(worstRate, Math.abs(rate));
    bad.push(T > Tmax || Math.abs(tilt) > tiltMax);
  }
  return { T: worstT, tilt: worstTilt, rate: worstRate, vmax, bad, ok: worstT <= Tmax && worstTilt <= tiltMax };
}
/*END SOLVER*/

/* ---------- page 1: stacked p / v / a / jerk / snap for four ways of moving 2 m ---------- */
const ROWS = [['位置 p', 'm', [-0.3, 2.4], ''], ['速度 v', 'm/s', [-0.3, 2.6], ''], ['加速度 a', 'm/s²', [-4.6, 4.6], '→ 倾角'], ['jerk', 'm/s³', [-17, 17], '→ 角速度'], ['snap', 'm/s⁴', [-120, 120], '→ 力矩']];
const KIND = { step: { c: 'bad', n: '阶跃（瞬移）' }, ramp: { c: 'ink', n: '匀速直线' }, mj: { c: 'b', n: '最小 jerk' }, ms: { c: 'acc', n: '最小 snap' } };
/* impulses (infinite values) per kind and derivative: [time, +1 | -1 | 0 (= ±)] */
const IMP = { step: [[], [[0, 1]], [[0, 0]], [[0, 0]], [[0, 0]]], ramp: [[], [], [[0, 1], [DUR, -1]], [[0, 0], [DUR, 0]], [[0, 0], [DUR, 0]]],
  mj: [[], [], [], [], [[0, 1], [DUR, -1]]], ms: [[], [], [], [], []] };
function figStack(typ) {
  const Wd = 640, x0 = 100, x1 = 528, tx = t => x0 + (t + 0.5) / 3.1 * (x1 - x0), RH = 60, GAP = 9, c = KIND[typ].c;
  let b = '';
  ROWS.forEach((r, k) => {
    const yt = 6 + k * (RH + GAP), yb = yt + RH, ty = v => yb - (Math.max(r[2][0], Math.min(r[2][1], v)) - r[2][0]) / (r[2][1] - r[2][0]) * RH;
    b += `<rect x="${x0}" y="${yt}" width="${x1 - x0}" height="${RH}" rx="4" class="sv-box"/>` +
      `<line x1="${x0}" y1="${ty(0).toFixed(1)}" x2="${x1}" y2="${ty(0).toFixed(1)}" class="sv-l-grid"/>` +
      S.text(x0 - 8, yt + RH / 2 - 2, r[0], 'sv-t', 'end') + S.text(x0 - 8, yt + RH / 2 + 15, r[1], 'sv-s', 'end') +
      (r[3] ? S.text(x1 + 8, yt + RH / 2 + 5, r[3], 'sv-s warn', 'start') : '');
    const pts = [], ts = [];
    for (let t = -0.5; t <= 2.6001; t += 0.01) ts.push(+t.toFixed(4));
    ts.forEach(t => {
      if (Math.abs(t) < 1e-9 || Math.abs(t - DUR) < 1e-9) { const tt = Math.abs(t) < 1e-9 ? 0 : DUR; pts.push([tx(tt), ty(prof(typ, k, tt, -1))]); pts.push([tx(tt), ty(prof(typ, k, tt, 1))]); }
      else pts.push([tx(t), ty(prof(typ, k, t, 1))]);
    });
    b += poly(pts, c, { w: 2.4, cls: 'trace draw', d: 0.15 + 0.12 * k });
    IMP[typ][k].forEach(([t, sgn]) => {
      const x = tx(t), y0 = ty(0);
      if (sgn >= 0) b += ln(x, y0, x, yt + 4, 'bad', { w: 2, d: 0.5 + 0.12 * k });
      if (sgn <= 0) b += ln(x, y0, x, yb - 4, 'bad', { w: 2, d: 0.5 + 0.12 * k });
      b += S.text(x + 7, sgn < 0 ? yb - 8 : yt + 16, sgn > 0 ? '∞' : sgn < 0 ? '−∞' : '±∞', 'sv-t', 'start').replace('class="sv-t"', 'class="sv-t" style="fill:var(--bad)"');
    });
  });
  const yAx = 6 + 5 * (RH + GAP) - GAP + 16;
  [0, 1, 2].forEach(t => { b += S.text(tx(t), yAx, t + ' s', 'sv-s'); });
  b += `<line x1="${tx(0)}" y1="6" x2="${tx(0)}" y2="${yAx - 12}" class="sv-l-soft" stroke-dasharray="3 4" style="stroke-width:1"/><line x1="${tx(DUR)}" y1="6" x2="${tx(DUR)}" y2="${yAx - 12}" class="sv-l-soft" stroke-dasharray="3 4" style="stroke-width:1"/>`;
  return S.svg(Wd, yAx + 6, b, '同一段 2 m、2 s 的移动：位置、速度、加速度、jerk、snap 五条曲线');
}
const CAP1 = {
  step: '<b>阶跃</b>：位置瞬移，速度、加速度都是无穷大，没有飞机做得到。',
  ramp: '<b>匀速直线</b>：起步、停下时速度突变，加速度无穷大，倾角得瞬间变。',
  mj: `<b>最小 jerk</b>：p、v、a 都连续（最大 ${f3(PK.mj.v)} m/s、${f3(PK.mj.a)} m/s²），jerk 两端跳变，snap 无穷大。`,
  ms: `<b>最小 snap</b>：连 jerk 也连续（最大 ${f3(PK.ms.v)} m/s、${f3(Math.abs(PK.ms.a))} m/s²），snap 只在两端有限地跳。` };

/* ---------- page 2: offline flight of the course model (same controller as chapter 8's cascade, side view) ---------- */
function runRef(typ) {
  const q = new K.Quad({ x: 0, z: 1.5 }); q.reset(0, 1.5);
  const out = []; let t = -0.5, n = 0, e = 0, th = 0, thT = 0, wm = 0; const h = 0.002;
  while (t < DUR + 2) {
    t += h; n++;
    const xr = prof(typ, 0, t, 1), vr = prof(typ, 1, t, 1), ar = prof(typ, 2, t, 1);
    const Fx = q.m * (ar + K.clamp(4 * (xr - q.x) + 3.2 * (vr - q.vx), -12, 12)), Fz = q.m * (K.g + 4 * (1.5 - q.z) - 3.2 * q.vz);
    const [T, thd] = K.geo(q, Fx, Fz, TILT); q.step(h, T, K.att(q, thd, 1.5));
    e = Math.max(e, Math.abs(xr - q.x)); wm = Math.max(wm, Math.abs(q.w)); if (Math.abs(q.th) > th) { th = Math.abs(q.th); thT = t; }
    if (n % 5 === 0) out.push([t, K.deg(q.th), K.deg(Math.atan(ar / G))]);
  }
  return { out, e: e * 100, th: K.deg(th), thT, wm: K.deg(wm) };
}
const RUN = { step: runRef('step'), mj: runRef('mj') };
function figRun(withStep) {
  const xr = [-0.5, 4], yr = [-60, 60];
  const ser = [{ pts: RUN.mj.out.map(p => [p[0], p[2]]), c: 'warn', dash: 1, label: '参考要求的倾角' }, { pts: RUN.mj.out.map(p => [p[0], p[1]]), c: 'b', label: '最小 jerk' }];
  if (withStep) ser.push({ pts: RUN.step.out.map(p => [p[0], p[1]]), c: 'bad', label: '阶跃' });
  const mp = pmap(0, 0, 640, 250, xr, yr);
  let b = S.plot(0, 0, 640, 250, { title: '实际倾角（°）', x: xr, y: yr, xt: [0, 1, 2, 3, 4], xu: 's', yt: [-45, 0, 45], series: ser,
    hl: [{ v: 45, c: 'bad', label: '倾角上限 45°' }, { v: -45, c: 'bad' }] });
  b = b.replace(/<polyline points="([^"]*)" class="sv-l-(b|bad)"\/>/g, '<polyline points="$1" pathLength="1" class="sv-l-$2 trace draw" style="--d:.3s;stroke-width:2.4"/>');
  if (withStep) b += pop(`<circle cx="${mp.X(RUN.step.thT).toFixed(1)}" cy="${mp.Y(RUN.step.th).toFixed(1)}" r="5" class="sv-fill-bad"/>` +
    S.text(mp.X(RUN.step.thT) + 10, mp.Y(RUN.step.th) + 4, `${RUN.step.thT.toFixed(2)} s 甩到 ${f1(RUN.step.th)}°`, 'sv-s bad', 'start'), 0.9);
  return S.svg(640, 250, b, '离线飞一趟：阶跃参考和最小 jerk 参考下的实际倾角');
}

/* ---------- page 3: the flatness chain (staged) ---------- */
const TOP = [['n-p', 'p(t)', '位置', 'px'], ['n-v', 'v', '1 阶导', ''], ['n-a', 'a', '2 阶导', ''], ['n-j', 'jerk', '3 阶导', ''], ['n-s', 'snap', '4 阶导', '']];
const figFlat = S.svg(520, 320,
  TOP.map((b, i) => g(b[0], S.box(8 + i * 104, 14, 88, 54, b[1], b[2], b[3]))).join('') +
  [0, 1, 2, 3].map(i => g('a-d' + (i + 1), ln(96 + i * 104, 41, 110 + i * 104, 41, 'soft', { d: 0.2 + 0.15 * i }))).join('') +
  g('n-psi', S.box(8, 112, 120, 54, 'ψ(t)', '机头朝向', 'px')) +
  g('n-A', S.box(150, 112, 154, 54, '推力 T + 姿态 R', 'T = m‖a + g‖', 'hl')) +
  g('n-J', S.box(254, 186, 154, 54, '角速度 ω', '由 jerk 算出', 'hl')) +
  g('n-S', S.box(358, 260, 154, 54, '力矩 τ', '由 snap → 推力差', 'hl')) +
  g('a-A', ln(258, 68, 258, 110, 'acc', { d: 0.8 })) + g('a-psi', ln(128, 139, 148, 139, 'warn', { d: 0.9 })) +
  g('a-J', ln(362, 68, 362, 184, 'acc', { d: 1.0 })) + g('a-S', ln(466, 68, 466, 258, 'acc', { d: 1.1 })) +
  S.text(10, 210, '平坦输出：', 'sv-s warn', 'start') + S.text(10, 230, 'p(t) 和 ψ(t)', 'sv-nw', 'start') +
  S.text(10, 262, '其余全靠求导', 'sv-s', 'start') + S.text(10, 280, '和代数算出', 'sv-s', 'start'),
  '微分平坦：位置往下求导，一层层得到推力和姿态、角速度、力矩');
const TX_FLAT = '\\qc{T}{acc}{T} = m\\,\\big\\|\\qc{a}{warn}{\\mathbf a} + g\\,\\mathbf e_3\\big\\|,\\qquad \\qc{zb}{acc}{\\mathbf z_B} = \\frac{\\mathbf a + g\\,\\mathbf e_3}{\\|\\mathbf a + g\\,\\mathbf e_3\\|}';
const TX_RATE = '\\mathbf h_\\omega = \\frac{m}{T}\\Big(\\dot{\\mathbf a} - (\\mathbf z_B\\!\\cdot\\!\\dot{\\mathbf a})\\,\\mathbf z_B\\Big),\\quad p = -\\mathbf h_\\omega\\!\\cdot\\!\\mathbf y_B,\\quad q = \\mathbf h_\\omega\\!\\cdot\\!\\mathbf x_B,\\quad r = \\dot\\psi\\,\\mathbf e_3\\!\\cdot\\!\\mathbf z_B';

/* ---------- page 4: drag the thrust vector (force triangle m a + m g = T) ---------- */
const VO = [260, 284], VSC = 4.46;                  /* origin (px) and scale (px per newton): m g = 119.9 px, Tmax = 233.8 px */
function figVec() {
  const R = TMAX * VSC, s45 = Math.sin(TILT) * R, c45 = Math.cos(TILT) * R, [ox, oy] = VO, gy = oy - W * VSC;
  return S.svg(520, 310,
    `<path d="M${ox} ${oy} L${(ox - s45).toFixed(1)} ${(oy - c45).toFixed(1)} A${R.toFixed(1)} ${R.toFixed(1)} 0 0 1 ${(ox + s45).toFixed(1)} ${(oy - c45).toFixed(1)} Z" class="sv-fill-tint" style="opacity:.8"/>` +
    `<path d="M${(ox - s45).toFixed(1)} ${(oy - c45).toFixed(1)} L${ox} ${oy} L${(ox + s45).toFixed(1)} ${(oy - c45).toFixed(1)} A${R.toFixed(1)} ${R.toFixed(1)} 0 0 0 ${(ox - s45).toFixed(1)} ${(oy - c45).toFixed(1)}" class="sv-l-bad" stroke-dasharray="5 5" style="fill:none;stroke-width:1.3;opacity:.8"/>` +
    S.text(ox, oy - R - 6, '最大推力 52.4 N', 'sv-s bad') + S.text(ox - s45 - 4, oy - c45 + 18, '倾角 45°', 'sv-s bad', 'end') +
    `<g id="c13-vq" transform="rotate(0 ${ox} ${oy})">${S.quad(ox, oy + 6, 0, 34, {})}</g>` +
    g('v-g', `<line id="c13-vg" x1="${ox}" y1="${oy}" x2="${ox}" y2="${gy.toFixed(1)}" class="sv-l-ink" style="stroke-width:2.5" marker-end="url(#AH-ink)"/>` + S.text(ox - 8, (oy + gy) / 2 - 6, 'm·g', 'sv-t', 'end') + S.text(ox - 8, (oy + gy) / 2 + 12, `${f1(W)} N`, 'sv-s', 'end')) +
    g('v-a', `<line id="c13-va" x1="${ox}" y1="${gy.toFixed(1)}" x2="${ox}" y2="${gy.toFixed(1)}" class="sv-l-warn" style="stroke-width:3" marker-end="url(#AH-warn)"/><text id="c13-vat" x="${ox}" y="${gy - 10}" text-anchor="middle" class="sv-nw">m·a</text>`) +
    g('v-T', `<line id="c13-vT" x1="${ox}" y1="${oy}" x2="${ox}" y2="${gy}" class="sv-l-acc" style="stroke-width:4" marker-end="url(#AH-acc)"/><text id="c13-vTt" x="${ox}" y="${gy}" class="sv-n" text-anchor="start">T</text>`) +
    `<circle id="c13-vh" cx="${ox}" cy="${gy}" r="16" class="sv-fill-acc" style="opacity:.22;cursor:grab"/><circle id="c13-vh2" cx="${ox}" cy="${gy}" r="7" class="sv-fill-acc" style="cursor:grab"/>` +
    `<text id="c13-vr1" x="8" y="22" class="sv-t" text-anchor="start"></text><text id="c13-vr2" x="8" y="44" class="sv-n" text-anchor="start"></text>` +
    `<text id="c13-vr3" x="8" y="66" class="sv-n" text-anchor="start"></text><text id="c13-vr4" x="8" y="88" class="sv-s bad" text-anchor="start"></text>` +
    S.text(512, 300, '拖绿色圆点', 'sv-s', 'end'),
    '力三角形：推力 = m·a + m·g，拖动推力箭头的尖端');
}
const TX_VEC = '\\qc{thr}{acc}{\\mathbf T} = m\\,\\qc{acc}{warn}{\\mathbf a} + \\qc{grav}{ink}{m g\\,\\mathbf e_3}';

/* ---------- page 5: jerk and the pitch rate it asks for (minimum jerk vs minimum snap) ---------- */
function figRate(both) {
  const xr = [-0.3, 2.4], ts = []; for (let t = -0.3; t <= 2.4001; t += 0.01) ts.push(+t.toFixed(4));
  const series = (typ, fn) => { const pts = []; ts.forEach(t => { if (Math.abs(t) < 1e-9 || Math.abs(t - DUR) < 1e-9) { const tt = Math.abs(t) < 1e-9 ? 0 : DUR; pts.push([tt, fn(typ, tt, -1)]); pts.push([tt, fn(typ, tt, 1)]); } else pts.push([t, fn(typ, t, 1)]); }); return pts; };
  const jerk = (typ, t, s) => prof(typ, 3, t, s), rate = (typ, t, s) => K.deg(rateOf(prof(typ, 2, t, s), prof(typ, 3, t, s)));
  const sj = [{ pts: series('ms', jerk), c: 'acc', label: '最小 snap' }], sr = [{ pts: series('ms', rate), c: 'acc', label: '最小 snap' }];
  if (both) { sj.push({ pts: series('mj', jerk), c: 'b', label: '最小 jerk' }); sr.push({ pts: series('mj', rate), c: 'b', label: '最小 jerk' }); }
  const tr = s => s.replace(/<polyline points="([^"]*)" class="sv-l-(acc|b)"\/>/g, '<polyline points="$1" pathLength="1" class="sv-l-$2 trace draw" style="--d:.3s;stroke-width:2.4"/>');
  const w0 = K.deg(rateOf(0, prof('mj', 3, 0, 1))), mp = pmap(0, 200, 640, 220, xr, [-100, 100]);
  let b = tr(S.plot(0, 0, 640, 200, { title: 'jerk（m/s³）', x: xr, y: [-17, 17], xt: [0, 1, 2], xu: 's', yt: [-15, 0, 15], series: sj })) +
    tr(S.plot(0, 200, 640, 220, { title: '需要的俯仰角速度（°/s）', x: xr, y: [-100, 100], xt: [0, 1, 2], xu: 's', yt: [-80, 0, 80], series: sr }));
  if (both) b += pop(`<circle cx="${mp.X(0).toFixed(1)}" cy="${mp.Y(w0).toFixed(1)}" r="6" class="sv-fill-bad"/>` + ln(mp.X(0) + 4, mp.Y(0) - 2, mp.X(0) + 4, mp.Y(w0) + 8, 'bad', { w: 2 }) +
    S.text(mp.X(0) + 14, mp.Y(w0) + 5, `t = 0：从 0 跳到 ${f1(w0)}°/s`, 'sv-s bad', 'start'), 0.9);
  return S.svg(640, 420, b, 'jerk 和平坦性要求的角速度：最小 jerk 起步时角速度跳变，最小 snap 从 0 起步');
}

/* ---------- page 6: walkthrough figures (2 m in 2 s) ---------- */
const MJ = PK.mj, aP = 10 / Math.sqrt(3) * LD / (DUR * DUR), tP = DUR * (0.5 - Math.sqrt(3) / 6),   /* analytic peak: t = 0.211 D */
  FH = M * aP, TP = M * Math.hypot(G, aP), TILTP = K.deg(Math.atan(aP / G));
const J0 = prof('mj', 3, 0, 1), W0 = rateOf(0, J0), S0 = prof('ms', 4, 0, 1), AL0 = S0 / G, TQ0 = IY * AL0, DF0 = TQ0 / ARM;
const D1 = 1, A1 = 10 / Math.sqrt(3) * LD / (D1 * D1), TILT1 = K.deg(Math.atan(A1 / G)), DMIN = Math.sqrt(10 / Math.sqrt(3) * LD / G);
function wRef() {
  const xr = [-0.3, 2.4], yr = [-3.5, 3.5], ts = []; for (let t = -0.3; t <= 2.4001; t += 0.02) ts.push(t);
  const mp = pmap(0, 0, 820, 240, xr, yr);
  return S.svg(820, 240, S.plot(0, 0, 820, 240, { title: '最小 jerk：2 s 飞 2 m', x: xr, y: yr, xt: [0, 0.5, 1, 1.5, 2], xu: 's', yt: [-3, 0, 2, 3],
    series: [{ pts: ts.map(t => [t, prof('mj', 0, t, 1)]), c: 'soft', label: '位置 m' }, { pts: ts.map(t => [t, prof('mj', 1, t, 1)]), c: 'b', label: '速度 m/s' }, { pts: ts.map(t => [t, prof('mj', 2, t, 1)]), c: 'warn', label: '加速度 m/s²' }] }) +
    `<circle cx="${mp.X(1)}" cy="${mp.Y(MJ.v)}" r="5" class="sv-fill-b"/>` + S.text(mp.X(1) + 8, mp.Y(MJ.v) - 8, `${f3(MJ.v)} m/s`, 'sv-nb', 'start') +
    `<circle cx="${mp.X(tP)}" cy="${mp.Y(aP)}" r="5" class="sv-fill-warn"/>` + S.text(mp.X(tP) + 8, mp.Y(aP) - 8, `${f3(aP)} m/s²（t = ${f3(tP)} s）`, 'sv-nw', 'start'), '参考曲线');
}
function wVec() {
  const ox = 120, oy = 210, k = 6, X = ox + FH * k, Y = oy - W * k;
  return S.svg(820, 240, `<line x1="${ox}" y1="${oy}" x2="${ox}" y2="${Y}" class="sv-l-ink" style="stroke-width:2.5" marker-end="url(#AH-ink)"/>` + S.text(ox - 8, (oy + Y) / 2, `m·g = ${f2(W)} N`, 'sv-t', 'end') +
    `<line x1="${ox}" y1="${Y}" x2="${X}" y2="${Y}" class="sv-l-warn" style="stroke-width:2.5" marker-end="url(#AH-warn)"/>` + S.text((ox + X) / 2, Y - 10, `m·a = ${f2(FH)} N`, 'sv-nw') +
    `<line x1="${ox}" y1="${oy}" x2="${X}" y2="${Y}" class="sv-l-acc" style="stroke-width:4" marker-end="url(#AH-acc)"/>` + S.text(X + 10, Y + 30, `T = ${f2(TP)} N`, 'sv-n', 'start') +
    S.text(470, 80, `T = 2.74 × √(${f3(aP)}² + 9.81²)`, 'sv-t', 'start') + S.text(470, 110, `= ${f2(TP)} N，最大推力的 ${f1(TP / TMAX * 100)} %`, 'sv-n', 'start') +
    S.text(470, 150, '推力向量 = m·(a + g)', 'sv-s', 'start'), '力三角形');
}
function wTilt() {
  return S.svg(820, 240, S.quad(220, 140, TILTP, 110, { fl: 60, fr: 60 }) +
    `<line x1="220" y1="140" x2="220" y2="20" class="sv-l-soft" stroke-dasharray="4 4"/><line x1="220" y1="140" x2="${(220 + 120 * Math.sin(K.rad(TILTP))).toFixed(1)}" y2="${(140 - 120 * Math.cos(K.rad(TILTP))).toFixed(1)}" class="sv-l-acc" style="stroke-width:3" marker-end="url(#AH-acc)"/>` +
    S.text(290, 40, `${f1(TILTP)}°`, 'sv-n', 'start') +
    S.text(470, 90, `倾角 = arctan(${f3(aP)} ÷ 9.81)`, 'sv-t', 'start') + S.text(470, 120, `= ${f1(TILTP)}°`, 'sv-n', 'start') +
    S.text(470, 160, '机身 z 轴必须对准 a + g（第 3 章）', 'sv-s', 'start'), '倾角');
}
const wRate = () => figRate(true).replace('viewBox="0 0 640 420"', 'viewBox="0 0 640 420" style="max-height:300px"');
function wTorque() {
  const Lf = 12 + 4 * 5, Rf = 12 + 4 * 5 - DF0 * 12;
  return S.svg(820, 240, S.quad(200, 150, 0, 110, { fl: Lf + DF0 * 6, fr: Rf + DF0 * 6 }) +
    S.text(70, 70, '左 +' + f2(DF0 / 2) + ' N', 'sv-n', 'middle') + S.text(330, 80, '右 −' + f2(DF0 / 2) + ' N', 'sv-nb', 'middle') +
    S.text(450, 60, `snap ${f1(S0)} m/s⁴ ÷ 9.81 = ${f1(AL0)} rad/s²`, 'sv-t', 'start') +
    S.text(450, 95, `力矩 = 0.03 × ${f1(AL0)} = ${f3(TQ0)} N·m`, 'sv-n', 'start') +
    S.text(450, 130, `推力差 = ${f3(TQ0)} ÷ 0.25 = ${f2(DF0)} N`, 'sv-n', 'start') +
    S.text(450, 170, '最小 jerk 在这一刻要无穷大的力矩', 'sv-s bad', 'start'), '力矩');
}
function wFeas() {
  const Ds = [2, 1.5, 1.2, 1.0];
  let b = S.text(20, 24, '同样 2 m，最小 jerk，只改总时间', 'sv-t', 'start');
  const x0 = 150, sc = 8;
  b += `<line x1="${x0 + 45 * sc}" y1="34" x2="${x0 + 45 * sc}" y2="220" class="sv-l-bad" stroke-dasharray="5 4"/>` + S.text(x0 + 45 * sc + 6, 46, '45° 上限', 'sv-s bad', 'start');
  Ds.forEach((D, i) => { const a = 10 / Math.sqrt(3) * LD / D / D, th = K.deg(Math.atan(a / G)), y = 50 + i * 42, bad = th > 45;
    b += S.text(x0 - 12, y + 17, D + ' s', 'sv-t', 'end') + `<rect x="${x0}" y="${y}" width="${(th * sc).toFixed(1)}" height="24" rx="4" class="sv-fill-${bad ? 'bad' : 'acc'}" opacity=".78"/>` +
      S.text(x0 + th * sc + 8, y + 17, `${f1(th)}°（a = ${f2(a)} m/s²）`, bad ? 'sv-s bad' : 'sv-s', 'start'); });
  return S.svg(820, 240, b, '最大倾角随总时间');
}

/* ---------- page 7: waypoints, segments, time allocation (staged) ---------- */
const WP = [[0, 1.0], [2, 2.5], [4.5, 1.2], [6, 2.2]], T7 = 5, T7s = 3.5;
const tr7 = polyTraj(WP, allocate(WP, T7, 'dist'), 4), tr7e = polyTraj(WP, allocate(WP, T7, 'equal'), 4), tr7s = polyTraj(WP, allocate(WP, T7s, 'dist'), 4);
const ck7 = check(tr7, M, TMAX, TILT, G), ck7e = check(tr7e, M, TMAX, TILT, G), ck7s = check(tr7s, M, TMAX, TILT, G);
function figWay() {
  const px = x => 22 + (x + 0.4) * 74, pz = z => 330 - (z - 0.6) * 122;
  const segPts = (tr, i) => { const pts = []; for (let k = 0; k <= 60; k++) { const t = tr.t0[i] + (tr.t0[i + 1] - tr.t0[i]) * k / 60, p = tr.ev(t, 0); pts.push([px(p[0]), pz(p[1])]); } return pts; };
  let b = '';
  b += g('w-eq', poly((() => { const p = []; for (let k = 0; k <= 180; k++) { const q = tr7e.ev(tr7e.T * k / 180, 0); p.push([px(q[0]), pz(q[1])]); } return p; })(), 'b', { dash: 1, w: 2 }) + S.text(px(2.75), pz(2.78), '平均分时间', 'sv-s b', 'start'));
  for (let i = 0; i < 3; i++) b += g('w-seg w-s' + i, poly(segPts(tr7, i), 'acc', { draw: true, w: 3, cls: 'trace', d: 0.3 + 0.3 * i }));
  /* red overlay: the parts that are infeasible when the same path is flown in 3.5 s */
  let red = '', run = [];
  ck7s.bad.forEach((bd, k) => { const p = tr7s.ev(tr7s.T * k / 400, 0); if (bd) run.push([px(p[0]), pz(p[1])]); else if (run.length) { red += poly(run.length > 1 ? run : run.concat(run), 'bad', { w: 6 }); run = []; } });
  if (run.length) red += poly(run, 'bad', { w: 6 });
  b += g('w-red', red + S.text(px(5.2), pz(2.85), `压到 ${T7s} s：红色段超 45°`, 'sv-s bad'));
  const TL = [[0.6, 2.2, 'end'], [3.6, 0.68, 'middle'], [5.25, 1.28, 'start']];
  b += g('w-time', [0, 1, 2].map(i => S.text(px(TL[i][0]), pz(TL[i][1]), `T${i + 1} = ${f2(tr7.t0[i + 1] - tr7.t0[i])} s`, 'sv-nw', TL[i][2])).join(''));
  b += g('w-join', `<circle cx="${px(WP[1][0])}" cy="${pz(WP[1][1])}" r="22" class="sv-l-warn" style="fill:none;stroke-width:2" stroke-dasharray="4 3"/>` + S.text(px(WP[1][0]) - 28, pz(WP[1][1]) - 20, 'p, v, a, jerk… 都连续', 'sv-s warn', 'end'));
  b += g('w-pts', WP.map((w, i) => pop(`<circle cx="${px(w[0])}" cy="${pz(w[1])}" r="7" class="sv-fill-warn"/>` + S.text(px(w[0]), pz(w[1]) + (i === 2 ? 24 : -14), 'W' + i, 'sv-t'), 0.1 + 0.1 * i)).join(''));
  return S.svg(540, 350, b, '四个航点，三段七次多项式');
}
const TX_SNAP = 'J = \\int_0^{T} \\Big\\| \\frac{d^4 \\mathbf p}{dt^4} \\Big\\|^2 dt \\;\\to\\; \\min,\\qquad \\mathbf p_i(t) = \\sum_{k=0}^{7} c_{ik}\\, t^k';

/* ---------- page 9: where the chapter sits ---------- */
const figRel = S.svg(820, 170,
  pop(S.box(6, 30, 170, 76, '规划层', '避障，给出走廊 / 航点', 'b'), 0.2) + ln(178, 68, 206, 68, 'soft', { d: 0.4 }) +
  pop(S.box(208, 30, 190, 76, '轨迹生成（本章）', '多项式 + 时间分配', 'hl'), 0.4) + ln(400, 68, 428, 68, 'acc', { d: 0.6 }) +
  pop(S.box(430, 30, 200, 76, '跟踪控制器', '第 8、12、14、16 章', ''), 0.6) + ln(632, 68, 660, 68, 'soft', { d: 0.8 }) +
  pop(S.box(662, 30, 152, 76, 'PX4 内环', '第 6 章 · 推力 + 角速度', 'px'), 0.8) +
  S.text(192, 128, '航点、走廊', 'sv-s') + S.text(414, 128, 'p, v, a, jerk, ψ', 'sv-s acc') + S.text(646, 128, '推力 + 角速度', 'sv-s') +
  S.text(410, 158, '不可行 → 退回规划层，不飞', 'sv-s bad'),
  '规划层 → 轨迹生成 → 跟踪控制 → PX4');

const tex = s => K.tex ? K.tex(s, { display: true }) : s;
el.innerHTML = `
<div id="hook"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>参考轨迹为什么必须平滑？平滑到几阶导数？</li>
<li>为什么只规划位置（和机头朝向）就够——“微分平坦”是什么？</li>
<li>怎样穿过一串航点生成最小 snap 轨迹？时间给多少才飞得出来？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c3">第 3 章</a> 想平移先倾斜 · <a href="#c4">第 4 章</a> 牛顿–欧拉 · <a href="#c10">第 10 章</a> 变化率与代价 J · <a href="#c12">第 12 章</a> SE(3) 控制</p>
<p>第 12 章的控制器要一条<b>参考轨迹</b>：每一刻想在哪（p）、多快（v）、加速度多大（a）。这一章讲这条轨迹怎么来。</p>

<h2>位置一跳，加速度无穷大</h2>
<p class="lead1">同样 2 s 飞 2 m，四种走法。用按钮切换，看哪一行出现红色的 ∞（无穷大）。</p>
<p><span class="term">导数</span>就是变化率（第 10 章的“字母上一点”）：速度是位置的导数，加速度是速度的导数。再往下：<span class="term">jerk</span>（加加速度）= 加速度的变化率，<span class="term">snap</span> = jerk 的变化率，也就是位置求导 3 次、4 次。它们对飞机有实际意义（图右侧）：加速度定机身倾角（第 3 章），jerk 定倾角变多快（角速度），snap 定角加速度，也就是力矩（桨之间的推力差）。</p>
<p>“最小 jerk”“最小 snap”：在所有从起点到终点的曲线里，挑整段 jerk²（或 snap²）累加起来最小、也就是最“温和”的那条（和第 10 章的总分 J 同一个想法）。</p>
<div id="stk"></div>
${K.more('两条曲线的公式和峰值', `<p>从静止到静止的一段（距离 L，时长 D，s = t / D）：<b>最小 jerk</b>（让 ∫jerk² dt 最小）的解是五次多项式 x = L(10s³ − 15s⁴ + 6s⁵)，最大速度 1.875 L/D（t = D/2），最大加速度 5.774 L/D²（t = 0.211 D），jerk 在两端从 0 跳到 60 L/D³。<b>最小 snap</b>（让 ∫snap² dt 最小）的解是七次多项式 x = L(35s⁴ − 84s⁵ + 70s⁶ − 20s⁷)，最大速度 2.1875 L/D，最大加速度 7.513 L/D²，最大 jerk 52.5 L/D³（在中点），snap 在两端从 0 跳到 ±840 L/D⁴（有限）。</p>
<p>注意：最小 snap 的峰值加速度反而<b>更大</b>（2 m / 2 s：${f3(Math.abs(PK.ms.a))} 对 ${f3(PK.mj.a)} m/s²）。它把“平滑”花在了起步和停下：两端连 jerk 都从 0 开始，于是中间得追得更猛。换来的是角速度连续、力矩有限。</p>`)}

<h2>阶跃让机身猛甩</h2>
<p class="lead1">参考不平滑会怎样？用第 12 章那种控制器离线飞一趟就知道。</p>
<div id="pr2"></div>
<div id="run2"></div>
${K.more('这个离线实验怎么做的', `<p>示例飞机的侧视模型（第 4 章，2.74 kg，电机延迟 30 ms），外环是带参考加速度前馈的 PD 位置控制（Kp = 4 /s²，Kd = 3.2 /s，修正量限幅 12 m/s²），把“想要的力”换成推力和倾角（第 12 章的几何做法），倾角限到 45°（PX4 默认 MPC_TILTMAX_AIR），内环跟踪倾角。阶跃参考：t = 0 时目标一下从 0 跳到 2 m；最小 jerk：2 s 飞完。结果：阶跃 ${RUN.step.thT.toFixed(2)} s 内甩到 ${f1(RUN.step.th)}°，角速度最高 ${RUN.step.wm.toFixed(0)}°/s，位置误差 200 cm（起步那一刻）；最小 jerk 最大倾角 ${f1(RUN.mj.th)}°、角速度 ${RUN.mj.wm.toFixed(0)}°/s、最大误差 ${f1(RUN.mj.e)} cm。橙色虚线是由参考加速度算出的“需要的倾角” arctan(a / g)（下一页的平坦性），实际倾角略滞后于它。</p>
<p>真机上：PX4 在自动模式（任务、定点）里会自己把航点变平滑（见“在真实系统里”）；但在 offboard 模式下你发什么它跟什么，参考跳一下，飞机就猛甩一下。</p>`)}

<h2>只规划位置就够</h2>
<p class="lead1">给出位置曲线和机头朝向，其余全能算出来。</p>
<div id="stFlat"></div>
<div class="formula" id="fxFlat">${tex(TX_FLAT)}
<div class="where">T：总推力；m：质量 2.74 kg；a：参考加速度；g e<sub>3</sub>：竖直向上 9.81 m/s²；‖…‖：箭头的长度；z<sub>B</sub>：机身 z 轴的方向。读法：推力大小 = m × “a + g”这根箭头的长度，机身 z 轴就指向这根箭头（和第 12 章没有纠偏时的 F 一样）。</div></div>
<p>这个性质叫<span class="term">微分平坦</span>（differential flatness）：只要给出位置 p(t) 和机头朝向（偏航角）ψ(t)，推力、姿态、角速度、力矩都能靠<b>求导 + 代数</b>算出来，不用解方程、不用仿真。p 和 ψ 叫<span class="term">平坦输出</span>。所以规划器只管画位置曲线。</p>
${K.more('展开：角速度公式、前提和出处', `<div class="formula">${tex(TX_RATE)}</div>
<p>符号：x<sub>B</sub>、y<sub>B</sub> 由 z<sub>B</sub> 和机头朝向 ψ 构造；ȧ 就是 jerk；p、q、r 机体角速度（这里 z 朝上，ENU）。把 ω 再求一次导、乘转动惯量，就是需要的力矩，里面出现 snap。</p>
<p>微分平坦的一般概念由 Fliess 等 1995 提出：系统的全部状态和输入都能写成某几个“平坦输出”及其有限阶导数的代数函数。Mellinger 和 Kumar 2011 把它系统地用于四旋翼的轨迹生成和控制。</p>
<p>前提：理想刚体模型（不计阻力，或把阻力写进模型：Faessler 等 2018），并且 a + g e₃ ≠ 0（自由落体时推力为零，方向定不下来）。还有一个数学上的奇点：z<sub>B</sub> 水平时 x<sub>B</sub> 的构造失效（机身倒立飞行才会遇到）。</p>`)}

<h2>推力方向就是 a + g</h2>
<p class="lead1">想要的加速度加上“托住重力”，就是推力。拖一下试试。</p>
<div id="vecbox" style="max-width:600px"></div>
<div class="formula" id="fxVec">${tex(TX_VEC)}</div>
<p class="try" data-chip="试一试">把圆点拖出浅色区：倾角超 45° 或推力超 52.4 N，读数变红。</p>

<h2>jerk 决定角速度</h2>
<p class="lead1">倾角 = arctan(a / g)，所以倾角变多快，取决于 a 变多快，也就是 jerk。</p>
<p>水平飞、加速度不大时：<b>需要的角速度 ≈ jerk ÷ g</b>（单位 rad/s）。jerk 一跳，角速度就跟着跳；角速度一跳，就要无穷大的角加速度（力矩），电机做不到。</p>
<div id="pr5"></div>
<div id="rate5"></div>
${K.more('为什么 jerk 对应角速度', `<p>只看水平加速度 a（高度不变）：倾角 θ = arctan(a / g)。对时间求导：θ̇ = g·j / (g² + a²)，j 是 jerk。所以 jerk 一跳，需要的角速度就跳。最小 jerk 起步时 j 从 0 跳到 60 L/D³ = ${f1(J0)} m/s³，θ̇ 从 0 跳到 ${f3(W0)} rad/s（${f1(K.deg(W0))}°/s），角加速度（力矩）是无穷大的冲击。最小 snap 起步时 jerk = 0，θ̇ 从 0 平滑地长起来，全程最大 ${f1(Math.abs(K.deg(rateOf(prof('ms', 2, 1, 1), prof('ms', 3, 1, 1)))))}°/s（t = 1 s）。</p>`)}

<h2>用数字走一遍</h2>
<div id="walk"></div>

<h2>航点之间：最小 snap</h2>
<p class="lead1">每两个航点之间一段七次多项式，接口处光滑，时间要分好。</p>
<div id="stWay"></div>
<div class="formula">${tex(TX_SNAP)}
<div class="where">读法：d⁴p/dt⁴ 就是 snap（位置求导 4 次）；∫…dt 把整段的 snap² 累加起来，越小越温和（→ min = 让它最小）。右边：第 i 段是一个七次多项式 c₀ + c₁t + c₂t² + … + c₇t⁷（Σ 是“把 k = 0 到 7 的项加起来”），8 个系数 c 待定。</div></div>
${K.more('展开：怎么解、时间怎么分', `<p><b>怎么解</b>：每段 8 个系数。约束：起点、终点给定位置，速度、加速度、jerk 为 0；每个中间航点给定位置，并且两侧直到 6 阶导数相等。数一数正好和未知数一样多，解一个线性方程组就得到最小 snap 的解（变分法的结论：最优解在每段内满足 d⁸p/dt⁸ = 0，即七次多项式，并在中间航点处 6 阶连续）。本页和“动手”页的曲线都是在你的浏览器里这样实时解出来的。Mellinger 和 Kumar 2011 把它写成二次规划（QP），还可以加不等式约束（例如走廊）；Richter 等 2016 给出无约束时的闭式解；Wang 等 2022 的 MINCO 把各段时长也当作变量一起优化。</p>
<p><b>时间分配</b>：总时长给定后，每段分多少是另一个优化问题。常见的简单规则是按距离分或平均分；Mellinger 和 Kumar 用梯度下降调整各段时长。本页的例子：总长 ${T7} s，按距离分，最大倾角 ${f1(K.deg(ck7.tilt))}°；平均分 ${f1(K.deg(ck7e.tilt))}°。</p>
<p><b>整体压缩时间</b>：所有段的时长同乘 k，路径形状不变，速度 ×1/k，加速度 ×1/k²，jerk ×1/k³。从 ${T7} s 压到 ${T7s} s：加速度 ×${f2((T7 / T7s) ** 2)}，最大倾角从 ${f1(K.deg(ck7.tilt))}° 涨到 ${f1(K.deg(ck7s.tilt))}°，最大推力从 ${f1(ck7.T)} N 涨到 ${f1(ck7s.T)} N。</p>`)}

<h2>动手：拖航点</h2>
<div id="pr8"></div>
<div id="d10"></div>

<h2>和前后章的关系</h2>
<p class="lead1">规划层给航点，本章把它变成平滑参考，控制器去跟踪。</p>
<p><span class="term">规划层</span>负责避开障碍、决定大致走哪条路，给出<span class="term">航点</span>（必须经过的点）或<span class="term">走廊</span>（一串可以安全飞的空间盒子）。</p>
${K.fig(figRel, '本章（蓝绿）夹在规划层和跟踪控制器之间。')}
<div id="tlRel"></div>

<h2>在真实系统里</h2>
<p class="lead1">真机上，参考轨迹还要守住 PX4 的这些上限。</p>
<p>在自动模式（任务、定点）里，PX4 会自己把航点变平滑；在 offboard 模式（<a href="#c6">第 6 章</a>：外部电脑直接发指令）下，你发什么它跟什么，所以轨迹必须自己生成好、自己检查能不能飞。</p>
<div id="tlPx4"></div>
${K.more('展开：PX4 自己怎么生成轨迹', `<p>PX4 v1.18 在自动模式（任务、定点、Go-to）里，由飞行任务 FlightTaskAuto 调用 <span class="mono">src/lib/motion_planning/PositionSmoothing</span>：每个轴一段<b>限 jerk 的 S 形曲线</b>（jerk 分段为常数），水平加速度上限 <span class="mono">MPC_ACC_HOR</span>（默认 3 m/s²），jerk 上限 <span class="mono">MPC_JERK_AUTO</span>（4 m/s³），巡航速度 <span class="mono">MPC_XY_CRUISE</span>（5 m/s），上升/下降加速度 <span class="mono">MPC_ACC_UP_MAX</span> 4 / <span class="mono">MPC_ACC_DOWN_MAX</span> 3 m/s²。位置环还会把倾角限在 <span class="mono">MPC_TILTMAX_AIR</span>（45°），姿态环把角速度限在 <span class="mono">MC_ROLLRATE_MAX</span> / <span class="mono">MC_PITCHRATE_MAX</span>（220°/s）。这些默认值都核对过 PX4 v1.18 的参数文件。</p>
<p><b>offboard 模式</b>（第 6 章）：PX4 不再替你平滑。发位置设定点时可以同时给速度、加速度（TrajectorySetpoint 的 velocity、acceleration 字段）作为前馈；发推力 + 角速度（CTBR）时，前馈就在你自己的控制器里（第 12 章）。所以 offboard 下轨迹必须自己生成好、自己检查可不可飞。</p>`)}
${K.ours('', K.more('展开：开源工具里的做法', `<p>常见开源实现：mav_trajectory_generation（ETH，Richter 等的多项式方法）、MINCO / GCOPTER（浙大 FAST Lab，Wang 等 2022）。它们都输出位置多项式，再用微分平坦算出姿态、角速度前馈交给控制器。</p>`))}

<h2>记住三件事 + 小测验</h2>
<div id="tlKey"></div>
<div id="q10"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>D. Mellinger, V. Kumar, 2011. Minimum Snap Trajectory Generation and Control for Quadrotors. <i>IEEE ICRA 2011</i>, 2520–2525. —— 最小 snap、平坦性、航点 QP 与时间分配。</li>
<li>M. Fliess, J. Lévine, P. Martin, P. Rouchon, 1995. Flatness and Defect of Non-linear Systems: Introductory Theory and Examples. <i>International Journal of Control</i> 61(6):1327–1361. —— 微分平坦的原始定义。</li>
<li>C. Richter, A. Bry, N. Roy, 2016. Polynomial Trajectory Planning for Aggressive Quadrotor Flight in Dense Indoor Environments. <i>Robotics Research (ISRR 2013)</i>, Springer STAR 114:649–666. —— 无约束闭式解，实用的多段多项式。</li>
<li>Z. Wang, X. Zhou, C. Xu, F. Gao, 2022. Geometrically Constrained Trajectory Optimization for Multicopters. <i>IEEE Transactions on Robotics</i> 38(5):3259–3278. —— MINCO：时间和航点一起优化。</li>
<li>T. Flash, N. Hogan, 1985. The Coordination of Arm Movements: An Experimentally Confirmed Mathematical Model. <i>Journal of Neuroscience</i> 5(7):1688–1703. —— 最小 jerk 曲线的出处。</li>
</ul>
<p class="credits"><b>素材来源：</b>封面 3D 模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）。图标：Tabler Icons（MIT）。公式排版：KaTeX（MIT）。本章其余图都由页面代码实时画出。</p>`;

if (K.texAll) K.texAll(el);

/* ---------- page 0: hook — the X500 flies a figure-8, attitude from flatness ---------- */
{
  const A8 = 2, unit = (() => { let u = 0; for (let i = 0; i <= 4000; i++) { const th = 2 * Math.PI * i / 4000; u = Math.max(u, Math.hypot(A8 * Math.sin(th), 2 * A8 * Math.sin(2 * th))); } return u; })();
  const OM = Math.sqrt(4 / unit), LAP = 2 * Math.PI / OM, SC = 0.22;            /* peak 4 m/s^2 (benchmark grade G2); shown at 1/4.5 scale */
  let tilt8 = 0, rate8 = 0;
  for (let i = 0; i <= 4000; i++) { const th = 2 * Math.PI * i / 4000, ax = -A8 * OM * OM * Math.sin(th), ay = -2 * A8 * OM * OM * Math.sin(2 * th);
    const jx = -A8 * OM ** 3 * Math.cos(th), jy = -4 * A8 * OM ** 3 * Math.cos(2 * th), n = Math.hypot(ax, ay, G), z = [ax / n, ay / n, G / n], d = jx * z[0] + jy * z[1];
    tilt8 = Math.max(tilt8, Math.atan(Math.hypot(ax, ay) / G)); rate8 = Math.max(rate8, Math.hypot(jx - d * z[0], jy - d * z[1], -d * z[2]) / n); }
  const hud = { tilt: 0, T: W };
  const hk = K.hook ? K.hook(el.querySelector('#hook'), {
    title: '第 13 章 · 轨迹生成与微分平坦',
    lead: '只画一条位置曲线，倾角、推力、角速度全都算得出来。',
    stats: [{ v: 4, unit: 'm/s²', label: '8 字最大加速度' }, { v: +f1(K.deg(tilt8)), dec: 1, unit: '°', label: '平坦性算出的最大倾角' },
      { v: +f2(LAP), dec: 2, unit: 's', label: '飞一圈' }, { v: Math.round(K.deg(rate8)), unit: '°/s', label: '最大角速度' }],
    visual: 'x500',
    model3d: { arrows: true, bob: false, spin: 0, view: { az: -1.05, el: 0.62, dist: 1.75 }, hint: '拖动旋转视角 · 8 字按 1/4.5 缩小显示',
      hud: () => `倾角 <b>${f1(hud.tilt)}°</b> · 推力 <b>${f1(hud.T)} N</b>` } }) : null;
  const vw = hk && hk.viewer;
  if (vw) {
    /* the path, drawn once as small world-frame arrows along the curve (NED: x north, y east) */
    for (let i = 0; i < 28; i++) { const th = 2 * Math.PI * i / 28;
      vw.arrow('p' + i, { frame: 'world', origin: [SC * A8 * Math.sin(th), SC * A8 / 2 * Math.sin(2 * th), 0], dir: [Math.cos(th), Math.cos(2 * th), 0], length: 0.045, color: 'b' }); }
    let t = RM() ? LAP * 0.25 : 0;
    const pose = t => { const th = OM * t, aN = -A8 * OM * OM * Math.sin(th), aE = -2 * A8 * OM * OM * Math.sin(2 * th), n = Math.hypot(aN, aE, G);
      hud.tilt = K.deg(Math.atan(Math.hypot(aN, aE) / G)); hud.T = M * n;
      vw.set({ x: SC * A8 * Math.sin(th), y: SC * A8 / 2 * Math.sin(2 * th), z: 0, roll: K.deg(Math.asin(aE / n)), pitch: K.deg(Math.atan2(-aN, G)), yaw: 0,
        thrust: [hud.T / TMAX, hud.T / TMAX, hud.T / TMAX, hud.T / TMAX] }); };
    pose(t);
    K.loop(dt => { if (!hk.el.offsetParent || RM()) return; t = (t + Math.min(dt, 0.05)) % LAP; pose(t); });
  }
}

/* ---------- page 1: stacked derivatives with a selector ---------- */
{
  const box = el.querySelector('#stk');
  const fig = K.h(`<figure class="svgfig">${figStack('mj')}<figcaption>${CAP1.mj}</figcaption></figure>`);
  const ctl = K.box(box, 'controls');
  box.appendChild(fig); glow(fig.querySelector('svg'));
  K.seg(ctl, { label: '参考线', options: [['step', '阶跃'], ['ramp', '匀速直线'], ['mj', '最小 jerk'], ['ms', '最小 snap']], value: 'mj',
    on: v => { fig.querySelector('svg').outerHTML = figStack(v); fig.querySelector('figcaption').innerHTML = CAP1[v]; glow(fig.querySelector('svg')); } });
}

/* ---------- page 2: predict, then the step curve joins the plot ---------- */
{
  const rb = el.querySelector('#run2');
  const fig = K.h(`<figure class="svgfig">${figRun(false)}<figcaption>最小 jerk（蓝）几乎贴着参考要求的倾角 arctan(a / g)（橙虚线）。阶跃会怎样？先猜。</figcaption></figure>`);
  rb.appendChild(fig); glow(fig.querySelector('svg'));
  const show = () => { fig.querySelector('svg').outerHTML = figRun(true); glow(fig.querySelector('svg'));
    fig.querySelector('figcaption').innerHTML = `阶跃：${RUN.step.thT.toFixed(2)} s 甩到 <b>${f1(RUN.step.th)}°</b>，角速度 ${RUN.step.wm.toFixed(0)}°/s；最小 jerk：最大 ${f1(RUN.mj.th)}°、${RUN.mj.wm.toFixed(0)}°/s。`; };
  if (K.predict) K.predict(el.querySelector('#pr2'), { q: '同一个控制器，参考位置一下从 0 跳到 2 m（阶跃）。机身会怎样？',
    options: ['和平滑参考差不多', '一瞬间甩到很大倾角，再反向拉回', '原地不动，等误差慢慢消', '马上翻过去坠毁'], answer: 1,
    hint: '控制器看到 2 m 的误差，立刻要最大的水平力：倾角只能猛打。', reveal: '对：要无穷大的加速度做不到，控制器只能把倾角猛打到很大，冲过头再拉回。', onReveal: show });
  else show();
}

/* ---------- page 3: flatness stage + formula links ---------- */
const stage = (sel, o) => K.stage ? K.stage(el.querySelector(sel), o) : (el.querySelector(sel).innerHTML = K.fig(o.svg, ''));
stage('#stFlat', { title: '从位置一路求导', svg: figFlat, steps: [
  { t: '<b>规划器只给两样</b>：位置曲线 p(t) 和机头朝向 ψ(t)。', on: ['.n-p', '.n-psi'] },
  { t: '<b>求导两次</b>：加速度 a 定出推力大小和方向，也就是姿态（第 3 章）。', on: ['.n-v', '.n-a', '.n-A'], draw: '.a-A line', dot: ['.a-d1 line', '.a-d2 line', '.a-A line'] },
  { t: '<b>再求导</b>：jerk 定出姿态转多快，即角速度 ω。', on: ['.n-j', '.n-J'], draw: '.a-J line', dot: ['.a-d3 line', '.a-J line'] },
  { t: '<b>四阶导</b>：snap 定出角加速度，也就是力矩（桨之间的推力差）。', on: ['.n-s', '.n-S'], draw: '.a-S line', dot: ['.a-d4 line', '.a-S line'] },
  { t: '<b>全都算得出</b>：控制器把它们当<b>前馈</b>提前给（第 12 章）。', on: ['.n-A', '.n-J', '.n-S', '.n-psi'], dot: ['.a-psi line'] },
] });
if (K.link) K.link(el.querySelector('#fxFlat'), { T: '.n-A', a: '.n-a', zb: '.n-A' });

/* ---------- page 4: draggable force triangle ---------- */
{
  const vb = el.querySelector('#vecbox');
  vb.innerHTML = K.fig(figVec(), '浅色区 = 可飞：推力 ≤ 52.4 N 且倾角 ≤ 45°。');
  const svg = vb.querySelector('svg'), q = s => svg.querySelector(s), [ox, oy] = VO, gy = oy - W * VSC;
  svg.style.touchAction = 'none';
  const upd = (px, py) => {
    px = K.clamp(px, 12, 508); py = K.clamp(py, 30, oy - 8);
    const Fx = (px - ox) / VSC, Fz = (oy - py) / VSC, T = Math.hypot(Fx, Fz), tl = K.deg(Math.atan2(Fx, Fz)), ax = Fx / M, az = Fz / M - G;
    const bad = T > TMAX || Math.abs(tl) > 45;
    q('#c13-va').setAttribute('x2', px.toFixed(1)); q('#c13-va').setAttribute('y2', py.toFixed(1));
    q('#c13-vat').setAttribute('x', ((ox + px) / 2).toFixed(1)); q('#c13-vat').setAttribute('y', (Math.min(gy, py) - 10).toFixed(1));
    q('#c13-vT').setAttribute('x2', px.toFixed(1)); q('#c13-vT').setAttribute('y2', py.toFixed(1));
    q('#c13-vTt').setAttribute('x', (px + 14).toFixed(1)); q('#c13-vTt').setAttribute('y', (py + 4).toFixed(1));
    ['#c13-vh', '#c13-vh2'].forEach(s => { q(s).setAttribute('cx', px.toFixed(1)); q(s).setAttribute('cy', py.toFixed(1)); });
    q('#c13-vq').setAttribute('transform', `rotate(${tl.toFixed(1)} ${ox} ${oy})`);
    q('#c13-vT').setAttribute('class', bad ? 'sv-l-bad' : 'sv-l-acc');
    q('#c13-vr1').textContent = `a = (${f2(ax)}, ${f2(az)}) m/s²`;
    q('#c13-vr2').textContent = `推力 T = ${f1(T)} N（${(T / TMAX * 100).toFixed(0)} %）`;
    q('#c13-vr3').textContent = `倾角 ${f1(tl)}°`;
    ['#c13-vr2', '#c13-vr3'].forEach((s, i) => q(s).setAttribute('class', (i ? Math.abs(tl) > 45 : T > TMAX) ? 'sv-t' : 'sv-n'));
    q('#c13-vr2').style.fill = T > TMAX ? 'var(--bad)' : ''; q('#c13-vr3').style.fill = Math.abs(tl) > 45 ? 'var(--bad)' : '';
    q('#c13-vr4').textContent = bad ? (Math.abs(tl) > 45 ? '超出：倾角 > 45°' : '超出：推力 > 52.4 N') : '';
  };
  let drag = false;
  const at = e => { const p = svg.createSVGPoint(); p.x = e.clientX; p.y = e.clientY; const m = svg.getScreenCTM(); return m ? p.matrixTransform(m.inverse()) : null; };
  svg.addEventListener('pointerdown', e => { const p = at(e); if (!p) return; drag = true; svg.setPointerCapture(e.pointerId); upd(p.x, p.y); });
  svg.addEventListener('pointermove', e => { if (!drag) return; const p = at(e); if (p) upd(p.x, p.y); });
  svg.addEventListener('pointerup', () => { drag = false; }); svg.addEventListener('pointercancel', () => { drag = false; });
  upd(ox + FH * VSC, gy);                       /* default: a = 2.887 m/s^2 forward (the walkthrough's peak) */
  if (K.link) K.link(el.querySelector('#fxVec'), { thr: '.v-T', acc: '.v-a', grav: '.v-g' });
}

/* ---------- page 5: predict, then minimum jerk joins the rate plot ---------- */
{
  const rb = el.querySelector('#rate5');
  const fig = K.h(`<figure class="svgfig">${figRate(false)}<figcaption>最小 snap（蓝绿）：jerk 从 0 起步，角速度也从 0 起步。最小 jerk 呢？</figcaption></figure>`);
  fig.querySelector('svg').style.maxHeight = '360px';
  rb.appendChild(fig); glow(fig.querySelector('svg'));
  const show = () => { fig.querySelector('svg').outerHTML = figRate(true); fig.querySelector('svg').style.maxHeight = '360px'; glow(fig.querySelector('svg'));
    fig.querySelector('figcaption').innerHTML = `最小 jerk（蓝）：jerk 一起步就是 ${f1(J0)} m/s³，角速度瞬间跳到 <b>${f1(K.deg(W0))}°/s</b>。最小 snap 没有跳变。`; };
  if (K.predict) K.predict(el.querySelector('#pr5'), { q: '最小 jerk，2 s 飞 2 m。起步那一瞬间，机身需要的角速度是？',
    options: ['0，然后慢慢长大', `一下跳到约 ${Math.round(K.deg(W0))}°/s`, '无穷大', '一直是 0'], answer: 1,
    hint: '起步时 jerk 从 0 跳到 15 m/s³，角速度 ≈ jerk ÷ g。', reveal: `对：${f1(J0)} ÷ 9.81 = ${f2(W0)} rad/s ≈ ${f1(K.deg(W0))}°/s，从 0 一步跳上去；无穷大的是角加速度（力矩）。`, onReveal: show });
  else show();
}

/* ---------- page 6: walkthrough ---------- */
K.steps(el.querySelector('#walk'), { title: '示例飞机水平飞 2 m，用 2 s（最小 jerk）', steps: [
  { svg: wRef(), t: `<b>参考</b>：最大速度 <b>${f3(MJ.v)} m/s</b>（t = 1 s），最大加速度 <b>${f3(aP)} m/s²</b>（t = ${f3(tP)} s）。` },
  { svg: wVec(), t: `<b>推力</b> = m·(a + g)：水平 2.74 × ${f3(aP)} = <b>${f2(FH)} N</b>，竖直 2.74 × 9.81 = <b>${f2(W)} N</b>，合起来 <b>${f2(TP)} N</b>（最大推力的 ${f1(TP / TMAX * 100)} %）。` },
  { svg: wTilt(), t: `<b>姿态</b>：机身 z 轴对准推力方向，倾角 = arctan(${f3(aP)} ÷ 9.81) = <b>${f1(TILTP)}°</b>。` },
  { svg: wRate(), t: `<b>角速度</b>：t = 0 时 jerk 从 0 跳到 <b>${f1(J0)} m/s³</b>，角速度 ≈ jerk ÷ g = <b>${f2(W0)} rad/s</b>（${f1(K.deg(W0))}°/s），瞬间跳上去。` },
  { svg: wTorque(), t: `<b>力矩</b>：换最小 snap，t = 0 的 snap 是 <b>${f1(S0)} m/s⁴</b>，角加速度 <b>${f1(AL0)} rad/s²</b>，力矩 <b>${f3(TQ0)} N·m</b>，左右推力差 <b>${f2(DF0)} N</b>。` },
  { svg: wFeas(), t: `<b>可行吗</b>：只给 <b>${D1} s</b>，最大加速度 <b>${f2(A1)} m/s²</b>，倾角 <b>${f1(TILT1)}°</b> > 45°，不可飞。刚好 45° 的最短时间 ${f3(DMIN)} s。` },
] });

/* ---------- page 7: waypoint stage ---------- */
stage('#stWay', { title: '穿过四个航点', svg: figWay(), steps: [
  { t: '<b>航点</b>：规划层给出几个必须经过的点。', on: '.w-pts' },
  { t: '<b>每段一条七次多项式</b>：8 个系数，最小 snap 的最优解正好是七次。', on: ['.w-seg', '.w-pts'], draw: '.w-seg polyline', dot: ['.w-s0 polyline', '.w-s1 polyline', '.w-s2 polyline'] },
  { t: '<b>接口处光滑</b>：两侧位置、速度、加速度、jerk……直到 6 阶导都相等。', on: ['.w-join', '.w-seg'] },
  { t: `<b>时间分配</b>：总长 ${T7} s。按距离分，最大倾角 ${f1(K.deg(ck7.tilt))}°；平均分（蓝线）${f1(K.deg(ck7e.tilt))}°，路径也变了。`, on: ['.w-time', '.w-eq', '.w-seg'] },
  { t: `<b>压到 ${T7s} s</b>：路径不变，加速度 ×${f2((T7 / T7s) ** 2)}。红色段倾角超 45°：不可飞。`, on: ['.w-red', '.w-seg'] },
] });

/* ---------- page 8: predict + demo (drag waypoints, live min-jerk / min-snap, feasibility) ---------- */
const d = K.demo(el.querySelector('#d10'), '动手', '拖航点，看轨迹能不能飞',
  '拖橙色航点；缩短总时间、换时间分配，看红色警告什么时候出现。');
const alert = K.box(d, 'c13-alert', '');
alert.style.cssText = 'display:none;margin:0 0 8px;padding:8px 12px;border-radius:8px;border-left:4px solid var(--bad);color:var(--bad);font-weight:600;background:color-mix(in srgb, var(--bad) 12%, transparent)';
const cv = K.canvas(d, 0.34, 240), cp = K.canvas(d, 0.22, 170);
cv.cv.style.touchAction = 'none'; cv.cv.style.cursor = 'grab';
glow(cp);
const tl = K.telemetry ? K.telemetry(d, [
  { key: 'T', label: '总时间', unit: 's', fmt: v => v.toFixed(1) },
  { key: 'v', label: '最大速度', unit: 'm/s', fmt: v => v.toFixed(2) },
  { key: 'tilt', label: '最大倾角', unit: '°', fmt: v => v.toFixed(1), bar: [0, 60], warn: v => v > 45 ? 'bad' : v > 35 ? 'warn' : 'ok' },
  { key: 'rate', label: '最大角速度', unit: '°/s', fmt: v => v.toFixed(0) },
  { key: 'thr', label: '最大推力', unit: 'N', fmt: v => v.toFixed(1), bar: [0, 60], warn: v => v > TMAX ? 'bad' : v > 0.85 * TMAX ? 'warn' : 'ok' },
  { key: 'st', label: '状态', unit: '' },
]) : null;
const ctl = K.box(d, 'controls');
const wps = WP.map(p => p.slice());
let cache = null, play = 0;
const dirty = () => { cache = null; play = 0; };
const meth = K.seg(ctl, { label: '方法', options: [['mj', '最小 jerk'], ['ms', '最小 snap']], value: 'ms', on: dirty });
const sT = K.slider(ctl, { id: 'c13-T', label: '总时间', min: 2.5, max: 10, step: 0.1, value: 5, fmt: v => v.toFixed(1) + ' s', on: dirty });
const alloc = K.seg(ctl, { label: '时间分配', options: [['dist', '按距离'], ['equal', '平均分']], value: 'dist', on: dirty });
const br = K.box(ctl, 'btnrow');
K.btn(br, '恢复默认', () => { WP.forEach((p, i) => { wps[i] = p.slice(); }); meth.set('ms'); alloc.set('dist'); sT.set(5); }, 'primary');
const ro = tl ? null : K.box(d, 'readout');
if (K.predict) K.predict(el.querySelector('#pr8'), { q: '路径不变，把总时间缩短一半。最大加速度变成原来的几倍？',
  options: ['不变', '2 倍', '4 倍', '8 倍'], answer: 2, hint: '时间减半，速度 ×2；加速度是“速度的变化 ÷ 时间”，又 ×2。',
  reveal: '对：加速度 ∝ 1/T²，jerk ∝ 1/T³。下面把总时间从 5 s 拉到 2.5 s 试试。' });
let view = null, dragI = -1;
const pick = e => { const r = cv.cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
cv.cv.addEventListener('pointerdown', e => { if (!view) return; const [mx, my] = pick(e); let best = -1, bd = 22;
  wps.forEach((w, i) => { const dd = Math.hypot(view.X(w[0]) - mx, view.Y(w[1]) - my); if (dd < bd) { bd = dd; best = i; } });
  if (best >= 0) { dragI = best; cv.cv.setPointerCapture(e.pointerId); cv.cv.style.cursor = 'grabbing'; } });
cv.cv.addEventListener('pointermove', e => { if (dragI < 0 || !view) return; const [mx, my] = pick(e);
  wps[dragI] = [K.clamp(view.ix(mx), -0.3, 6.3), K.clamp(view.iz(my), 0.3, 3.0)]; dirty(); });
const endDrag = () => { dragI = -1; cv.cv.style.cursor = 'grab'; };
cv.cv.addEventListener('pointerup', endDrag); cv.cv.addEventListener('pointercancel', endDrag);
function compute() {
  const tr = polyTraj(wps, allocate(wps, sT.v, alloc.v), meth.v === 'ms' ? 4 : 3), ck = check(tr, M, TMAX, TILT, G), pts = [];
  for (let i = 0; i <= 400; i++) { const t = tr.T * i / 400, a = tr.ev(t, 2), j = tr.ev(t, 3), fz = a[1] + G;
    pts.push([t, K.deg(Math.atan2(a[0], fz)), K.deg((fz * j[0] - a[0] * j[1]) / (a[0] * a[0] + fz * fz)), M * Math.hypot(a[0], fz)]); }
  return { tr, ck, pts };
}
K.loop(dt => {
  if (!d.offsetParent) return;
  if (!cache) cache = compute();
  const C = cache, c = K.col();
  play = (play + (RM() ? 0 : Math.min(dt, 0.05))) % (C.tr.T + 1);
  const tp = Math.min(play, C.tr.T);
  const o = cv.fit(), ctx = o.ctx, v = view = K.view(o.w, o.h, -0.5, 6.5, 0, 3.2, 10);
  K.grid(ctx, v, c, 1);
  /* path: teal where feasible, red where the tilt or the thrust limit is broken */
  ctx.save(); ctx.lineWidth = 3.5; ctx.lineCap = 'round';
  for (let i = 0; i < 400; i++) { const p = C.tr.ev(C.tr.T * i / 400, 0), q = C.tr.ev(C.tr.T * (i + 1) / 400, 0);
    ctx.strokeStyle = C.ck.bad[i] || C.ck.bad[i + 1] ? c.bad : c.acc; ctx.beginPath(); ctx.moveTo(v.X(p[0]), v.Y(p[1])); ctx.lineTo(v.X(q[0]), v.Y(q[1])); ctx.stroke(); }
  ctx.restore();
  wps.forEach((w, i) => { ctx.fillStyle = c.warn; ctx.globalAlpha = 0.25; ctx.beginPath(); ctx.arc(v.X(w[0]), v.Y(w[1]), 13, 0, 7); ctx.fill(); ctx.globalAlpha = 1;
    ctx.beginPath(); ctx.arc(v.X(w[0]), v.Y(w[1]), 6.5, 0, 7); ctx.fill(); K.text(ctx, 'W' + i, v.X(w[0]), v.Y(w[1]) - 16, c.warn, '600 12px "Noto Sans SC", sans-serif', 'center'); });
  const p = C.tr.ev(tp, 0), a = C.tr.ev(tp, 2), fz = a[1] + G, T = M * Math.hypot(a[0], fz);
  K.drawQuad(ctx, v.X(p[0]), v.Y(p[1]), Math.atan2(a[0], fz), v.s * 1.0, { thrust: [T / TMAX, T / TMAX] });
  K.text(ctx, '机身倾角 = 平坦性算出的 arctan(a 水平 ÷ (a 竖直 + g))', 10, 18, c.soft);
  /* plots: tilt, pitch rate, thrust with the limits */
  const b = cp.fit(), w3 = b.w / 3, X = [0, C.tr.T], xf = x => x.toFixed(1) + 's';
  const pl = [K.plot(b.ctx, 0, 0, w3, b.h, { title: '倾角', unit: '°', x: X, y: [-70, 70], xfmt: xf, series: [{ pts: C.pts, i: 1, color: c.acc }], hl: [{ v: 45, color: c.bad, label: '45°' }, { v: -45, color: c.bad }] }),
    K.plot(b.ctx, w3, 0, w3, b.h, { title: '角速度', unit: '°/s', x: X, y: [-400, 400], xfmt: xf, series: [{ pts: C.pts, i: 2, color: c.b }] }),
    K.plot(b.ctx, 2 * w3, 0, w3, b.h, { title: '推力', unit: 'N', x: X, y: [0, 65], xfmt: xf, series: [{ pts: C.pts, i: 3, color: c.acc }], hl: [{ v: TMAX, color: c.bad, label: '52.4 N' }, { v: W, color: c.soft, label: '悬停' }] })];
  b.ctx.save(); b.ctx.strokeStyle = c.warn; b.ctx.lineWidth = 1.2; pl.forEach(q => { b.ctx.beginPath(); b.ctx.moveTo(q.X(tp), q.pt); b.ctx.lineTo(q.X(tp), q.pb); b.ctx.stroke(); }); b.ctx.restore();
  const tiltD = K.deg(C.ck.tilt), why = tiltD > 45 && C.ck.T > TMAX ? '倾角超 45°，推力超 52.4 N' : tiltD > 45 ? `最大倾角 ${f1(tiltD)}° 超过 45°（MPC_TILTMAX_AIR）` : `最大推力 ${f1(C.ck.T)} N 超过 52.4 N`;
  alert.style.display = C.ck.ok ? 'none' : 'block';
  if (!C.ck.ok) alert.textContent = '✕ 不可飞：' + why + '。加长总时间，或把航点摆得更顺。';
  if (tl) tl.set({ T: C.tr.T, v: C.ck.vmax, tilt: tiltD, rate: K.deg(C.ck.rate), thr: C.ck.T, st: C.ck.ok ? '可飞' : '不可飞' });
  else ro.innerHTML = `<span>最大倾角 <b>${f1(tiltD)}°</b></span><span>最大推力 <b>${f1(C.ck.T)} N</b></span><span>${C.ck.ok ? '可飞' : '<b class="hot">不可飞</b>'}</span>`;
});
d.appendChild(K.h(`<p class="try" data-chip="试一试">① 方法切到“最小 jerk”，看中间“角速度”图：起步和每个航点附近更尖；切回“最小 snap”变圆滑。② 总时间从 5 s 往左拖到 3.5 s 以下，路径出现红色、上方弹出“不可飞”。③ “时间分配”换成“平均分”，路径形状和最大倾角都会变。</p>`));
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>侧视二维（前后 + 上下），起点终点静止；只看<b>参考本身</b>要求什么：飞机按平坦性算出的姿态理想地跟着走，没有控制器、阻力、电机延迟。可行性只查两条：推力 ≤ 52.4 N（示例飞机最大推力）、倾角 ≤ 45°（PX4 默认 MPC_TILTMAX_AIR）；角速度只显示不设限（真机姿态环默认限 220°/s）。时间分配只用两种简单规则。');

/* ---------- pages 9 / 10 / 11: tiles ---------- */
if (K.tiles) {
  K.tiles(el.querySelector('#tlRel'), [
    { title: '第 12 章：SE(3) 用前馈', text: '推力里加 m·a_ref，角速度里加 jerk 算出的 ω_ff。', href: '#c12', go: '回顾第 12 章' },
    { title: '第 16 章：MPC 看整段参考', text: '把未来 1 s 的参考都放进预测。', href: '#c16', go: '去第 16 章' },
    { title: '第 3 章：想平移先倾斜', text: '倾角 = arctan(a / g) 的来历。', href: '#c3', go: '回顾第 3 章' },
  ]);
  K.tiles(el.querySelector('#tlPx4'), [
    { icon: 'drone', stat: { v: 45, unit: '°' }, title: 'MPC_TILTMAX_AIR', text: '位置环允许的最大倾角' },
    { icon: 'gauge', stat: { v: 3, unit: 'm/s²' }, title: 'MPC_ACC_HOR', text: '自动模式水平加速度上限' },
    { icon: 'wave-sine', stat: { v: 4, unit: 'm/s³' }, title: 'MPC_JERK_AUTO', text: '自动模式 jerk 上限' },
    { icon: 'route', stat: { v: 5, unit: 'm/s' }, title: 'MPC_XY_CRUISE', text: '自动模式巡航速度' },
  ]);
  K.tiles(el.querySelector('#tlKey'), [
    { icon: 'chart-line', title: '平滑到 snap', text: 'a → 倾角，jerk → 角速度，snap → 力矩。位置一跳，后面全是无穷大。' },
    { icon: 'math-function', title: '只规划 p(t) 和 ψ(t)', text: '推力、姿态、角速度都能算出来（微分平坦），给控制器当前馈。' },
    { icon: 'clock', stat: { v: 4, unit: '×' }, title: '时间减半，加速度 ×4', text: '时间分配决定倾角、推力超不超限。' },
  ]);
}

K.quiz(el.querySelector('#q10'), 'c13', [
  { q: '参考位置突然跳 2 m（阶跃），对飞机意味着什么？',
    o: ['没影响，控制器会跟上', '要求无穷大的速度和加速度：倾角、推力顶到上限，机身猛甩', '只是速度快一点', '控制器会自动把它变平滑'], a: 1,
    e: '位置跳变等于要求无穷大的速度和加速度。做不到，于是倾角、推力饱和，误差也最大。', h: '位置对时间求导，跳变处的导数是多少？' },
  { q: '“微分平坦”说的是什么？',
    o: ['四旋翼只能在平地上飞', '给出位置曲线和机头朝向，推力、姿态、角速度都能直接算出来', '轨迹必须是直线', '有了它控制器就不需要反馈'], a: 1,
    e: '推力 = m‖a + g e₃‖，方向就是机身 z 轴；再求导得到角速度和力矩。反馈仍然需要：模型有误差、有风。' },
  { q: '最小 jerk 参考某一刻水平加速度 2.887 m/s²、高度不变。按平坦性，机身要倾多少度？',
    o: ['2.9°', 'arctan(2.887 / 9.81) ≈ 16.4°', '45°', '取决于 PID 增益'], a: 1,
    e: '推力向量 = m(a + g e₃)：水平 2.887、竖直 9.81，倾角 arctan(2.887/9.81) ≈ 16.4°，推力 2.74 × √(2.887² + 9.81²) ≈ 28.0 N。飞之前就能算好。' },
  { q: '位置的哪一阶导数直接决定机身需要的角速度？',
    o: ['速度', '加速度', 'jerk（三阶导）', '位置本身'], a: 2,
    e: '加速度定倾角，倾角变多快取决于加速度变多快，也就是 jerk。snap 再往下定力矩。' },
  { q: '一段静止到静止的轨迹，路径不变、总时间缩短一半，最大加速度变成？',
    o: ['不变', '2 倍', '4 倍', '8 倍'], a: 2,
    e: '时间缩成 1/2：速度 ×2，加速度 ×4，jerk ×8。所以时间分配一紧，倾角、推力很快超限。' },
  { q: '为什么常用“最小 snap”（Mellinger 和 Kumar 2011 提出）而不是最小 jerk？',
    o: ['算得最快', 'snap 对应力矩（桨之间的推力差）；压低它让电机指令温和，并且 jerk 连续、角速度不跳', '它的峰值加速度最小', '论文规定的'], a: 1,
    e: '最小 snap 两端 jerk 从 0 开始，角速度不跳，力矩有限。它的峰值加速度其实比最小 jerk 还大（2 m / 2 s：3.76 对 2.89 m/s²），所以“峰值加速度最小”不对；它也不是算得最快的。' },
]);
} });

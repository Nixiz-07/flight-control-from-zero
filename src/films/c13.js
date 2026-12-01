/* 第 13 章 · 轨迹生成与微分平坦 — film tour (engine: src/film.js; manual: FILM_GUIDE.md; storyboard: storyboards/c13film.md).
   Content source: src/c13.js (paged chapter, readability-reviewed and fact-checked; not built).  The /*SOLVER*\/ block is copied
   verbatim from src/c13.js (the waypoint solver, so every number matches); tests_visual/films/c13/numbers.mjs checks that and
   recomputes every number the film writes.

   Numbers (course demo aircraft: m = 2.74 kg, W = 26.88 N, Tmax = 1.95 W = 52.41 N, I = 0.03 kg·m², arm 0.25 m, motor lag 30 ms):
   2 m in 2 s rest to rest: minimum jerk vmax 1.875 m/s, amax 2.887 m/s² (t = 0.423 s), jerk(0) 15 m/s³, w(0+) = 15 / 9.81 = 87.6 °/s,
   force triangle 7.91 / 26.88 -> 28.02 N, 16.4°; minimum snap vmax 2.1875 m/s, amax 3.757 m/s², snap(0) 105 m/s⁴ -> 10.70 rad/s²,
   0.321 N·m, 1.28 N, peak rate 76.7 °/s; step reference -> 38.1° within 0.16 s, 423 °/s, minimum jerk 19.4°, 88 °/s;
   duration 1 s -> 11.55 m/s², 49.6° > 45°, shortest for 45°: 1.085 s. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro, up = K.film.up;
  const M = 2.74, G = K.g, W = M * G, TMAX = 1.95 * W, IY = 0.03, ARM = 0.25, TILT = K.rad(45);
  const LD = 2, DUR = 2;                              /* the running example: 2 m in 2 s, rest to rest */
  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2), f3 = v => v.toFixed(3);
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const ln = (x1, y1, x2, y2, c, w, dash) => `<line x1="${(+x1).toFixed(1)}" y1="${(+y1).toFixed(1)}" x2="${(+x2).toFixed(1)}" y2="${(+y2).toFixed(1)}" class="sv-l-${c}"${dash ? ' stroke-dasharray="5 4"' : ''}${w ? ` style="stroke-width:${w}"` : ''} marker-end="url(#AH-${c})"/>`;
  const poly = (pts, c, o) => { o = o || {};
    return `<polyline points="${pts.map(p => p[0].toFixed(1) + ',' + p[1].toFixed(1)).join(' ')}" class="sv-l-${c}" style="fill:none${o.w ? ';stroke-width:' + o.w : ''}"${o.dash ? ' stroke-dasharray="6 4"' : ''}/>`; };
  /* plot-area mapping identical to K.S.plot's (for markers drawn on top of a K.S.plot) */
  const pmap = (X0, Y0, Wd, H, xr, yr) => { const pl = X0 + 44, pr = X0 + Wd - 8, pt = Y0 + 26, pb = Y0 + H - 26;
    return { X: v => pl + (v - xr[0]) / (xr[1] - xr[0]) * (pr - pl), Y: v => pb - (Math.max(yr[0], Math.min(yr[1], v)) - yr[0]) / (yr[1] - yr[0]) * (pb - pt), pl, pr, pt, pb }; };
  /* wrap the polylines of a K.S.plot by colour: {colour: 'class'} */
  const wrapPl = (svg, map) => svg.replace(/<polyline points="[^"]*" class="sv-l-(\w+)"[^>]*\/>/g, (m, c) => map[c] ? `<g class="${map[c]}">${m}</g>` : m);
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';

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
  function peaks(typ, Ld, D) {
    Ld = Ld || LD; D = D || DUR; const o = { v: 0, tv: 0, a: 0, ta: 0, j: 0, tj: 0 };
    for (let i = 0; i <= 4000; i++) { const t = D * i / 4000;
      [['v', 1], ['a', 2], ['j', 3]].forEach(([n, k]) => { const x = prof(typ, k, t, 1, Ld, D); if (Math.abs(x) > Math.abs(o[n]) + 1e-12) { o[n] = x; o['t' + n] = t; } }); }
    return o;
  }
  const PK = { mj: peaks('mj'), ms: peaks('ms') };
  const AMJ = PK.mj.a, AMS = Math.abs(PK.ms.a);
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

  /* ---------- the offline flight of the course model: step reference vs minimum jerk (same controller as chapter 8's cascade) ---------- */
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

  /* ---------- numbers of the walkthrough (2 m in 2 s) ---------- */
  const aP = 10 / Math.sqrt(3) * LD / (DUR * DUR), tP = DUR * (0.5 - Math.sqrt(3) / 6),   /* analytic peak: t = 0.211 D */
    FH = M * aP, TP = M * Math.hypot(G, aP), TILTP = K.deg(Math.atan(aP / G));
  const J0 = prof('mj', 3, 0, 1), W0 = rateOf(0, J0), S0 = prof('ms', 4, 0, 1), AL0 = S0 / G, TQ0 = IY * AL0, DF0 = TQ0 / ARM;
  const WMS = Math.abs(K.deg(rateOf(prof('ms', 2, 1, 1), prof('ms', 3, 1, 1))));
  const D1 = 1, A1 = 10 / Math.sqrt(3) * LD / (D1 * D1), TILT1 = K.deg(Math.atan(A1 / G)), DMIN = Math.sqrt(10 / Math.sqrt(3) * LD / G);

  /* ---------- waypoints ---------- */
  const WP = [[0, 1.0], [2, 2.5], [4.5, 1.2], [6, 2.2]], T7 = 5, T7s = 3.5;
  const tr7 = polyTraj(WP, allocate(WP, T7, 'dist'), 4), tr7e = polyTraj(WP, allocate(WP, T7, 'equal'), 4), tr7s = polyTraj(WP, allocate(WP, T7s, 'dist'), 4);
  const ck7 = check(tr7, M, TMAX, TILT, G), ck7e = check(tr7e, M, TMAX, TILT, G), ck7s = check(tr7s, M, TMAX, TILT, G);

  /* ---------- the cover: Gerono figure-8, peak acceleration 4 m/s² (benchmark grade G2), shown at 1/4.5 scale ---------- */
  const A8 = 2, SC = 0.22;
  const UNIT = (() => { let u = 0; for (let i = 0; i <= 4000; i++) { const th = 2 * PI * i / 4000; u = Math.max(u, Math.hypot(A8 * Math.sin(th), 2 * A8 * Math.sin(2 * th))); } return u; })();
  const OM = Math.sqrt(4 / UNIT), LAP = 2 * PI / OM;
  const acc8 = tt => { const th = OM * tt; return [-A8 * OM * OM * Math.sin(th), -2 * A8 * OM * OM * Math.sin(2 * th)]; };
  const tilt8 = tt => { const a = acc8(tt); return K.deg(Math.atan(Math.hypot(a[0], a[1]) / G)); };
  const thr8 = tt => { const a = acc8(tt); return M * Math.hypot(a[0], a[1], G); };
  let TILT8 = 0, RATE8 = 0;
  for (let i = 0; i <= 4000; i++) { const th = 2 * PI * i / 4000, ax = -A8 * OM * OM * Math.sin(th), ay = -2 * A8 * OM * OM * Math.sin(2 * th);
    const jx = -A8 * OM ** 3 * Math.cos(th), jy = -4 * A8 * OM ** 3 * Math.cos(2 * th), n = Math.hypot(ax, ay, G), z = [ax / n, ay / n, G / n], d = jx * z[0] + jy * z[1];
    TILT8 = Math.max(TILT8, Math.atan(Math.hypot(ax, ay) / G)); RATE8 = Math.max(RATE8, Math.hypot(jx - d * z[0], jy - d * z[1], -d * z[2]) / n); }
  const PATH8 = []; for (let i = 0; i <= 96; i++) { const th = 2 * PI * i / 96; PATH8.push([SC * A8 * Math.sin(th), SC * A8 / 2 * Math.sin(2 * th), 0]); }
  function pose8(s) {                                  /* flatness: attitude and thrust from the path's acceleration (yaw fixed) */
    const th = OM * s.tt, a = acc8(s.tt), n = Math.hypot(a[0], a[1], G);
    s.x = SC * A8 * Math.sin(th); s.y = SC * A8 / 2 * Math.sin(2 * th); s.h = 0;
    s.roll = K.deg(Math.asin(a[1] / n)); s.pitch = K.deg(Math.atan2(-a[0], G)); s.yaw = 0;
    s.tot = M * n; s.f1 = s.f2 = s.f3 = s.f4 = s.tot / 4;
  }
  /* thrust split for the force-triangle scenes */
  const vertN = s => s.tot * up(s)[2];
  const horzV = s => { const u = up(s); return [u[0], u[1], 0]; };
  const horzN = s => { const u = up(s); return s.tot * Math.hypot(u[0], u[1]); };

  /* ---------------- figures ---------------- */
  /* demo 1: stacked p / v / a / jerk / snap for four ways of moving 2 m (≤ 450 units wide) */
  const ROWS = [['位置 p', 'm', [-0.3, 2.4], ''], ['速度 v', 'm/s', [-0.3, 2.6], ''], ['加速度 a', 'm/s²', [-4.6, 4.6], '→ 倾角'], ['jerk', 'm/s³', [-17, 17], '→ 角速度'], ['snap', 'm/s⁴', [-120, 120], '→ 力矩']];
  const KIND = { step: { c: 'bad', n: '阶跃（瞬移）' }, ramp: { c: 'ink', n: '匀速直线' }, mj: { c: 'b', n: '最小 jerk' }, ms: { c: 'acc', n: '最小 snap' } };
  const IMP = { step: [[], [[0, 1]], [[0, 0]], [[0, 0]], [[0, 0]]], ramp: [[], [], [[0, 1], [DUR, -1]], [[0, 0], [DUR, 0]], [[0, 0], [DUR, 0]]],
    mj: [[], [], [], [], [[0, 1], [DUR, -1]]], ms: [[], [], [], [], []] };
  function figStack(typ) {
    const Wd = 380, x0 = 96, x1 = 368, tx = t => x0 + (t + 0.5) / 3.1 * (x1 - x0), RH = 54, GAP = 8, c = KIND[typ].c;
    let b = '';
    ROWS.forEach((r, k) => {
      const yt = 6 + k * (RH + GAP), yb = yt + RH, ty = v => yb - (Math.max(r[2][0], Math.min(r[2][1], v)) - r[2][0]) / (r[2][1] - r[2][0]) * RH;
      b += `<rect x="${x0}" y="${yt}" width="${x1 - x0}" height="${RH}" rx="4" class="sv-box"/>` +
        `<line x1="${x0}" y1="${ty(0).toFixed(1)}" x2="${x1}" y2="${ty(0).toFixed(1)}" class="sv-l-grid"/>` +
        S.text(x0 - 8, yt + 19, r[0], 'sv-t', 'end') + S.text(x0 - 8, yt + 35, r[1], 'sv-s', 'end') + (r[3] ? S.text(x0 - 8, yt + 50, r[3], 'sv-s warn', 'end') : '');
      const pts = [];
      for (let t = -0.5; t <= 2.6001; t += 0.02) { const tt = +t.toFixed(4);
        if (Math.abs(tt) < 1e-9 || Math.abs(tt - DUR) < 1e-9) { const t0 = Math.abs(tt) < 1e-9 ? 0 : DUR; pts.push([tx(t0), ty(prof(typ, k, t0, -1))]); pts.push([tx(t0), ty(prof(typ, k, t0, 1))]); }
        else pts.push([tx(tt), ty(prof(typ, k, tt, 1))]); }
      b += poly(pts, c, { w: 2.4 });
      IMP[typ][k].forEach(([t, sgn]) => {
        const x = tx(t), y0 = ty(0);
        if (sgn >= 0) b += ln(x, y0, x, yt + 4, 'bad', 2);
        if (sgn <= 0) b += ln(x, y0, x, yb - 4, 'bad', 2);
        b += S.text(x + 7, sgn < 0 ? yb - 8 : yt + 16, sgn > 0 ? '∞' : sgn < 0 ? '−∞' : '±∞', 'sv-t', 'start').replace('class="sv-t"', 'class="sv-t" style="fill:var(--bad)"');
      });
    });
    const yAx = 6 + 5 * (RH + GAP) - GAP + 16;
    [0, 1, 2].forEach(t => { b += S.text(tx(t), yAx, t + ' s', 'sv-s'); });
    b += `<line x1="${tx(0)}" y1="6" x2="${tx(0)}" y2="${yAx - 12}" class="sv-l-soft" stroke-dasharray="3 4" style="stroke-width:1"/><line x1="${tx(DUR)}" y1="6" x2="${tx(DUR)}" y2="${yAx - 12}" class="sv-l-soft" stroke-dasharray="3 4" style="stroke-width:1"/>`;
    return S.svg(Wd, yAx + 6, b, '同一段 2 m、2 s 的移动：位置、速度、加速度、jerk、snap 五条曲线');
  }
  const CAP1 = {
    step: '<b>阶跃</b>：位置瞬移。速度、加速度都是无穷大，没有飞机做得到。',
    ramp: '<b>匀速直线</b>：起步、停下时速度突变，加速度无穷大，倾角得瞬间变。',
    mj: `<b>最小 jerk</b>：p、v、a 都连续（最快 ${f3(PK.mj.v)} m/s，最大加速度 ${f3(AMJ)} m/s²）；jerk 在两端突然跳一下，snap 无穷大。`,
    ms: `<b>最小 snap</b>：连 jerk 也连续（最快 ${f3(PK.ms.v)} m/s，最大加速度 ${f3(AMS)} m/s²）；只有 snap 在两端有限地跳。` };

  /* step vs minimum jerk, actual tilt (560 wide); parts: .r-ref .r-mj .r-st .r-stp */
  function figRun() {
    const xr = [-0.5, 4], yr = [-60, 60], mp = pmap(0, 0, 560, 260, xr, yr);
    const ser = [{ pts: RUN.mj.out.map(p => [p[0], p[2]]), c: 'warn', dash: 1, label: '参考要求的倾角' }, { pts: RUN.mj.out.map(p => [p[0], p[1]]), c: 'b', label: '最小 jerk' },
      { pts: RUN.step.out.map(p => [p[0], p[1]]), c: 'bad', label: '阶跃' }];
    let b = wrapPl(S.plot(0, 0, 560, 260, { title: '实际倾角（°）', x: xr, y: yr, xt: [0, 1, 2, 3, 4], xu: 's', yt: [-45, 0, 45], series: ser,
      hl: [{ v: 45, c: 'bad', label: '倾角上限 45°' }, { v: -45, c: 'bad' }] }), { bad: 'r-st', b: 'r-mj', warn: 'r-ref' });
    b += g('r-stp', `<circle cx="${mp.X(RUN.step.thT).toFixed(1)}" cy="${mp.Y(RUN.step.th).toFixed(1)}" r="5" class="sv-fill-bad"/>` +
      S.text(mp.X(RUN.step.thT) + 10, mp.Y(RUN.step.th) + 4, `${RUN.step.thT.toFixed(2)} s · ${f1(RUN.step.th)}°`, 'sv-s bad', 'start'));
    return S.svg(560, 260, b, '离线飞一趟：阶跃参考和最小 jerk 参考下的实际倾角');
  }

  /* flatness chain (520 wide) */
  const TOP = [['n-p', 'p(t)', '位置', 'px'], ['n-v', 'v', '1 阶导', ''], ['n-a', 'a', '2 阶导', ''], ['n-j', 'jerk', '3 阶导', ''], ['n-s', 'snap', '4 阶导', '']];
  const figFlat = S.svg(520, 320,
    TOP.map((b, i) => g(b[0], S.box(8 + i * 104, 14, 88, 54, b[1], b[2], b[3]))).join('') +
    [0, 1, 2, 3].map(i => `<line x1="${96 + i * 104}" y1="41" x2="${110 + i * 104}" y2="41" class="sv-l-soft" marker-end="url(#AH-soft)"/>`).join('') +
    g('n-psi', S.box(8, 112, 120, 54, 'ψ(t)', '机头朝向', 'px')) +
    g('n-A', S.box(150, 112, 154, 54, '推力 T + 姿态 R', 'T = m‖a + g‖', 'hl')) +
    g('n-J', S.box(254, 186, 154, 54, '角速度 ω', '由 jerk 算出', 'hl')) +
    g('n-S', S.box(358, 260, 154, 54, '力矩 τ', '由 snap → 推力差', 'hl')) +
    ln(258, 68, 258, 110, 'acc') + ln(128, 139, 148, 139, 'warn') + ln(362, 68, 362, 184, 'acc') + ln(466, 68, 466, 258, 'acc') +
    S.text(10, 210, '平坦输出：', 'sv-s warn', 'start') + S.text(10, 230, 'p(t) 和 ψ(t)', 'sv-nw', 'start') +
    S.text(10, 262, '其余全靠求导', 'sv-s', 'start') + S.text(10, 280, '和代数算出', 'sv-s', 'start'),
    '微分平坦：位置往下求导，一层层得到推力和姿态、角速度、力矩');
  const TX_FLAT = '\\cacc{T} = m\\,\\big\\|\\cwarn{\\mathbf a} + g\\,\\mathbf e_3\\big\\|,\\qquad \\cb{\\mathbf z_B} = \\frac{\\mathbf a + g\\,\\mathbf e_3}{\\|\\mathbf a + g\\,\\mathbf e_3\\|}';
  const TX_RATE = '\\mathbf h_\\omega = \\frac{m}{T}\\Big(\\dot{\\mathbf a} - (\\mathbf z_B\\!\\cdot\\!\\dot{\\mathbf a})\\,\\mathbf z_B\\Big),\\quad p = -\\mathbf h_\\omega\\!\\cdot\\!\\mathbf y_B,\\quad q = \\mathbf h_\\omega\\!\\cdot\\!\\mathbf x_B,\\quad r = \\dot\\psi\\,\\mathbf e_3\\!\\cdot\\!\\mathbf z_B';
  const TX_SNAP = 'J = \\int_0^{T} \\Big\\| \\frac{d^4 \\mathbf p}{dt^4} \\Big\\|^2 dt \\;\\to\\; \\min,\\qquad \\mathbf p_i(t) = \\sum_{k=0}^{7} c_{ik}\\, t^k';

  /* jerk and the pitch rate it asks for (560 wide); parts: .s-ms .s-mj .s-jump */
  function figRate() {
    const xr = [-0.3, 2.4], ts = []; for (let t = -0.3; t <= 2.4001; t += 0.01) ts.push(+t.toFixed(4));
    const series = (typ, fn) => { const pts = []; ts.forEach(t => { if (Math.abs(t) < 1e-9 || Math.abs(t - DUR) < 1e-9) { const tt = Math.abs(t) < 1e-9 ? 0 : DUR; pts.push([tt, fn(typ, tt, -1)]); pts.push([tt, fn(typ, tt, 1)]); } else pts.push([t, fn(typ, t, 1)]); }); return pts; };
    const jerk = (typ, t, s) => prof(typ, 3, t, s), rate = (typ, t, s) => K.deg(rateOf(prof(typ, 2, t, s), prof(typ, 3, t, s)));
    const sj = [{ pts: series('ms', jerk), c: 'acc', label: '最小 snap' }, { pts: series('mj', jerk), c: 'b', label: '最小 jerk' }];
    const sr = [{ pts: series('ms', rate), c: 'acc', label: '最小 snap' }, { pts: series('mj', rate), c: 'b', label: '最小 jerk' }];
    const w0 = K.deg(rateOf(0, prof('mj', 3, 0, 1))), mp = pmap(0, 200, 560, 220, xr, [-100, 100]);
    let b = wrapPl(S.plot(0, 0, 560, 200, { title: 'jerk（m/s³）', x: xr, y: [-17, 17], xt: [0, 1, 2], xu: 's', yt: [-15, 0, 15], series: sj }), { acc: 's-ms', b: 's-mj' }) +
      wrapPl(S.plot(0, 200, 560, 220, { title: '需要的俯仰角速度（°/s）', x: xr, y: [-100, 100], xt: [0, 1, 2], xu: 's', yt: [-80, 0, 80], series: sr }), { acc: 's-ms', b: 's-mj' });
    b += g('s-jump', g('s-dot', `<circle cx="${mp.X(0).toFixed(1)}" cy="${mp.Y(w0).toFixed(1)}" r="6" class="sv-fill-bad"/>`) + S.text(mp.X(0) + 14, mp.Y(w0) + 5, `t = 0：从 0 跳到 ${f1(w0)}°/s`, 'sv-s bad', 'start'));
    return S.svg(560, 420, b, 'jerk 和平坦性要求的角速度：最小 jerk 起步时角速度跳变，最小 snap 从 0 起步');
  }

  /* walkthrough figures */
  function figRef() {
    const xr = [-0.3, 2.4], yr = [-3.5, 3.5], ts = []; for (let t = -0.3; t <= 2.4001; t += 0.02) ts.push(t);
    const mp = pmap(0, 0, 560, 270, xr, yr);
    return S.svg(560, 270, S.plot(0, 0, 560, 270, { title: '最小 jerk：2 s 飞 2 m', x: xr, y: yr, xt: [0, 0.5, 1, 1.5, 2], xu: 's', yt: [-3, 0, 2, 3],
      series: [{ pts: ts.map(t => [t, prof('mj', 0, t, 1)]), c: 'soft', label: '位置 m' }, { pts: ts.map(t => [t, prof('mj', 1, t, 1)]), c: 'b', label: '速度 m/s' }, { pts: ts.map(t => [t, prof('mj', 2, t, 1)]), c: 'warn', label: '加速度 m/s²' }] }) +
      g('mv', `<circle cx="${mp.X(1).toFixed(1)}" cy="${mp.Y(PK.mj.v).toFixed(1)}" r="5" class="sv-fill-b"/>` + S.text(mp.X(1) + 8, mp.Y(PK.mj.v) - 10, `${f3(PK.mj.v)} m/s`, 'sv-nb', 'start')) +
      g('ma', `<circle cx="${mp.X(tP).toFixed(1)}" cy="${mp.Y(aP).toFixed(1)}" r="5" class="sv-fill-warn"/>` + S.text(mp.X(tP) + 8, mp.Y(aP) - 10, `${f3(aP)} m/s²（t = ${f3(tP)} s）`, 'sv-nw', 'start')), '参考曲线');
  }
  function figTorque() {
    const Lf = 12 + 4 * 5, Rf = 12 + 4 * 5 - DF0 * 12;
    return S.svg(560, 250, S.quad(130, 150, 0, 72, { fl: Lf + DF0 * 6, fr: Rf + DF0 * 6 }) +
      S.text(60, 62, '左 +' + f2(DF0 / 2) + ' N', 'sv-n', 'middle') + S.text(200, 62, '右 −' + f2(DF0 / 2) + ' N', 'sv-nb', 'middle') +
      S.text(268, 56, `snap ${f1(S0)} m/s⁴ ÷ 9.81 = ${f1(AL0)} rad/s²`, 'sv-t', 'start') +
      S.text(268, 92, `力矩 = 0.03 × ${f1(AL0)} = ${f3(TQ0)} N·m`, 'sv-n', 'start') +
      S.text(268, 128, `推力差 = ${f3(TQ0)} ÷ 0.25 = ${f2(DF0)} N`, 'sv-n', 'start') +
      S.text(268, 170, '最小 jerk 在这一刻', 'sv-s bad', 'start') + S.text(268, 190, '要无穷大的力矩', 'sv-s bad', 'start'), '力矩');
  }
  function figFeas() {
    const Ds = [2, 1.5, 1.2, 1.0], x0 = 62, sc = 5;
    let b = `<line x1="${x0 + 45 * sc}" y1="14" x2="${x0 + 45 * sc}" y2="${50 + 4 * 42}" class="sv-l-bad" stroke-dasharray="5 4"/>` + S.text(x0 + 45 * sc + 6, 28, '45° 上限', 'sv-s bad', 'start');
    Ds.forEach((D, i) => { const a = 10 / Math.sqrt(3) * LD / D / D, th = K.deg(Math.atan(a / G)), y = 40 + i * 42, bad = th > 45;
      b += g('f' + i, S.text(x0 - 10, y + 17, D + ' s', 'sv-t', 'end') + `<rect x="${x0}" y="${y}" width="${(th * sc).toFixed(1)}" height="24" rx="4" class="sv-fill-${bad ? 'bad' : 'acc'}" opacity=".78"/>` +
        S.text(x0 + th * sc + 8, y + 17, `${f1(th)}°（a = ${f2(a)} m/s²）`, bad ? 'sv-s bad' : 'sv-s', 'start')); });
    return S.svg(560, 224, b, '最大倾角随总时间');
  }
  function figWay() {
    const px = x => 22 + (x + 0.4) * 74, pz = z => 330 - (z - 0.6) * 122;
    const segPts = (tr, i) => { const pts = []; for (let k = 0; k <= 60; k++) { const t = tr.t0[i] + (tr.t0[i + 1] - tr.t0[i]) * k / 60, p = tr.ev(t, 0); pts.push([px(p[0]), pz(p[1])]); } return pts; };
    let b = '';
    b += g('w-eq', poly((() => { const p = []; for (let k = 0; k <= 180; k++) { const q = tr7e.ev(tr7e.T * k / 180, 0); p.push([px(q[0]), pz(q[1])]); } return p; })(), 'b', { dash: 1, w: 2 }) + S.text(px(2.75), pz(2.78), '平均分时间', 'sv-s b', 'start'));
    for (let i = 0; i < 3; i++) b += g('w-seg w-s' + i, poly(segPts(tr7, i), 'acc', { w: 3 }));
    let red = '', run = [];
    ck7s.bad.forEach((bd, k) => { const p = tr7s.ev(tr7s.T * k / 400, 0); if (bd) run.push([px(p[0]), pz(p[1])]); else if (run.length) { red += poly(run.length > 1 ? run : run.concat(run), 'bad', { w: 6 }); run = []; } });
    if (run.length) red += poly(run, 'bad', { w: 6 });
    b += g('w-red', red + S.text(px(5.2), pz(2.85), `压到 ${T7s} s：红色段超 45°`, 'sv-s bad'));
    const TL = [[0.6, 2.2, 'end'], [3.6, 0.68, 'middle'], [5.25, 1.28, 'start']];
    b += g('w-time', [0, 1, 2].map(i => S.text(px(TL[i][0]), pz(TL[i][1]), `T${i + 1} = ${f2(tr7.t0[i + 1] - tr7.t0[i])} s`, 'sv-nw', TL[i][2])).join(''));
    b += g('w-join', `<circle cx="${px(WP[1][0])}" cy="${pz(WP[1][1])}" r="22" class="sv-l-warn" style="fill:none;stroke-width:2" stroke-dasharray="4 3"/>` + S.text(px(WP[1][0]) - 28, pz(WP[1][1]) - 20, 'p, v, a, jerk… 都连续', 'sv-s warn', 'end'));
    b += g('w-pts', WP.map((w, i) => `<circle cx="${px(w[0])}" cy="${pz(w[1])}" r="7" class="sv-fill-warn"/>` + S.text(px(w[0]), pz(w[1]) + (i === 2 ? 24 : -14), 'W' + i, 'sv-t')).join(''));
    return S.svg(540, 350, b, '四个航点，三段七次多项式');
  }
  /* where the chapter sits: a vertical stack, 360 wide */
  const figRel = S.svg(360, 340,
    g('rl1', S.box(30, 10, 300, 60, '规划层', '避障，给出航点 / 走廊', 'b')) + ln(180, 72, 180, 108, 'soft') + S.text(190, 96, '航点、走廊', 'sv-s', 'start') +
    g('rl2', S.box(30, 110, 300, 60, '轨迹生成（本章）', '多项式 + 时间分配 + 检查能不能飞', 'hl')) + ln(180, 172, 180, 208, 'acc') + S.text(190, 196, 'p, v, a, jerk, ψ', 'sv-s acc', 'start') +
    g('rl3', S.box(30, 210, 300, 60, '跟踪控制器', '第 8、12、14、16 章', '')) + ln(180, 272, 180, 304, 'soft') + S.text(190, 294, '推力 + 角速度', 'sv-s', 'start') +
    g('rl4', S.box(30, 306, 300, 30, 'PX4 内环（第 6 章）', '', 'px')),
    '规划层 → 轨迹生成 → 跟踪控制 → PX4');

  /* ---------------- demos ---------------- */
  /* 1 · stacked derivatives with a selector */
  function stackDemo(box, api) {
    const d = K.demo(box, '动手', '四种走法：同样 2 s 飞 2 m', '');
    const ctl = K.box(d, 'controls'), fig = K.h(`<figure class="svgfig" style="margin:0 auto;max-width:420px">${figStack('mj')}<figcaption>${CAP1.mj}</figcaption></figure>`), seen = new Set(['mj']);
    d.appendChild(fig); if (K.glow) K.glow(fig.querySelector('svg'));
    const show = v => { fig.querySelector('svg').outerHTML = figStack(v); fig.querySelector('figcaption').innerHTML = CAP1[v]; seen.add(v);
      if (seen.size === 4) api.done('四种都看过了：越往后，“突变”被推到越高阶的导数上。'); };
    K.seg(ctl, { label: '参考线', options: [['step', '阶跃'], ['ramp', '匀速直线'], ['mj', '最小 jerk'], ['ms', '最小 snap']], value: 'mj', on: show });
    K.box(d, 'legend', '五行从上到下：位置（m）、速度（m/s）、加速度（m/s²）、jerk（m/s³）、snap（m/s⁴）。横轴是时间，左右两条虚线是起点 0 s 和终点 2 s。红色 ∞ = 无穷大。行名下面的“→ 倾角”表示这一行决定机身的什么。');
  }

  /* 2 · draggable force triangle (m a + m g = T), compact */
  const VO = [200, 284], VSC = 4.1;                  /* origin (px) and scale (px per newton): m g = 110 px, Tmax = 215 px */
  function figVec() {
    const R = TMAX * VSC, s45 = Math.sin(TILT) * R, c45 = Math.cos(TILT) * R, [ox, oy] = VO, gy = oy - W * VSC;
    return S.svg(400, 300,
      `<path d="M${ox} ${oy} L${(ox - s45).toFixed(1)} ${(oy - c45).toFixed(1)} A${R.toFixed(1)} ${R.toFixed(1)} 0 0 1 ${(ox + s45).toFixed(1)} ${(oy - c45).toFixed(1)} Z" class="sv-fill-tint" style="opacity:.8"/>` +
      `<path d="M${(ox - s45).toFixed(1)} ${(oy - c45).toFixed(1)} L${ox} ${oy} L${(ox + s45).toFixed(1)} ${(oy - c45).toFixed(1)} A${R.toFixed(1)} ${R.toFixed(1)} 0 0 0 ${(ox - s45).toFixed(1)} ${(oy - c45).toFixed(1)}" class="sv-l-bad" stroke-dasharray="5 5" style="fill:none;stroke-width:1.3;opacity:.8"/>` +
      S.text(ox, oy - R - 6, '最大推力 52.4 N', 'sv-s bad') + S.text(ox - s45 + 4, oy - c45 + 18, '倾角 45°', 'sv-s bad', 'end') +
      `<g id="c13-vq" transform="rotate(0 ${ox} ${oy})">${S.quad(ox, oy + 6, 0, 30, {})}</g>` +
      `<line id="c13-vg" x1="${ox}" y1="${oy}" x2="${ox}" y2="${gy.toFixed(1)}" class="sv-l-ink" style="stroke-width:2.5" marker-end="url(#AH-ink)"/>` + S.text(ox - 8, (oy + gy) / 2 - 4, 'm·g', 'sv-t', 'end') + S.text(ox - 8, (oy + gy) / 2 + 13, `${f1(W)} N`, 'sv-s', 'end') +
      `<line id="c13-va" x1="${ox}" y1="${gy.toFixed(1)}" x2="${ox}" y2="${gy.toFixed(1)}" class="sv-l-warn" style="stroke-width:3" marker-end="url(#AH-warn)"/><text id="c13-vat" x="${ox}" y="${gy - 10}" text-anchor="middle" class="sv-nw">m·a</text>` +
      `<line id="c13-vT" x1="${ox}" y1="${oy}" x2="${ox}" y2="${gy}" class="sv-l-acc" style="stroke-width:4" marker-end="url(#AH-acc)"/><text id="c13-vTt" x="${ox}" y="${gy}" class="sv-n" text-anchor="start">T</text>` +
      `<circle id="c13-vh" cx="${ox}" cy="${gy}" r="16" class="sv-fill-acc" style="opacity:.22;cursor:grab"/><circle id="c13-vh2" cx="${ox}" cy="${gy}" r="7" class="sv-fill-acc" style="cursor:grab"/>` +
      S.text(392, 292, '拖绿色圆点', 'sv-s', 'end'),
      '力三角形：推力 = m·a + m·g，拖动推力箭头的尖端');
  }
  function vecDemo(box, api) {
    const d = K.demo(box, '动手', '拖一拖：想要的加速度 → 推力', '');
    const wrap = K.box(d, 'vecw'); wrap.style.cssText = 'width:100%;max-width:420px;margin:0 auto';
    wrap.innerHTML = K.fig(figVec(), '浅色扇形 = 可飞：推力 ≤ 52.4 N 且倾角 ≤ 45°。');
    const tl = K.telemetry(d, [{ key: 'ax', label: '水平加速度', unit: 'm/s²', fmt: v => v.toFixed(2) }, { key: 'az', label: '竖直加速度', unit: 'm/s²', fmt: v => v.toFixed(2) },
      { key: 'T', label: '推力', unit: 'N', fmt: v => v.toFixed(1), bar: [0, 60], warn: v => v > TMAX ? 'bad' : v > 0.85 * TMAX ? 'warn' : 'ok' },
      { key: 'tilt', label: '倾角', unit: '°', fmt: v => v.toFixed(1), bar: [-60, 60], warn: v => Math.abs(v) > 45 ? 'bad' : Math.abs(v) > 35 ? 'warn' : 'ok' }, { key: 'st', label: '状态' }]);
    K.box(d, 'legend', '和文字同色的竖直箭头 = m·g（托住重力，26.9 N）；橙箭头 = m·a（想要的加速度 × 质量）；青箭头 = 推力 T = m·a + m·g，机身 z 轴要对准它。圆点就是 T 的尖端。');
    K.box(d, 'assume', '<b>简化：</b>只看侧面（前后 + 上下）；示例飞机 2.74 kg，最大推力 52.4 N，倾角上限取 PX4 默认 45°。');
    const svg = wrap.querySelector('svg'), q = s => svg.querySelector(s), [ox, oy] = VO, gy = oy - W * VSC;
    svg.style.touchAction = 'none';
    let out = false;
    const upd = (px, py) => {
      px = K.clamp(px, 12, 388); py = K.clamp(py, 30, oy - 8);
      const Fx = (px - ox) / VSC, Fz = (oy - py) / VSC, T = Math.hypot(Fx, Fz), tl2 = K.deg(Math.atan2(Fx, Fz)), ax = Fx / M, az = Fz / M - G;
      const bad = T > TMAX || Math.abs(tl2) > 45;
      q('#c13-va').setAttribute('x2', px.toFixed(1)); q('#c13-va').setAttribute('y2', py.toFixed(1));
      q('#c13-vat').setAttribute('x', ((ox + px) / 2).toFixed(1)); q('#c13-vat').setAttribute('y', (Math.min(gy, py) - 10).toFixed(1));
      q('#c13-vT').setAttribute('x2', px.toFixed(1)); q('#c13-vT').setAttribute('y2', py.toFixed(1));
      q('#c13-vTt').setAttribute('x', (px + 14).toFixed(1)); q('#c13-vTt').setAttribute('y', (py + 4).toFixed(1));
      ['#c13-vh', '#c13-vh2'].forEach(s => { q(s).setAttribute('cx', px.toFixed(1)); q(s).setAttribute('cy', py.toFixed(1)); });
      q('#c13-vq').setAttribute('transform', `rotate(${tl2.toFixed(1)} ${ox} ${oy})`);
      q('#c13-vT').setAttribute('class', bad ? 'sv-l-bad' : 'sv-l-acc');
      tl.set({ ax, az, T, tilt: tl2, st: bad ? (Math.abs(tl2) > 45 ? '倾角超 45°：不可飞' : '推力超 52.4 N：不可飞') : '可飞' });
      if (bad && !out) { out = true; api.done('拖出扇形了：想要的加速度太大，倾角或推力超限，参考轨迹就“不可飞”。'); }
    };
    let drag = false;
    const at = e => { const p = svg.createSVGPoint(); p.x = e.clientX; p.y = e.clientY; const m = svg.getScreenCTM(); return m ? p.matrixTransform(m.inverse()) : null; };
    svg.addEventListener('pointerdown', e => { const p = at(e); if (!p) return; drag = true; svg.setPointerCapture(e.pointerId); upd(p.x, p.y); });
    svg.addEventListener('pointermove', e => { if (!drag) return; const p = at(e); if (p) upd(p.x, p.y); });
    svg.addEventListener('pointerup', () => { drag = false; }); svg.addEventListener('pointercancel', () => { drag = false; });
    upd(ox + FH * VSC, gy);                       /* default: a = 2.887 m/s^2 forward (the walkthrough's peak) */
  }

  /* 3 · drag waypoints: live minimum jerk / minimum snap, feasibility */
  function wpDemo(box, api) {
    const d = K.demo(box, '动手', '拖航点，看轨迹能不能飞', '');
    const alert = K.box(d, 'c13-alert', '');
    alert.style.cssText = 'display:none;margin:0 0 8px;padding:8px 12px;border-radius:8px;border-left:4px solid var(--bad);color:var(--bad);font-weight:600;background:color-mix(in srgb, var(--bad) 12%, transparent)';
    const cv = K.canvas(d, 0.34, 210), cpW = K.canvas(d, 0.22, 150), cpN = K.canvas(d, 0.8, 240);
    cv.cv.style.touchAction = 'none'; cv.cv.style.cursor = 'grab';
    if (K.glow) { K.glow(cpW); K.glow(cpN); }
    const tl = K.telemetry(d, [
      { key: 'T', label: '总时间', unit: 's', fmt: v => v.toFixed(1) },
      { key: 'v', label: '最大速度', unit: 'm/s', fmt: v => v.toFixed(2) },
      { key: 'tilt', label: '最大倾角', unit: '°', fmt: v => v.toFixed(1), bar: [0, 60], warn: v => v > 45 ? 'bad' : v > 35 ? 'warn' : 'ok' },
      { key: 'rate', label: '最大角速度', unit: '°/s', fmt: v => v.toFixed(0) },
      { key: 'thr', label: '最大推力', unit: 'N', fmt: v => v.toFixed(1), bar: [0, 60], warn: v => v > TMAX ? 'bad' : v > 0.85 * TMAX ? 'warn' : 'ok' },
      { key: 'st', label: '状态', unit: '' }]);
    const ctl = K.box(d, 'controls');
    const wps = WP.map(p => p.slice());
    let cache = null, play = 0, sawBad = false;
    const dirty = () => { cache = null; play = 0; };
    const meth = K.seg(ctl, { label: '方法', options: [['mj', '最小 jerk'], ['ms', '最小 snap']], value: 'ms', on: dirty });
    const sT = K.slider(ctl, { id: 'c13-T', label: '总时间', min: 2.5, max: 10, step: 0.1, value: 5, fmt: v => v.toFixed(1) + ' s', on: dirty });
    const alloc = K.seg(ctl, { label: '时间分配', options: [['dist', '按距离'], ['equal', '平均分']], value: 'dist', on: dirty });
    const br = K.box(ctl, 'btnrow');
    K.btn(br, '恢复默认', () => { WP.forEach((p, i) => { wps[i] = p.slice(); }); meth.set('ms'); alloc.set('dist'); sT.set(5); dirty(); }, 'primary');
    K.box(d, 'legend', '上图：从侧面看，横轴是前后（m），纵轴是高度（m），格子每格 1 m；橙点 W0～W3 = 航点（可拖）；青线 = 参考路径，红段 = 不可飞；小飞机沿路径飞，机身倾角由平坦性算出。下面三张图的横轴是时间（s）：倾角（°）、角速度（°/s）、推力（N），竖线 = 飞机现在在哪一刻。');
    K.box(d, 'assume', '<b>简化：</b>侧视二维（前后 + 上下），起点终点静止；只看<b>参考本身</b>要求什么：飞机按平坦性算出的姿态理想地跟着走，没有控制器、阻力、电机延迟。可行性只查两条：推力 ≤ 52.4 N（示例飞机最大推力）、倾角 ≤ 45°（PX4 默认 MPC_TILTMAX_AIR）；角速度只显示不设限（真机姿态环默认限 220°/s）。时间分配只用两种简单规则。');
    let view = null, dragI = -1;
    const pick = e => { const r = cv.cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
    cv.cv.addEventListener('pointerdown', e => { if (!view) return; const [mx, my] = pick(e); let best = -1, bd = 24;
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
    api.loop(dt => {
      if (!cache) cache = compute();
      const C = cache, c = K.col();
      play = (play + Math.min(dt, 0.05)) % (C.tr.T + 1);
      const tp = Math.min(play, C.tr.T);
      const o = cv.fit(), ctx = o.ctx, v = view = K.view(o.w, o.h, -0.5, 6.5, 0, 3.2, 10);
      K.grid(ctx, v, c, 1);
      ctx.save(); ctx.lineWidth = 3.5; ctx.lineCap = 'round';
      for (let i = 0; i < 400; i++) { const p = C.tr.ev(C.tr.T * i / 400, 0), q = C.tr.ev(C.tr.T * (i + 1) / 400, 0);
        ctx.strokeStyle = C.ck.bad[i] || C.ck.bad[i + 1] ? c.bad : c.acc; ctx.beginPath(); ctx.moveTo(v.X(p[0]), v.Y(p[1])); ctx.lineTo(v.X(q[0]), v.Y(q[1])); ctx.stroke(); }
      ctx.restore();
      wps.forEach((w, i) => { ctx.fillStyle = c.warn; ctx.globalAlpha = 0.25; ctx.beginPath(); ctx.arc(v.X(w[0]), v.Y(w[1]), 13, 0, 7); ctx.fill(); ctx.globalAlpha = 1;
        ctx.beginPath(); ctx.arc(v.X(w[0]), v.Y(w[1]), 6.5, 0, 7); ctx.fill(); K.text(ctx, 'W' + i, v.X(w[0]), v.Y(w[1]) - 16, c.warn, '600 12px "Noto Sans SC", sans-serif', 'center'); });
      const p = C.tr.ev(tp, 0), a = C.tr.ev(tp, 2), fz = a[1] + G, T = M * Math.hypot(a[0], fz);
      K.drawQuad(ctx, v.X(p[0]), v.Y(p[1]), Math.atan2(a[0], fz), v.s * 1.0, { thrust: [T / TMAX, T / TMAX] });
      const narrow = d.clientWidth < 470; cpW.wrap.style.display = narrow ? 'none' : ''; cpN.wrap.style.display = narrow ? '' : 'none';
      const b = (narrow ? cpN : cpW).fit(), X = [0, C.tr.T], xf = x => x.toFixed(1) + 's', pl = [];
      const spec = [{ title: '倾角', unit: '°', y: [-70, 70], i: 1, color: c.acc, hl: [{ v: 45, color: c.bad, label: '45°' }, { v: -45, color: c.bad }] },
        { title: '角速度', unit: '°/s', y: [-400, 400], i: 2, color: c.b },
        { title: '推力', unit: 'N', y: [0, 65], i: 3, color: c.acc, hl: [{ v: TMAX, color: c.bad, label: '52.4 N' }, { v: W, color: c.soft, label: '悬停' }] }];
      spec.forEach((sp, k) => { const w3 = narrow ? b.w : b.w / 3, h3 = narrow ? b.h / 3 : b.h;
        pl.push(K.plot(b.ctx, narrow ? 0 : k * w3, narrow ? k * h3 : 0, w3, h3, { title: sp.title, unit: sp.unit, x: X, y: sp.y, xfmt: xf, series: [{ pts: C.pts, i: sp.i, color: sp.color }], hl: sp.hl })); });
      b.ctx.save(); b.ctx.strokeStyle = c.warn; b.ctx.lineWidth = 1.2; pl.forEach(q => { b.ctx.beginPath(); b.ctx.moveTo(q.X(tp), q.pt); b.ctx.lineTo(q.X(tp), q.pb); b.ctx.stroke(); }); b.ctx.restore();
      const tiltD = K.deg(C.ck.tilt), why = tiltD > 45 && C.ck.T > TMAX ? '倾角超 45°，推力超 52.4 N' : tiltD > 45 ? `最大倾角 ${f1(tiltD)}° 超过 45°（MPC_TILTMAX_AIR）` : `最大推力 ${f1(C.ck.T)} N 超过 52.4 N`;
      alert.style.display = C.ck.ok ? 'none' : 'block';
      if (!C.ck.ok) { alert.textContent = '✕ 不可飞：' + why + '。加长总时间，或把航点摆得更顺。'; if (!sawBad) { sawBad = true; api.done('出现红色“不可飞”了：时间压得太紧（或航点摆得太陡），倾角超过 45°。把总时间拉回去，它就消失。'); } }
      tl.set({ T: C.tr.T, v: C.ck.vmax, tilt: tiltD, rate: K.deg(C.ck.rate), thr: C.ck.T, st: C.ck.ok ? '可飞' : '不可飞' });
    });
  }

  /* ---------------- the film ---------------- */
  K.film({
    id: 'c13', num: 13, part: 2, title: '轨迹生成与微分平坦', sub: '参考轨迹为什么要平滑，为什么只规划位置就够，航点之间怎么连', minutes: 20,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c14', num: 14, title: '抗干扰：积分、扰动观测器、ESO/ADRC' },
    state: { tt: 0, tot: W, totA: 0, wt: 0, compV: 0, compH: 0, pathA: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, rear: { caz: PI, cel: 0.16, cdist: 1.7, cty: 0 },
      rearW: { caz: PI, cel: 0.14, cdist: 5.2, cty: 0.3, cfol: 0 }, side: { caz: PI / 2, cel: 0.14, cdist: 2.7, cty: 0 }, sideW: { caz: PI / 2, cel: 0.14, cdist: 4.6, cty: 0.12 },
      f8: { caz: PI + 0.9, cel: 0.62, cdist: 2.5, cty: 0, cfol: 0 }, wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 T ${f1(s.tot)} N`, lpad: 0.06, legend: '总推力 T（粗）' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'bad', w: 0.011, label: `m·g ${f1(W)} N`, lpad: 0.07, legend: '重量 m·g' },
        { id: 'vert', dir: [0, 0, 1], N: vertN, op: 'compV', color: 'b', w: 0.008, label: s => `竖直 ${f1(vertN(s))} N`, lpad: -0.3, loff: [0, 0, 0], legend: '推力的竖直分量（托住重力）' },
        { id: 'horz', dir: horzV, N: horzN, op: s => s.compH * (horzN(s) > 0.3 ? 0.95 : 0), color: 'warn', w: 0.008, label: s => `m·a ${f1(horzN(s))} N`, lpad: 0.04, loff: [0, 0, -0.08], legend: '推力的水平分量 m·a' },
      ],
      lines: [
        { id: 'path8', pts: PATH8, op: 'pathA', color: 'b', legend: '8 字参考路径（缩小到 1/4.5）' },
      ],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', id: 'cover', kick: '第 13 章', say: '只画一条位置曲线，其余都能算出来。', toc: '只画位置曲线，其余都能算', model: 'x500',
        sub: '这一章回答三个问题：① 参考轨迹为什么必须平滑？平滑到几阶导数？② 为什么只规划位置（和机头朝向）就够？“微分平坦”是什么？③ 怎样穿过一串航点生成最小 snap 轨迹？时间给多少才飞得出来？',
        read: [ro('8 字最大加速度', 4, 0, 'm/s²', 'ink'), ro('机身倾角', tilt8(LAP * 0.25), 1, '°', 'acc', '', s => tilt8(s.tt)), ro('总推力', thr8(LAP * 0.25), 1, 'N', 'acc', '', s => thr8(s.tt)), ro('飞一圈', LAP, 2, 's', 'ink')],
        note: '画面：飞机沿一条 8 字曲线飞（缩小到 1/4.5），倾角和推力都是只从这条位置曲线算出来的，没有控制器，也不是仿真。点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 3 章（想平移先倾斜）、第 4 章（牛顿–欧拉）、第 10 章（变化率与代价 J）、第 12 章（SE(3) 控制）。',
        st: { cam: 'f8', rot: 1, spin: 1, pathA: 1, totA: 0 }, v2: 'top',
        link: s => pose8(s),
        beats: [{ at: 0.2, set: { tt: LAP * 10.25 }, dur: LAP * 10.25, e: 'lin', amb: 1 }, { at: 0.5, show: '.r0, .r1, .r2, .r3' }, { at: 1.0, show: '.flm-note' }],
        more: [{ t: '三维模型和 8 字的说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。画面里的 8 字是 Gerono 曲线：x = a·sin θ，y = (a/2)·sin 2θ，a = 2 m，调节速度使最大加速度为 4 m/s²（${f2(LAP)} s 一圈），再缩小到 1/4.5 显示。每一刻的倾角和推力都是 arctan(|a| / g) 和 m‖a + g e₃‖（@{flatf}的式子）；机头朝向固定不动。最大倾角 ${f1(K.deg(TILT8))}°，最大角速度 ${Math.round(K.deg(RATE8))}°/s。${K.ours('', '')}</p>` }] },

      /* ---------- 参考轨迹要平滑 ---------- */
      { sec: '参考轨迹要平滑', id: 'ref', kick: '先弄清：什么是参考轨迹', say: '控制器要一条“参考轨迹”：每一刻想在哪、多快。', small: 1, toc: '什么是参考轨迹',
        sub: '<b>参考轨迹</b> = 一份按时间排好的清单：第 t 秒时，位置 p 在哪、速度 v 多大、加速度 a 多大。第 12 章的控制器就是“照着这份清单飞”。本章的例子：向右飞 <b>2 m</b>，用 <b>2 s</b>，起点和终点都停着不动。这条曲线怎么画，就是这一章的内容。',
        st: { cam: 'rearW', rot: 0.3, spin: 1, y: -LD / 2 }, v2: 'rear',
        beats: [{ at: 1.0, set: { y: LD / 2 }, dur: DUR, e: 'io' }] },
      { id: 'derivs', kick: '往下求导', say: '位置求导得速度，再求导得加速度，再往下是 jerk 和 snap。', small: 1, toc: '往下求导：v、a、jerk、snap',
        sub: '<b>导数</b>就是变化率（第 10 章讲过：字母上一点）：速度是位置每秒变多少，加速度是速度每秒变多少。再往下两阶叫 <b>jerk</b>（加加速度）和 <b>snap</b>。它们对飞机都有实际意义，右边四格依次点亮。',
        chipCols: 1, chips: [{ t: '速度 v', s: '位置每秒变多少' }, { t: '加速度 a', s: '速度每秒变多少 → 决定机身倾角（第 3 章）' }, { t: 'jerk', s: '加速度每秒变多少 → 决定倾角变多快（角速度）' }, { t: 'snap', s: 'jerk 每秒变多少 → 决定角加速度，也就是力矩（桨之间的推力差）' }],
        st: { cam: 'rear', rot: 0.3, spin: 1 },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.8, chip: 1 }, { at: 3.0, chip: 2 }, { at: 4.2, chip: 3 }] },
      { id: 'stack', kick: '动手', type: 'demo', place: 'plate', say: '同样 2 s 飞 2 m，四种走法：看哪一行出现 ∞。', small: 1, toc: '动手：四种走法',
        sub: '“最小 jerk”“最小 snap”：在所有从起点到终点的曲线里，挑 jerk²（或 snap²）累加起来最小、也就是最“温和”的那条（和第 10 章的总分 J 同一个想法）。',
        task: '<ol><li>点“阶跃”：位置瞬间跳 2 m，速度、加速度都出现红色 ∞（无穷大），没有飞机做得到。</li><li>点“匀速直线”：速度不再是 ∞，但起步、停下那一刻加速度还是 ∞：倾角得瞬间变。</li><li>点“最小 jerk”：位置、速度、加速度都连续了，只有 jerk 在两端突然跳一下；再点“最小 snap”：连 jerk 都连续，只有 snap 在两端有限地跳。</li></ol>',
        st: { cam: 'hero' }, mount: stackDemo,
        more: [{ t: '两条曲线的公式和峰值', html: `<p>从静止到静止的一段（距离 L，时长 D，s = t / D）：<b>最小 jerk</b>（让 ∫jerk² dt 最小）的解是五次多项式 x = L(10s³ − 15s⁴ + 6s⁵)，最大速度 1.875 L/D（t = D/2），最大加速度 5.774 L/D²（t = 0.211 D），jerk 在两端从 0 跳到 60 L/D³。<b>最小 snap</b>（让 ∫snap² dt 最小）的解是七次多项式 x = L(35s⁴ − 84s⁵ + 70s⁶ − 20s⁷)，最大速度 2.1875 L/D，最大加速度 7.513 L/D²，最大 jerk 52.5 L/D³（在中点），snap 在两端从 0 跳到 ±840 L/D⁴（有限）。</p><p>2 m、2 s 时：最小 jerk 最大加速度 ${f3(AMJ)} m/s²，最小 snap ${f3(AMS)} m/s²。</p>` }] },
      { id: 'rwsnap', kick: '又一个直觉', rw: { from: '最小 snap 什么都更温和？', to: `峰值加速度反而更大：${f2(AMS)} 对 ${f2(AMJ)} m/s²。` }, toc: '最小 snap：峰值加速度反而更大',
        sub: '最小 snap 把“平滑”花在起步和停下：两端连 jerk 都从 0 开始，于是中间得追得更猛。换来的是角速度不会跳、力矩有限（后面几幕讲）。',
        read: [ro('最小 jerk 的最大加速度', AMJ, 2, 'm/s²', 'b'), ro('最小 snap 的最大加速度', AMS, 2, 'm/s²', 'acc')],
        st: { cam: 'rear', rot: 0.3, spin: 1 },
        beats: [{ at: 0.8, strike: 1 }, { at: 1.6, type: 1 }, { at: 2.6, show: '.r0' }, { at: 3.2, show: '.r1' }] },
      { id: 'mjnum', kick: '本章的例子', say: `最小 jerk 飞 2 m：最快 ${f3(PK.mj.v)} m/s，最大加速度 ${f3(aP)} m/s²。`, small: 1, toc: '例子：最快 1.875 m/s，最大加速度 2.887 m/s²',
        sub: '后面几幕都用这组数。<b>m/s</b>：每秒走多少米；<b>m/s²</b>：每秒速度增加多少 m/s。',
        fig: figRef(), figCap: '横轴：时间（s）。灰线：位置（m）；蓝线：速度（m/s）；橙线：加速度（m/s²）。两个圆点：速度最大的一刻（t = 1 s）和加速度最大的一刻（t = 0.423 s）。',
        beats: [{ at: 0.8, on: ['.mv'], focus: { t: '.mv', label: '最快' } }, { at: 2.4, on: ['.ma'], focus: { t: '.ma', label: '加速度最大' } }] },

      /* ---------- 阶跃让机身猛甩 ---------- */
      { sec: '不平滑会怎样', id: 'stepq', kick: '停一下，想一想', type: 'pause', say: '参考位置一下从 0 跳到 2 m（阶跃）。机身会怎样？', small: 1, toc: '阶跃：机身会怎样',
        sub: '控制器看到 2 m 的误差，立刻要最大的水平力。用第 12 章那种控制器，离线飞一趟。',
        think: { a: '一瞬间甩到很大的倾角，再反向拉回。', why: `要无穷大的加速度做不到，控制器只能把倾角猛打：${RUN.step.thT.toFixed(2)} s 内甩到 ${f1(RUN.step.th)}°，角速度最高 ${RUN.step.wm.toFixed(0)}°/s。最小 jerk 的参考只倾 ${f1(RUN.mj.th)}°、${RUN.mj.wm.toFixed(0)}°/s。` },
        st: { cam: 'rear', rot: 0.3, spin: 1 } },
      { id: 'stepfig', kick: '离线实验的结果', say: `阶跃：${RUN.step.thT.toFixed(2)} s 甩到 ${f1(RUN.step.th)}°。最小 jerk：只倾 ${f1(RUN.mj.th)}°。`, small: 1, toc: `阶跃甩到 ${f1(RUN.step.th)}°，最小 jerk ${f1(RUN.mj.th)}°`,
        fig: figRun(), figCap: '横轴：时间（s）；纵轴：机身实际倾角（°，向前为正）。红线：阶跃参考；蓝线：最小 jerk 参考；橙虚线：参考加速度要求的倾角 arctan(a / g)（第 3 章：倾角由加速度定）；红色水平虚线：倾角上限 45°。',
        cap: '<b>最小 jerk</b>（蓝）几乎贴着参考要求的倾角（橙虚线）：平滑的参考，机身跟得上。<b>点一下</b>，把阶跃加进来。',
        beats: [{ at: 0.3, on: ['.r-mj', '.r-ref'] }, { click: true, on: ['.r-st', '.r-stp'], focus: { t: '.r-stp', label: '阶跃' }, cap: `<b>阶跃</b>（红）：${RUN.step.thT.toFixed(2)} s 甩到 <b>${f1(RUN.step.th)}°</b>，角速度 ${RUN.step.wm.toFixed(0)}°/s，位置误差一开始就是 200 cm；最小 jerk 最大 ${f1(RUN.mj.th)}°、${RUN.mj.wm.toFixed(0)}°/s。` }],
        more: [{ t: '这个离线实验怎么做的', html: `<p>示例飞机的侧视模型（第 4 章，2.74 kg，电机延迟 30 ms），外环是带参考加速度前馈的 PD 位置控制（Kp = 4 /s²，Kd = 3.2 /s，修正量限幅 12 m/s²），把“想要的力”换成推力和倾角（第 12 章的几何做法），倾角限到 45°（PX4 默认 MPC_TILTMAX_AIR），内环跟踪倾角。阶跃参考：t = 0 时目标一下从 0 跳到 2 m；最小 jerk：2 s 飞完。结果：阶跃 ${RUN.step.thT.toFixed(2)} s 内甩到 ${f1(RUN.step.th)}°，角速度最高 ${RUN.step.wm.toFixed(0)}°/s，位置误差 200 cm（起步那一刻）；最小 jerk 最大倾角 ${f1(RUN.mj.th)}°、角速度 ${RUN.mj.wm.toFixed(0)}°/s、最大误差 ${f1(RUN.mj.e)} cm。</p><p>真机上：PX4 在自动模式（任务、定点）里会自己把航点变平滑（见@{px4}）；但在 offboard 模式下你发什么它跟什么，参考跳一下，飞机就猛甩一下。</p>` }] },

      /* ---------- 只规划位置就够 ---------- */
      { sec: '只规划位置就够', id: 'tri', kick: '想要的加速度 → 推力', say: '推力 = m·a + m·g，所以推力要斜过去。', toc: '推力 = m·a + m·g',
        sub: `第 3 章讲过：推力垂直于机身，想平移先倾斜。现在反过来算：想要加速度 a，推力得多大、朝哪边？推力要同时做两件事：<b>托住重力</b>（竖直 m·g = ${f2(W)} N）和<b>产生加速度</b>（水平 m·a = 2.74 × ${f3(aP)} = ${f2(FH)} N）。两截合起来就是推力：<b>${f2(TP)} N</b>，倾 <b>${f1(TILTP)}°</b>。`,
        read: [ro('m·g（竖直）', W, 2, 'N', 'b', '2.74 × 9.81 ='), ro('m·a（水平）', FH, 2, 'N', 'warn', `2.74 × ${f3(aP)} =`), ro('推力 T', TP, 2, 'N', 'acc', '√(26.88² + 7.91²) ='), ro('倾角', TILTP, 1, '°', 'ink', `arctan(${f3(aP)} ÷ 9.81) =`)],
        st: { cam: 'sideW', rot: 0.3, spin: 1, tot: TP, pitch: -TILTP },
        beats: [{ at: 0.4, set: { wt: 1, compV: 1 }, dur: 0.6, show: '.r0' }, { at: 1.6, set: { compH: 1 }, dur: 0.6, show: '.r1' }, { at: 2.8, set: { totA: 1 }, dur: 0.6, show: '.r2' }, { at: 3.8, show: '.r3' }] },
      { id: 'tridemo', kick: '动手', type: 'demo', place: 'plate', say: '拖一拖：想要的加速度越大，推力越斜、越大。', small: 1, toc: '动手：力三角形',
        task: `<ol><li>先别动：默认的水平加速度 ${f3(aP)} m/s²，推力 ${f1(TP)} N、倾角 ${f1(TILTP)}°，和上一幕一样。</li><li>把绿点往右拖：想要的加速度越大，倾角越大，推力也越大。再往上、往下拖，竖直加速度也会变。</li><li>拖出浅色扇形：倾角超 45° 或推力超 52.4 N 时箭头和读数变红，这样的参考轨迹就“不可飞”。</li></ol>`,
        st: { cam: 'hero' }, mount: vecDemo },
      { id: 'flat', kick: '平坦输出', say: '只规划位置和机头朝向，其余全能算出来。', toc: '微分平坦：一层层往下算', cap: '<b>规划器只给两样</b>：位置曲线 p(t) 和机头朝向 ψ(t)（读“谱赛”，就是偏航角）。<b>点一下</b>，看其余的量怎么来。',
        fig: figFlat, figCap: '从左上到右下：位置 p(t) 一层层求导（每求一次导得到下一格）；青色箭头指向由它们算出的量；橙色的 ψ(t) 是规划器给的另一个量。',
        beats: [{ at: 0.3, on: ['.n-p', '.n-psi'] },
          { click: true, on: ['.n-v', '.n-a', '.n-A'], focus: { t: '.n-A', label: '推力 + 姿态' }, cap: '<b>求导两次</b>：加速度 a 定出推力的大小和方向，也就是姿态（上一幕）。' },
          { click: true, on: ['.n-j', '.n-J'], focus: { t: '.n-J', label: '角速度' }, cap: '<b>再求导</b>：jerk 定出姿态转多快，即角速度 ω（后面几幕讲）。' },
          { click: true, on: ['.n-s', '.n-S'], focus: { t: '.n-S', label: '力矩' }, cap: '<b>四阶导</b>：snap 定出角加速度，也就是力矩（桨之间的推力差）。' },
          { click: true, on: ['.n-A', '.n-J', '.n-S', '.n-psi'], focus: null, cap: '<b>全都算得出</b>：这个性质叫<b>微分平坦</b>，p 和 ψ 叫<b>平坦输出</b>。控制器把算出的量当<b>前馈</b>（提前给的指令，第 7、12 章讲过）提前用上。' }] },
      { id: 'flatf', type: 'formula', kick: '平坦性的式子', say: '推力大小 = 质量 × “a + g”这根箭头的长度；机身 z 轴就指向这根箭头。', small: 1, toc: '式子：T = m‖a + g e₃‖',
        tex: TX_FLAT,
        sym: [['T', '总推力（N）'], ['m', '质量 2.74 kg'], ['\\mathbf a', '参考加速度（一根箭头，m/s²）'], ['g\\,\\mathbf e_3', '竖直向上的 9.81 m/s²（“托住重力”那一份）'], ['\\|\\cdot\\|', '箭头的长度'], ['\\mathbf z_B', '机身 z 轴的方向（机身“头顶”朝哪，第 2 章）']],
        sub: '把“想要的加速度”和“托住重力”两根箭头首尾相接，就是上一幕的力三角形，只是都除以了质量 m。式子和第 12 章里没有纠偏项时的 F 一样。',
        st: { cam: 'sideW', rot: 0.3, spin: 1, tot: TP, pitch: -TILTP, wt: 1, compV: 1, compH: 1, totA: 1 },
        more: [{ t: '展开：角速度公式、前提和出处', html: `<div class="formula">${K.tex(TX_RATE, { display: true })}</div>
<p>符号：x<sub>B</sub>、y<sub>B</sub> 由 z<sub>B</sub> 和机头朝向 ψ 构造；ȧ 就是 jerk；p、q、r 是机体角速度（这里 z 朝上，ENU）。把 ω 再求一次导、乘转动惯量，就是需要的力矩，里面出现 snap。</p>
<p>微分平坦的一般概念由 Fliess 等 1995 提出：系统的全部状态和输入都能写成某几个“平坦输出”及其有限阶导数的代数函数。Mellinger 和 Kumar 2011 把它系统地用于四旋翼的轨迹生成和控制。</p>
<p>前提：理想刚体模型（不计阻力，或把阻力写进模型：Faessler 等 2018），并且 a + g e₃ ≠ 0（自由落体时推力为零，方向定不下来）。还有一个数学上的奇点：z<sub>B</sub> 水平时 x<sub>B</sub> 的构造失效（机身倒立飞行才会遇到）。</p>` }] },

      /* ---------- jerk 决定角速度 ---------- */
      { sec: 'jerk 决定角速度', id: 'rate', kick: '倾角变多快？', say: '倾角由加速度定；倾角变多快，由 jerk 定。', toc: 'jerk 决定角速度',
        sub: '倾角 = arctan(a ÷ g)（arctan 是反正切：已知比值，求角）。加速度每秒变多少（就是 jerk），倾角就每秒变多少。水平飞、加速度不大时：<b>需要的角速度 ≈ jerk ÷ g</b>（rad/s；<b>角速度</b>就是机身每秒转多少）。jerk 一跳，角速度就跟着跳；角速度一跳，就要无穷大的角加速度（力矩），电机做不到。',
        st: { cam: 'side', rot: 0.3, spin: 1, tot: TP, totA: 0, pitch: 0 },
        beats: [{ at: 0.4, set: { pitch: -TILTP }, dur: 2.4, e: 'io' }, { at: 3.4, set: { pitch: 0 }, dur: 2.4, e: 'io' }],
        more: [{ t: '为什么 jerk 对应角速度', html: `<p>只看水平加速度 a（高度不变）：倾角 θ = arctan(a / g)。对时间求导：θ̇ = g·j / (g² + a²)，j 是 jerk。所以 jerk 一跳，需要的角速度就跳。最小 jerk 起步时 j 从 0 跳到 60 L/D³ = ${f1(J0)} m/s³，θ̇ 从 0 跳到 ${f3(W0)} rad/s（${f1(K.deg(W0))}°/s），角加速度（力矩）是无穷大的冲击。最小 snap 起步时 jerk = 0，θ̇ 从 0 平滑地长起来，全程最大 ${f1(WMS)}°/s（t = 1 s）。</p>` }] },
      { id: 'rateq', kick: '停一下，想一想', type: 'pause', say: '最小 jerk，2 s 飞 2 m。起步那一瞬间，机身要转多快？', small: 1, toc: '起步那一瞬间，要转多快',
        sub: `提示：起步时 jerk 从 0 一下变成 ${f1(J0)} m/s³，角速度 ≈ jerk ÷ g。`,
        think: { a: `一下跳到约 ${Math.round(K.deg(W0))}°/s（从 0 一步跳上去）。`, why: `${f1(J0)} ÷ 9.81 = ${f2(W0)} rad/s ≈ ${f1(K.deg(W0))}°/s。无穷大的不是角速度，而是角加速度（力矩）：从 0 跳到 ${f1(K.deg(W0))}°/s 的一瞬间，要无穷大的转动力。` },
        st: { cam: 'side', rot: 0.3, spin: 1 } },
      { id: 'ratefig', kick: '角速度曲线', say: '最小 jerk 起步时角速度跳变；最小 snap 从 0 慢慢长起来。', small: 1, toc: '角速度：最小 jerk 跳变，最小 snap 不跳',
        cap: '<b>最小 snap</b>（青）：起步时 jerk 是 0，需要的角速度也从 0 平滑长起来，最大 ' + f1(WMS) + '°/s（t = 1 s）。<b>点一下</b>，把最小 jerk 加进来。',
        fig: figRate(), figCap: '上图：jerk（m/s³）随时间（s）。下图：平坦性要求的俯仰角速度（°/s）。青线：最小 snap；蓝线：最小 jerk；红点：最小 jerk 在 t = 0 的跳变。',
        beats: [{ at: 0.3, on: ['.s-ms'] },
          { click: true, on: ['.s-mj', '.s-jump'], focus: { t: '.s-dot', label: '一步跳上去' }, cap: `<b>最小 jerk</b>（蓝）：起步 jerk 就是 ${f1(J0)} m/s³，角速度在 t = 0 瞬间跳到 <b>${f1(K.deg(W0))}°/s</b>。最小 snap 没有跳变。` }] },
      { id: 'torque', kick: '再往下一阶', say: `snap 决定力矩：最小 snap 起步只要 ${f3(TQ0)} N·m。`, small: 1, toc: 'snap 决定力矩',
        sub: '<b>力矩</b>就是让机身转起来的“拧劲”（第 3 章）。角加速度（角速度每秒变多少）≈ snap ÷ g；力矩 = 转动惯量 × 角加速度（侧视模型的转动惯量 0.03 kg·m²，力臂 0.25 m，第 4 章）。',
        fig: figTorque(), figCap: '侧视图：左右两侧各代表两个桨。箭头长短 = 推力；起步那一刻，左边多推 0.64 N、右边少推 0.64 N，差 1.28 N，机身开始转。',
        },

      /* ---------- 飞得出来吗 ---------- */
      { sec: '飞得出来吗', id: 'feas', kick: '时间给多少', say: `只给 1 s 飞 2 m：倾角 ${f1(TILT1)}°，超过 45°，不可飞。`, small: 1, toc: '时间太短：不可飞',
        sub: `总时间越短，加速度越大（∝ 1 ÷ 时间²），倾角也越大。刚好 45° 的最短时间是 <b>${f3(DMIN)} s</b>。参考轨迹必须自己检查：<b>推力 ≤ 最大推力、倾角 ≤ 上限</b>，否则就是<b>不可飞</b>。`,
        cap: '最小 jerk 飞同样 2 m，只改总时间。<b>点一下</b>，一条一条看。',
        fig: figFeas(), figCap: '横条：最小 jerk 飞同样 2 m、只改总时间时，需要的最大倾角（°）。红色竖虚线：45° 倾角上限（PX4 默认 MPC_TILTMAX_AIR）。条变红 = 超限。',
        beats: [{ click: true, on: ['.f0'], focus: { t: '.f0', label: '2 s' }, cap: `<b>2 s</b>：最大加速度 ${f2(aP)} m/s²，倾角 ${f1(TILTP)}°，轻松。` },
          { click: true, on: ['.f1'], focus: { t: '.f1', label: '1.5 s' }, cap: '<b>1.5 s</b>：倾角 27.6°，还行。' },
          { click: true, on: ['.f2'], focus: { t: '.f2', label: '1.2 s' }, cap: '<b>1.2 s</b>：倾角 39.3°，接近上限。' },
          { click: true, on: ['.f3'], focus: { t: '.f3', label: '1 s：不可飞' }, cap: `<b>1 s</b>：最大加速度 ${f2(A1)} m/s²，倾角 <b>${f1(TILT1)}°</b> &gt; 45°，不可飞。` }] },

      /* ---------- 航点之间：最小 snap ---------- */
      { sec: '航点之间：最小 snap', id: 'way', kick: '穿过一串航点', say: '每两个航点之间一段七次多项式，接口处光滑。', small: 1, toc: '航点之间的最小 snap',
        sub: '<b>航点</b>：规划层给出、飞机必须经过的点（见@{rel}）。<b>多项式</b> = 1, t, t², t³…这些项各乘一个系数再加起来；最高到 t⁷ 就叫七次多项式，每段有 8 个系数待定。',
        cap: '<b>点一下</b>，一步一步看。',
        fig: figWay(), figCap: '侧视图：横轴是前后（m），纵轴是高度（m）。橙点 W0～W3 = 航点；青线 = 三段七次多项式；蓝虚线 = 平均分时间时的路径；红段 = 压到 3.5 s 时倾角超 45° 的部分。',
        beats: [{ click: true, on: ['.w-pts'], focus: { t: '.w-pts', label: '4 个航点' }, cap: '<b>航点</b>：规划层给出几个必须经过的点。' },
          { click: true, on: ['.w-seg', '.w-pts'], focus: null, cap: '<b>每段一条七次多项式</b>：8 个系数，最小 snap 的最优解正好是七次。三段 T1、T2、T3 各用多少时间，等下说。' },
          { click: true, on: ['.w-join', '.w-seg'], focus: { t: '.w-join', label: '接口处光滑' }, cap: '<b>接口处光滑</b>：两侧位置、速度、加速度、jerk……直到 6 阶导都相等。' },
          { click: true, on: ['.w-time', '.w-eq', '.w-seg'], focus: null, cap: `<b>时间分配</b>：总长 ${T7} s。按距离分，最大倾角 ${f1(K.deg(ck7.tilt))}°；平均分（蓝虚线）${f1(K.deg(ck7e.tilt))}°，路径也变了。` },
          { click: true, on: ['.w-red', '.w-seg'], focus: { t: '.w-red', label: '超 45°' }, cap: `<b>压到 ${T7s} s</b>：路径不变，加速度 × ${f2((T7 / T7s) ** 2)}，最大倾角涨到 ${f1(K.deg(ck7s.tilt))}°。红色段倾角超 45°：不可飞。` }],
        more: [{ t: '展开：怎么解、时间怎么分', html: `<p><b>怎么解</b>：每段 8 个系数。约束：起点、终点给定位置，速度、加速度、jerk 为 0；每个中间航点给定位置，并且两侧直到 6 阶导数相等。数一数正好和未知数一样多，解一个线性方程组就得到最小 snap 的解（变分法的结论：最优解在每段内满足 d⁸p/dt⁸ = 0，即七次多项式，并在中间航点处 6 阶连续）。本幕和“动手”幕的曲线都是在你的浏览器里这样实时解出来的。Mellinger 和 Kumar 2011 把它写成二次规划（QP），还可以加不等式约束（例如走廊）；Richter 等 2016 给出无约束时的闭式解；Wang 等 2022 的 MINCO 把各段时长也当作变量一起优化。</p>
<p><b>时间分配</b>：总时长给定后，每段分多少是另一个优化问题。常见的简单规则是按距离分或平均分；Mellinger 和 Kumar 用梯度下降调整各段时长。本幕的例子：总长 ${T7} s，按距离分，最大倾角 ${f1(K.deg(ck7.tilt))}°；平均分 ${f1(K.deg(ck7e.tilt))}°。</p>
<p><b>整体压缩时间</b>：所有段的时长同乘 k，路径形状不变，速度 × 1/k，加速度 × 1/k²，jerk × 1/k³。从 ${T7} s 压到 ${T7s} s：加速度 × ${f2((T7 / T7s) ** 2)}，最大倾角从 ${f1(K.deg(ck7.tilt))}° 涨到 ${f1(K.deg(ck7s.tilt))}°，最大推力从 ${f1(ck7.T)} N 涨到 ${f1(ck7s.T)} N。</p>` }] },
      { id: 'snapf', type: 'formula', kick: '最小 snap 的式子', say: '在所有穿过航点的曲线里，挑 snap² 累加起来最小的那条。', small: 1, toc: '式子：J = ∫‖snap‖² dt',
        tex: TX_SNAP,
        sym: [['J', '总分：越小越温和'], ['\\dfrac{d^4\\mathbf p}{dt^4}', 'snap：位置对时间求 4 次导'], ['\\int_0^T \\ldots dt', '“积分”：把 0 到 T 秒每一刻的值累加起来'], ['\\mathbf p_i(t)', '第 i 段的位置曲线'], ['\\sum_{k=0}^{7} c_{ik}t^k', '把 k = 0 到 7 的项加起来：c₀ + c₁t + … + c₇t⁷（c 是 8 个待定系数）']],
        sub: '积分号 ∫ 就是“累加”：把每一刻 snap 的平方加起来（平方让正负都算数）。这个总分越小，曲线越温和；“→ min”就是让它最小。解出来的每段正好是七次多项式。',
        st: { cam: 'hero' } },
      { id: 'halfq', kick: '停一下，想一想', type: 'pause', say: '路径不变，把总时间缩短一半。最大加速度变成原来的几倍？', small: 1, toc: '时间减半，加速度几倍',
        sub: '提示：时间减半，速度会怎样？加速度是“速度的变化 ÷ 时间”。',
        think: { a: '4 倍（加速度 ∝ 1 ÷ 时间²；jerk 是 8 倍）。', why: '时间减半，速度 × 2；加速度是速度的变化除以时间，时间也减半，又 × 2，合起来 × 4。所以时间一紧，倾角和推力很快超限。下一幕自己试。' },
        st: { cam: 'hero' } },
      { id: 'wpdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖航点、缩时间，看轨迹什么时候“不可飞”。', small: 1, toc: '动手：拖航点',
        task: '<ol><li>方法切到“最小 jerk”，看下面“角速度”图：起步和每个航点附近更尖；切回“最小 snap”变圆滑。</li><li>把<b>总时间</b>从 5 s 往左拖到 3.5 s 以下：路径出现红色，上方弹出“不可飞”。</li><li>“时间分配”换成“平均分”，路径形状和最大倾角都会变。也可以直接拖橙色航点，把它们摆得更顺。</li></ol>',
        st: { cam: 'hero' }, mount: wpDemo },

      /* ---------- 和前后章的关系 ---------- */
      { sec: '和真实系统', id: 'rel', kick: '这一章在哪', say: '本章夹在“规划”和“跟踪控制”之间。', toc: '和前后章的关系',
        sub: '<b>规划层</b>负责避开障碍、决定大致走哪条路，给出<b>航点</b>（必须经过的点）或<b>走廊</b>（一串可以安全飞的空间盒子）。本章把它们变成平滑、可飞的参考；控制器去跟踪。检查发现不可飞，就退回规划层，不飞。',
        fig: figRel, figCap: '从上到下：规划层 → 本章（轨迹生成）→ 跟踪控制器 → PX4 内环。箭头旁边写着每一步传下去的东西。',
        chipCols: 1, chips: [{ t: '第 12 章：SE(3) 用前馈', s: '推力里加 m·a_ref，角速度里加 jerk 算出的 ω_ff' }, { t: '第 16 章：MPC 看整段参考', s: '把未来 1 s 的参考都放进预测' }, { t: '第 3 章：想平移先倾斜', s: '倾角 = arctan(a / g) 的来历' }],
        beats: [{ at: 0.6, chip: 0 }, { at: 1.4, chip: 1 }, { at: 2.2, chip: 2 }] },
      { id: 'px4', kick: '在真实飞控里', say: '真机上，参考轨迹还要守住 PX4 的这些上限。', small: 1, toc: 'PX4 的上限',
        sub: 'PX4 是最常用的开源飞控软件（第 6 章）。它在自动模式（任务、定点）里会自己把航点变平滑；在 offboard 模式（外部电脑直接发指令）下，你发什么它跟什么，所以轨迹必须自己生成好、自己检查能不能飞。',
        chipCols: 2, chips: [{ t: 'MPC_TILTMAX_AIR 45°', s: '位置环允许的最大倾角' }, { t: 'MPC_ACC_HOR 3 m/s²', s: '自动模式水平加速度上限' }, { t: 'MPC_JERK_AUTO 4 m/s³', s: '自动模式 jerk 上限' }, { t: 'MPC_XY_CRUISE 5 m/s', s: '自动模式巡航速度' }],
        st: { cam: 'hero' },
        beats: [{ at: 0.5, chip: 0 }, { at: 1.2, chip: 1 }, { at: 1.9, chip: 2 }, { at: 2.6, chip: 3 }],
        more: [{ t: '展开：PX4 自己怎么生成轨迹', html: `<p>PX4 v1.18 在自动模式（任务、定点、Go-to）里，由飞行任务 FlightTaskAuto 调用 <span class="mono">src/lib/motion_planning/PositionSmoothing</span>：每个轴一段<b>限 jerk 的 S 形曲线</b>（jerk 分段为常数），水平加速度上限 <span class="mono">MPC_ACC_HOR</span>（默认 3 m/s²），jerk 上限 <span class="mono">MPC_JERK_AUTO</span>（4 m/s³），巡航速度 <span class="mono">MPC_XY_CRUISE</span>（5 m/s），上升/下降加速度 <span class="mono">MPC_ACC_UP_MAX</span> 4 / <span class="mono">MPC_ACC_DOWN_MAX</span> 3 m/s²。位置环还会把倾角限在 <span class="mono">MPC_TILTMAX_AIR</span>（45°），姿态环把角速度限在 <span class="mono">MC_ROLLRATE_MAX</span> / <span class="mono">MC_PITCHRATE_MAX</span>（220°/s）。这些默认值都核对过 PX4 v1.18 的参数文件。</p>
<p><b>offboard 模式</b>（第 6 章）：PX4 不再替你平滑。发位置设定点时可以同时给速度、加速度（TrajectorySetpoint 的 velocity、acceleration 字段）作为前馈；发推力 + 角速度（CTBR）时，前馈就在你自己的控制器里（第 12 章）。所以 offboard 下轨迹必须自己生成好、自己检查可不可飞。</p>` },
          { t: '展开：开源工具里的做法', html: '<p>常见开源实现：mav_trajectory_generation（ETH，Richter 等的多项式方法）、MINCO / GCOPTER（浙大 FAST Lab，Wang 等 2022）。它们都输出位置多项式，再用微分平坦算出姿态、角速度前馈交给控制器。</p>' }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '参考位置突然跳 2 m（阶跃），对飞机意味着什么？',
        o: ['没影响，控制器会跟上', '要求无穷大的速度和加速度：倾角、推力顶到上限，机身猛甩', '只是速度快一点', '控制器会自动把它变平滑'], a: 1,
        e: '位置跳变等于要求无穷大的速度和加速度。做不到，于是倾角、推力饱和，误差也最大（@{stepfig}：38.1° 的猛甩）。容易选的“控制器会自动变平滑”不对：控制器只会尽力追，参考本身不平滑，它就只能猛打。',
        w: { 0: '跟不上：阶跃要无穷大的加速度，机身只能猛甩到很大的倾角（@{stepfig}），再反向拉回。', 2: '不只是“快一点”：位置一跳，速度和加速度都是无穷大。', 3: '控制器没有这个功能：它只管追参考；平滑要靠生成参考的这一步（本章）。' },
        h: '位置对时间求导，跳变处的导数是多少？（@{stack}）', st: { cam: 'rear', rot: 0.3, spin: 1 } },
      { type: 'quiz', q: '“微分平坦”说的是什么？',
        o: ['四旋翼只能在平地上飞', '给出位置曲线和机头朝向，推力、姿态、角速度都能直接算出来', '轨迹必须是直线', '有了它控制器就不需要反馈'], a: 1,
        e: '推力 = m‖a + g e₃‖，方向就是机身 z 轴；再求导得到角速度和力矩（@{flat}）。容易选的“不需要反馈”不对：模型有误差、有风，反馈仍然需要，平坦性只是给了很准的前馈。',
        w: { 0: '“平坦”是数学上的名字，和地面无关。', 2: '平坦性适用于各种光滑的曲线，不只是直线。', 3: '平坦性假设模型完全准确（理想刚体、没有风）；真机有误差，反馈仍然要纠偏。' },
        h: '翻回@{flat}：规划器只给哪两样？', st: { cam: 'hero' } },
      { type: 'quiz', q: '最小 jerk 参考某一刻水平加速度 2.887 m/s²、高度不变。按平坦性，机身要倾多少度？',
        o: ['2.9°', 'arctan(2.887 / 9.81) ≈ 16.4°', '45°', '取决于 PID 增益'], a: 1,
        e: `推力向量 = m(a + g e₃)：水平 2.887、竖直 9.81，倾角 arctan(2.887 / 9.81) ≈ 16.4°，推力 2.74 × √(2.887² + 9.81²) ≈ 28.0 N（@{tri}）。飞之前就能算好。容易选的“2.9°”把加速度的数字直接当成了角度。`,
        w: { 0: '2.887 的单位是 m/s²，不是度；要用 arctan(a ÷ g) 换成角度。', 2: '45° 是倾角的上限，不是这一刻要的倾角。', 3: '增益只影响控制器追得好不好；参考要求的倾角由加速度直接算出，和增益无关。' },
        h: '倾角 = arctan(水平加速度 ÷ 9.81)（@{tri}）。', st: { cam: 'hero' } },
      { type: 'quiz', q: '位置的哪一阶导数直接决定机身需要的角速度？',
        o: ['速度', '加速度', 'jerk（三阶导）', '位置本身'], a: 2,
        e: '加速度定倾角，倾角变多快取决于加速度变多快，也就是 jerk（@{rate}）。容易选的“加速度”定的是倾角本身，不是倾角变化的快慢。snap 再往下定力矩。',
        w: { 0: '速度和机身倾角没有直接关系。', 1: '加速度决定的是倾角（机身歪多少），不是倾角变多快。', 3: '位置只决定飞机在哪，和机身转多快无关。' },
        h: '角速度 = 倾角每秒变多少；倾角由加速度定（@{rate}）。', st: { cam: 'side', rot: 0.3, spin: 1 } },
      { type: 'quiz', q: '一段静止到静止的轨迹，路径不变、总时间缩短一半，最大加速度变成？',
        o: ['不变', '2 倍', '4 倍', '8 倍'], a: 2,
        e: '时间缩成 1/2：速度 × 2，加速度 × 4，jerk × 8（@{halfq}）。所以时间分配一紧，倾角、推力很快超限。容易选的“2 倍”只算了速度那一次，忘了加速度还要再除一次时间。',
        w: { 0: '路径不变、时间变短，一定要飞得更快、更猛。', 1: '2 倍是速度的变化；加速度是速度的变化再除以时间，时间也减半，又 × 2。', 3: '8 倍是 jerk 的变化；加速度是 × 4。' },
        h: '加速度 ∝ 1 ÷ 时间²。', st: { cam: 'hero' } },
      { type: 'quiz', q: '为什么常用“最小 snap”（Mellinger 和 Kumar 2011 提出）而不是最小 jerk？',
        o: ['算得最快', 'snap 对应力矩（桨之间的推力差）；压低它让电机指令温和，并且 jerk 连续、角速度不跳', '它的峰值加速度最小', '论文规定的'], a: 1,
        e: `最小 snap 两端 jerk 从 0 开始，角速度不跳，力矩有限（@{ratefig}）。它的峰值加速度其实比最小 jerk 还大（2 m / 2 s：${f2(AMS)} 对 ${f2(AMJ)} m/s²，@{rwsnap}），所以“峰值加速度最小”不对；它也不是算得最快的。`,
        w: { 0: '最小 snap 要解 7 次多项式、8 个系数，比最小 jerk 的 5 次更费算力，并不是最快。', 2: `正好反了：最小 snap 的峰值加速度 ${f2(AMS)} m/s² 比最小 jerk 的 ${f2(AMJ)} m/s² 还大（@{rwsnap}）。`, 3: '不是规定：是因为它让 jerk 连续、角速度不跳、力矩有限，对电机更友好。' },
        h: '看@{ratefig}：起步的那一瞬间，两条曲线有什么区别？', st: { cam: 'hero' } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 13 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>平滑到 snap</b>：加速度定倾角，jerk 定角速度，snap 定力矩。位置一跳，后面全是无穷大。', '<b>只规划 p(t) 和 ψ(t)</b>：推力、姿态、角速度都能算出来（微分平坦），给控制器当前馈。', '<b>时间减半，加速度 × 4</b>：时间分配决定倾角、推力超不超限；检查发现不可飞，就别飞。'],
        sub: '下一章（第 14 章 · 抗干扰）：风、载荷、机械臂带来的看不见的力：先估出来，再抵消掉。',
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与模型来源', html: `<ul>
<li>D. Mellinger, V. Kumar, 2011. Minimum Snap Trajectory Generation and Control for Quadrotors. <i>IEEE ICRA 2011</i>, 2520–2525. 最小 snap、平坦性、航点 QP 与时间分配。</li>
<li>M. Fliess, J. Lévine, P. Martin, P. Rouchon, 1995. Flatness and Defect of Non-linear Systems: Introductory Theory and Examples. <i>International Journal of Control</i> 61(6):1327–1361. 微分平坦的原始定义。</li>
<li>C. Richter, A. Bry, N. Roy, 2016. Polynomial Trajectory Planning for Aggressive Quadrotor Flight in Dense Indoor Environments. <i>Robotics Research (ISRR 2013)</i>, Springer STAR 114:649–666. 无约束闭式解，实用的多段多项式。</li>
<li>Z. Wang, X. Zhou, C. Xu, F. Gao, 2022. Geometrically Constrained Trajectory Optimization for Multicopters. <i>IEEE Transactions on Robotics</i> 38(5):3259–3278. MINCO：时间和航点一起优化。</li>
<li>T. Flash, N. Hogan, 1985. The Coordination of Arm Movements: An Experimentally Confirmed Mathematical Model. <i>Journal of Neuroscience</i> 5(7):1688–1703. 最小 jerk 曲线的出处。</li></ul>
<p><b>模型来源：</b>X500 三维模型：PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause（桨缩放到 10 英寸）。本章的图和曲线都由本章代码按文中模型实时画出。公式排版：KaTeX（MIT）。</p>` }] },
    ],
  });
})();

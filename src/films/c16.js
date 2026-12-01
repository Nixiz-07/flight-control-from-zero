/* 第 16 章 · 模型预测控制 MPC — film tour (engine: src/film.js; manual: FILM_GUIDE.md; storyboard: storyboards/c16film.md).
   Content source: src/c16.js (readability-reviewed, fact-checked text, numbers, demos, quiz, K.more), storyboards/c16.md,
   tests_basics/c12/numbers.js (old MPC checks).  The ENGINE block below is copied VERBATIM from src/c16.js, so every number
   matches the reviewed chapter; tests_visual/films/c16/numbers_c16.js evals the block of THIS file, checks it is identical
   and recomputes every number the film shows.

   Toy problem ("park next to a wall"): start 0 m at rest, target 2.8 m, wall 3 m; a = g tan(theta), tilt <= 30 deg
   (5.66 m/s^2), 0.12 s lag; 11 tilt levels x 3 segments = 1331 candidates over 1.5 s; replan every 0.1 s.
   Numbers: first plan 30/0/-30 deg, J 4.59, 181 crash; after 0.1 s x 0.008 m, v 0.19 m/s, a 3.25 m/s^2, replan 30/-13/-25,
   J 3.98, 265 crash; t = 1.0 s x 1.68 m, v 2.48 m/s, 1090 crash, first segment -13 deg; whole run 60 plans, max 2.96 m,
   t95 1.52 s, 2.72 m at 6 s, top speed 2.56 m/s; PD (kp 6) hits at 1.25 s; wrong model (u / 1.4) hits at 1.97 s;
   R 0.002 / 0.02 / 0.2 -> t95 1.52 / 1.68 / 2.56 s, effort 20.0 / 15.9 / 7.2; brake 2.56 / 5.66 = 0.45 s + 0.12 = 0.57 s;
   terminal cost on: H 0.1 s -> 2.14 m after 6 s, H 3 s -> t95 3.24 s; off: H <= 0.6 s crash, 0.3 s at 1.18 s;
   tan vs linear: -1.0 / -9.3 / -21.5 % at 10 / 30 / 45 deg; 125 Hz -> 8 ms; 11^6 = 1 771 561; 11^20 = 6.7e20;
   Sun et al. 2022: NMPC 2.7 ms vs DFBC 0.020 ms; 0.473 / 0.982 m, with INDI 0.102 / 0.122 m; 50 ms delay 66.7 % / 5.3 %.
   The closed-loop runs cost ~35 ms each, so every number is computed lazily (memo) the first time a scene needs it:
   scene texts that show numbers are getters (the engine reads them at render time). */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;

/*ENGINE*/
/* The chapter's toy MPC (kept from the fact-checked old lesson l08; tests_basics/c16/numbers.js evals this block).
   1-D "park next to a wall": the model is chapter 4's horizontal translation with altitude held, a = g tan(theta),
   with a first-order lag TAU from the tilt command to the achieved acceleration (attitude loop + motors lumped).
   Planner: enumerate 11 tilt levels x 3 piecewise-constant segments = 1331 sequences, each rolled forward over the
   horizon H in NSTEP steps; cost = sum[(x - xt)^2 + R u^2] h + terminal 0.6 (x - xt)^2 + 0.15 v^2; a candidate that
   reaches WALL - 3 cm is discarded (state constraint); the tilt cap 30 deg is the input constraint (the menu). */
const WALL = 3, AM = K.g * Math.tan(K.rad(30)), TAU = 0.12, LV = 11, NSEG = 3, NSTEP = 30, R0 = 0.002;
const levels = Array.from({ length: LV }, (_, i) => -AM + 2 * AM * i / (LV - 1));
const degOf = u => K.deg(Math.atan(u / K.g));
/* o: {R (effort weight), term (terminal cost on, default true)} */
function roll(s, u, H, xt, keep, o) {
  o = o || {}; const R = o.R == null ? R0 : o.R, term = o.term !== false;
  const h = H / NSTEP; let x = s.x, v = s.v, a = s.a, Je = 0, Ju = 0, Jt = 0, ok = true; const pts = keep ? [[0, x]] : null;
  for (let n = 0; n < NSTEP; n++) {
    const uc = u[(n * NSEG / NSTEP) | 0]; a += (uc - a) * h / TAU; v += a * h; x += v * h;
    if (keep) pts.push([(n + 1) * h, x]);
    Je += (x - xt) ** 2 * h; Ju += R * uc * uc * h;
    if (x > WALL - 0.03) { ok = false; break; }
  }
  if (ok && term) Jt = 0.6 * (x - xt) ** 2 + 0.15 * v * v;
  return { J: Je + Ju + Jt, Je, Ju, Jt, ok, pts, x, v };
}
/* fan: optional filter (i, j, k) -> true to keep that candidate's predicted path for drawing */
function planner(s, H, xt, o, fan) {
  let best = 1e18, bu = -AM, bp = null, crash = 0; const paths = fan ? [] : null;
  for (let i = 0; i < LV; i++) for (let j = 0; j < LV; j++) for (let k = 0; k < LV; k++) {
    const u = [levels[i], levels[j], levels[k]], keep = !!(fan && fan(i, j, k)), r = roll(s, u, H, xt, keep, o);
    if (keep) paths.push({ pts: r.pts, ok: r.ok });
    if (!r.ok) { crash++; continue; }
    if (r.J < best) { best = r.J; bu = u[0]; bp = u; }
  }
  return { bu, bp, best, crash, paths };
}
/* closed loop: replan every 0.1 s, plant step 5 ms; o.pd = PD gain instead of MPC; o.wrong: real vehicle 40 % heavier */
function fly(o) {
  const s = { x: 0, v: 0, a: 0 }, tr = [], plans = []; let mt = 0, u = 0, hit = false, xmax = 0, vmax = 0, tHit = null, E = 0;
  for (let k = 0; k < 6 / 0.005; k++) {
    const t = k * 0.005;
    if (o.pd) u = K.clamp(o.pd * (o.xt - s.x) - 0.9 * Math.sqrt(o.pd) * s.v, -AM, AM);
    else { mt -= 0.005; if (mt <= 0) { const p = planner(s, o.H, o.xt, o); u = p.bu; plans.push({ t, s: { ...s }, p }); mt = 0.1; } }
    E += u * u * 0.005;
    s.a += (u * (o.wrong ? 1 / 1.4 : 1) - s.a) * 0.005 / TAU; s.v += s.a * 0.005; s.x += s.v * 0.005;
    if (s.x > WALL) { s.x = WALL; s.v = 0; s.a = 0; hit = true; if (tHit == null) tHit = t; }
    xmax = Math.max(xmax, s.x); vmax = Math.max(vmax, s.v);
    if (k % 8 === 0) tr.push([t, s.x]);
  }
  const t95 = (tr.find(p => p[1] >= 0.95 * o.xt) || [null])[0];
  return { tr, plans, hit, x: s.x, xmax, vmax, tHit, E, t95 };
}
/*END ENGINE*/

  /* ---------------- constants, formatting ---------------- */
  const XT = 2.8, H0 = 1.5, s0 = { x: 0, v: 0, a: 0 };
  const M = 2.74, W = M * K.g, TMAX = 1.95 * W, T30 = W / Math.cos(K.rad(30));
  const f2 = (v, d) => v.toFixed(d == null ? 2 : d), f1 = v => v.toFixed(1);
  const dg = u => { const d = Math.round(degOf(u)); return (d < 0 ? '−' + (-d) : String(d)) + '°'; };   /* typographic minus, no "-0" */
  const seq = u => u.map(dg).join(' / ');
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const iu = idx => idx.map(i => levels[i]);
  const cross = (x, y, r) => { r = r || 5; return `<path d="M${(x - r).toFixed(1)} ${(y - r).toFixed(1)} L${(x + r).toFixed(1)} ${(y + r).toFixed(1)} M${(x - r).toFixed(1)} ${(y + r).toFixed(1)} L${(x + r).toFixed(1)} ${(y - r).toFixed(1)}" class="sv-l-bad" style="stroke-width:2.2"/>`; };
  const memo = fn => { let v, done = false; return () => { if (!done) { v = fn(); done = true; } return v; }; };

  /* ---------------- the runs (computed once, on first use) ---------------- */
  const P0 = memo(() => planner(s0, H0, XT));
  const FL = memo(() => fly({ H: H0, xt: XT }));                                 /* the default MPC run */
  const RPD = memo(() => fly({ pd: 6, xt: XT })), RW = memo(() => fly({ H: H0, xt: XT, wrong: true }));
  const RR = [FL, memo(() => fly({ H: H0, xt: XT, R: 0.02 })), memo(() => fly({ H: H0, xt: XT, R: 0.2 }))], RS = [0.002, 0.02, 0.2];
  const H01 = memo(() => fly({ H: 0.1, xt: XT })), H3 = memo(() => fly({ H: 3, xt: XT })), H03 = memo(() => fly({ H: 0.3, xt: XT, term: false }));
  const pl1 = () => FL().plans[1], pl10 = () => FL().plans[10];
  const brakeT = () => FL().vmax / AM + TAU;                                      /* time to stop from the top speed (+ lag) */
  const CANDS = memo(() => [[10, 10, 10], [10, 5, 5], [10, 5, 0], [10, 0, 0], [7, 5, 5], [5, 5, 5]].map(c => { const u = iu(c); return { u, r: roll(s0, u, H0, XT, true) }; }));
  const bestIdx = () => CANDS().findIndex(c => c.u.every((v, i) => v === P0().bp[i]));
  const LIN = [10, 30, 45].map(d => { const nl = K.g * Math.tan(K.rad(d)), li = K.g * K.rad(d); return { d, nl, li, e: (li - nl) / nl * 100 }; });

  /* stage replays of the closed-loop runs: position and achieved acceleration every 5 ms.  An MPC run is replayed exactly
     from its plans (state at each replan + the command it chose, same Euler step and wall clamp as fly); PD as in fly. */
  function replay(run, wrong) {
    const out = [], gain = wrong ? 1 / 1.4 : 1;
    run.plans.forEach((P, i) => {
      const s = { ...P.s }, tEnd = i + 1 < run.plans.length ? run.plans[i + 1].t : 6, n = Math.round((tEnd - P.t) / 0.005);
      for (let k = 0; k < n; k++) { out.push([P.t + k * 0.005, s.x, s.a]); s.a += (P.p.bu * gain - s.a) * 0.005 / TAU; s.v += s.a * 0.005; s.x += s.v * 0.005; if (s.x > WALL) { s.x = WALL; s.v = 0; s.a = 0; } }
    });
    return out;
  }
  function tracePD(kp) {
    const s = { x: 0, v: 0, a: 0 }, out = [];
    for (let k = 0; k < 6 / 0.005; k++) {
      const u = K.clamp(kp * (XT - s.x) - 0.9 * Math.sqrt(kp) * s.v, -AM, AM); out.push([k * 0.005, s.x, s.a]);
      s.a += (u - s.a) * 0.005 / TAU; s.v += s.a * 0.005; s.x += s.v * 0.005; if (s.x > WALL) { s.x = WALL; s.v = 0; s.a = 0; }
    }
    return out;
  }
  const TRK = {};
  const trace = k => TRK[k] || (TRK[k] = k === 'pd' ? tracePD(6) : replay(k === 'mpc' ? FL() : k === 'wrong' ? RW() : H03(), k === 'wrong'));
  const at = (k, t) => { const T = trace(k); return T[K.clamp(Math.floor(t / 0.005 + 1e-6), 0, T.length - 1)]; };
  /* first time a replayed run touches the wall (Infinity if never): the 撞墙！ label stays on from then (the run bounces back) */
  const HT = {}, hitT = k => HT[k] != null ? HT[k] : (HT[k] = ((trace(k).find(p => p[1] >= WALL - 1e-9) || [Infinity])[0]));
  /* the lane on the 3D stage: start 0 m sits XOFF behind the hover point, so the 3 m run is centred under a fixed camera */
  const XOFF = 1.75;
  const runLink = s => { if (!s.rk) return; const p = at(s.rk, s.run); s.x = p[1] - XOFF; s.pitch = -K.deg(Math.atan(p[2] / K.g)); s.hitOn = s.run >= hitT(s.rk) ? 1 : 0; };
  const hv = s => typeof s.h === 'number' ? s.h : 0;
  const post = (id, xm, len, color, label, legend) => ({ id, at: s => [xm - XOFF - s.x, -s.y, 0.45 - hv(s)], dir: [0, 0, -1], len, op: 'posts', color, w: 0.012, label, lpad: -(len + 0.12), legend });

  /* ---------------- figures ---------------- */
  /* a position-time frame: plot body + mappings (x in m, clamped to the frame) */
  function frame(Wd, Hh, t0, span, title, o) {
    o = o || {}; const ym = o.ymax || 3.3;
    const pl = 44, pr = Wd - 8, pt = 26, pb = Hh - 26;
    const X = t => pl + (t - t0) / span * (pr - pl), Y = x => pb - (Math.max(-0.2, Math.min(ym, x)) + 0.2) / (ym + 0.2) * (pb - pt);
    const b = S.plot(0, 0, Wd, Hh, { title, x: [t0, t0 + span], y: [-0.2, ym], xu: 's', yt: [0, 1, 2, 3], xt: o.xt,
      hl: [{ v: WALL, c: 'bad', label: '墙 3 m' }, { v: XT, c: 'warn' }], series: o.series }) + S.text(pl + 6, Y(XT) + 16, '目标 2.8 m', 'sv-s warn', 'start');
    return { X, Y, b, pl, pr, pt, pb };
  }
  const pline = (F, t0, pts, cls, extra) => `<polyline points="${pts.map(p => F.X(t0 + p[0]).toFixed(1) + ',' + F.Y(p[1]).toFixed(1)).join(' ')}" class="${cls}" style="fill:none${extra || ''}"/>`;

  /* the lane and the action menu */
  const figSetup = memo(() => {
    const X = m => 40 + m * 460 / 3;
    let b = `<line x1="24" y1="104" x2="${X(3)}" y2="104" class="sv-l-grid"/>` + `<rect x="${X(3)}" y="22" width="9" height="86" class="sv-fill-bad" opacity=".75"/>` + S.text(X(3) - 6, 34, '墙 3 m', 'sv-s bad', 'end') +
      `<line x1="${X(XT)}" y1="56" x2="${X(XT)}" y2="112" class="sv-l-warn" stroke-dasharray="5 4" style="stroke-width:2"/>` + S.text(X(XT), 128, '目标 2.8 m', 'sv-s warn', 'end') +
      S.quad(X(0), 86, 0, 30, {}) + S.text(X(0) - 14, 128, '现在 0 m，静止', 'sv-s', 'start') + S.text(X(1.5), 70, '只能前后倾斜来加速、刹车 →', 'sv-s');
    b += S.text(24, 160, '动作菜单：倾角 11 档（上限 30°）', 'sv-t', 'start');
    levels.forEach((u, i) => { const x = 40 + i * 22, hgt = u / AM * 34; b += `<line x1="${x}" y1="${(212 - hgt).toFixed(1)}" x2="${x}" y2="212" class="sv-l-acc" style="stroke-width:7"/>`; });
    b += `<line x1="30" y1="212" x2="270" y2="212" class="sv-l-soft"/>` + S.text(40, 252, '−30°', 'sv-s') + S.text(150, 252, '0°', 'sv-s') + S.text(260, 252, '30°', 'sv-s') + S.text(150, 270, '后仰 = 刹车 · 前倾 = 加速', 'sv-s');
    b += S.text(318, 196, '每段 0.5 s 选一档，三段：', 'sv-s', 'start') + S.text(318, 224, `11 × 11 × 11 = ${LV ** 3} 串`, 'sv-n', 'start') + S.text(318, 250, '每串都往前推演 1.5 s', 'sv-s', 'start');
    return S.svg(560, 280, b, '本章的例子：靠墙停车，以及动作菜单');
  });

  /* one replan: a fan of candidate futures from rest */
  const figFan = memo(() => {
    const FAN = planner(s0, H0, XT, {}, (i, j, k) => i % 2 === 0 && j % 5 === 0 && k % 5 === 0);
    const bestPts = roll(s0, P0().bp, H0, XT, true).pts, nextPts = roll(pl1().s, pl1().p.bp, H0, XT, true).pts;
    const F = frame(560, 380, 0, 1.6, '候选的未来（位置 m，横轴：从现在起的秒数）', { ymax: 4.1 });
    let fan = '', bad = '';
    FAN.paths.forEach(p => {
      if (p.ok) fan += pline(F, 0, p.pts, 'sv-l-b', ';stroke-width:1.3;opacity:.45');
      else { const e = p.pts[p.pts.length - 1]; bad += pline(F, 0, p.pts, 'sv-l-bad', ';stroke-width:1.3;opacity:.5') + cross(F.X(e[0]), F.Y(e[1]), 4); }
    });
    const nOk = FAN.paths.filter(p => p.ok).length, nBad = FAN.paths.length - nOk;
    const exec = bestPts.filter(p => p[0] <= 0.1 + 1e-9), x1 = F.X(0.1);
    return S.svg(560, 380, F.b +
      g('f-fan', fan + S.text(F.X(1.58), F.pb - 8, `蓝：可行的候选（画了 ${nOk} 串，共 1331）`, 'sv-s b', 'end')) +
      g('f-bad', bad + S.text(F.X(1.58), F.Y(3.5), `红：撞墙 → 出局（画了 ${nBad} 串）`, 'sv-s bad', 'end')) +
      g('f-best', pline(F, 0, bestPts, 'sv-l-acc', ';stroke-width:3.6') + S.text(F.X(1.58), F.Y(3.85), `代价最低：${seq(P0().bp)}`, 'sv-s acc', 'end')) +
      g('f-exec', pline(F, 0, exec, 'sv-l-acc', ';stroke-width:8;stroke-linecap:round')) + g('f-exl',
        `<line x1="${x1}" y1="${F.pt}" x2="${x1}" y2="${F.pb}" class="sv-l-warn" stroke-dasharray="4 3" style="stroke-width:1.2"/>` + S.text(x1 + 5, F.Y(3.85), '只执行最前面 0.1 s', 'sv-s warn', 'start')) +
      g('f-next', pline(F, 0.1, nextPts, 'sv-l-acc', ';stroke-width:2;stroke-dasharray:6 4;opacity:.8') + S.text(x1 + 5, F.Y(3.5), '0.1 s 后：用新测量重算（虚线）', 'sv-s acc', 'start')) +
      g('f-now', `<circle cx="${F.X(0)}" cy="${F.Y(0)}" r="7" class="sv-fill-acc"/>` + S.text(F.X(0) + 10, F.Y(0) - 12, '现在', 'sv-s', 'start')),
      '从现在出发的一把候选未来');
  });

  /* the cost of the best plan for effort weight RS[i]: error area, three effort bars, terminal point */
  const COST = [0, 1, 2].map(i => memo(() => {
    const R = RS[i], p = planner(s0, H0, XT, { R }), r = roll(s0, p.bp, H0, XT, true, { R });
    const F = frame(400, 250, 0, 1.5, '代价最低那串的预测（位置 m）', { xt: [0, 0.5, 1, 1.5] });
    const area = `<polygon points="${r.pts.map(q => F.X(q[0]).toFixed(1) + ',' + F.Y(q[1]).toFixed(1)).join(' ')} ${F.X(1.5).toFixed(1)},${F.Y(XT).toFixed(1)} ${F.X(0).toFixed(1)},${F.Y(XT).toFixed(1)}" class="sv-fill-warn" opacity=".22"/>`;
    const e = r.pts[r.pts.length - 1];
    let bars = S.text(200, 274, '三段倾角指令（力气那本账）', 'sv-t') + `<line x1="236" y1="282" x2="236" y2="364" class="sv-l-soft"/>`;
    p.bp.forEach((u, k) => {
      const d = degOf(u), y = 290 + k * 26, wd = Math.abs(d) / 30 * 130;
      bars += S.text(20, y + 13, `第 ${k + 1} 段`, 'sv-s', 'start') +
        `<rect x="${(d >= 0 ? 236 : 236 - wd).toFixed(1)}" y="${y}" width="${Math.max(1.5, wd).toFixed(1)}" height="17" rx="3" class="sv-fill-b" opacity=".8"/>` +
        S.text(d >= 0 ? 236 + wd + 6 : 236 - wd - 6, y + 13, dg(u), 'sv-s', d >= 0 ? 'start' : 'end');
    });
    bars += S.text(236, 382, '每段 0.5 s；越长 = 动作越大', 'sv-s');
    return { p, r, svg: S.svg(400, 392, F.b +
      g('c-err', area + S.text(F.X(0.22), F.Y(1.9), '误差（橙色面积）', 'sv-s warn', 'start')) + pline(F, 0, r.pts, 'sv-l-acc', ';stroke-width:3') +
      g('c-term', `<circle cx="${F.X(e[0]).toFixed(1)}" cy="${F.Y(e[1]).toFixed(1)}" r="6" class="sv-fill-acc"/>` + S.text(F.X(1.45), F.Y(0.5), `终点：${f2(e[1])} m，还有 ${f2(r.v)} m/s`, 'sv-s acc', 'end')) +
      g('c-eff', bars), '代价：橙色面积是误差，蓝色横条是动作的大小') };
  }));

  /* walkthrough: six candidates + their cost table */
  const figCands = memo(() => {
    const F = frame(560, 250, 0, 1.6, '6 种候选未来（位置 m）'), bi = bestIdx();
    let b = F.b;
    CANDS().forEach((c, i) => {
      const L = 'ABCDEF'[i], col = !c.r.ok ? 'bad' : i === bi ? 'acc' : 'b', e = c.r.pts[c.r.pts.length - 1];
      let body = pline(F, 0, c.r.pts, 'sv-l-' + col, i === bi ? ';stroke-width:3.4' : ';stroke-width:2');
      if (!c.r.ok) body += cross(F.X(e[0]), F.Y(e[1]));
      body += S.text(F.X(e[0]) + (c.r.ok ? 8 : -10), F.Y(e[1]) + (c.r.ok ? 4 : -10) + (i === 1 ? 14 : 0), L, 'sv-t', c.r.ok ? 'start' : 'end');
      const x0 = i % 2 ? 292 : 16, y = 276 + ((i / 2) | 0) * 24, cls = !c.r.ok ? 'sv-s bad' : i === bi ? 'sv-n' : 'sv-s';
      body += S.text(x0, y, `${L}  ${seq(c.u)}`, cls, 'start') + S.text(x0 + 252, y, c.r.ok ? '代价 ' + f2(c.r.J) : '撞墙 ✗', cls, 'end');
      b += g('c' + L, body);
    });
    return S.svg(560, 340, b, '6 种候选未来和它们的代价');
  });
  const figExec = memo(() => {
    const F = frame(560, 250, 0, 1.6, '只执行第一小段（位置 m）'), best = roll(s0, P0().bp, H0, XT, true).pts;
    return S.svg(560, 250, F.b + pline(F, 0, best, 'sv-l-acc', ';stroke-dasharray:5 4;opacity:.6') + pline(F, 0, best.filter(p => p[0] <= 0.1 + 1e-9), 'sv-l-acc', ';stroke-width:7;stroke-linecap:round') +
      `<line x1="${F.X(0.1)}" y1="${F.pt}" x2="${F.X(0.1)}" y2="${F.pb}" class="sv-l-warn" stroke-dasharray="4 3"/>` + S.text(F.X(0.1) + 6, F.pt + 16, '0.1 s', 'sv-s warn', 'start'), '只执行第一小段');
  });
  function figReplan(P, oldP, title, ex) {
    const F = frame(560, 250, P.t, 1.6, title);
    let b = F.b;
    if (oldP) { const r = roll(oldP.s, oldP.p.bp, H0, XT, true); b += pline(F, oldP.t, r.pts.filter(p => p[0] + oldP.t >= P.t - 1e-9), 'sv-l-soft', ';stroke-dasharray:5 4;stroke-width:2'); }
    ex.forEach(c => { const r = roll(P.s, iu(c), H0, XT, true); if (!r.ok) { b += pline(F, P.t, r.pts, 'sv-l-bad', ';opacity:.6'); const e = r.pts[r.pts.length - 1]; b += cross(F.X(P.t + e[0]), F.Y(e[1])); } });
    const r = roll(P.s, P.p.bp, H0, XT, true);
    b += pline(F, P.t, r.pts, 'sv-l-acc', ';stroke-width:3.2') + `<circle cx="${F.X(P.t)}" cy="${F.Y(P.s.x)}" r="5" class="sv-fill-acc"/>`;
    return S.svg(560, 250, b, '重新规划');
  }
  const figWhole = memo(() => {
    const b = S.plot(0, 0, 560, 230, { title: '整个过程（位置 m）', x: [0, 6], y: [0, 3.3], xu: 's', yt: [0, 1, 2, 3], hl: [{ v: WALL, c: 'bad', label: '墙 3 m' }, { v: XT, c: 'warn' }], series: [{ pts: FL().tr, c: 'acc' }] });
    const X = t => 44 + t / 6 * (552 - 44), Y = x => 204 - x / 3.3 * (204 - 26);
    return S.svg(560, 230, b + S.text(546, Y(XT) + 16, '目标 2.8 m', 'sv-s warn', 'end') + FL().plans.filter((_, i) => i % 2 === 0 && i < 40).map(P => `<circle cx="${X(P.t).toFixed(1)}" cy="${Y(P.s.x).toFixed(1)}" r="3" class="sv-fill-acc"/>`).join(''), '整个过程');
  });

  /* PD vs MPC vs MPC with a wrong model */
  const figCon = memo(() => {
    const X = t => 44 + t / 6 * (552 - 44), Y = x => 234 - x / 3.3 * (234 - 26);
    const ln = (tr, cls, extra) => `<polyline points="${tr.map(p => X(p[0]).toFixed(1) + ',' + Y(p[1]).toFixed(1)).join(' ')}" class="${cls}" style="fill:none;stroke-width:2.6${extra || ''}"/>`;
    const lab = (r, txt, c, y) => (r.hit ? cross(X(r.tHit), Y(WALL), 6) + `<line x1="${X(r.tHit).toFixed(1)}" y1="${Y(WALL) + 7}" x2="326" y2="${y - 5}" class="sv-l-${c}" stroke-dasharray="3 3" style="stroke-width:1"/>` : '') + S.text(330, y, txt, 'sv-s ' + c, 'start');
    return S.svg(560, 260, S.plot(0, 0, 560, 260, { title: '同样从 0 出发、目标 2.8 m、倾角都限 30°（位置 m）', x: [0, 6], y: [0, 3.3], xu: 's', yt: [0, 1, 2, 3], hl: [{ v: WALL, c: 'bad', label: '墙 3 m' }, { v: XT, c: 'warn' }] }) +
      g('pPD', ln(RPD().tr, 'sv-l-b') + lab(RPD(), `PD：${f2(RPD().tHit)} s 撞墙`, 'b', 150)) +
      g('pW', ln(RW().tr, 'sv-l-bad', ';stroke-dasharray:7 5') + lab(RW(), `MPC，模型错了：${f2(RW().tHit)} s 撞墙`, 'bad', 202)) +
      g('pMPC', ln(FL().tr, 'sv-l-acc', ';stroke-width:3.2') + S.text(330, 176, `MPC：最远 ${f2(FL().xmax)} m，没撞`, 'sv-s acc', 'start')),
      'PD、MPC 和模型错了的 MPC');
  });

  /* linear vs nonlinear model */
  const figLin = memo(() => {
    const Wd = 520, Hh = 270, pl = 44, pr = Wd - 8, pt = 26, pb = Hh - 26, X = d => pl + d / 45 * (pr - pl), Y = a => pb - a / 10 * (pb - pt);
    const nl = [], li = []; for (let d = 0; d <= 45.001; d += 1) { nl.push([d, K.g * Math.tan(K.rad(d))]); li.push([d, K.g * K.rad(d)]); }
    const pl2 = (pts, cls, st) => `<polyline points="${pts.map(p => X(p[0]).toFixed(1) + ',' + Y(p[1]).toFixed(1)).join(' ')}" class="${cls}" style="fill:none;${st}"/>`;
    let mk = '';
    LIN.forEach(L => {
      mk += g('m' + L.d, `<line x1="${X(L.d)}" y1="${Y(L.li)}" x2="${X(L.d)}" y2="${Y(L.nl)}" class="sv-l-bad" style="stroke-width:2"/>` +
        `<circle cx="${X(L.d)}" cy="${Y(L.nl)}" r="4.5" class="sv-fill-acc"/><circle cx="${X(L.d)}" cy="${Y(L.li)}" r="4.5" class="sv-fill-b"/>` +
        S.text(X(L.d) + (L.d === 45 ? -10 : 6), Y(L.li) + 20, `${L.e.toFixed(0)}%`, 'sv-n', L.d === 45 ? 'end' : 'start'));
    });
    return S.svg(Wd, Hh, S.plot(0, 0, Wd, Hh, { title: '倾角 → 水平加速度（m/s²）', x: [0, 45], y: [0, 10], xu: '°', xt: [0, 10, 20, 30, 40], yt: [0, 2, 4, 6, 8, 10],
      series: [{ pts: [[0, 0], [0, 0]], c: 'acc', label: '真实 g·tanθ' }, { pts: [[0, 0], [0, 0]], c: 'b', dash: 1, label: '线性化 g·θ' }] }) +
      pl2(nl, 'sv-l-acc', 'stroke-width:3') + pl2(li, 'sv-l-b', 'stroke-width:2.5;stroke-dasharray:7 5') + mk,
      '小角度时两条线几乎重合，倾角越大，线性化的模型越低估加速度');
  });

  /* computation budget (log scale); the third bar is this chapter's enumeration, measured in the browser */
  function timePlanner() {
    const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());
    planner(s0, H0, XT);                                             /* warm-up */
    const t0 = now(); for (let i = 0; i < 4; i++) planner(s0, H0, XT); return (now() - t0) / 4;
  }
  function figComp(myMs) {
    const x0 = 200, x1 = 540, X = v => x0 + (Math.log10(v) + 2) / 4 * (x1 - x0);   /* 0.01 ms … 100 ms */
    const rows = [['微分平坦控制', 0.020, 'Sun 2022，机载电脑', 'b', 'cD'], ['非线性 MPC', 2.7, 'Sun 2022，20 步 × 50 ms', 'acc', 'cN'], ['本章穷举 1331 串', myMs, '你的浏览器，刚刚实测', 'warn', 'cE']];
    let b = '';
    [0.01, 0.1, 1, 10, 100].forEach(v => { b += `<line x1="${X(v)}" y1="30" x2="${X(v)}" y2="196" class="sv-l-grid"/>` + S.text(X(v), 214, (v < 1 ? v : v.toFixed(0)) + ' ms', 'sv-s'); });
    rows.forEach((r, i) => {
      const y = 44 + i * 52;
      b += g(r[4], S.text(190, y + 14, r[0], 'sv-t', 'end') + S.text(190, y + 32, r[2], 'sv-s', 'end') +
        `<rect x="${x0}" y="${y}" width="${Math.max(2, X(r[1]) - x0).toFixed(1)}" height="26" rx="4" class="sv-fill-${r[3]}" opacity=".8"/>` +
        (X(r[1]) - x0 > 110 ? `<text x="${(X(r[1]) - 8).toFixed(1)}" y="${y + 18}" text-anchor="end" class="sv-n" style="fill:#fff">${r[1].toFixed(1)} ms</text>`
          : `<text x="${(Math.max(x0 + 2, X(r[1])) + 6).toFixed(1)}" y="${y + 18}" class="sv-n">${r[1] < 0.1 ? r[1].toFixed(3) : r[1].toFixed(1)} ms</text>`));
    });
    b += g('cB', `<line x1="${X(8)}" y1="24" x2="${X(8)}" y2="200" class="sv-l-bad" stroke-dasharray="6 4" style="stroke-width:2"/>` + S.text(X(8) - 4, 20, '125 Hz：每拍 8 ms', 'sv-s bad', 'end'));
    return S.svg(560, 226, b, '每次算一个控制指令要多久（对数坐标）');
  }

  /* Sun et al. 2022 (T-RO), NMPC vs differential-flatness-based control */
  const figSun = memo(() => {
    const bar = (x, v, vmax, h0, cls, lab) => { const hgt = v / vmax * h0; return `<rect x="${x}" y="${(210 - hgt).toFixed(1)}" width="34" height="${hgt.toFixed(1)}" rx="3" class="sv-fill-${cls}" opacity=".85"/>` + S.text(x + 17, 204 - hgt, lab, 'sv-n'); };
    let L = S.text(150, 22, '实机 16 条轨迹，平均位置误差（m）', 'sv-t') + `<line x1="20" y1="210" x2="290" y2="210" class="sv-l-soft"/>`;
    [['不带 INDI', 0.473, 0.982], ['带 INDI 内环', 0.102, 0.122]].forEach(([lab, a, c], i) => {
      const x = 40 + i * 130;
      L += bar(x - 6, a, 1, 160, 'acc', a.toFixed(3)) + bar(x + 46, c, 1, 160, 'b', c.toFixed(3)) + S.text(x + 37, 230, lab, 'sv-s');
    });
    let Rr = S.text(450, 22, '仿真，延迟 50 ms：崩溃率', 'sv-t') + `<line x1="360" y1="210" x2="540" y2="210" class="sv-l-soft"/>`;
    Rr += bar(400, 66.7, 100, 160, 'acc', '66.7%') + bar(470, 5.3, 100, 160, 'b', '5.3%') + S.text(417, 230, 'NMPC', 'sv-s') + S.text(487, 230, '平坦', 'sv-s');
    const leg = `<rect x="40" y="246" width="12" height="12" rx="2" class="sv-fill-acc"/>` + S.text(58, 256, '非线性 MPC', 'sv-s', 'start') + `<rect x="150" y="246" width="12" height="12" rx="2" class="sv-fill-b"/>` + S.text(168, 256, '微分平坦控制（第 12、13 章）', 'sv-s', 'start');
    return S.svg(560, 266, g('sL', L) + g('sR', Rr) + leg, 'Sun 等 2022：NMPC 与微分平坦控制的比较');
  });

  /* relation to the other chapters */
  const figRel = S.svg(560, 300,
    g('r-c4', S.box(10, 16, 170, 62, '第 4 章 动力学模型', '预测用的方程', 'b')) +
    g('r-c13', S.box(380, 16, 170, 62, '第 13 章 参考轨迹', '视界里每一点的目标', 'b')) +
    g('r-c14', S.box(10, 222, 170, 62, '第 14–15 章 扰动估计', 'd̂ 加进模型', 'b')) +
    g('r-c8', S.box(380, 222, 170, 62, '第 7–8 章 反馈与内环', '每拍重测 · CTBR 给内环', 'b')) +
    g('r-c10', S.box(195, 4, 170, 56, '第 10 章 LQR', '同一本误差 + 力气的账', 'b')) +
    g('r-a10b', `<line x1="280" y1="60" x2="280" y2="114" class="sv-l-b" marker-end="url(#AH-b)" style="stroke-width:2"/>`) +
    g('r-mpc', S.box(195, 118, 170, 64, 'MPC', '预测 → 打分 → 只走第一步', 'hl')) +
    g('r-a4', `<line x1="150" y1="78" x2="222" y2="116" class="sv-l-b" marker-end="url(#AH-b)" style="stroke-width:2"/>`) +
    g('r-a10', `<line x1="410" y1="78" x2="338" y2="116" class="sv-l-warn" marker-end="url(#AH-warn)" style="stroke-width:2"/>`) +
    g('r-a11', `<line x1="150" y1="222" x2="222" y2="184" class="sv-l-b" marker-end="url(#AH-b)" style="stroke-width:2"/>`) +
    g('r-a8', `<line x1="338" y1="184" x2="410" y2="220" class="sv-l-acc" marker-end="url(#AH-acc)" style="stroke-width:2.5"/>` +
      `<polyline points="470,222 470,150 368,150" class="sv-l-soft" stroke-dasharray="5 4" style="fill:none" marker-end="url(#AH-soft)"/>` + S.text(476, 140, '新的测量', 'sv-s', 'start')),
    'MPC 用第 4 章的模型、第 10 章的代价、第 13 章的参考、第 14 章的扰动估计；每拍重新测量就是反馈');

  /* where MPC runs (companion computer -> PX4 rate loop) */
  const figArch = S.svg(560, 156,
    `<rect x="6" y="20" width="250" height="118" rx="10" class="sv-box b"/>` + S.text(131, 40, '机载电脑', 'sv-s b') +
    S.box(20, 52, 222, 72, 'MPC', '预测 + 优化，几十到 125 Hz', 'hl') +
    `<rect x="330" y="20" width="224" height="118" rx="10" class="sv-box px"/>` + S.text(442, 40, '飞控板上的 PX4', 'sv-s warn') +
    S.box(344, 52, 196, 72, '角速度环 → 电机', '几百 Hz（第 6、8 章）') +
    `<line x1="242" y1="88" x2="342" y2="88" class="sv-l-acc" style="stroke-width:2.5" marker-end="url(#AH-acc)"/>` + S.text(292, 80, 'CTBR', 'sv-s acc') +
    `<polyline points="442,138 442,148 131,148 131,140" class="sv-l-soft" stroke-dasharray="4 3" style="fill:none" marker-end="url(#AH-soft)"/>` + S.text(292, 144, '状态估计', 'sv-s'),
    'MPC 在机载电脑上算 CTBR，PX4 只跑最里面的角速度环');

  /* our benchmark (drawer, full build only) */
  const BM = [['se3', 31.7, 98.9], ['indi', 37.3, 96.6], ['l1', 37.1, 84.7], ['nfc', 34.0, 91.3], ['mpc', 22.8, 104.1]];
  const figBench = () => {
    let b = S.text(10, 18, '整定后测试误差（mm，越低越好）：左 core（分布内） · 右 stress（分布外）', 'sv-s', 'start');
    BM.forEach((m, i) => {
      const y = 34 + i * 30, isM = m[0] === 'mpc';
      b += S.text(70, y + 15, m[0], isM ? 'sv-t' : 'sv-s', 'end') +
        `<rect x="80" y="${y}" width="${(m[1] * 4).toFixed(1)}" height="20" rx="3" class="sv-fill-${isM ? 'acc' : 'b'}" opacity=".8"/>` + S.text(86 + m[1] * 4, y + 15, m[1].toFixed(1), 'sv-s', 'start') +
        `<rect x="330" y="${y}" width="${(m[2] * 1.6).toFixed(1)}" height="20" rx="3" class="sv-fill-${isM ? 'bad' : 'b'}" opacity=".7"/>` + S.text(336 + m[2] * 1.6, y + 15, m[2].toFixed(1), 'sv-s', 'start');
    });
    return S.svg(560, 190, b, '整定后 MPC：分布内误差最低，分布外最差');
  };

  /* ---------------- formulas ---------------- */
  const TX_J = 'J = \\sum_{k=0}^{N-1} \\Big[\\, \\cwarn{(x_k - x_{\\text{ref},k})^2} + \\cb{R\\,u_k^2} \\Big] + \\cacc{V_f(x_N)}';
  const TX_LIN = '\\cacc{a = g\\tan\\theta} \\qquad\\longrightarrow\\qquad \\cb{a \\approx g\\,\\theta}';
  const TX_OCP = '\\min_{u_0,\\dots,u_{N-1}} J \\quad \\text{s.t.} \\;\\; x_{k+1} = f(x_k, u_k),\\;\\; u_{\\min} \\le u_k \\le u_{\\max},\\;\\; x_k \\in \\mathcal{X}';

  /* ---------------- demos ---------------- */
  /* three effort weights R: the best plan from rest, its cost split into error + effort + terminal */
  function rDemo(box, api) {
    const d = K.demo(box, '动手', '代价里的“汇率” R', '');
    const view = K.box(d, 'lview'), seen = new Set();
    function draw(v) {
      const i = +v, c = COST[i]();
      view.innerHTML = K.fig(c.svg, `R = ${RS[i]}：误差 <b>${f2(c.r.Je)}</b> + 力气 <b>${f2(c.r.Ju)}</b> + 终点 <b>${f2(c.r.Jt)}</b> = 代价 <b>${f2(c.r.J)}</b>。最好一串：${seq(c.p.bp)}。`);
      const sv = view.querySelector('svg'); if (sv) sv.style.cssText += ';max-width:340px;margin:0 auto;display:block'; if (K.glow) K.glow(sv);
      seen.add(i);
      if (seen.size === 3) api.done(`看到了：R 越大，用力越“贵”，最好一串的动作越小（${seq(COST[0]().p.bp)} → ${seq(COST[2]().p.bp)}），1.5 s 后离目标也越远。`);
    }
    K.seg(K.box(d, 'controls'), { label: '力气的权重 R', options: [['0', '0.002（默认）'], ['1', '0.02'], ['2', '0.2（很省力）']], value: '0', on: draw });
    K.box(d, 'legend', '上：横轴时间（s），纵轴位置（m）；青线 = 这个 R 下代价最低那串预测出的未来，橙色面积 = 离目标 2.8 m 有多远（误差那本账），青点 = 1.5 s 时的终点。下：三段的倾角指令，横条越长、动作越大（力气那本账）。');
    K.box(d, 'assume', '<b>简化：</b>只看第一次规划（从 0 m 静止出发，预测 1.5 s），用的是本章穷举 1331 串的规划器；代价 = Σ（误差² + R × 动作²）× 步长 + 终点代价。');
    draw('0');
  }

  /* horizon demo: the lane + the live fan of candidate futures, replanned every 0.1 s (ported from src/c16.js) */
  function hDemo(box, api) {
    const d = K.demo(box, '动手', '靠墙停车：预测看多远', '');
    const cA = K.canvas(d, 0.13, 120), cB = K.canvas(d, 0.3, 220);
    if (K.glow) K.glow(cB);
    const tl = K.telemetry(d, [
      { key: 'H', label: '预测时域', unit: 's', fmt: v => v.toFixed(2) },
      { key: 'bad', label: '撞墙候选', unit: '/ 1331', fmt: v => v.toFixed(0), warn: v => v > 1300 ? 'bad' : v > 600 ? 'warn' : '' },
      { key: 'ms', label: '本次规划耗时', unit: 'ms', fmt: v => v.toFixed(2), bar: [0, 8], warn: v => v > 8 ? 'bad' : v > 4 ? 'warn' : 'ok' },
      { key: 'gap', label: '离墙', unit: 'cm', fmt: v => v.toFixed(0), warn: v => v < 1 ? 'bad' : v < 10 ? 'warn' : '' },
      { key: 'st', label: '状态', unit: '' },
    ]);
    const ctl = K.box(d, 'controls');
    const sH = K.slider(ctl, { id: 'c16-h', label: '预测时域 H', min: 0.1, max: 3, step: 0.05, value: 1.5, fmt: v => v.toFixed(2) + ' s', on: () => restart() });
    const sT = K.slider(ctl, { id: 'c16-t', label: '目标位置（墙在 3 m）', min: 1.5, max: 2.95, step: 0.05, value: 2.8, fmt: v => v.toFixed(2) + ' m', on: () => restart() });
    const sgTerm = K.seg(ctl, { label: '终点代价', options: [['1', '有'], ['0', '无']], value: '1', on: () => restart() });
    const sgWrong = K.seg(ctl, { label: '模型', options: [['0', '准'], ['1', '错了（实际重 40%）']], value: '0', on: () => restart() });
    K.btn(K.box(ctl, 'btnrow'), '重新出发', () => restart(), 'primary');
    K.box(d, 'legend', '上：从侧面看，飞机往右飞；红色 = 墙（3 m），橙色虚线 = 目标；淡青色虚影 = 最好那串预测的未来。下：横轴时间（s），纵轴位置（m）；粗青线 = 已经飞过的，细蓝线 = 这一拍预测的候选未来，细红线 = 会撞墙的候选，青色虚线 = 选中的那串。<b>撞墙候选</b> = 1331 串里预测会撞墙的有几串。');
    K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只有前后一个方向，高度不变；倾角到加速度用 a = g·tanθ 加 0.12 s 一阶延迟近似（姿态环 + 电机合在一起）；MPC 用“枚举 11³ 种三段常值动作”代替真正的数值优化，每 0.1 s 重算一次，视界无论多长都只分 30 步；“模型错了”只模拟质量偏差。规划耗时是你的浏览器跑这 1331 串的实测时间，只用来感受量级。');
    let Q, t, plan, lastMs = 0, crashT = null, mpcT = 0, ua = 0;
    const hb = K.buf(8), fanSel = (i, j, k) => j % 5 === 0 && k % 5 === 0;
    function restart() { Q = { x: 0, v: 0, a: 0, hit: false }; t = -0.4; hb.clear(); mpcT = 0; ua = 0; plan = null; crashT = null; }
    restart();
    const nowMs = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());
    function replan() {
      const o = { term: sgTerm.v === '1' }, t0 = nowMs();
      const p = planner(Q, sH.v, sT.v, o);
      lastMs = nowMs() - t0;
      const fan = planner(Q, sH.v, sT.v, o, fanSel).paths;                 /* drawing only (not timed) */
      plan = { t: Math.max(t, 0), H: sH.v, p, fan, best: p.bp ? roll(Q, p.bp, sH.v, sT.v, true, o).pts : null };
      return p.bu;
    }
    api.loop(dt => {
      if (!(dt > 0)) return;
      K.sub(Math.min(dt, 0.05), 0.005, h => {
        t += h;
        if (t < 0) return;
        mpcT -= h; if (mpcT <= 0) { ua = replan(); mpcT = 0.1; }
        const gain = sgWrong.v === '1' ? 1 / 1.4 : 1;
        Q.a += (ua * gain - Q.a) * h / TAU; Q.v += Q.a * h; Q.x += Q.v * h;
        if (Q.x > WALL) { Q.x = WALL; Q.v = 0; Q.a = 0; if (!Q.hit) { Q.hit = true; crashT = t; } }
        if (t > 6.5) restart();
      });
      if (t >= 0) hb.push(t, Q.x);
      const c = K.col();
      /* lane: side view with the ghosts of the chosen plan */
      const a = cA.fit(), ctx = a.ctx, X0 = 40, X1 = a.w - 50, X = x => X0 + (x + 0.2) / (WALL + 0.3) * (X1 - X0), y = a.h * 0.58;
      ctx.fillStyle = c.bad; ctx.globalAlpha = 0.85; ctx.fillRect(X(WALL), 8, 6, a.h - 16); ctx.globalAlpha = 1;
      for (let yy = 12; yy < a.h - 10; yy += 10) { ctx.strokeStyle = c.line; ctx.beginPath(); ctx.moveTo(X(WALL) + 6, yy); ctx.lineTo(X(WALL) + 16, yy + 8); ctx.stroke(); }
      K.text(ctx, '墙', X(WALL) + 12, 20, c.bad, '600 12px "Noto Sans SC", sans-serif');
      ctx.strokeStyle = c.grid; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(X(-0.2), y + 26); ctx.lineTo(X(WALL), y + 26); ctx.stroke();
      ctx.strokeStyle = c.warn; ctx.lineWidth = 2; ctx.setLineDash([5, 4]); ctx.beginPath(); ctx.moveTo(X(sT.v), y - 34); ctx.lineTo(X(sT.v), y + 30); ctx.stroke(); ctx.setLineDash([]);
      K.text(ctx, '目标', X(sT.v), y + 44, c.warn, '12px "Noto Sans SC", sans-serif', 'center');
      if (plan && plan.best) {
        const n = plan.best.length - 1;
        [0.25, 0.5, 0.75, 1].forEach(fq => { const p = plan.best[Math.round(n * fq)]; K.drawQuad(ctx, X(p[1]), y, 0, 90, { alpha: 0.18 + 0.1 * (1 - fq), color: c.acc }); });
        K.text(ctx, `虚影：最好那串预测的未来（${plan.H.toFixed(2)} s 内）`, 10, 16, c.soft);
      }
      K.drawQuad(ctx, X(Q.x), y, Math.atan(Q.a / K.g), 90, { color: Q.hit ? c.bad : c.ink });
      if (Q.hit) K.text(ctx, '撞墙！', X(WALL) - 10, y - 30, c.bad, '700 14px "Noto Sans SC", sans-serif', 'right');
      /* position plot with the live fan of candidate futures */
      const b = cB.fit(), bx = b.ctx;
      const P = K.plot(bx, 0, 0, b.w, b.h, { title: '位置（m）：粗线 = 已经飞过；细线 = 这一拍预测的候选未来', x: [0, 7], y: [0, 3.3], xfmt: x => x.toFixed(0) + 's',
        hl: [{ v: WALL, color: c.bad, label: '墙' }, { v: sT.v, color: c.warn }], series: [{ buf: hb, i: 1, color: c.acc, w: 2.5 }] });
      if (plan) {
        bx.save(); bx.beginPath(); bx.rect(P.pl, P.pt - 2, P.pr - P.pl, P.pb - P.pt + 4); bx.clip();
        const line = (pts, col, alpha, w, dash) => { bx.globalAlpha = alpha; bx.strokeStyle = col; bx.lineWidth = w; bx.setLineDash(dash || []); bx.beginPath(); pts.forEach((p, k) => { const px = P.X(plan.t + p[0]), py = P.Y(p[1]); k ? bx.lineTo(px, py) : bx.moveTo(px, py); }); bx.stroke(); };
        plan.fan.forEach(f => line(f.pts, f.ok ? c.b : c.bad, f.ok ? 0.22 : 0.3, 1));
        if (plan.best) line(plan.best, c.acc, 1, 2.5, [6, 4]);
        bx.globalAlpha = 1; bx.setLineDash([]);
        bx.strokeStyle = c.soft; bx.lineWidth = 1; bx.beginPath(); bx.moveTo(P.X(plan.t), P.pt); bx.lineTo(P.X(plan.t), P.pb); bx.stroke();
        bx.restore();
      }
      const gap = (WALL - Q.x) * 100, st = Q.hit ? `撞墙（${crashT.toFixed(2)} s）` : t < 0 ? '准备' : Math.abs(Q.x - sT.v) < 0.05 && Math.abs(Q.v) < 0.05 ? '到达' : '飞行中';
      tl.set({ H: sH.v, bad: plan ? plan.p.crash : 0, ms: lastMs, gap, st });
      if (Q.hit && sgTerm.v === '0' && sgWrong.v === '0') api.done(`看到了：视界 ${sH.v.toFixed(2)} s、又没有终点代价，等它看见墙，已经刹不住了。把终点代价选回“有”，它就能停住。`);
    });
  }

  /* scene fields written as getters (they show numbers from the lazy runs) become memoised, writable data on first read */
  const settle = scenes => scenes.map(sc => { Object.entries(Object.getOwnPropertyDescriptors(sc)).forEach(([k, d]) => {
    if (!d.get) return;
    const put = v => Object.defineProperty(sc, k, { value: v, writable: true, configurable: true, enumerable: true });
    Object.defineProperty(sc, k, { get() { const v = d.get.call(sc); put(v); return v; }, set: put, configurable: true, enumerable: true });
  }); return sc; });

  /* ---------------- the film ---------------- */
  const lane = { cam: 'lane', x: -XOFF, h: 0, posts: 1, rot: 0.3, spin: 1, flow: 0.2 };
  K.film({
    id: 'c16', num: 16, part: 2, title: '模型预测控制 MPC', sub: '先预测未来一小段，再挑最好的一串动作，只执行第一步', minutes: 25,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c17', num: 17, title: '带机械臂飞行' },
    state: { posts: 0, run: 0, rk: '', hitOn: 0 },
    cams: {
      hero: { caz: PI + 0.7, cel: 0.26, cdist: 2.2, cty: -0.02 },
      lane: { caz: PI / 2, cel: 0.09, cdist: 7.4, cty: -0.3, cfol: 0 },
      wide: { caz: PI + 1.0, cel: 0.2, cdist: 3.1, cty: -0.3 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        post('wallM', WALL, 1.7, 'bad', '墙 3 m', '红色标杆：墙（3 m 处）'),
        post('tgtM', XT, 1.7, 'warn', '目标 2.8 m', '橙色标杆：目标（2.8 m 处）'),
        post('zeroM', 0, 1.7, 'soft', '起点 0 m', '灰色标杆：起点（0 m）'),
      ],
      labels: [{ id: 'hit', at: [0, 0, 0.42], text: '撞墙！', op: 'hitOn', color: 'bad' }],
    },
    scenes: settle([
      /* ---------- 开场 ---------- */
      { sec: '开场', id: 'cover', kick: '第 16 章', say: '先算好几秒后的未来，再决定现在这一下。', toc: '先预演未来，再决定现在', model: K.ours('', 'x500'),
        sub: '这一章回答三个问题：① MPC（模型预测控制）每一拍在做什么？为什么算出一整串动作，却只执行第一步？② 倾角上限、墙这样的“规矩”，MPC 怎么遵守？PID 为什么做不到？③ 预测看多远合适？一拍只有 8 ms，算得过来吗？',
        note: '点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 4 章（动力学模型）、第 7 章（反馈与 PID）、第 10 章（LQR：误差 + 力气的账）、第 13 章（参考轨迹）、第 14 章（扰动估计）。',
        st: { cam: 'hero', caz: PI + 0.45, rot: 0.3 },
        beats: [{ at: 0.2, set: { caz: PI + 1.3 }, dur: 9, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。${K.ours('', '')}所有力的箭头用同一个比例尺（每牛顿 2.8 cm）。这一章舞台上飞机的前后移动来自本章那个简化模型的闭环仿真（只看前后方向），不是完整的飞行仿真。</p>` }] },
      { id: 'drive', kick: '先打个比方', say: '开车看到弯，你会先在脑子里预演几种开法。', small: 1, toc: '开车时的预演',
        sub: '挑一个最舒服、又不出界的，先打一点方向；过一秒路况变了，再预演一次。<b>模型预测控制</b>（Model Predictive Control，简称 <b>MPC</b>）就是把这件事交给计算机：用<b>模型</b>（第 4 章的运动方程）预演，用<b>代价</b>（一个分数）给每种开法打分，用<b>约束</b>（不许违反的规矩）排除犯规的开法。',
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.2, set: { caz: PI + 0.2 }, dur: 8, e: 'io', amb: 1 }] },
      { id: 'c10', kick: '和第 10 章的关系', say: '第 10 章说过：MPC = LQR + 约束 + 有限视界。', small: 1, toc: 'MPC = LQR + 约束 + 有限视界',
        sub: '<a href="#c10-mpc">第 10 章讲过</a>：<b>LQR</b>（线性二次调节器）用“误差 + 力气”的账，一次算出一组固定的增益；但它不知道推力、倾角有上限，而且一直算到无穷远。下面三格依次亮起，这一章把它们一样一样展开。',
        chips: [{ t: '同一本账', s: '误差 + 力气（第 10 章）' }, { t: '约束', s: '不许违反的规矩：倾角上限、不能撞墙' }, { t: '有限视界', s: '只往前看一段时间，每拍重算' }], chipCols: 3,
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.4, chip: 1 }, { at: 2.2, chip: 2 }] },
      { id: 'rw1', type: 'rewrite', kick: '一个直觉', rw: { from: 'MPC 只是更复杂的 PID？', to: 'PID 只看现在；MPC 先预演未来，还守住上限。' }, toc: 'MPC 不是更复杂的 PID',
        sub: '第 7 章的 PID 按“现在”的误差出力，不会往前看；算出的动作太大，只能事后截到上限。MPC 在动手之前，先把未来一段时间预演一遍，犯规的动作根本不考虑。',
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.6, strike: 1 }, { at: 1.4, type: 1 }] },

      /* ---------- 例子 ---------- */
      { sec: '本章的例子：靠墙停车', id: 'setup', kick: '全章的例子', say: '飞机要停在 2.8 m 处，3 m 处有一堵墙。', small: 1, toc: '例子：停在墙前 20 cm',
        sub: '飞机从 0 m 静止出发，只能前后倾斜来加速、刹车（第 3 章讲过：想平移，先倾斜），高度不变。目标离墙只有 20 cm：冲过头就会撞。镜头在飞机右侧，飞机往右飞。',
        st: Object.assign({}, lane),
        beats: [{ at: 0.6, focus: { t: 'arrow:tgtM', label: '目标' } }, { at: 2.0, focus: { t: 'arrow:wallM', label: '墙' } }, { at: 3.4, focus: null }] },
      { id: 'tilt', type: 'count', kick: '能用多大力', say: '倾 30°，最多 5.66 m/s² 的加速度。', toc: '倾 30°：最多 5.66 m/s²',
        sub: '第 3 章讲过：保持高度时，水平加速度 = g·tanθ（g = 9.81 m/s²，θ = 倾角；tanθ = 推力“水平那截 ÷ 竖直那截”）。本章把倾角限在 30° 以内，所以加速、刹车最多都是 5.66 m/s²。从“接到倾角指令”到“真的有这个加速度”，还要约 0.12 s（姿态环和电机要时间）。',
        read: [ro('倾角上限', 30, 0, '°', 'ink'), ro('最大加速度', AM, 2, 'm/s²', 'acc', '9.81 × tan30° ='), ro('延迟', TAU, 2, 's', 'ink')],
        st: Object.assign({}, lane),
        beats: [{ at: 0.4, show: '.r0' }, { at: 0.6, set: { pitch: -30 }, dur: 1.2, e: 'io' }, { at: 1.4, show: '.r1' }, { at: 2.4, show: '.r2' }, { at: 3.2, set: { pitch: 0 }, dur: 1.0, e: 'io' }] },
      { id: 'menu', kick: '候选动作', say: '倾角分 11 档，1.5 秒分 3 段：一共 1331 串动作。', small: 1, toc: '11 档 × 3 段 = 1331 串',
        fig: figSetup, figCap: '上：起点、目标和墙（横向是位置）。下：动作菜单，11 档倾角，从 −30°（后仰，刹车）到 30°（前倾，加速）。',
        sub: '<b>预测时域</b>（也叫<b>视界</b>）：往前预测多长时间，这里 1.5 s。每段 0.5 s 选一档倾角，三段连起来就是一串动作：11 × 11 × 11 = 1331 串。每一串都用模型往前推演，看飞机会到哪。',
        note: '为了看得清楚，这里把候选动作一个个列出来（叫<b>穷举</b>）；真实的 MPC 不穷举，用数值优化直接找最好的一串（@{comp}）。',
        beats: [{ at: 0.6, show: '.flm-note' }] },

      /* ---------- 一拍里 ---------- */
      { sec: '一拍里发生了什么', id: 'fan', kick: '一拍里', say: '预测一把未来，挑最好的一串，只走第一步。', small: 1, toc: '一拍：测 → 预测 → 出局 → 挑最好 → 只走第一段',
        fig: figFan, figCap: '横轴：从现在起的时间（s）；纵轴：位置（m）。蓝线 = 可行的候选未来（只画了一部分），红线和 ✕ = 撞墙出局，粗青线 = 代价最低的一串，最粗的一小段 = 真正执行的 0.1 s。',
        cap: '<b>点一下</b>，一步一步看。',
        get beats() { return [
          { click: true, on: ['.f-now'], focus: { t: '.f-now', label: '现在' }, cap: '<b>① 测</b>：现在在 0 m、静止（第 5 章的状态估计给出）。' },
          { click: true, on: ['.f-fan', '.f-now'], focus: null, cap: '<b>② 预测</b>：用模型把每串候选往前推 1.5 s。每条蓝线就是一串动作预测出的未来。' },
          { click: true, on: ['.f-bad'], focus: { t: '.f-bad', label: '出局' }, cap: `<b>③ 出局</b>：预测会撞墙的直接淘汰（1331 串里 ${P0().crash} 串）。“不许撞墙”这种规矩就是<b>约束</b>。` },
          { click: true, on: ['.f-best', '.f-now'], focus: { t: '.f-best', label: '最好的一串' }, cap: `<b>④ 挑最好</b>：剩下的按“误差 + 力气”打分（@{J}细讲），${seq(P0().bp)} 代价最低。` },
          { click: true, on: ['.f-exec', '.f-exl', '.f-next'], focus: { t: '.f-exec', label: '只走 0.1 s' }, cap: '<b>⑤ 只走第一段</b>：执行最前面 0.1 s，其余扔掉；0.1 s 后用新的测量从头再算（虚线）。' }]; } },
      { id: 'whyfirst', type: 'pause', kick: '停一下，想一想', say: '算了 1.5 s 的计划，为什么只执行 0.1 s？', small: 1, toc: '为什么只执行 0.1 s？',
        sub: '提示：模型和真实的飞机，总是一模一样吗？',
        think: { a: '因为模型总有误差，路上也会有新情况。', why: '风、碰撞、模型算不准……每 0.1 s 用最新的测量从头再算一次，计划跑偏了马上就能改。这就是第 7 章的反馈。' },
        st: { cam: 'hero', rot: 0.3 } },
      { id: 'recede', kick: '滚动时域', say: '每拍只走第一段，再从头算：这叫滚动时域。', small: 1, toc: '滚动时域：每 0.1 s 重算',
        sub: '像开车时视线一直往前挪：永远看前面 1.5 s，但每 0.1 s 只走一小步。看飞机：它先全力前倾加速，快到目标时提前后仰刹车，停在目标附近，没撞墙。因为每拍都重新测量，MPC 也是一种反馈控制。',
        get read() { return [ro('时间', 4, 1, 's', 'ink', '', s => s.run), ro('位置', at('mpc', 4)[1], 2, 'm', 'acc', '', s => s.x + XOFF)]; },
        note: '飞机的动作来自本章模型的闭环仿真（每 0.1 s 重新规划一次），只看前后方向。',
        st: Object.assign({ rk: 'mpc', run: 0 }, lane), link: runLink,
        beats: [{ at: 0.3, show: '.r0, .r1' }, { at: 0.4, set: { run: 4 }, dur: 4, e: 'lin' }, { at: 4.6, show: '.flm-note' }] },

      /* ---------- 代价 ---------- */
      { sec: '代价：误差加力气', id: 'J', type: 'formula', kick: '打分的式子', say: '代价 = 每一步（离目标多远² + R × 力气²）加起来，再加终点分。', small: 1, toc: '式子：代价 J',
        tex: TX_J,
        sym: [['J', '代价（一个分数），越小越好'], ['\\sum_{k=0}^{N-1}', '把第 0 步到第 N−1 步的值全部加起来（N：视界分成的步数）'], ['x_k', '预测的第 k 步位置（m）'], ['x_{\\text{ref},k}', '那一刻的目标位置（这里一直是 2.8 m）'],
          ['u_k', '第 k 步的动作（倾角对应的加速度，m/s²）'], ['R', '力气的权重：误差和力气之间的“汇率”'], ['V_f(x_N)', '终点代价：替视界以外的未来打分']],
        sub: 'Σ 读“西格玛”，意思是“全部加起来”。平方让偏左、偏右都算正的代价，而且偏得越多罚得越重（偏 2 倍，罚 4 倍）。R 越大，用力越“贵”。',
        fig: () => COST[0]().svg, figCap: '代价最低那串（R = 0.002）的预测：橙色面积 = 误差那本账，下面的蓝色横条 = 三段动作（力气那本账），青点 = 终点（终点代价看它离目标多远、还剩多快）。',
        beats: [{ at: 1.0, on: ['.c-err'], focus: { t: '.c-err', label: '误差' } }, { at: 2.6, on: ['.c-eff'], focus: { t: '.c-eff', label: '力气' } }, { at: 4.2, on: ['.c-term'], focus: { t: '.c-term', label: '终点' } }, { at: 5.6, on: null, focus: null }],
        get more() { return [{ t: '实验里的具体数；数学写法', html: `<p>实验里每一小步的代价是（位置误差² + R × 动作²）× 步长，终点代价 = 0.6 × 终点误差² + 0.15 × 终点速度²。这里只罚位置（相当于第 10 章的 q₁ = 1、q₂ = 0），速度只在终点代价里罚。跟踪轨迹时，x<sub>ref,k</sub> 就是第 13 章的参考轨迹。</p>
<p>每一拍 MPC 解的是这样一个<b>优化问题</b>（在所有可能里找最好的）：</p>${K.tex(TX_OCP, { display: true })}
<p>读法：在所有动作序列 u<sub>0</sub> … u<sub>N−1</sub> 里，找代价 J 最小的那一串（min 读“最小化”，s.t. 读“满足”）；它必须满足模型方程（第 4 章的 f，从 x<sub>k</sub> 推出 x<sub>k+1</sub>）、动作上下限（推力、倾角）和状态约束（集合 𝒳，比如“不能越过墙”）。解出来只用 u<sub>0</sub>，下一拍用新的测量再解一次。</p>` }]; } },
      { id: 'lqr', kick: '和 LQR 比', say: '这本账，和第 10 章 LQR 的是同一本。', small: 1, toc: '和 LQR 是同一本账',
        sub: 'LQR 一直加到无穷远、没有上限，所以能离线一次算出一组固定的增益。MPC 只加有限的 N 步，用终点代价补上后面，再把约束写进去，所以每拍都要重新算。反过来：没有约束、视界无穷长时，MPC 算出来的就是 LQR 那组固定增益。',
        chips: [{ t: 'LQR（第 10 章）', s: '看到无穷远 · 没有约束 · 离线算一次' }, { t: 'MPC（这一章）', s: '只看 N 步 + 终点代价 · 带约束 · 每拍重算' }], chipCols: 2,
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.6, chip: 1 }] },
      { id: 'rdemo', type: 'demo', place: 'plate', kick: '动手', say: '换三种 R，看最好那串怎么变。', toc: '动手：力气的权重 R',
        get task() { const c = COST.map(f => f()); return `<ol><li>默认 R = 0.002：最好那串是 ${seq(c[0].p.bp)}，全力加速、全力刹车，代价 ${f2(c[0].r.J)}。</li><li>点 0.02：最后一段只后仰 ${dg(-c[1].p.bp[2])}，力气那本账从 ${f2(c[0].r.Ju)} 涨到 ${f2(c[1].r.Ju)}。</li><li>点 0.2（很省力）：三段只有 ${seq(c[2].p.bp)}，1.5 s 时还没到目标（终点 ${f2(c[2].r.x)} m），误差那本账变大。</li></ol>`; },
        mount: rDemo },
      { id: 'rres', type: 'count', kick: '整个闭环', say: 'R 越大：越省力，也越慢。', toc: 'R 越大：越省力、越慢',
        get sub() { return `把“每拍只走第一步”的整个闭环飞 6 秒，到达目标 95% 所用的时间如下。用掉的力气（∫u²dt：动作的平方随时间累加，第 10 章的力气账）从 ${f2(RR[0]().E, 1)} 降到 ${f2(RR[2]().E, 1)}。`; },
        get read() { return RS.map((R, i) => ro(`R = ${R}`, RR[i]().t95, 2, 's', i === 0 ? 'acc' : 'b', '到 95% 用时')); },
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }] },

      /* ---------- 走一遍 ---------- */
      { sec: '用数字走一遍', id: 'cands', kick: '第一次规划', say: '挑 6 串看看：两串撞墙，C 代价最低。', small: 1, toc: '6 串候选：谁出局、谁最好',
        fig: figCands, figCap: '横轴：时间（s）；纵轴：位置（m）。下面的表：每串的三段倾角和它的代价（越小越好）。红色 = 撞墙出局，青色 = 代价最低。',
        cap: '<b>点一下</b>，一组一组看。',
        get beats() { const C = CANDS(); return [
          { click: true, on: ['.cA', '.cB'], focus: { t: '.cA, .cB', label: '撞墙' }, cap: `A 一直前倾冲、B 冲完不刹：预测都会越过墙 → 出局。1331 串里一共 ${P0().crash} 串这样出局。` },
          { click: true, on: ['.cE', '.cF'], focus: { t: '.cE, .cF', label: '太保守' }, cap: `E 动作太小、F 一动不动：都到不了目标，误差那本账很大（代价 ${f2(C[4].r.J)}、${f2(C[5].r.J)}）。` },
          { click: true, on: ['.cD'], focus: { t: '.cD', label: 'D' }, cap: `D（${seq(C[3].u)}）刹得太早太狠，到不了目标，代价 ${f2(C[3].r.J)}。` },
          { click: true, on: ['.cC'], focus: { t: '.cC', label: '最好' }, cap: `C = ${seq(P0().bp)}：先全力前倾，再放平，最后全力后仰刹车。代价 ${f2(P0().best)}，所有 1331 串里最低。` }]; } },
      { id: 'exec', type: 'count', kick: '只走一小段', say: '只执行第一段的头 0.1 秒。', toc: '只执行 0.1 s',
        fig: figExec, figCap: '粗青线 = 真正执行的 0.1 s；虚线 = 计划里没执行的部分，扔掉不用。',
        sub: '执行完，飞机的新状态如下。加速度还没到 5.66 m/s²：0.12 s 的延迟让它慢慢涨上去。',
        get read() { const s = pl1().s; return [ro('位置', s.x, 3, 'm', 'acc'), ro('速度', s.v, 2, 'm/s', 'acc'), ro('加速度', s.a, 2, 'm/s²', 'acc')]; },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.6, show: '.r2' }] },
      { id: 'replan', kick: '重新规划', say: '0.1 s 后，用新状态从头再算 1331 串。', small: 1, toc: '0.1 s 后：从头再算',
        fig: () => figReplan(pl1(), FL().plans[0], 't = 0.1 s 重新规划（位置 m）', [[10, 10, 10], [10, 5, 5]]), figCap: '横轴时间（s），纵轴位置（m）。灰色虚线：上一次的计划；红线 + ✕：撞墙的候选（举两个例子）；粗青线：新的最好一串。',
        get sub() { const P = pl1(); return `这次 <b>${P.p.crash}</b> 串会撞墙。新的最好一串是 ${seq(P.p.bp)}（代价 ${f2(P.p.best)}）：后半段和上次不一样。每次只信第一段。`; } },
      { id: 'replan10', kick: '快到的时候', get say() { return `1.0 s 时：${pl10().p.crash} 串都会撞墙，它提前刹车。`; }, small: 1, toc: '1.0 s：提前刹车',
        fig: () => figReplan(pl10(), null, `t = ${f2(pl10().t, 1)} s 重新规划（位置 m）`, [[10, 10, 10], [5, 5, 5]]), figCap: '红线 + ✕：“不刹车”的候选，会撞墙；粗青线：新的最好一串。',
        get sub() { const P = pl10(); return `这时已到 ${f2(P.s.x)} m、速度 ${f2(P.s.v)} m/s。剩下的候选里最好的一串，第一段就后仰 ${dg(-P.p.bp[0])}：离墙还有 ${f2(WALL - P.s.x, 1)} m，就开始刹车了。`; } },
      { id: 'whole', kick: '整个过程', get say() { return `一共重算 ${FL().plans.length} 次：最远 ${f2(FL().xmax)} m，没撞墙。`; }, toc: '整个过程：没撞墙',
        fig: figWhole, figCap: '整个 6 秒（横轴 s，纵轴位置 m）；青点 = 每次重新规划时的位置（每隔一次画一个，画到 4 s）。',
        get sub() { return `6 秒里每 0.1 s 规划一次。最远到 ${f2(FL().xmax)} m（离墙 ${f2((WALL - FL().xmax) * 100, 0)} cm），到达目标 95% 用了 ${f2(FL().t95)} s，6 秒时在 ${f2(FL().x)} m。`; } },

      /* ---------- 约束 ---------- */
      { sec: '约束写进问题里', id: 'cons', kick: '两种约束', say: '约束有两种：管动作的，和管状态的。', small: 1, toc: '输入约束和状态约束',
        sub: '<b>输入约束</b>管“能做什么动作”：倾角 ≤ 30°、推力 0–52.4 N，菜单里根本没有犯规的动作。<b>状态约束</b>管“会到哪”：不能越过墙，预测会撞墙的候选直接出局。三格依次亮起。',
        chips: [{ t: '输入约束', s: '倾角 ≤ 30°、推力 0–52.4 N：菜单里没有犯规的动作' }, { t: '状态约束', s: '不能越过墙：会撞墙的未来直接出局' }, { t: 'PID 呢？', s: '只看现在的误差；算出来太大，才截到上限。它不知道墙在哪。' }], chipCols: 3,
        st: Object.assign({}, lane),
        beats: [{ at: 0.6, chip: 0 }, { at: 1.4, chip: 1 }, { at: 2.2, chip: 2 }] },
      { id: 'whohits', type: 'pause', kick: '停一下，想一想', say: 'PD 和 MPC 的倾角都限 30°。谁会撞墙？', small: 1, toc: '谁会撞墙？',
        sub: '<b>PD</b>（第 7 章）：按“离目标多远”和“跑多快”出力，算出的倾角超过 30° 就截到 30°。四个选项：A 只有 PD；B 只有 MPC；C 两个都撞；D 都不撞。提示：30° 的刹车能力有限，谁会提前算到“现在不刹就来不及”？',
        get think() { return { a: `A：只有 PD 撞墙（${f2(RPD().tHit)} s）。`, why: 'PD 一路按误差加速，离墙近了才想刹车，可 30° 刹不住了。MPC 在预测里就看见了墙，提前刹车。舞台上是 PD 那次飞行。' }; },
        st: Object.assign({ rk: 'pd', run: 0 }, lane), link: runLink,
        beats: [{ click: true, reveal: 1, set: { run: 2 }, dur: 2, e: 'lin' }] },
      { id: 'conplot', kick: '三次飞行', get say() { return `PD 在 ${f2(RPD().tHit)} s 撞墙；MPC 提前刹车。`; }, toc: 'PD 撞墙，MPC 不撞',
        fig: figCon, figCap: '横轴：时间（s）；纵轴：位置（m）。蓝线 = PD，粗青线 = MPC，红色虚线 = 模型错了的 MPC，✕ = 撞墙。三个控制器的倾角都限 30°。',
        cap: '<b>点一下</b>，一条一条看。',
        get beats() { return [
          { click: true, on: ['.pPD'], focus: { t: '.pPD', label: 'PD' }, cap: `<b>PD</b>（P = 6）：一路冲，${f2(RPD().tHit)} s 撞墙。我们试了 P = 1 到 12：这个阻尼下都会撞。` },
          { click: true, on: ['.pMPC'], focus: { t: '.pMPC', label: 'MPC' }, cap: `<b>MPC</b>：提前刹车，最远 ${f2(FL().xmax)} m，没撞。` },
          { click: true, on: ['.pW'], focus: { t: '.pW', label: '模型错了' }, cap: `<b>MPC，模型错了</b>：真实的飞机比模型重 40%，它也在 ${f2(RW().tHit)} s 撞墙。下一幕细说。` },
          { click: true, on: null, focus: null, cap: 'PD 只能事后削顶；MPC 在算动作之前，就把“不许撞墙”写进了问题。' }]; },
        more: [{ t: 'PID 为什么做不到、这个比较公平吗、推力约束、硬约束与软约束', html: `<p><b>PID 只能事后削顶。</b>PID 先按当前误差算出一个动作，太大就截断到上限（第 7 章的饱和与积分饱和）。它不知道墙在哪，也不知道“现在全速冲，过一会儿刹不住”。MPC 在算动作之前就把这些写进了问题。</p>
<p><b>公平吗？</b>这里 PD 的阻尼偏小（D = 0.9√P），所以会冲过头；我们试了 P = 1 到 12，这个阻尼下都会撞。阻尼调大的 PD 也可以不撞，但那是靠调参“间接”避开；MPC 是把“不许撞墙”直接写成约束。</p>
<p><b>推力约束的具体数：</b>示例飞机（2.74 kg，最大推力 52.4 N）倾斜 30° 还要保持高度，总推力要 ${f2(W)} ÷ cos30° = ${f2(T30)} N，占最大值的 ${f2(T30 / TMAX * 100, 0)}%；只靠推力算，最多能倾斜 ${f2(K.deg(Math.acos(W / TMAX)), 0)}° 还不掉高。PX4 的默认倾角上限是 MPC_TILTMAX_AIR = 45°（第 6 章）。</p>
<p><b>硬约束与软约束：</b>“绝不能违反”的叫硬约束；可以违反但要罚很多分的叫软约束。实际系统常把状态约束做成软约束：飞机已经被风吹到墙边时，硬约束会让问题无解，软约束仍然能给出“尽快回来”的动作。</p>` }] },
      { id: 'rw2', type: 'rewrite', kick: '第二个直觉', rw: { from: '有了约束，就一定不会撞墙？', to: '模型错了，约束也保不住：实际重 40%，MPC 照样撞墙。' }, toc: '模型错了，约束也保不住',
        get sub() { return `“模型错了”：同样的指令，真实的加速和刹车都只有预想的 1/1.4，MPC 却按旧模型预测，以为刹得住，结果 ${f2(RW().tHit)} s 撞墙。约束只在模型准的时候才可靠，所以 MPC 常和第 14 章的扰动估计一起用（把估出来的“额外的力”加进模型）。`; },
        st: Object.assign({ rk: 'wrong', run: 0 }, lane), link: runLink,
        beats: [{ at: 0.3, set: { run: 2.6 }, dur: 2.6, e: 'lin' }, { at: 3.0, strike: 1 }, { at: 3.7, type: 1 }] },

      /* ---------- 看多远 ---------- */
      { sec: '看多远：预测时域', id: 'brake', type: 'count', kick: '刹车要时间', get say() { return `从 ${f2(FL().vmax)} m/s 刹停，要约 ${f2(brakeT())} s。`; }, toc: '刹停要约 0.57 s',
        get sub() { return `默认那次飞行最快到 ${f2(FL().vmax)} m/s。30° 后仰最多减速 5.66 m/s²，刹停要 ${f2(FL().vmax)} ÷ 5.66 = ${f2(FL().vmax / AM)} s，再加 0.12 s 的延迟。预测时域比这还短，就看不见“现在不刹就来不及”。`; },
        get read() { return [ro('最高速度', FL().vmax, 2, 'm/s', 'acc'), ro('刹停', FL().vmax / AM, 2, 's', 'ink', `${f2(FL().vmax)} ÷ 5.66 =`), ro('加上延迟', brakeT(), 2, 's', 'bad', '+ 0.12 =')]; },
        st: Object.assign({}, lane),
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }] },
      { id: 'hq', type: 'pause', kick: '停一下，想一想', say: '视界缩到 0.3 s，再去掉终点代价。会怎样？', small: 1, toc: '视界 0.3 s、无终点代价：会怎样？',
        get sub() { return `四个选项：A 更稳，停得更准；B 撞墙；C 一动不动；D 算不出来，报错。提示：刹停要 ${f2(brakeT())} s，0.3 s 的视界看得见吗？`; },
        get think() { return { a: `B：撞墙（${f2(H03().tHit)} s）。`, why: '0.3 s 的视界里“撞墙”还看不见，冲向目标的动作代价最低；等看见墙时，所有候选都会撞。舞台上就是这次飞行。' }; },
        st: Object.assign({ rk: 'h03', run: 0 }, lane), link: runLink,
        beats: [{ click: true, reveal: 1, set: { run: 1.8 }, dur: 1.8, e: 'lin' }] },
      { id: 'term', type: 'count', kick: '终点代价', say: '终点代价：替视界以外的未来打分。', toc: '终点代价补视界以外',
        sub: '终点代价 = 0.6 × 终点误差² + 0.15 × 终点速度²：到了视界终点还带着速度，就说明“以后还得刹车”，要罚分。有了它，短视界也不会冲过头；但视界太短会畏手畏脚，太长则每段太粗（视界无论多长，都只分 3 段）。下面是有终点代价时的三种视界：',
        get read() { return [ro('视界 0.1 s：6 s 后只到', H01().x, 2, 'm', 'b'), ro('视界 1.5 s：到 95% 用时', FL().t95, 2, 's', 'acc'), ro('视界 3 s：到 95% 用时', H3().t95, 2, 's', 'b')]; },
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }],
        more: [{ t: '各种视界的结果（有、无终点代价）', mount: el => {
          const rows = [0.1, 0.2, 0.3, 0.5, 0.6, 0.8, 1.5, 3].map(H => { const a = fly({ H, xt: XT }), b = fly({ H, xt: XT, term: false });
            const cell = r => r.hit ? `<td style="color:var(--bad)">${f2(r.tHit)} s 撞墙</td>` : `<td>不撞，${r.t95 == null ? '6 s 内没到 95%' : '95% 用 ' + f2(r.t95) + ' s'}</td>`;
            return `<tr><td>${H} s</td>${cell(a)}${cell(b)}</tr>`; }).join('');
          el.innerHTML = `<p>同一个模型，闭环飞 6 秒（打开这个抽屉时现场算的）：</p><div class="tblw"><table class="tbl"><thead><tr><th>视界</th><th>有终点代价</th><th>无终点代价</th></tr></thead><tbody>${rows}</tbody></table></div>
<p>没有终点代价时，H ≤ 0.6 s 都会撞墙，0.8 s 起不撞：它冲得比默认那次更快，刹停要更久，所以 0.6 s 的视界也还不够。终点代价替视界以外的未来打分（“到了终点还带着速度，以后要付代价”），让短视界也不至于冲过头。第 10 章说的“终点用 LQR 的代价地图”，就是同一个思路。</p>`; } }] },
      { id: 'hdemo', type: 'demo', place: 'plate', kick: '动手', say: '拖动预测时域，看 MPC 看多远才不撞墙。', toc: '动手：看多远',
        task: '<ol><li>先看默认 1.5 s：飞机提前刹车，停在橙色目标线附近。</li><li>把“预测时域”拉到 0.1 s：它畏手畏脚，半天到不了；拉到 3 s：动作太粗，到得慢。</li><li>把“终点代价”选“无”、时域拉到 0.3 s：“撞墙候选”格变红，飞机撞墙。</li><li>终点代价选回“有”，再把模型选“错了”：预测准不准，决定约束靠不靠得住。</li></ol>',
        mount: hDemo },

      /* ---------- 线性还是非线性 ---------- */
      { sec: '线性还是非线性', id: 'lin', type: 'formula', kick: '把模型拉直', say: '把弯线拉直：a ≈ g·θ。小角度准，大角度低估。', small: 1, toc: '线性化：小角度准、大角度低估',
        tex: TX_LIN,
        sym: [['a', '水平加速度（m/s²）'], ['g', '重力加速度 9.81 m/s²'], ['\\theta', '倾角，用弧度（1 弧度 ≈ 57.3°）']],
        sub: `第 10 章讲过：<b>线性化</b>就是在悬停附近，用一条直线代替弯曲线。线性的模型让优化又快又稳；代价是大角度时不准：10° 时少算 ${Math.abs(LIN[0].e).toFixed(0)}%，30° 时 ${Math.abs(LIN[1].e).toFixed(0)}%，45° 时 ${Math.abs(LIN[2].e).toFixed(0)}%。`,
        fig: figLin, figCap: '横轴：倾角（°）；纵轴：水平加速度（m/s²）。青色实线 = 真实的 g·tanθ，蓝色虚线 = 线性化的 g·θ，红色竖线 = 两者之差。',
        beats: [{ at: 1.0, focus: { t: '.m10', label: `10°：${Math.abs(LIN[0].e).toFixed(0)}%` } }, { at: 2.6, focus: { t: '.m30', label: `30°：${Math.abs(LIN[1].e).toFixed(0)}%` } }, { at: 4.2, focus: { t: '.m45', label: `45°：${Math.abs(LIN[2].e).toFixed(0)}%` } }, { at: 5.6, focus: null }] },
      { id: 'kinds', kick: '三种 MPC', say: '线性 MPC、线性时变 MPC、非线性 MPC。', small: 1, toc: '线性 / 线性时变 / 非线性 MPC',
        sub: '<b>二次规划</b>（QP）：代价是平方和、约束是直线（线性）的优化问题。它的代价像一只碗，只有一个最低点（数学上叫<b>凸</b>），所以求解器又快、又一定找得到最好的解。三格依次亮起。',
        chips: [{ t: '线性 MPC', s: '在悬停附近线性化：每拍一个 QP，快，一定找到最好的解' }, { t: '线性时变 MPC', s: '沿参考轨迹逐点线性化：仍是 QP，准一些' }, { t: '非线性 MPC（NMPC）', s: '用完整模型，每拍迭代求解：最准，最费算力，也可能算不收敛' }], chipCols: 3,
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.4, chip: 1 }, { at: 2.2, chip: 2 }],
        more: [{ t: 'QP、SQP、线性时变', html: `<p><b>线性 MPC</b>：模型在悬停或参考附近线性化，代价是二次的，约束是线性的，于是每一拍是一个<b>二次规划</b>（QP）。QP 是凸问题，求解器很快，一定能找到全局最好的解。</p>
<p><b>非线性 MPC（NMPC）</b>：直接用第 4 章的非线性模型（含旋转矩阵、每个桨的推力上下限）。每一拍是一个非线性规划，常用 <b>SQP</b>（序列二次规划：反复线性化、解 QP）；为了实时，通常每拍只迭代一次，从上一拍的解出发（热启动，叫<b>实时迭代</b>，RTI）。更准，但更费算力，也可能不收敛。</p>
<p><b>中间路线：线性时变（LTV）MPC</b>：沿着参考轨迹的每一个点分别线性化，模型随时间变，但每拍仍然只是一个 QP（没有约束时就是一次 Riccati 递推，第 10 章）。</p>
<p>图里的数：倾角 10° 时线性化低估 ${Math.abs(LIN[0].e).toFixed(1)}%，30° 时 ${Math.abs(LIN[1].e).toFixed(1)}%（${f2(LIN[1].li)} vs ${f2(LIN[1].nl)} m/s²），45° 时 ${Math.abs(LIN[2].e).toFixed(1)}%。</p>` }] },

      /* ---------- 算力 ---------- */
      { sec: '8 毫秒内算得完吗', id: 'budget', type: 'count', kick: '计算预算', say: '125 Hz 时，每拍只有 8 ms。', toc: '125 Hz：每拍 8 ms',
        sub: '<b>125 Hz</b> = 每秒算 125 次控制指令，所以每次只有 1000 ÷ 125 = 8 ms：预测和挑选必须在这之前算完。穷举的串数，每多一段就 × 11：',
        read: [ro('每拍的时间', 1000 / 125, 0, 'ms', 'bad', '1000 ÷ 125 =')],
        list: [`3 段：11³ = ${(LV ** 3).toLocaleString('en-US').replace(/,/g, ' ')} 串，本章的穷举算得过来。`, `6 段：11⁶ = ${(11 ** 6).toLocaleString('en-US').replace(/,/g, ' ')} 串，已经太慢。`, `20 步：11²⁰ ≈ ${(11 ** 20).toExponential(1).replace(/e\+(\d+)/, ' × 10^$1').replace('^20', '²⁰')} 串，永远算不完。`],
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.k0' }, { at: 2.0, show: '.k1' }, { at: 2.8, show: '.k2' }] },
      { id: 'comp', kick: '真实系统怎么算', say: '真实的 MPC 不穷举：用数值优化，几步下山。', small: 1, toc: '数值优化：几步下山',
        fig: () => figComp(timePlanner()), figCap: '每次算一个控制指令要多久（对数坐标：往右每一格 × 10）。红色虚线 = 125 Hz 的 8 ms 预算。前两条：Sun 等 2022 在机载电脑上的实测；最后一条：本章的穷举，在你的浏览器里打开这一幕时实测。',
        sub: '<b>数值优化</b>：从一个猜测出发，沿着“代价下降最快的方向”一步步改，几步就走到碗底；计算量只随步数温和地增长。<b>非线性 MPC</b> 每次约 2.7 ms，比 8 ms 少；<b>微分平坦控制</b>（第 13 章：从轨迹直接算出前馈，下一节细说）只要约 0.020 ms。',
        beats: [{ at: 1.0, focus: { t: '.cB', label: '8 ms 预算' } }, { at: 2.6, focus: { t: '.cN', label: '2.7 ms' } }, { at: 4.2, focus: { t: '.cE', label: '本章穷举' } }, { at: 5.6, focus: null }],
        more: [{ t: '为什么不能穷举、真实系统怎么做', html: `<p>穷举的数量随段数指数增长：3 段 11³ = 1331 串；6 段 11⁶ = 1 771 561 串；分成 20 步（Sun 等 2022 的 NMPC 用 20 步 × 50 ms = 1 秒视界）就是 11²⁰ ≈ 6.7 × 10²⁰ 串，永远算不完。数值优化沿着“代价下降最快的方向”走，计算量只随步数大致线性或多项式增长。</p>
<p>Sun 等 2022 的 NMPC 用 ACADO 工具箱 + qpOASES 求解器，跑在机载 NVIDIA Jetson TX2 上，平均每次约 2.7 ms，频率限制在 100 Hz；同一台电脑上微分平坦控制只要约 0.020 ms，快约 100 倍。现在常用的开源工具还有 acados（Verschueren 等 2022）。</p>
<p>省算力的常见做法：视界前密后疏（前几步步长小，后面步长大）、热启动、每拍只做一次 SQP 迭代、把 MPC 放在较慢的外环（几十到一百赫兹），里面保留 PX4 快速的角速度环（第 8 章）。</p>` }] },

      /* ---------- NMPC vs 平坦 ---------- */
      { sec: 'NMPC 对比微分平坦', id: 'sun', kick: '一篇对比论文', say: 'NMPC 更准，但慢约 100 倍，也更怕延迟。', small: 1, toc: 'NMPC vs 微分平坦（Sun 2022）',
        fig: figSun, figCap: '数据：Sun 等 2022（IEEE T-RO），同一架 0.75 kg 竞速四旋翼。左：实机平均位置误差，越低越好；右：仿真加 50 ms 延迟时的崩溃率（飞失败的比例）。',
        sub: '<b>微分平坦控制</b>：第 13 章的平坦性算出前馈，加上第 12 章那样的几何反馈。<b>INDI 内环</b>：第 15 章的增量动态逆，用测到的角加速度补“还差多少”。<b>延迟</b>：测量送到控制器要多久。',
        cap: '<b>点一下</b>，左右两半分别看。',
        beats: [
          { click: true, on: ['.sL'], focus: { t: '.sL', label: '实机误差' }, cap: '<b>实机 16 条轨迹</b>：不带 INDI 时 NMPC 0.473 m、平坦 0.982 m；加了 INDI 内环后 0.102 m 对 0.122 m，差距很小。' },
          { click: true, on: ['.sR'], focus: { t: '.sR', label: '50 ms 延迟' }, cap: '<b>仿真加 50 ms 延迟</b>：NMPC 66.7% 崩溃，平坦只有 5.3%。NMPC 更怕延迟。' },
          { click: true, on: null, focus: null, cap: '怎么读：轨迹可行、内环好时，两者差不多；轨迹逼近飞机的极限时，MPC 处理约束的本事才显出来；但它更费算力、更怕延迟。' }],
        more: [{ t: '这篇论文比了什么、结论怎么读', html: `<p>S. Sun、A. Romero、P. Foehn、E. Kaufmann、D. Scaramuzza 在同一架 0.75 kg 竞速四旋翼上比较了非线性 MPC（NMPC）和<b>基于微分平坦的控制</b>（DFBC：第 13 章的平坦性给出前馈，加上第 12 章那样的几何反馈），仿真加实机，速度到 20 m/s。</p>
<ul>
<li><b>实机 16 条轨迹（最快 19.4 m/s）：</b>不带内环 INDI 时平均位置误差 NMPC 0.473 m、DFBC 0.982 m（DFBC 有几条没能飞完）；加上 INDI 内环后 0.102 m 对 0.122 m，差距变得很小。</li>
<li><b>动力学上不可行的轨迹</b>（要求的加速度超过飞机能给的）：NMPC 明显更好（实机带 INDI 时 0.550 m 对 1.328 m），因为它把推力上限当约束处理，会主动“抄近路”而不是硬追。</li>
<li><b>延迟：</b>仿真里 76 条可行轨迹，加 50 ms 状态估计延迟、不带 INDI 时，NMPC 崩溃率 66.7%，DFBC 5.3%（带 INDI 时 68.0% 对 6.7%）；延迟在 30 ms 以下时 NMPC 略好。</li>
<li><b>计算：</b>NMPC 约 2.7 ms，DFBC 约 0.020 ms。</li>
</ul>
<p>注意这些数字来自他们的平台（直接发每个电机的转速指令，不经过 PX4），不能直接和别的论文或我们的仿真比较。</p>` }] },

      /* ---------- 在全局里 ---------- */
      { sec: '在整个系统里', id: 'rel', kick: '和其他章的关系', say: 'MPC 不是孤立的：模型、参考、扰动估计、内环都要用上。', small: 1, toc: 'MPC 和其他章怎么接',
        fig: figRel, figCap: '中间是 MPC；四周是它用到的前面各章。箭头 = 谁提供给谁；虚线 = 新的测量送回 MPC。',
        cap: '<b>点一下</b>，一样一样看。',
        beats: [
          { click: true, on: ['.r-c4', '.r-a4', '.r-mpc'], focus: { t: '.r-c4', label: '模型' }, cap: '<b>第 4 章</b>：预测用的就是动力学模型。这一章的实验用了它的简化版 a = g·tanθ。' },
          { click: true, on: ['.r-c10', '.r-a10b', '.r-mpc'], focus: { t: '.r-c10', label: '代价' }, cap: '<b>第 10 章</b>：代价就是 LQR 的“误差 + 力气”；MPC = LQR + 约束 + 有限视界，终点代价常直接用 LQR 的。' },
          { click: true, on: ['.r-c13', '.r-a10', '.r-mpc'], focus: { t: '.r-c13', label: '参考' }, cap: '<b>第 13 章</b>：视界里每一点都要有目标（参考轨迹），平坦性还给出参考的姿态和推力。' },
          { click: true, on: ['.r-c14', '.r-a11', '.r-mpc'], focus: { t: '.r-c14', label: '扰动' }, cap: '<b>第 14、15 章</b>：扰动估计 d̂ 加进模型（或像积分一样作为额外状态），预测才准；L1、INDI（第 15 章）也常和 NMPC 一起用。' },
          { click: true, on: ['.r-c8', '.r-a8', '.r-mpc'], focus: { t: '.r-c8', label: '反馈 + 内环' }, cap: '<b>第 7–8 章</b>：每拍重测就是反馈；MPC 常只做外环，把 CTBR 交给 PX4 的角速度环。' }] },
      { id: 'arch', kick: '在真实飞控里', say: 'PX4 本身没有 MPC：它一般跑在机载电脑上。', small: 1, toc: 'MPC 跑在机载电脑上',
        fig: figArch, figCap: '左：机载电脑上的 MPC 每拍算出总推力和角速度（CTBR）；右：飞控板上的 PX4 只把它们变成电机指令；虚线：PX4 的状态估计送回 MPC，当作“新的测量”。',
        sub: '<b>机载电脑</b>（companion computer）：和飞控板一起装在飞机上的小电脑（如 Jetson），算力比飞控板大得多。<b>CTBR</b>（第 6 章）：只给 PX4 发“总推力 + 机身角速度”的接口。',
        more: [{ t: 'PX4 里和这一章有关的参数', html: `<p><b>别被名字骗了：</b>PX4 参数前缀 <span class="mono">MPC_</span> 是 Multicopter Position Control（多旋翼位置控制，第 8 章的 P + PID 级联），不是模型预测控制。例如 <span class="mono">MPC_TILTMAX_AIR</span>（默认 45°）是位置控制允许的最大倾角。</p>
<p>MPC 放在机载电脑上时，常见的接口是 offboard 模式下发“总推力 + 机体角速度”（CTBR，第 6 章），PX4 只跑最里面的角速度环；这时 PX4 的角速度上限（<span class="mono">MC_ROLLRATE_MAX</span> / <span class="mono">MC_PITCHRATE_MAX</span> 默认 220°/s，<span class="mono">MC_YAWRATE_MAX</span> 200°/s）和推力范围就是 MPC 应该知道的输入约束。</p>` },
          { t: K.ours('', '一个公开的参考实现'),
            mount: el => { el.innerHTML = K.ours('',
              `<p>Sun 等 2022 的 NMPC：ACADO + qpOASES，机载 Jetson TX2 上 100 Hz，视界 20 步 × 50 ms = 1 s，约束是每个桨的推力上下限；输出给 INDI 内环或直接给电机转速。开源的 MPC 求解框架有 acados，四旋翼的例子有苏黎世大学的 rpg_mpc / data_driven_mpc。</p>`); } }] },
      { id: 'px4', kick: '原版 PX4 里', say: '别被名字骗了：PX4 的 MPC_ 参数不是 MPC。', small: 1, toc: 'PX4：MPC_ 不是 MPC',
        sub: '四格依次亮起。参数的默认值在上一幕的“深入”里。',
        chips: [{ t: 'MPC_ = 位置控制', s: 'Multicopter Position Control：第 8 章的级联，例如 MPC_TILTMAX_AIR = 45°' }, { t: 'MPC 在机载电脑上', s: '发 CTBR 给 PX4，PX4 只跑角速度环' },
          { t: '输入约束从哪来', s: 'PX4 的角速度上限（默认 220°/s，偏航 200°/s）和推力范围' },
          { t: K.ours('', '一次 NMPC 求解：2.7 ms'), s: K.ours('', 'Sun 2022，机载电脑上 100 Hz') }], chipCols: 2,
        st: { cam: 'hero', rot: 0.3 },
        beats: [{ at: 0.5, chip: 0 }, { at: 1.3, chip: 1 }, { at: 2.1, chip: 2 }, { at: 2.9, chip: 3 }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: 'MPC 算出未来一整串最优动作以后，执行多少？',
        o: ['全部执行完再重新算', '只执行第一步，下一拍用新测量从头再算', '执行一半', '随机挑一步'], a: 1,
        e: '这叫滚动时域。模型和真实世界总有偏差，用最新测量重算，等于加上了反馈。容易选的“全部执行完”不对：那样中途出了意外（风、模型错）也不会改，就没有反馈了。',
        w: { 0: '那样中途出了意外（风、模型错）也不会改，就没有反馈了。', 2: '执行一半也一样：这半段里出了意外照样不改。MPC 每拍都只用第一步。', 3: '动作是按代价挑出来的，不是随机的；每拍用的都是最好那串的第一步。' },
        h: '回想@{fan}的第 ⑤ 步：只走哪一段？', st: { cam: 'hero', rot: 0.3 } },
      { type: 'quiz', get q() { return `走一遍里，第一次规划有 ${P0().crash} 串动作被直接排除，为什么？`; },
        o: ['代价太高', '它们预测会越过墙，违反了状态约束', '倾角超过 30°', '计算超时'], a: 1,
        e: '撞墙的候选不论代价多低都不合格，这是状态约束。容易选的“倾角超过 30°”不对：倾角上限是输入约束，菜单里根本没有超过 30° 的动作，用不着排除。',
        w: { 0: '代价高的只是排名靠后，还留在候选里；被直接排除的是犯规的。', 2: '菜单里根本没有超过 30° 的动作（输入约束），用不着排除。', 3: '本章的穷举在浏览器里只要几毫秒，和超时无关。' },
        h: '@{cands}：红色的线停在哪里？', st: Object.assign({}, lane) },
      { type: 'quiz', q: '去掉终点代价，把预测时域缩到 0.3 s，实验里的 MPC 会？',
        o: ['更准', '撞墙：刹车距离在视界以外，等看见墙时已经刹不住', '原地不动', '计算量变大很多'], a: 1,
        get e() { return `刹停要约 ${f2(brakeT())} s，比 0.3 s 长。终点代价或更长的视界都能补上这一点。容易选的“计算量变大”不对：视界变短，算得反而更少；问题是看不见墙。`; },
        w: { 0: '视界变短，看得更近，不会更准；刹车需要的距离落在视界外面。', 2: '它会动：短视界里冲向目标的动作代价最低，只是看不见后面的墙。', 3: '视界变短，算得反而更少；问题是看不见墙。' },
        h: '@{brake}：刹停要多久？比 0.3 s 长还是短？', st: Object.assign({}, lane) },
      { type: 'quiz', q: '把代价里“力气”的权重 R 从 0.002 调到 0.2，会怎样？',
        o: ['动作更猛，到得更快', '动作更温和，到得更慢', '不再遵守约束', '没有影响'], a: 1,
        get e() { return `R 是误差和力气之间的汇率。实验里到达 95% 的时间从 ${f2(RR[0]().t95)} s 变成 ${f2(RR[2]().t95)} s，用掉的力气少了一大半。容易选的“更猛”说反了：R 越大，用力越“贵”，所以 MPC 越省着用。`; },
        get w() { return { 0: '说反了：R 越大，用力越“贵”，MPC 越省着用。', 2: 'R 只改代价里的汇率；约束（30°、墙）照样在菜单和出局规则里。', 3: `有影响：到达 95% 的时间从 ${f2(RR[0]().t95)} s 变成 ${f2(RR[2]().t95)} s。` }; },
        h: '回想@{rdemo}和@{rres}。', st: { cam: 'hero', rot: 0.3 } },
      { type: 'quiz', q: '线性 MPC 和非线性 MPC（NMPC）的主要区别是？',
        o: ['线性 MPC 不能处理约束', 'NMPC 用完整的非线性模型、每拍迭代求解，更准但更费算力', 'NMPC 不需要模型', '线性 MPC 只能控制高度'], a: 1,
        e: '线性 MPC 把模型线性化，每拍是一个二次规划（QP），快且一定有最优解；NMPC 用完整模型，每拍迭代求解。容易选的“线性 MPC 不能处理约束”不对：两者都能处理约束，区别在模型。',
        w: { 0: '两者都能处理约束，区别在模型：线性化的，还是完整的。', 2: 'MPC 的 M 就是模型（Model）：没有模型，就没法预测。', 3: '线性化只是把模型拉直，和控制哪个方向无关。' },
        h: '@{kinds}的三格。', st: { cam: 'hero', rot: 0.3 } },
      { type: 'quiz', q: 'Sun 等 2022 比较 NMPC 和微分平坦控制，下面哪句符合他们的结果？',
        o: ['NMPC 在所有情况下都远好于微分平坦控制', '轨迹超出飞机能力时 NMPC 明显更好，但它约慢 100 倍，延迟大时更容易崩溃', '微分平坦控制算得更慢', '加了 INDI 内环后两者都变差'], a: 1,
        e: 'NMPC 约 2.7 ms、DFBC 约 0.020 ms；50 ms 延迟下 NMPC 崩溃率高得多（66.7% 对 5.3%）。容易选的“所有情况下都远好于”说过头了：轨迹可行且加了 INDI 内环时，两者差不多（0.102 m 对 0.122 m）。',
        w: { 0: '不是所有情况：轨迹可行、加了 INDI 内环时，两者差不多（0.102 m 对 0.122 m）。', 2: '说反了：微分平坦控制约 0.020 ms，NMPC 约 2.7 ms。', 3: '加了 INDI 两者都变好了：0.473 → 0.102 m、0.982 → 0.122 m。' },
        h: '@{sun}的两半图，再加@{comp}的计算时间。', st: { cam: 'hero', rot: 0.3 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 16 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>预测 → 打分 → 只走第一步</b>：每拍用新测量重算（滚动时域），所以 MPC 也是反馈；代价就是第 10 章“误差 + 力气”的账。', '<b>约束写进问题</b>：倾角、推力、墙，犯规的未来直接出局；PID 只能事后削顶。但模型错了，约束也保不住。', '<b>看多远 × 算多快</b>：视界太短会短视，终点代价补视界以外；一拍只有 8 ms，所以真实 MPC 用数值优化，常放在机载电脑上。'],
        st: { cam: 'wide', caz: PI + 0.6, rot: 0.3 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>J. B. Rawlings, D. Q. Mayne, M. M. Diehl, 2017. <i>Model Predictive Control: Theory, Computation, and Design</i>, 2nd ed. Nob Hill Publishing. —— MPC 的标准教材（滚动时域、终点代价与稳定性、约束）。</li>
<li>S. Sun, A. Romero, P. Foehn, E. Kaufmann, D. Scaramuzza, 2022. A Comparative Study of Nonlinear MPC and Differential-Flatness-Based Control for Quadrotor Agile Flight. <i>IEEE Transactions on Robotics</i>（arXiv 2109.01365）。—— 本章“NMPC 对比微分平坦”一节的数据。</li>
<li>D. Hanover, P. Foehn, S. Sun, E. Kaufmann, D. Scaramuzza, 2022. Performance, Precision, and Payloads: Adaptive Nonlinear MPC for Quadrotors. <i>IEEE Robotics and Automation Letters</i>（arXiv 2109.04210）。—— 把 L1 自适应（第 15 章）加进 NMPC。</li>
<li>G. Torrente, E. Kaufmann, P. Foehn, D. Scaramuzza, 2021. Data-Driven MPC for Quadrotors. <i>IEEE Robotics and Automation Letters</i> 6(2):3769–3776。—— 用高斯过程学模型误差，放进 MPC。</li>
<li>R. Verschueren 等, 2022. acados — a modular open-source framework for fast embedded optimal control. <i>Mathematical Programming Computation</i>。—— 常用的开源 NMPC 求解框架。</li></ul>
<p><b>图片与模型来源：</b>X500 三维模型：PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。${K.ours('', '')}公式排版：KaTeX（MIT）。本章的图都由页面代码现场计算绘制。</p>` }] },
    ]),
  });
})();

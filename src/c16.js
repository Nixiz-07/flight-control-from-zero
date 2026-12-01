K.add({ id: 'c16', num: 16, title: '模型预测控制 MPC', sub: '先预测未来一小段，再挑最好的一串动作，只执行第一步', render(el) {
const S = K.S;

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

const XT = 2.8, H0 = 1.5;
const f2 = (v, d) => v.toFixed(d == null ? 2 : d);
const dg = u => f2(degOf(u), 0) + '°';
const seq = u => u.map(dg).join(' / ');
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const pop = (body, d) => `<g class="pop" style="--d:${d}s">${body}</g>`;
const tex = s => K.tex ? K.tex(s, { display: true }) : s;
/* visible term / symbol box (same look as chapters 14, 15) */
const gl = (html, leg) => `<p class="c16-gl${leg ? ' leg' : ''}">${html}</p>`;
const iu = idx => idx.map(i => levels[i]);
const cross = (x, y, r) => { r = r || 5; return `<path d="M${(x - r).toFixed(1)} ${(y - r).toFixed(1)} L${(x + r).toFixed(1)} ${(y + r).toFixed(1)} M${(x - r).toFixed(1)} ${(y + r).toFixed(1)} L${(x + r).toFixed(1)} ${(y - r).toFixed(1)}" class="sv-l-bad" style="stroke-width:2.2"/>`; };

/* ---------- the runs every figure uses (computed once) ---------- */
const s0 = { x: 0, v: 0, a: 0 }, P0 = planner(s0, H0, XT);
const FL = fly({ H: H0, xt: XT });                                   /* the default MPC run */
const pl1 = FL.plans[1], pl10 = FL.plans[10];
const RPD = fly({ pd: 6, xt: XT }), RW = fly({ H: H0, xt: XT, wrong: true });
const RS = [0.002, 0.02, 0.2], RR = RS.map(R => R === R0 ? FL : fly({ H: H0, xt: XT, R }));

/* a position-time frame: plot body + mappings (x in m, clamped to the frame) */
function frame(W, Hh, t0, span, title, o) {
  o = o || {}; const ym = o.ymax || 3.3;
  const pl = 44, pr = W - 8, pt = 26, pb = Hh - 26;
  const X = t => pl + (t - t0) / span * (pr - pl), Y = x => pb - (Math.max(-0.2, Math.min(ym, x)) + 0.2) / (ym + 0.2) * (pb - pt);
  const b = S.plot(0, 0, W, Hh, { title, x: [t0, t0 + span], y: [-0.2, ym], xu: 's', yt: [0, 1, 2, 3], xt: o.xt,
    hl: [{ v: WALL, c: 'bad', label: '墙 3 m' }, { v: XT, c: 'warn' }], series: o.series }) + S.text(pl + 6, Y(XT) + 16, '目标 2.8 m', 'sv-s warn', 'start');
  return { X, Y, b, pl, pr, pt, pb };
}
const pline = (F, t0, pts, cls, extra) => `<polyline points="${pts.map(p => F.X(t0 + p[0]).toFixed(1) + ',' + F.Y(p[1]).toFixed(1)).join(' ')}" class="${cls}" style="fill:none${extra || ''}"/>`;

/* ---------- page 1: the receding-horizon stage (ghost futures fanning out) ---------- */
const FAN = planner(s0, H0, XT, {}, (i, j, k) => i % 2 === 0 && j % 5 === 0 && k % 5 === 0);
const bestPts = roll(s0, P0.bp, H0, XT, true).pts, nextPts = roll(pl1.s, pl1.p.bp, H0, XT, true).pts;
const figFan = (() => {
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
    g('f-best', pline(F, 0, bestPts, 'sv-l-acc', ';stroke-width:3.6') + S.text(F.X(1.58), F.Y(3.85), `代价最低：${seq(P0.bp)}`, 'sv-s acc', 'end')) +
    g('f-exec', pline(F, 0, exec, 'sv-l-acc', ';stroke-width:8;stroke-linecap:round') +
      `<line x1="${x1}" y1="${F.pt}" x2="${x1}" y2="${F.pb}" class="sv-l-warn" stroke-dasharray="4 3" style="stroke-width:1.2"/>` + S.text(x1 + 5, F.Y(3.85), '只执行最前面 0.1 s', 'sv-s warn', 'start')) +
    g('f-next', pline(F, 0.1, nextPts, 'sv-l-acc', ';stroke-width:2;stroke-dasharray:6 4;opacity:.8') + S.text(x1 + 5, F.Y(3.5), '0.1 s 后：用新测量重算（虚线）', 'sv-s acc', 'start')) +
    g('f-now', `<circle cx="${F.X(0)}" cy="${F.Y(0)}" r="7" class="sv-fill-acc"/>` + S.text(F.X(0) + 10, F.Y(0) - 12, '现在', 'sv-s', 'start')),
    '从现在出发的一把候选未来：蓝色可行，红色撞墙出局，蓝绿色是代价最低的一串，只执行它最前面的 0.1 秒');
})();

/* ---------- page 2: the cost, three effort weights R ---------- */
function figCost(R) {
  const p = planner(s0, H0, XT, { R }), r = roll(s0, p.bp, H0, XT, true, { R });
  const F = frame(380, 285, 0, 1.5, '代价最低那串的预测（位置 m）', { xt: [0, 0.5, 1, 1.5] });
  const area = `<polygon points="${r.pts.map(q => F.X(q[0]).toFixed(1) + ',' + F.Y(q[1]).toFixed(1)).join(' ')} ${F.X(1.5).toFixed(1)},${F.Y(XT).toFixed(1)} ${F.X(0).toFixed(1)},${F.Y(XT).toFixed(1)}" class="sv-fill-warn" opacity=".22"/>`;
  const e = r.pts[r.pts.length - 1];
  /* effort bars: the three segments' tilt commands */
  const bx = 410, by = 150, bw = 36, sc = 80 / 30;
  let bars = S.text(484, 22, '三段倾角指令', 'sv-t');
  p.bp.forEach((u, i) => {
    const d = degOf(u), x = bx + i * 48, hgt = Math.abs(d) * sc;
    bars += `<rect x="${x}" y="${(d >= 0 ? by - hgt : by).toFixed(1)}" width="${bw}" height="${Math.max(1.5, hgt).toFixed(1)}" rx="3" class="sv-fill-b" opacity=".8"/>` +
      S.text(x + bw / 2, d >= 0 ? by - hgt - 6 : by - 6, dg(u), 'sv-s') + S.text(x + bw / 2, 258, `第 ${i + 1} 段`, 'sv-s');
  });
  bars += `<line x1="${bx - 6}" y1="${by}" x2="${bx + 138}" y2="${by}" class="sv-l-soft"/>` + S.text(484, 276, '每段 0.5 s', 'sv-s');
  return { p, r, svg: S.svg(560, 285, F.b +
    g('c-err', area + S.text(F.X(0.25), F.Y(1.9), '误差（橙色面积）', 'sv-s warn', 'start')) + pline(F, 0, r.pts, 'sv-l-acc', ';stroke-width:3') +
    g('c-term', `<circle cx="${F.X(e[0]).toFixed(1)}" cy="${F.Y(e[1]).toFixed(1)}" r="6" class="sv-fill-acc"/>` + S.text(F.X(1.45), F.Y(0.5), `终点：${f2(e[1])} m，还有 ${f2(r.v)} m/s`, 'sv-s acc', 'end')) +
    g('c-eff', bars), '代价：橙色面积是误差，蓝色柱子是动作的大小') };
}
const COST = RS.map(R => figCost(R));

/* ---------- page 3: walkthrough figures (the demo's own planner, from rest, horizon 1.5 s) ---------- */
const CANDS = [[10, 10, 10], [10, 5, 5], [10, 5, 0], [10, 0, 0], [7, 5, 5], [5, 5, 5]].map(c => { const u = iu(c); return { u, r: roll(s0, u, H0, XT, true) }; });
const bestIdx = CANDS.findIndex(c => c.u.every((v, i) => v === P0.bp[i]));
const PW = 560, PH = 250;
function setupFig() {
  let b = `<rect x="560" y="40" width="8" height="140" class="sv-fill-soft"/>` + S.text(564, 30, '墙 3 m', 'sv-s bad') +
    `<line x1="40" y1="150" x2="560" y2="150" class="sv-l-grid"/>` + `<line x1="528" y1="110" x2="528" y2="170" class="sv-l-warn" style="stroke-width:2"/>` + S.text(528, 190, '目标 2.8 m', 'sv-s warn') +
    S.quad(48, 140, 0, 30, {}) + S.text(48, 190, '现在 0 m，静止', 'sv-s');
  b += S.text(620, 40, '动作菜单（倾角上限 30°）', 'sv-t', 'start');
  levels.forEach((u, i) => { const x = 620 + i * 18; b += `<line x1="${x}" y1="${120 - u * 9}" x2="${x}" y2="120" class="sv-l-acc" style="stroke-width:6"/>`; });
  b += `<line x1="612" y1="120" x2="808" y2="120" class="sv-l-soft"/>` + S.text(620, 190, '−30°', 'sv-s') + S.text(710, 190, '0°', 'sv-s') + S.text(800, 190, '30°', 'sv-s');
  b += S.text(300, 40, `11 档 × 3 段 = 11³ = ${LV ** 3} 种动作串`, 'sv-n') + S.text(300, 64, '每串往前推演 1.5 秒', 'sv-s');
  return S.svg(820, 210, b, 'MPC 的起点和动作菜单');
}
function candFig(mode) {
  const F = frame(PW, PH, 0, 1.6, '6 种候选未来（位置 m）');
  let b = F.b, side = S.text(PW + 20, 34, '候选（三段倾角）    代价', 'sv-s', 'start');
  CANDS.forEach((c, i) => {
    const isBest = i === bestIdx, col = !c.r.ok ? 'bad' : (mode === 2 && isBest ? 'acc' : mode === 2 ? 'soft' : 'b'), op = mode === 2 && !isBest ? ';opacity:.45' : '';
    b += pline(F, 0, c.r.pts, 'sv-l-' + col, op + (isBest && mode === 2 ? ';stroke-width:3.4' : ''));
    const e = c.r.pts[c.r.pts.length - 1];
    if (!c.r.ok) b += cross(F.X(e[0]), F.Y(e[1]));
    b += S.text(F.X(e[0]) + (c.r.ok ? 8 : -10), F.Y(e[1]) + (c.r.ok ? 4 : -10) + (i === 1 ? 14 : 0), String.fromCharCode(65 + i), 'sv-t', c.r.ok ? 'start' : 'end');
    const y = 62 + i * 30, cls = !c.r.ok ? 'sv-s bad' : (mode === 2 && isBest ? 'sv-n' : 'sv-s');
    side += S.text(PW + 20, y, String.fromCharCode(65 + i) + '  ' + seq(c.u), cls, 'start') + S.text(810, y, c.r.ok ? f2(c.r.J) : '撞墙 ✗', cls, 'end');
  });
  side += S.text(PW + 20, 62 + 6 * 30 + 4, mode === 2 ? `1331 种里 ${P0.crash} 种撞墙，直接排除` : '每段 0.5 s，倾角 −30° 到 30°', mode === 2 ? 'sv-s bad' : 'sv-s', 'start');
  return S.svg(820, PH, b + side, '候选未来和它们的代价');
}
function execFig() {
  const F = frame(PW, PH, 0, 1.6, '只执行第一小段（位置 m）'); const best = CANDS[bestIdx].r.pts;
  let b = F.b + pline(F, 0, best, 'sv-l-acc', ';stroke-dasharray:5 4;opacity:.6') + pline(F, 0, best.filter(p => p[0] <= 0.1 + 1e-9), 'sv-l-acc', ';stroke-width:6');
  b += `<line x1="${F.X(0.1)}" y1="${F.pt}" x2="${F.X(0.1)}" y2="${F.pb}" class="sv-l-warn" stroke-dasharray="4 3"/>` + S.text(F.X(0.1) + 6, F.pt + 16, '0.1 s', 'sv-s warn', 'start');
  const s = pl1.s;
  const side = S.text(PW + 20, 50, '执行 0.1 s 以后：', 'sv-t', 'start') + S.text(PW + 20, 80, '位置 ' + f2(s.x, 3) + ' m', 'sv-n', 'start') + S.text(PW + 20, 104, '速度 ' + f2(s.v) + ' m/s', 'sv-n', 'start') +
    S.text(PW + 20, 128, '加速度 ' + f2(s.a) + ' m/s²', 'sv-n', 'start') + S.text(PW + 20, 170, '虚线部分不执行，', 'sv-s', 'start') + S.text(PW + 20, 190, '下一刻重新算', 'sv-s', 'start');
  return S.svg(820, PH, b + side, '只执行第一小段');
}
function replanFig(P, oldP, title, note) {
  const F = frame(PW, PH, P.t, 1.6, title);
  let b = F.b;
  if (oldP) { const r = roll(oldP.s, oldP.p.bp, H0, XT, true); b += pline(F, oldP.t, r.pts.filter(p => p[0] + oldP.t >= P.t - 1e-9), 'sv-l-soft', ';stroke-dasharray:5 4'); }
  [[5, 5, 5], [0, 0, 0]].forEach(c => { const r = roll(P.s, iu(c), H0, XT, true); if (!r.ok) { b += pline(F, P.t, r.pts, 'sv-l-bad', ';opacity:.6'); const e = r.pts[r.pts.length - 1]; b += cross(F.X(P.t + e[0]), F.Y(e[1])); } });
  const r = roll(P.s, P.p.bp, H0, XT, true);
  b += pline(F, P.t, r.pts, 'sv-l-acc', ';stroke-width:3.2') + `<circle cx="${F.X(P.t)}" cy="${F.Y(P.s.x)}" r="5" class="sv-fill-acc"/>`;
  const side = S.text(PW + 20, 40, `t = ${f2(P.t, 1)} s 的状态`, 'sv-t', 'start') + S.text(PW + 20, 66, '位置 ' + f2(P.s.x) + ' m，速度 ' + f2(P.s.v) + ' m/s', 'sv-s', 'start') +
    S.text(PW + 20, 104, '新的最好一串：', 'sv-t', 'start') + S.text(PW + 20, 128, seq(P.p.bp), 'sv-n', 'start') + S.text(PW + 20, 152, '代价 ' + f2(P.p.best), 'sv-n', 'start') +
    S.text(PW + 20, 190, `${P.p.crash} / 1331 种会撞墙`, 'sv-s bad', 'start') + S.text(PW + 20, 214, note, 'sv-s', 'start');
  return S.svg(820, PH, b + side, '重新规划');
}
function wholeFig() {
  const b = S.plot(0, 0, 820, 230, { title: '整个过程（位置 m），点是每 0.1 s 一次的重新规划', x: [0, 6], y: [0, 3.3], xu: 's', yt: [0, 1, 2, 3], hl: [{ v: WALL, c: 'bad', label: '墙 3 m' }, { v: XT, c: 'warn' }], series: [{ pts: FL.tr, c: 'acc' }] });
  const X = t => 44 + t / 6 * (812 - 44), Y = x => 204 - x / 3.3 * (204 - 26);
  return S.svg(820, 230, b + S.text(806, Y(XT) + 16, '目标 2.8 m', 'sv-s warn', 'end') + FL.plans.filter((_, i) => i % 2 === 0 && i < 40).map(P => `<circle cx="${X(P.t)}" cy="${Y(P.s.x)}" r="3" class="sv-fill-acc"/>`).join(''), '整个过程');
}

/* ---------- page 4: constraints, PD vs MPC (and MPC with a wrong model) ---------- */
const figCon = S.svg(820, 260, S.plot(0, 0, 820, 260, { title: '同样从 0 出发、目标 2.8 m、倾角都限 30°（位置 m）', x: [0, 6], y: [0, 3.3], xu: 's', yt: [0, 1, 2, 3],
  hl: [{ v: WALL, c: 'bad', label: '墙 3 m' }, { v: XT, c: 'warn' }],
  series: [{ pts: RPD.tr, c: 'b', label: 'PD' }, { pts: FL.tr, c: 'acc', label: 'MPC' }, { pts: RW.tr, c: 'bad', dash: 1, label: 'MPC，模型错了' }] }) +
  [[RPD, 'PD 撞墙', 'b'], [RW, '模型错了：撞墙', 'bad']].filter(r => r[0].hit).map(([r, lab, c], i) => { const x = 44 + r.tHit / 6 * (812 - 44), y = 234 - WALL / 3.3 * (234 - 26);
    return cross(x, y, 6) + `<line x1="${x}" y1="${y + 6}" x2="470" y2="${120 + i * 28}" class="sv-l-${c}" stroke-dasharray="3 3" style="stroke-width:1"/>` + S.text(476, 124 + i * 28, lab + '（' + r.tHit.toFixed(2) + ' s）', 'sv-s ' + c, 'start'); }).join('') +
  S.text(476, 180, `MPC：最远 ${f2(FL.xmax)} m，没撞`, 'sv-s acc', 'start'),
  'PD、MPC 和模型错了的 MPC');

/* ---------- page 6: linear vs nonlinear model ---------- */
const LIN = [10, 30, 45].map(d => { const nl = K.g * Math.tan(K.rad(d)), li = K.g * K.rad(d); return { d, nl, li, e: (li - nl) / nl * 100 }; });
const figLin = (() => {
  const W = 520, Hh = 270, pl = 44, pr = W - 8, pt = 26, pb = Hh - 26, X = d => pl + d / 45 * (pr - pl), Y = a => pb - a / 10 * (pb - pt);
  const nl = [], li = []; for (let d = 0; d <= 45.001; d += 1) { nl.push([d, K.g * Math.tan(K.rad(d))]); li.push([d, K.g * K.rad(d)]); }
  const pl2 = (pts, cls, st) => `<polyline points="${pts.map(p => X(p[0]).toFixed(1) + ',' + Y(p[1]).toFixed(1)).join(' ')}" pathLength="1" class="${cls} draw" style="fill:none;${st}"/>`;
  let mk = '';
  LIN.forEach((L, i) => {
    mk += pop(`<line x1="${X(L.d)}" y1="${Y(L.li)}" x2="${X(L.d)}" y2="${Y(L.nl)}" class="sv-l-bad" style="stroke-width:2"/>` +
      `<circle cx="${X(L.d)}" cy="${Y(L.nl)}" r="4.5" class="sv-fill-acc"/><circle cx="${X(L.d)}" cy="${Y(L.li)}" r="4.5" class="sv-fill-b"/>` +
      S.text(X(L.d) + (L.d === 45 ? -10 : 6), Y(L.li) + 20, `${L.e.toFixed(0)}%`, 'sv-n', L.d === 45 ? 'end' : 'start'), 0.9 + 0.25 * i);
  });
  return S.svg(W, Hh, S.plot(0, 0, W, Hh, { title: '倾角 → 水平加速度（m/s²）', x: [0, 45], y: [0, 10], xu: '°', xt: [0, 10, 20, 30, 40], yt: [0, 2, 4, 6, 8, 10],
    series: [{ pts: [[0, 0], [0, 0]], c: 'acc', label: '真实 g·tanθ' }, { pts: [[0, 0], [0, 0]], c: 'b', dash: 1, label: '线性化 g·θ' }] }) +
    g('l-nl', pl2(nl, 'sv-l-acc', 'stroke-width:3;--d:.3s')) + g('l-lin', pl2(li, 'sv-l-b', 'stroke-width:2.5;stroke-dasharray:7 5;--d:.6s')) + mk,
    '小角度时两条线几乎重合，倾角越大，线性化的模型越低估加速度');
})();

/* ---------- page 7: computation budget (log scale) ---------- */
function timePlanner() {
  const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());
  planner(s0, H0, XT);                                             /* warm-up */
  const t0 = now(); for (let i = 0; i < 4; i++) planner(s0, H0, XT); return (now() - t0) / 4;
}
function figComp(myMs) {
  const x0 = 200, x1 = 540, X = v => x0 + (Math.log10(v) + 2) / 4 * (x1 - x0);   /* 0.01 ms … 100 ms */
  const rows = [['微分平坦控制', 0.020, 'Sun 2022，机载电脑', 'b'], ['非线性 MPC', 2.7, 'Sun 2022，20 步 × 50 ms', 'acc'], ['本章穷举 1331 串', myMs, '你的浏览器，刚刚实测', 'warn']];
  let b = '';
  [0.01, 0.1, 1, 10, 100].forEach(v => { b += `<line x1="${X(v)}" y1="30" x2="${X(v)}" y2="196" class="sv-l-grid"/>` + S.text(X(v), 214, (v < 1 ? v : v.toFixed(0)) + ' ms', 'sv-s'); });
  rows.forEach((r, i) => {
    const y = 44 + i * 52;
    b += S.text(190, y + 14, r[0], 'sv-t', 'end') + S.text(190, y + 32, r[2], 'sv-s', 'end') +
      `<rect x="${x0}" y="${y}" width="${Math.max(2, X(r[1]) - x0).toFixed(1)}" height="26" rx="4" class="sv-fill-${r[3]} pop" style="--d:${0.3 + 0.2 * i}s" opacity=".8"/>` +
      (X(r[1]) - x0 > 110 ? `<text x="${(X(r[1]) - 8).toFixed(1)}" y="${y + 18}" text-anchor="end" class="sv-n" style="fill:#fff">${r[1].toFixed(1)} ms</text>`
        : `<text x="${(Math.max(x0 + 2, X(r[1])) + 6).toFixed(1)}" y="${y + 18}" class="sv-n">${r[1] < 0.1 ? r[1].toFixed(3) : r[1].toFixed(1)} ms</text>`);
  });
  b += `<line x1="${X(8)}" y1="24" x2="${X(8)}" y2="200" class="sv-l-bad" stroke-dasharray="6 4" style="stroke-width:2"/>` + S.text(X(8) - 4, 20, '125 Hz：每拍 8 ms', 'sv-s bad', 'end');
  return S.svg(560, 226, b, '每次算一个控制指令要多久（对数坐标）');
}

/* ---------- page 8: Sun et al. 2022 (T-RO), NMPC vs differential-flatness-based control ---------- */
const figSun = (() => {
  const bar = (x, v, vmax, h0, cls, d, lab) => { const hgt = v / vmax * h0; return pop(`<rect x="${x}" y="${(210 - hgt).toFixed(1)}" width="34" height="${hgt.toFixed(1)}" rx="3" class="sv-fill-${cls}" opacity=".85"/>` + S.text(x + 17, 204 - hgt, lab, 'sv-n'), d); };
  let b = S.text(150, 22, '实机 16 条轨迹，平均位置误差（m）', 'sv-t') + `<line x1="20" y1="210" x2="290" y2="210" class="sv-l-soft"/>`;
  [['不带 INDI', 0.473, 0.982], ['带 INDI 内环', 0.102, 0.122]].forEach(([lab, a, c], i) => {
    const x = 40 + i * 130;
    b += bar(x - 6, a, 1, 160, 'acc', 0.3 + i * 0.3, a.toFixed(3)) + bar(x + 46, c, 1, 160, 'b', 0.4 + i * 0.3, c.toFixed(3)) + S.text(x + 37, 230, lab, 'sv-s');
  });
  b += S.text(450, 22, '仿真，延迟 50 ms：崩溃率', 'sv-t') + `<line x1="360" y1="210" x2="540" y2="210" class="sv-l-soft"/>`;
  b += bar(400, 66.7, 100, 160, 'acc', 1.0, '66.7%') + bar(470, 5.3, 100, 160, 'b', 1.1, '5.3%') + S.text(417, 230, 'NMPC', 'sv-s') + S.text(487, 230, '平坦', 'sv-s');
  b += `<rect x="40" y="246" width="12" height="12" rx="2" class="sv-fill-acc"/>` + S.text(58, 256, '非线性 MPC', 'sv-s', 'start') + `<rect x="150" y="246" width="12" height="12" rx="2" class="sv-fill-b"/>` + S.text(168, 256, '微分平坦控制（第 12、13 章）', 'sv-s', 'start');
  return S.svg(560, 266, b, 'Sun 等 2022：NMPC 与微分平坦控制的比较');
})();

/* ---------- page 9: relation to other chapters ---------- */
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

/* ---------- page 10: where MPC runs (companion computer -> PX4 rate loop) ---------- */
const figArch = S.svg(560, 150,
  `<rect x="6" y="20" width="250" height="118" rx="10" class="sv-box b"/>` + S.text(131, 40, '机载电脑', 'sv-s b') +
  pop(S.box(20, 52, 222, 72, 'MPC', '预测 + 优化，几十到 125 Hz', 'hl'), 0.2) +
  `<rect x="330" y="20" width="224" height="118" rx="10" class="sv-box px"/>` + S.text(442, 40, '飞控板上的 PX4', 'sv-s warn') +
  pop(S.box(344, 52, 196, 72, '角速度环 → 电机', '几百 Hz（第 6、8 章）'), 0.6) +
  `<line x1="242" y1="88" x2="342" y2="88" pathLength="1" class="sv-l-acc draw" style="--d:.4s;stroke-width:2.5" marker-end="url(#AH-acc)"/>` + S.text(292, 80, 'CTBR', 'sv-s acc') +
  `<polyline points="442,138 442,146 131,146 131,140" class="sv-l-soft" stroke-dasharray="4 3" style="fill:none" marker-end="url(#AH-soft)"/>` + S.text(292, 142, '状态估计', 'sv-s'),
  'MPC 在机载电脑上算 CTBR，PX4 只跑最里面的角速度环');

/* ---------- page 10 (ours): benchmark bars ---------- */
const BM = [['se3', 31.7, 98.9], ['indi', 37.3, 96.6], ['l1', 37.1, 84.7], ['nfc', 34.0, 91.3], ['mpc', 22.8, 104.1]];
const figBench = (() => {
  let b = S.text(10, 18, '整定后测试误差（mm，越低越好）：左 core（分布内） · 右 stress（分布外）', 'sv-s', 'start');
  BM.forEach((m, i) => {
    const y = 34 + i * 30, isM = m[0] === 'mpc';
    b += S.text(70, y + 15, m[0], isM ? 'sv-t' : 'sv-s', 'end') +
      `<rect x="80" y="${y}" width="${(m[1] * 4).toFixed(1)}" height="20" rx="3" class="sv-fill-${isM ? 'acc' : 'b'}" opacity=".8"/>` + S.text(86 + m[1] * 4, y + 15, m[1].toFixed(1), 'sv-s', 'start') +
      `<rect x="330" y="${y}" width="${(m[2] * 1.6).toFixed(1)}" height="20" rx="3" class="sv-fill-${isM ? 'bad' : 'b'}" opacity=".7"/>` + S.text(336 + m[2] * 1.6, y + 15, m[2].toFixed(1), 'sv-s', 'start');
  });
  return S.svg(560, 190, b, '整定后 MPC：分布内误差最低，分布外最差');
})();

/* ---------- formulas ---------- */
const TX_J = 'J = \\sum_{k=0}^{N-1} \\Big[\\, \\qc{err}{warn}{(x_k - x_{\\text{ref},k})^2} + \\qc{eff}{b}{R\\,u_k^2} \\Big] + \\qc{term}{acc}{V_f(x_N)}';
const TX_LIN = '\\qc{nl}{acc}{a = g\\tan\\theta} \\qquad \\text{线性化：} \\qc{lin}{b}{a \\approx g\\,\\theta}';
const TX_OCP = '\\min_{u_0,\\dots,u_{N-1}} J \\quad \\text{约束：} \\; x_{k+1} = f(x_k, u_k),\\;\\; u_{\\min} \\le u_k \\le u_{\\max},\\;\\; x_k \\in \\mathcal{X}';

const Tw = 2.74 * K.g, Tmax = 1.95 * Tw, T30 = Tw / Math.cos(K.rad(30));
const brakeT = FL.vmax / AM + TAU;                                   /* time to stop from the default run's top speed (+ lag) */

el.innerHTML = `
<style>
.c16-gl { font-size: 14.5px; line-height: 1.65; max-width: 74ch; margin: 8px 0; padding: 6px 12px; border-left: 3px solid var(--accent);
  background: var(--tint); border-radius: 0 8px 8px 0 }
.c16-gl::before { content: "名词"; display: inline-block; font: 600 11.5px/1.6 var(--f-mono); color: var(--accent); margin-right: 8px; letter-spacing: .06em }
.c16-gl.leg::before { content: "符号" }
.c16-gl b { color: var(--accent) }
</style>
<div id="hook"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>MPC 每一拍在做什么？为什么算出一整串动作，却只执行第一步？</li>
<li>推力上限、倾角上限、墙：MPC 怎么遵守？PID 为什么做不到？</li>
<li>预测看多远合适？一拍只有 8 ms，算得过来吗？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c4">第 4 章</a> 动力学模型 · <a href="#c7">第 7 章</a> 反馈与 PID · <a href="#c10">第 10 章</a> LQR（误差 + 力气的账）· <a href="#c13">第 13 章</a> 参考轨迹 · <a href="#c14">第 14 章</a> 扰动估计</p>
<p><b>先打个比方：</b>开车看到前面有弯，你会在脑子里“预演”几种打方向、踩刹车的方式，挑一个最舒服又不出界的，先打一点方向；过一秒，路况变了，再预演一次。<b>模型预测控制</b>（Model Predictive Control，简称 MPC）就是把这件事交给计算机：用模型预演，用代价打分，用约束排除犯规的动作。第 7 章的 PID 只看“现在”的误差，不会往前看。</p>
<p><b>和第 10 章的关系：</b>第 10 章的 LQR 用“误差 + 力气”的账一次算出增益，但它不知道上限、一直看到无穷远。它的最后一页说过：<a href="#c10-10">MPC = LQR + 约束 + 有限视界</a>。这一章把这句话一样一样展开。</p>

<h2>先预测，再行动</h2>
<p class="lead1">MPC 每一拍：预测一把未来，挑最好的一串，只走第一步。</p>
${gl('<b>本章的例子</b>：飞机从 0 m 静止出发，要停在 2.8 m 处，3 m 处是一堵墙；它只能前后倾斜（最多 30°）来加速、刹车。<b>预测时域</b>（也叫视界）：往前预测多长时间，这里 1.5 s。<b>约束</b>：不许违反的规矩，这里是“倾角不超过 30°”和“不能撞墙”。为了看得清楚，候选动作是穷举的：倾角分 11 档，1.5 秒分 3 段，每段选一档，共 11 × 11 × 11 = 1331 串。')}
<div id="stFan"></div>
<p>每一拍只执行最前面的一小段、然后用新测量从头再算，这叫<b>滚动时域</b>：像开车时视线一直往前挪。因为每拍都重新测量，MPC 也是一种反馈。</p>
${K.more('数学写法：每一拍解一个优化问题', `<div class="formula">${tex(TX_OCP)}</div>
<p>读法：在所有可能的动作序列 u<sub>0</sub> … u<sub>N−1</sub> 里，找总代价 J 最小的那一串；它必须满足模型方程（第 4 章的 f，从 x<sub>k</sub> 推出 x<sub>k+1</sub>）、动作上下限（推力、倾角）和状态约束（集合 𝒳，比如“不能越过墙”）。N 叫<span class="term">预测时域</span>（往前看几步）。解出来只用 u<sub>0</sub>，下一拍用新的测量再解一次，这叫<span class="term">滚动时域</span>（receding horizon）。</p>
<p>为什么只执行第一步：模型总有误差，路上也会有新情况（风、碰撞）。每一拍用最新测量重算，等于加上了第 7 章的<b>反馈</b>。图里只画了 1331 串中的一部分；真实的 MPC 不穷举，用数值优化直接求出最好的一串（见“8 毫秒内算得完吗”）。</p>`)}

<h2>代价：误差加力气</h2>
<p class="lead1">代价 = 离目标多远 + 用了多大力气；权重 R 是两者的“汇率”。</p>
<div class="formula" id="fxJ">${tex(TX_J)}</div>
${gl('<b>Σ</b>（读作 sigma）：把 k = 0 到 N−1 每一步的值加起来 · <b>x<sub>k</sub></b> 预测的第 k 步位置 · <b>x<sub>ref,k</sub></b> 那一刻的目标位置（这里一直是 2.8 m）· <b>u<sub>k</sub></b> 第 k 步的动作（倾角对应的加速度）· <b>R</b> 力气的权重 · <b>V<sub>f</sub></b> 终点代价：替“视界以外的未来”打分，比如到终点还带着速度就要罚分 · 平方让偏左偏右都算正的代价', 1)}
<p>这本账和<a href="#c10-5">第 10 章 LQR</a> 的“误差 + 力气”是同一本：LQR 一直加到无穷远、没有上限；MPC 只加有限的 N 步，再用终点代价补上后面。没有约束、视界无穷长时，MPC 的解就是 LQR 那个固定增益。</p>
<div id="costbox"></div>
${K.more('展开：实验里的具体数', `<p>跟踪轨迹时，x<sub>ref,k</sub> 就是第 13 章的参考轨迹；u<sub>k</sub> 的单位是 m/s²。</p>
<p>实验里每一小步的代价是（位置误差² + R × 动作²）× 步长，终点代价 = 0.6 × 终点误差² + 0.15 × 终点速度²。整个闭环飞 6 秒，到达目标 95% 所用的时间：R = 0.002 时 ${f2(RR[0].t95)} s，R = 0.02 时 ${f2(RR[1].t95)} s，R = 0.2 时 ${f2(RR[2].t95)} s；∫u²dt（用掉的“力气”）分别是 ${f2(RR[0].E, 1)}、${f2(RR[1].E, 1)}、${f2(RR[2].E, 1)}。</p>
<p>和第 7 章的关系：PID 的增益也在“误差”和“动作”之间取舍，但只能间接地调；MPC 和 LQR（线性二次调节器）一样，把取舍直接写成权重。第 10 章的 LQR 账里位置误差和速度误差各有一个权重 q₁、q₂；这里只罚位置（相当于 q₁ = 1、q₂ = 0），速度只在终点代价里罚。</p>`)}

<h2>用数字走一遍</h2>
<p class="lead1">把第一拍拆开：1331 串怎么推演、怎么打分、怎么淘汰，执行一小段以后又怎么重算。</p>
<div id="walk12"></div>

<h2>约束写进问题里</h2>
<p class="lead1">犯规的动作根本不在菜单上，会撞墙的未来直接出局。</p>
<div id="tlCon"></div>
<div id="prCon"></div>
${K.more('展开：PID 为什么做不到、这个比较公平吗', `<p><b>PID 只能事后削顶。</b>PID 先按当前误差算出一个动作，太大就截断到上限（第 7 章的饱和与积分饱和）。它不知道墙在哪，也不知道“现在全速冲，过一会儿刹不住”。MPC 在算动作之前就把这些写进了问题。</p>
<p><b>公平吗？</b>这里 PD 的阻尼偏小（D = 0.9√P），所以会冲过头；我们试了 P = 1 到 12，这个阻尼下都会撞。阻尼调大的 PD 也可以不撞，但那是靠调参“间接”避开；MPC 是把“不许撞墙”直接写成约束。</p>
<p><b>推力约束的具体数：</b>示例飞机（2.74 kg，最大推力 52.4 N）倾斜 30° 还要保持高度，总推力要 ${f2(Tw)} ÷ cos30° = ${f2(T30)} N，占最大值的 ${f2(T30 / Tmax * 100, 0)}%；只靠推力算，最多能倾斜 ${f2(K.deg(Math.acos(Tw / Tmax)), 0)}° 还不掉高。PX4 的默认倾角上限是 MPC_TILTMAX_AIR = 45°（第 6 章）。</p>
<p><b>硬约束与软约束：</b>“绝不能违反”的叫硬约束；可以违反但要罚很多分的叫软约束。实际系统常把状态约束做成软约束：飞机已经被风吹到墙边时，硬约束会让问题无解，软约束仍然能给出“尽快回来”的动作。</p>
<p><b>模型错了：</b>红色虚线里真实的飞机比模型重 40%，刹车比预想的弱，MPC 照样撞墙。约束只在模型准的时候才可靠，所以常和第 14 章的扰动估计一起用。</p>`)}

<h2>动手：看多远</h2>
<p class="lead1">预测时域太短，看不到“现在不刹就来不及”；太长，每段太粗。终点代价能替短视界补上后面的账。</p>
<div id="prHor"></div>
<div id="d12"></div>

<h2>线性还是非线性</h2>
<p class="lead1">把模型拉直（线性化），优化就变得又快又稳；代价是大角度时不准。</p>
${gl('<b>线性化</b>（第 10、11 章讲过）：在悬停附近，用一条直线代替弯曲的曲线，只在那一小块附近准。这里 tanθ ≈ θ（θ 用弧度：1 弧度 ≈ 57.3°）。<b>二次规划</b>（QP）：代价是“平方和”、约束是直线（线性）的优化问题；它的代价像一只碗，只有一个最低点（数学上叫<b>凸</b>），所以求解器又快又一定找得到最好的解。')}
<div class="formula" id="fxLin">${tex(TX_LIN)}</div>
<div id="linbox"></div>
<div id="tlLin"></div>
${K.more('展开：QP、SQP、线性时变', `<p><b>线性 MPC</b>：模型在悬停或参考附近线性化，代价是二次的，约束是线性的，于是每一拍是一个<span class="term">二次规划</span>（QP）。QP 是凸问题，求解器很快，一定能找到全局最好的解。</p>
<p><b>非线性 MPC（NMPC）</b>：直接用第 4 章的非线性模型（含旋转矩阵、每个桨的推力上下限）。每一拍是一个非线性规划，常用 <span class="term">SQP</span>（序列二次规划：反复线性化、解 QP）；为了实时，通常每拍只迭代一次，从上一拍的解热启动（<span class="term">实时迭代</span>，RTI）。更准，但更费算力，也可能不收敛。</p>
<p><b>中间路线：线性时变（LTV）MPC</b>：沿着参考轨迹的每一个点分别线性化，模型随时间变，但每拍仍然只是一个 QP（没有约束时就是一次 Riccati 递推）。</p>
<p>图里的数：倾角 10° 时线性化低估 ${Math.abs(LIN[0].e).toFixed(1)}%，30° 时 ${Math.abs(LIN[1].e).toFixed(1)}%（${f2(LIN[1].li)} vs ${f2(LIN[1].nl)} m/s²），45° 时 ${Math.abs(LIN[2].e).toFixed(1)}%。</p>`)}

<h2>8 毫秒内算得完吗</h2>
<p class="lead1">125 Hz 时每拍只有 8 ms：预测和优化必须在这之前算完。</p>
<p>穷举的串数随段数爆炸（每多一段 × 11），所以真实的 MPC 用<b>数值优化</b>：从一个猜测出发，沿着“代价下降最快的方向”一步步改，几步就到最低点，计算量只随步数温和地增长。</p>
<div id="compbox"></div>
<div id="tlComp"></div>
${K.more('展开：为什么不能穷举、真实系统怎么做', `<p>穷举的数量随段数指数增长：3 段 11³ = 1331 串；6 段 11⁶ = 1 771 561 串；分成 20 步（Sun 等 2022 的 NMPC 用 20 步 × 50 ms = 1 秒视界）就是 11²⁰ ≈ 6.7 × 10²⁰ 串，永远算不完。数值优化沿着“代价下降最快的方向”走，计算量只随步数大致线性或多项式增长。</p>
<p>Sun 等 2022 的 NMPC 用 ACADO 工具箱 + qpOASES 求解器，跑在机载 NVIDIA Jetson TX2 上，平均每次约 2.7 ms，频率限制在 100 Hz；同一台电脑上微分平坦控制只要约 0.020 ms，快约 100 倍。现在常用的开源工具还有 acados（Verschueren 等 2022）。</p>
<p>省算力的常见做法：视界前密后疏（前几步步长小，后面步长大）、热启动、每拍只做一次 SQP 迭代、把 MPC 放在较慢的外环（几十到一百赫兹），里面保留 PX4 快速的角速度环（第 8 章）。</p>`)}

<h2>NMPC 对比微分平坦</h2>
<p class="lead1">同一架飞机、同样的轨迹：NMPC 更准，但更费算力，也更怕延迟。</p>
${gl('<b>NMPC</b>：用完整非线性模型的 MPC（上一页）。<b>微分平坦控制</b>（简称 DFBC）：第 13 章的平坦性算出前馈，加上第 12 章那样的几何反馈。<b>INDI 内环</b>：第 15 章的增量动态逆，用测到的角加速度补“还差多少”。<b>崩溃率</b>：仿真里飞失败（坠机或偏离太远）的比例。')}
${K.fig(figSun, '数据：Sun 等 2022（IEEE T-RO）。左：实机平均位置误差，越低越好；右：仿真加 50 ms 延迟时的崩溃率。怎么读：轨迹可行、内环好时两者差不多；轨迹逼近极限时 MPC 处理约束的本事才显出来；但它更怕延迟。')}
${K.more('展开：这篇论文比了什么、结论怎么读', `<p>S. Sun、A. Romero、P. Foehn、E. Kaufmann、D. Scaramuzza 在同一架 0.75 kg 竞速四旋翼上比较了非线性 MPC（NMPC）和<span class="term">基于微分平坦的控制</span>（DFBC：第 13 章的平坦性给出前馈，加上第 12 章那样的几何反馈），仿真加实机，速度到 20 m/s。</p>
<ul>
<li><b>实机 16 条轨迹（最快 19.4 m/s）：</b>不带内环 INDI 时平均位置误差 NMPC 0.473 m、DFBC 0.982 m（DFBC 有几条没能飞完）；加上 INDI 内环后 0.102 m 对 0.122 m，差距变得很小。</li>
<li><b>动力学上不可行的轨迹</b>（要求的加速度超过飞机能给的）：NMPC 明显更好（实机带 INDI 时 0.550 m 对 1.328 m），因为它把推力上限当约束处理，会主动“抄近路”而不是硬追。</li>
<li><b>延迟：</b>仿真里 76 条可行轨迹，加 50 ms 状态估计延迟、不带 INDI 时，NMPC 崩溃率 66.7%，DFBC 5.3%（带 INDI 时 68.0% 对 6.7%）；延迟在 30 ms 以下时 NMPC 略好。</li>
<li><b>计算：</b>NMPC 约 2.7 ms，DFBC 约 0.020 ms。</li>
</ul>
<p>怎么读：轨迹可行、内环好时，两种方法差不多；轨迹逼近极限时，MPC 处理约束的本事才显出来。注意这些数字来自他们的平台（直接发每个电机的转速指令，不经过 PX4），不能直接和别的论文或我们的仿真比较。</p>`)}

<h2>和前后章的关系</h2>
<p class="lead1">MPC 不是孤立的：模型、参考、扰动估计、内环都要用上。</p>
<div id="stRel"></div>

<h2>在真实系统里</h2>
<p class="lead1">PX4 本身没有 MPC：MPC 一般跑在机载电脑上，把指令发给 PX4。</p>
${gl('<b>机载电脑</b>（也叫伴飞电脑，companion computer）：和飞控板一起装在飞机上的一台小电脑（如 Jetson），算力比飞控板大得多。<b>CTBR</b>（第 6 章）：只给 PX4 发“总推力 + 机体角速度”的接口。')}
${K.fig(figArch, '左：机载电脑上的 MPC 每拍算出总推力和角速度（CTBR）；右：飞控板上的 PX4 只把它们变成电机指令；虚线：PX4 的状态估计送回 MPC 当“新的测量”。')}
<div id="tlReal"></div>
${K.more('展开：PX4 里和这一章有关的参数', `<p><b>别被名字骗了：</b>PX4 参数前缀 <span class="mono">MPC_</span> 是 Multicopter Position Control（多旋翼位置控制，第 8 章的 P + PID 级联），不是模型预测控制。例如 <span class="mono">MPC_TILTMAX_AIR</span>（默认 45°）是位置控制允许的最大倾角。</p>
<p>MPC 放在机载电脑上时，常见的接口是 offboard 模式下发“总推力 + 机体角速度”（CTBR，第 6 章），PX4 只跑最里面的角速度环；这时 PX4 的角速度上限（<span class="mono">MC_ROLLRATE_MAX</span> / <span class="mono">MC_PITCHRATE_MAX</span> 默认 220°/s，<span class="mono">MC_YAWRATE_MAX</span> 200°/s）和推力范围就是 MPC 应该知道的输入约束。</p>`)}
${K.ours('', K.more('展开：一个公开的参考实现', `<p>Sun 等 2022 的 NMPC：ACADO + qpOASES，机载 Jetson TX2 上 100 Hz，视界 20 步 × 50 ms = 1 s，约束是每个桨的推力上下限；输出给 INDI 内环或直接给电机转速。开源的 MPC 求解框架有 acados，四旋翼的例子有苏黎世大学的 rpg_mpc / data_driven_mpc。</p>`))}

<h2>记住三件事 + 小测验</h2>
<div id="tlKey"></div>
<div id="q12"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>J. B. Rawlings, D. Q. Mayne, M. M. Diehl, 2017. <i>Model Predictive Control: Theory, Computation, and Design</i>, 2nd ed. Nob Hill Publishing. —— MPC 的标准教材（滚动时域、终点代价与稳定性、约束）。</li>
<li>S. Sun, A. Romero, P. Foehn, E. Kaufmann, D. Scaramuzza, 2022. A Comparative Study of Nonlinear MPC and Differential-Flatness-Based Control for Quadrotor Agile Flight. <i>IEEE Transactions on Robotics</i>（arXiv 2109.01365）。—— 本章“NMPC 对比微分平坦”一页的数据。</li>
<li>D. Hanover, P. Foehn, S. Sun, E. Kaufmann, D. Scaramuzza, 2022. Performance, Precision, and Payloads: Adaptive Nonlinear MPC for Quadrotors. <i>IEEE Robotics and Automation Letters</i>（arXiv 2109.04210）。—— 把 L1 自适应（第 15 章）加进 NMPC。</li>
<li>G. Torrente, E. Kaufmann, P. Foehn, D. Scaramuzza, 2021. Data-Driven MPC for Quadrotors. <i>IEEE Robotics and Automation Letters</i> 6(2):3769–3776。—— 用高斯过程学模型误差，放进 MPC。</li>
<li>R. Verschueren 等, 2022. acados — a modular open-source framework for fast embedded optimal control. <i>Mathematical Programming Computation</i>。—— 常用的开源 NMPC 求解框架。</li>
</ul>
<p class="credits"><b>素材来源：</b>封面 3D 模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）。图标：Tabler Icons（MIT）。公式排版：KaTeX（MIT）。本章图表均由页面代码现场计算绘制。</p>`;

if (K.texAll) K.texAll(el);

/* ---------- page 0: cover ---------- */
if (K.hook) K.hook(el.querySelector('#hook'), {
  title: '第 16 章 · 模型预测控制 MPC',
  lead: '先算好几秒后的未来，再决定现在这一下。',
  stats: [{ v: 1331, unit: '串', label: '每拍比较的未来（本章实验）' }, { v: 0.1, unit: 's', dec: 1, label: '多久重算一次' }, { v: 8, unit: 'ms', label: '125 Hz 时每拍的计算预算' }],
  visual: 'x500' });

const stage = (sel, o) => K.stage ? K.stage(el.querySelector(sel), o) : (el.querySelector(sel).innerHTML = K.fig(o.svg, ''));

/* ---------- page 1: the receding-horizon stage ---------- */
stage('#stFan', { title: '一拍里发生了什么', svg: figFan, steps: [
  { t: '<b>测</b>：现在在 0 m、静止（第 5 章的状态估计给出）。', on: '.f-now' },
  { t: '<b>预测</b>：用第 4 章的模型，把每串候选动作往前推 1.5 s。', on: '.f-fan', draw: '.f-fan polyline' },
  { t: `<b>出局</b>：预测会撞墙的直接淘汰（1331 串里 ${P0.crash} 串）。这就是约束。`, on: '.f-bad', draw: '.f-bad polyline' },
  { t: `<b>挑最好</b>：剩下的按“误差 + 力气”打分，${seq(P0.bp)} 代价最低。`, on: '.f-best', draw: '.f-best polyline', dot: '.f-best polyline' },
  { t: '<b>只走第一段</b>：执行 0.1 s 就扔掉其余，用新测量从头再算。', on: ['.f-exec', '.f-next'], draw: '.f-next polyline', dot: '.f-exec polyline' },
] });

/* ---------- page 2: cost with three weights ---------- */
{
  const box = el.querySelector('#costbox');
  const fig = K.h(`<figure class="svgfig narrow">${COST[0].svg}<figcaption></figcaption></figure>`);
  box.appendChild(fig);
  const cap = fig.querySelector('figcaption');
  const set = v => {
    const i = +v, c = COST[i];
    fig.querySelector('svg').outerHTML = c.svg;
    cap.innerHTML = `误差 <b>${f2(c.r.Je)}</b> + 力气 <b>${f2(c.r.Ju)}</b> + 终点 <b>${f2(c.r.Jt)}</b> = <b>${f2(c.r.J)}</b>；闭环到达 95% 用时 <b>${f2(RR[i].t95)} s</b>。`;
    if (K.link) { if (box._lk) box._lk.clear(); box._lk = K.link(el.querySelector('#fxJ'), { err: '.c-err', eff: '.c-eff', term: '.c-term' }); }
  };
  K.seg(K.box(box, 'controls'), { label: '力气的权重 R', options: [['0', '0.002（默认）'], ['1', '0.02'], ['2', '0.2（很省力）']], value: '0', on: set });
  set('0');
}

/* ---------- page 3: walkthrough ---------- */
K.steps(el.querySelector('#walk12'), { title: '实验里的 MPC 第一次规划：从 0 m 静止出发，目标 2.8 m，墙在 3 m，预测 1.5 s', steps: [
  { svg: setupFig(), t: `倾角只能在 ±30° 内选 11 档；1.5 秒分 3 段，每段选一档，一共 <b>${LV ** 3}</b> 串动作。每一串都用模型往前推演。` },
  { svg: candFig(1), t: `挑 6 串看看。A、B 一直往前冲或不刹够，会撞墙；F 不动，代价 <b>${f2(CANDS[5].r.J)}</b>（一直离目标 2.8 m）；E 动作太小，到不了。` },
  { svg: candFig(2), t: `撞墙的直接出局（<b>${P0.crash}</b> 串）。剩下的里代价最低的是 ${seq(P0.bp)}（代价 <b>${f2(P0.best)}</b>）：先全力前倾，再放平，最后全力后仰刹车。` },
  { svg: execFig(), t: `只执行第一段（前倾 30°）的头 0.1 秒。之后位置 <b>${f2(pl1.s.x, 3)} m</b>、速度 <b>${f2(pl1.s.v)} m/s</b>。剩下的计划扔掉。` },
  { svg: replanFig(pl1, FL.plans[0], 't = 0.1 s 重新规划（位置 m）', '灰色虚线：上一次的计划'), t: `用新状态从头再算 1331 串，<b>${pl1.p.crash}</b> 串会撞墙。新的最好一串是 ${seq(pl1.p.bp)}，后半段和上次不一样：每次只信第一段。` },
  { svg: replanFig(pl10, null, `t = ${f2(pl10.t, 1)} s 重新规划（位置 m）`, '红线：“不刹车”的候选'), t: `${f2(pl10.t, 1)} 秒时已到 ${f2(pl10.s.x)} m、速度 ${f2(pl10.s.v)} m/s。<b>${pl10.p.crash}</b> 串都会撞墙，最好一串第一段后仰 ${f2(-degOf(pl10.p.bp[0]), 0)}°：提前刹车。` },
  { svg: wholeFig(), t: `一共重新规划了 <b>${FL.plans.length}</b> 次，最远到 <b>${f2(FL.xmax)} m</b>，没撞墙，最后停在 ${f2(FL.x)} m。` },
] });

/* ---------- page 4: constraints ---------- */
if (K.tiles) K.tiles(el.querySelector('#tlCon'), [
  { icon: 'adjustments', title: '输入约束', text: '倾角 ≤ 30°、推力 0–52.4 N：菜单里根本没有犯规的动作。', span: [1, 1] },
  { icon: 'alert-triangle', title: '状态约束', text: '不能越过墙：预测会撞墙的候选直接出局。', span: [1, 1] },
  { icon: 'x', title: 'PID 呢？', text: '只看现在的误差；算出来太大，才截到上限。它不知道墙在哪。', span: [1, 1] },
]);
if (K.predict) K.predict(el.querySelector('#prCon'), { q: 'PD 和 MPC 的倾角都限 30°，从 0 m 出发去 2.8 m，墙在 3 m。谁会撞墙？',
  options: ['只有 PD', '只有 MPC', '两个都撞', '都不撞'], answer: 0,
  hint: '30° 的刹车能力有限。谁会提前算到“现在不刹就来不及”？',
  reveal: box => { box.innerHTML = K.fig(figCon, `PD 在 ${f2(RPD.tHit)} s 撞墙；MPC 提前刹车，最远 ${f2(FL.xmax)} m。但模型错了（实际重 40%），MPC 也在 ${f2(RW.tHit)} s 撞墙。`); } });
else el.querySelector('#prCon').innerHTML = K.fig(figCon, '');

/* ---------- page 5: horizon demo ---------- */
const d = K.demo(el.querySelector('#d12'), '动手', '靠墙停车：预测看多远',
  '① 先看默认 1.5 s：飞机提前刹车，停在橙色目标线。② 把“预测时域”拉到 0.1 s：它畏手畏脚、半天到不了；拉到 3 s：动作太粗、到得慢。③ 把“终点代价”选“无”、时域设 0.3 s：看“撞墙候选”格变红、飞机撞墙。④ 模型选“错了”：预测准不准决定约束靠不靠得住。');
const cA = K.canvas(d, 0.13, 120), cB = K.canvas(d, 0.3, 220);
if (K.glow) K.glow(cB);
const tl = K.telemetry ? K.telemetry(d, [
  { key: 'H', label: '预测时域', unit: 's', fmt: v => v.toFixed(2) },
  { key: 'bad', label: '撞墙候选', unit: '/ 1331', fmt: v => v.toFixed(0), warn: v => v > 1300 ? 'bad' : v > 600 ? 'warn' : '' },
  { key: 'ms', label: '本次规划耗时', unit: 'ms', fmt: v => v.toFixed(2), bar: [0, 8], warn: v => v > 8 ? 'bad' : v > 4 ? 'warn' : 'ok' },
  { key: 'gap', label: '离墙', unit: 'cm', fmt: v => v.toFixed(0), warn: v => v < 1 ? 'bad' : v < 10 ? 'warn' : '' },
  { key: 'st', label: '状态', unit: '' },
]) : null;
const ctl = K.box(d, 'controls');
const sH = K.slider(ctl, { id: 'c16-h', label: '预测时域 H', min: 0.1, max: 3, step: 0.05, value: 1.5, fmt: v => v.toFixed(2) + ' s', on: () => restart() });
const sT = K.slider(ctl, { id: 'c16-t', label: '目标位置（墙在 3 m）', min: 1.5, max: 2.95, step: 0.05, value: 2.8, fmt: v => v.toFixed(2) + ' m', on: () => restart() });
const sgTerm = K.seg(ctl, { label: '终点代价', options: [['1', '有'], ['0', '无']], value: '1', on: () => restart() });
const sgWrong = K.seg(ctl, { label: '模型', options: [['0', '准'], ['1', '错了（实际重 40%）']], value: '0', on: () => restart() });
K.btn(K.box(ctl, 'btnrow'), '重新出发', () => restart(), 'primary');
const ro = tl ? null : K.box(d, 'readout');
let Q, t, hb = K.buf(8), mpcT, ua, plan = null, lastMs = 0, crashT = null;
const fanSel = (i, j, k) => j % 5 === 0 && k % 5 === 0;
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
if (K.predict) K.predict(el.querySelector('#prHor'), { q: '把预测时域缩到 0.3 s，并且去掉终点代价（不再给“视界以外”打分）。MPC 会怎样？',
  options: ['更稳，停得更准', '撞墙：等它看见墙，已经刹不住了', '一动不动', '算不出来，报错'], answer: 1,
  hint: `刹车要时间：从约 ${f2(FL.vmax, 1)} m/s 用 30° 刹停要 ${f2(brakeT, 2)} s（含 0.12 s 延迟）。0.3 s 的视界看得见吗？`,
  reveal: `对：0.3 s 的视界里“撞墙”还看不见，等看见时所有候选都会撞。下面的实验已经设成 H = 0.3 s、无终点代价。再打开终点代价看看：它变得畏手畏脚。`,
  onReveal: () => { sgTerm.set('0'); sH.set(0.3); } });
K.loop(dt => {
  if (!d.offsetParent) return;
  K.sub(dt, 0.005, h => {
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
  const P = K.plot(bx, 0, 0, b.w, b.h, { title: '位置（m）：实线 = 已经飞过；细线 = 这一拍预测的候选未来', x: [0, 7], y: [0, 3.3], xfmt: x => x.toFixed(0) + 's',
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
  if (tl) tl.set({ H: sH.v, bad: plan ? plan.p.crash : 0, ms: lastMs, gap, st });
  else ro.innerHTML = `<span>撞墙候选 <b>${plan ? plan.p.crash : 0}</b> / 1331</span><span>规划耗时 <b>${lastMs.toFixed(2)} ms</b></span><span>${st}</span>`;
});
K.box(d, 'assume', `<b>这个实验做了哪些简化：</b>只有前后一个方向，高度不变；倾角到加速度用 a = g·tanθ 加 0.12 s 一阶延迟近似（姿态环 + 电机合在一起）；MPC 用“枚举 11³ 种三段常值动作”代替真正的数值优化，每 0.1 s 重算一次，视界无论多长都只分 30 步；“模型错了”只模拟质量偏差。规划耗时是你的浏览器跑这 1331 串的实测时间，只用来感受量级。`);
el.querySelector('#d12').insertAdjacentHTML('beforeend', K.more('展开：实验里的数', `<p>默认（H = 1.5 s，有终点代价）：最远 ${f2(FL.xmax)} m，到 95% 用 ${f2(FL.t95)} s。有终点代价时：H = 0.1 s 畏手畏脚，6 秒后只到 ${f2(fly({ H: 0.1, xt: XT }).x)} m；H = 3 s 每段 1 秒，动作太粗，到 95% 要 ${f2(fly({ H: 3, xt: XT }).t95)} s。去掉终点代价后，H ≤ 0.6 s 都会撞墙，0.8 s 起不撞：从最高速度 ${f2(FL.vmax)} m/s 用 30° 刹停要 ${f2(FL.vmax / AM, 2)} s，再加 0.12 s 延迟约 ${f2(brakeT, 2)} s；没有终点代价时它冲得更快，刹停要更久，所以 0.6 s 的视界也还不够，看不见刹车距离。</p>
<p>终点代价的作用：替视界以外的未来打分（“到了终点还带着速度，以后要付代价”），让短视界也不至于冲过头。常见做法是用悬停时无穷时域 LQR 的代价当终点代价。</p>`));

/* ---------- page 6: linear vs nonlinear ---------- */
{
  const lb = el.querySelector('#linbox');
  lb.innerHTML = K.fig(figLin, `30° 时线性化低估 ${Math.abs(LIN[1].e).toFixed(0)}%；10° 时只差 ${Math.abs(LIN[0].e).toFixed(0)}%。`, 'narrow');
  if (K.link) K.link(el.querySelector('#fxLin'), { nl: '.l-nl', lin: '.l-lin' });
  if (K.tiles) K.tiles(el.querySelector('#tlLin'), [
    { icon: 'math-function', title: '线性 MPC', text: '每拍一个二次规划（QP）：凸、快，一定找到最好的解。', span: [1, 1] },
    { icon: 'route', title: '线性时变 MPC', text: '沿参考轨迹逐点线性化：仍是 QP，准一些。', span: [1, 1] },
    { icon: 'brain', title: '非线性 MPC（NMPC）', text: '用完整模型，每拍迭代求解：最准，最费算力。', span: [1, 1] },
  ]);
}

/* ---------- page 7: computation ---------- */
{
  const cb = el.querySelector('#compbox');
  let myMs = timePlanner();
  cb.innerHTML = K.fig(figComp(myMs), '本章的穷举在你的浏览器里只要零点几到几毫秒；但段数一多，穷举就爆炸。');
  if (K.onVisible) K.onVisible(cb, () => { myMs = timePlanner(); cb.querySelector('svg').outerHTML = figComp(myMs); }, { once: true });
  if (K.tiles) K.tiles(el.querySelector('#tlComp'), [
    { icon: 'stack-2', stat: { v: 1331, unit: '串' }, title: '3 段 × 11 档', text: '本章实验：穷举得过来。', span: [1, 1] },
    { icon: 'alert-triangle', stat: { v: 177, unit: '万串' }, title: '6 段', text: '11⁶ = 1 771 561：已经太慢。', span: [1, 1] },
    { icon: 'cpu', title: '20 步：11²⁰ ≈ 6.7 × 10²⁰', text: '所以真实 MPC 用数值优化，不穷举。', span: [1, 1] },
  ]);
}

/* ---------- page 9: relations ---------- */
stage('#stRel', { title: 'MPC 和其他章怎么接', svg: figRel, steps: [
  { t: '<b>第 4 章</b>：预测用的就是动力学模型。这一章的实验用了它的简化版 a = g·tanθ。', on: ['.r-c4', '.r-a4', '.r-mpc'], dot: '.r-a4 line' },
  { t: '<b>第 10 章</b>：代价就是 LQR 的“误差 + 力气”；MPC = LQR + 约束 + 有限视界，终点代价常直接用 LQR 的。', on: ['.r-c10', '.r-a10b', '.r-mpc'], dot: '.r-a10b line' },
  { t: '<b>第 13 章</b>：视界里每一点都要有参考，平坦性还给出参考的姿态和推力。', on: ['.r-c13', '.r-a10', '.r-mpc'], dot: '.r-a10 line' },
  { t: '<b>第 14、15 章</b>：扰动估计 d̂ 加进模型（或像积分一样作为额外状态），预测才准；L1、INDI（第 15 章）也常和 NMPC 一起用。', on: ['.r-c14', '.r-a11', '.r-mpc'], dot: '.r-a11 line' },
  { t: '<b>第 7–8 章</b>：每拍重测就是反馈；MPC 常只做外环，把 CTBR 交给 PX4 的角速度环。', on: ['.r-c8', '.r-a8', '.r-mpc'], dot: ['.r-a8 line', '.r-a8 polyline'] },
] });

/* ---------- page 10 / 11: tiles ---------- */
if (K.tiles) {
  K.tiles(el.querySelector('#tlReal'), [
    { icon: 'alert-triangle', title: 'PX4 的 MPC_ ≠ MPC', text: 'MPC_ 是多旋翼位置控制（第 8 章的级联）。', span: [1, 1] },
    { icon: 'cpu', title: '跑在机载电脑上', text: '发 CTBR 给 PX4（第 6 章），PX4 只跑角速度环。', span: [1, 1] },
    K.PUBLIC ? { icon: 'clock', stat: { v: 2.7, unit: 'ms' }, title: '一次 NMPC 求解', text: 'Sun 2022，机载 100 Hz。', span: [1, 1] }
      : { icon: 'chart-line', stat: { v: 22.8, unit: 'mm' }, title: '我们的 mpc.py', text: '整定后分布内误差最低；分布外最差（见展开）。', span: [1, 1] },
  ]);
  K.tiles(el.querySelector('#tlKey'), [
    { icon: 'refresh', title: '预测 → 打分 → 只走第一步', text: '每拍用新测量重算，所以 MPC 也是反馈。' },
    { icon: 'alert-triangle', title: '约束写进问题', text: '倾角、推力、墙：犯规的未来直接出局；PID 只能事后削顶。' },
    { icon: 'clock', stat: { v: 8, unit: 'ms' }, title: '看多远 × 算多快', text: '视界太短会短视，太长算不过来；终点代价补视界以外。' },
  ]);
}

K.quiz(el.querySelector('#q12'), 'c16', [
  { q: 'MPC 算出未来一整串最优动作以后，执行多少？', o: ['全部执行完再重新算', '只执行第一步，下一拍用新测量从头再算', '执行一半', '随机挑一步'], a: 1,
    e: '这叫滚动时域。模型和真实世界总有偏差，用最新测量重算，等于加上了反馈。选“全部执行完”的同学：那样中途出了意外（风、模型错）也不会改，就没有反馈了。' },
  { q: `走一遍里，第一次规划有 ${P0.crash} 串动作被直接排除，为什么？`, o: ['代价太高', '它们预测会越过墙，违反了状态约束', '倾角超过 30°', '计算超时'], a: 1,
    e: '撞墙的候选不论代价多低都不合格，这是状态约束。选“倾角超过 30°”的同学：倾角上限是输入约束，菜单里根本没有超过 30° 的动作，用不着排除。' },
  { q: '去掉终点代价，把预测时域缩到 0.3 s，实验里的 MPC 会？', o: ['更准', '撞墙：刹车距离在视界以外，等看见墙时已经刹不住', '原地不动', '计算量变大很多'], a: 1,
    e: `刹停要约 ${f2(brakeT, 2)} s，比 0.3 s 长。终点代价或更长的视界都能补上这一点。选“计算量变大”的同学：视界变短，算得反而更少；问题是看不见墙。` },
  { q: '把代价里“力气”的权重 R 从 0.002 调到 0.2，会怎样？', o: ['动作更猛，到得更快', '动作更温和，到得更慢', '不再遵守约束', '没有影响'], a: 1,
    e: `R 是误差和力气之间的汇率。实验里到达 95% 的时间从 ${f2(RR[0].t95)} s 变成 ${f2(RR[2].t95)} s，用掉的力气少了一大半。选“更猛”的同学：R 越大，用力越“贵”，所以 MPC 越省着用。` },
  { q: '线性 MPC 和非线性 MPC（NMPC）的主要区别是？', o: ['线性 MPC 不能处理约束', 'NMPC 用完整的非线性模型、每拍迭代求解，更准但更费算力', 'NMPC 不需要模型', '线性 MPC 只能控制高度'], a: 1,
    e: '线性 MPC 把模型线性化，每拍是一个二次规划（QP），快且一定有最优解；NMPC 用完整模型，每拍迭代求解。选“线性 MPC 不能处理约束”的同学：两者都能处理约束，区别在模型。' },
  { q: 'Sun 等 2022 比较 NMPC 和微分平坦控制，下面哪句符合他们的结果？', o: ['NMPC 在所有情况下都远好于微分平坦控制', '轨迹超出飞机能力时 NMPC 明显更好，但它约慢 100 倍，延迟大时更容易崩溃', '微分平坦控制算得更慢', '加了 INDI 内环后两者都变差'], a: 1,
    e: 'NMPC 约 2.7 ms、DFBC 约 0.020 ms；50 ms 延迟下 NMPC 崩溃率高得多；轨迹可行且加了 INDI 内环时两者差不多（0.102 m 对 0.122 m）。' },
]);
} });

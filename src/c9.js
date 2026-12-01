K.add({ id: 'c9', num: 9, title: '稳定性与带宽', sub: '稳不稳、快不快：时间常数、带宽、阻尼、延迟和稳定裕度', render(el) {
const S = K.S;
/* numbers of this chapter (recomputed in tests_basics/c9b/numbers.js with the same models):
   - first-order loop th' = K (thd - th): the attitude loop of chapter 8 (K = 8 /s, rate loop assumed instant)
   - the altitude PD of chapter 7 (m 2.74 kg, Tmax 52.4 N, motor lag 30 ms, Kp 6, Kd 4) + a pure measurement delay
   - an outer P loop (K = 8) on an inner first-order lag tau_i = 1 / (r K) */
const M = 2.74, W = M * K.g, TMAX = 1.95 * W, TAU = 0.03, H = 0.002, KATT = 8, KRATE = 25;
const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2), TWO_PI = 2 * Math.PI;
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const pop = (b, d) => `<g class="pop" style="--d:${d}s">${b}</g>`;
const tex = s => K.tex(s, { display: true });
const glow = root => { const s = root && root.querySelector ? (root.tagName === 'svg' ? root : root.querySelector('svg')) : null; if (s && K.glow) K.glow(s); };

/* ---------- plots: K.S.plot + solid traces that draw in and glow ---------- */
function plotFig(o) {
  const Wd = o.w || 600, Hp = o.ph || 250, pl = 44, pr = Wd - 8, pt = 26, pb = Hp - 26;
  const X = t => pl + (t - o.x[0]) / (o.x[1] - o.x[0]) * (pr - pl), Y = v => pb - (K.clamp(v, o.y[0], o.y[1]) - o.y[0]) / (o.y[1] - o.y[0]) * (pb - pt);
  let b = S.plot(0, 0, Wd, Hp, { title: o.title, x: o.x, y: o.y, xu: o.xu == null ? 's' : o.xu, xt: o.xt, yt: o.yt, series: o.series, hl: o.hl });
  b = b.replace(/<polyline points="([^"]*)" class="sv-l-(acc|b|bad)"\/>/g, '<polyline points="$1" pathLength="1" class="sv-l-$2 trace draw" style="--d:.2s"/>');
  return S.svg(Wd, o.h || Hp, b + (o.ann ? o.ann(X, Y) : '') + (o.extra || ''), o.label || o.title);
}
const peak = s => s.reduce((a, p) => p[1] > a[1] ? p : a, s[0]);
const settle = (s, zr, tol) => { let last = 0; s.forEach(p => { if (Math.abs(p[1] - zr) > tol) last = p[0]; }); return last; };
const overshoot = z => z >= 1 ? 0 : Math.exp(-Math.PI * z / Math.sqrt(1 - z * z)) * 100;

/* ---------- models ---------- */
/* first-order loop: step response and sine following (steady state) */
const step1 = (k, t) => 10 * (1 - Math.exp(-k * t));
const follow = (k, fHz) => { const w = TWO_PI * fHz; return { A: 1 / Math.hypot(1, w / k), ph: Math.atan(w / k) }; };
/* chapter 7's altitude loop (motor lag on/off), PD on a measurement delayed by D seconds; target 1.0 -> 1.5 m */
function altSim(kp, kd, D, dur, lag) {
  const st = { z: 1.0, vz: 0, T: W }, nd = Math.round(D / H), hist = [], out = [[0, 1]];
  for (let n = 1; n <= Math.round(dur / H); n++) {
    hist.push([st.z, st.vz]); const m = hist[Math.max(0, hist.length - 1 - nd)];
    const Tc = K.clamp(W + M * (kp * (1.5 - m[0]) - kd * m[1]), 0, TMAX);
    st.T += (Tc - st.T) * (lag ? Math.min(1, H / TAU) : 1); st.vz += (st.T / M - K.g) * H; st.z += st.vz * H;
    if (st.z < 0) { st.z = 0; if (st.vz < 0) st.vz = 0; }
    if (n % 10 === 0) out.push([n * H, st.z]);
  }
  return out;
}
/* margins of that loop: L(jw) = (kd jw + kp) e^{-jwD} / ((jw)^2 (tau jw + 1)); frequency sweep */
function Lw(w, kp, kd, D) { return [Math.hypot(kp, kd * w) / (w * w * Math.hypot(1, TAU * w)), (Math.atan2(kd * w, kp) - w * D - Math.PI - Math.atan(TAU * w)) * 180 / Math.PI]; }
function margins(kp, kd, D) {
  let wc = null, w180 = null, p = null;
  for (let w = 0.05; w < 300; w *= 1.001) { const c = Lw(w, kp, kd, D); if (p) { if (p[0] >= 1 && c[0] < 1 && wc == null) wc = w; if (p[1] > -180 && c[1] <= -180 && w180 == null) w180 = w; } p = c; }
  const pm = 180 + Lw(wc, kp, kd, D)[1];
  return { wc, pm, dm: pm * Math.PI / 180 / wc, w180, gm: w180 ? 1 / Lw(w180, kp, kd, D)[0] : Infinity };
}
/* outer P (gain k) on an inner first-order lag ti: th' = w, w' = (k (thd - th) - w) / ti ; thd = 10 deg */
function sepSim(k, ti, dur) { let th = 0, w = 0; const h = 0.0005, out = [[0, 0]];
  for (let n = 1; n <= Math.round(dur / h); n++) { w += (k * (10 - th) - w) / ti * h; th += w * h; if (n % 20 === 0) out.push([n * h, th]); } return out; }
/* shower: valve u' = k (40 - T), the head gets the valve's water 2 s later; valve between 10 and 60 C */
function shower(k, dur) { const h = 0.01, nd = 200, us = []; let u = 20; const out = [];
  for (let n = 0; n <= dur / h; n++) { us.push(u); const T = us[Math.max(0, us.length - 1 - nd)]; u = K.clamp(u + k * (40 - T) * h, 10, 60); if (n % 10 === 0) out.push([n * h, T]); } return out; }

/* ---------- page 1: ball in a bowl / on a hill / in a frictionless bowl ---------- */
const figStab = (() => {
  const C = [['s-a', 'acc', '碗底', '稳定', t => 40 * Math.exp(-3.2 * t) * Math.cos(TWO_PI * 3 * t)],
    ['s-b', 'bad', '山顶', '不稳定', t => 5 * Math.exp(3 * t) * Math.cos(TWO_PI * 3 * t)],
    ['s-c', 'b', '无摩擦的碗', '临界稳定', t => 30 * Math.cos(TWO_PI * 3 * t)]];
  let b = '';
  C.forEach(([cls, c, name, lab, dev], i) => {
    const x0 = 6 + i * 186, hill = i === 1, by = hill ? 46 : 90;
    const land = hill ? `M${x0 + 14} 120 Q${x0 + 90} -8 ${x0 + 166} 120` : `M${x0 + 14} 40 Q${x0 + 90} 160 ${x0 + 166} 40`;
    let pts = [], out = false;
    for (let k = 0; k <= 150 && !out; k++) { const t = k / 150, d = dev(t); if (Math.abs(d) > 50) { out = true; pts.push([x0 + 16 + t * 152, 214 - Math.sign(d) * 50]); } else pts.push([x0 + 16 + t * 152, 214 - d]); }
    b += g(cls, S.text(x0 + 90, 18, name + ' · ' + lab, 'sv-t') +
      `<path d="${land}" class="sv-l-${i === 2 ? 'b' : 'ink'}" style="fill:none;stroke-width:${i === 2 ? 2.5 : 2}"/>` +
      `<circle cx="${x0 + 90}" cy="${by}" r="10" class="sv-fill-${c}"/>` +
      S.arrow(x0 + 52, by, x0 + 76, by, { c: 'warn' }) + S.text(x0 + 46, by + 4, '推', 'sv-s warn', 'end') +
      `<line x1="${x0 + 16}" y1="214" x2="${x0 + 170}" y2="214" class="sv-l-grid"/><line x1="${x0 + 16}" y1="160" x2="${x0 + 16}" y2="268" class="sv-l-ink" style="stroke-width:1"/>` +
      S.text(x0 + 22, 164, '偏离', 'sv-s', 'start') + S.text(x0 + 170, 284, '时间 →', 'sv-s', 'end') +
      `<polyline points="${pts.map(p => p[0].toFixed(1) + ',' + p[1].toFixed(1)).join(' ')}" class="sv-l-${c} rsp trace" style="fill:none"/>` +
      (out ? S.text(pts[pts.length - 1][0] - 4, 160, '飞走了', 'sv-s bad', 'end') : ''));
  });
  return S.svg(560, 292, b, '碗底的球推一下会回来（稳定）；山顶的球会滚走（不稳定）；无摩擦的碗一直晃（临界稳定）');
})();

/* ---------- page 2: time constant ---------- */
function figTau(k) {
  const tau = 1 / k, pts = []; for (let t = 0; t <= 1.6001; t += 0.01) pts.push([t, step1(k, t)]);
  return plotFig({ title: '想要的倾角从 0 跳到 10°（姿态环；纵轴：倾角 °）', x: [0, 1.6], y: [0, 12], xt: [0, 0.25, 0.5, 0.75, 1, 1.5], yt: [0, 5, 6.3, 10],
    series: [{ pts, c: 'acc', label: `K = ${k} /s` }], hl: [{ v: 10, c: 'warn', label: '目标 10°' }],
    ann: (X, Y) => (tau <= 1.6 ? `<line x1="${X(tau)}" y1="${Y(0)}" x2="${X(tau)}" y2="${Y(6.32)}" class="sv-l-warn" stroke-dasharray="3 3" style="stroke-width:1.2"/><circle cx="${X(tau)}" cy="${Y(6.32)}" r="5" class="sv-fill-warn"/>` +
      S.text(X(tau) + 8, Y(6.32) + 16, `τ = ${tau.toFixed(3)} s：到 63%`, 'sv-nw', 'start') : '') +
      (3 * tau <= 1.6 ? `<circle cx="${X(3 * tau)}" cy="${Y(9.5)}" r="4" class="sv-fill-acc"/>` + S.text(X(3 * tau) + 6, Y(9.5) + 16, '3τ：95%', 'sv-s', 'start') : '') });
}

/* ---------- page 3: bandwidth (sine following + amplitude-ratio curve) ---------- */
const FREQS = [0.05, 0.1, 0.19, 0.3, 0.5, 0.7, 1, 1.27, 2, 3, 5];
const LF = f => 548 + (Math.log10(f) - Math.log10(0.05)) / 2 * 280;   /* 0.05 ... 5 Hz on a log axis */
function figBW(k, fHz) {
  const { A, ph } = follow(k, fHz), w = TWO_PI * fHz, tg = [], rs = [];
  for (let t = 0; t <= 3.0001; t += 0.005) { tg.push([t, 10 * Math.sin(w * t)]); rs.push([t, 10 * A * Math.sin(w * t - ph)]); }
  let b = S.plot(0, 0, 530, 260, { title: '目标：来回摆 ±10°（纵轴：倾角 °）', x: [0, 3], y: [-12, 12], xu: 's', yt: [-10, -5, 0, 5, 10],
    series: [{ pts: tg, c: 'warn', dash: 1, label: '目标' }, { pts: rs, c: 'acc', label: '实际' }] });
  b = b.replace(/<polyline points="([^"]*)" class="sv-l-acc"\/>/, '<polyline points="$1" class="sv-l-acc trace"/>');
  /* right panel: share of the swing that is followed, vs frequency (log axis) */
  const Yr = v => 226 - v * 190, bw = k / TWO_PI;
  let r = `<rect x="548" y="36" width="280" height="190" class="sv-box"/>` + S.text(548, 15, '跟上的幅度', 'sv-t', 'start') +
    [0, 0.5, 0.71, 1].map(v => `<line x1="548" y1="${Yr(v)}" x2="828" y2="${Yr(v)}" class="sv-l-grid"/>` + S.text(544, Yr(v) + 4, Math.round(v * 100) + '%', 'sv-s', 'end')).join('') +
    [0.1, 0.3, 1, 3].map(f => S.text(LF(f), 244, f + ' Hz', 'sv-s')).join('') + S.text(828, 258, '目标频率（对数刻度）→', 'sv-s', 'end');
  let cv = []; for (let e = -1.301; e <= 0.7; e += 0.02) { const f = Math.pow(10, e); cv.push([LF(f), Yr(follow(k, f).A)]); }
  r += `<polyline points="${cv.map(p => p[0].toFixed(1) + ',' + p[1].toFixed(1)).join(' ')}" class="sv-l-acc trace"/>`;
  if (bw >= 0.05 && bw <= 5) r += `<line x1="${LF(bw)}" y1="36" x2="${LF(bw)}" y2="226" class="sv-l-b" stroke-dasharray="4 4" style="stroke-width:1.2"/>` + S.text(LF(bw) + (bw > 1 ? -6 : 6), bw > 1 ? 212 : 56, `带宽 ${f2(bw)} Hz`, 'sv-nb', bw > 1 ? 'end' : 'start');
  r += `<circle cx="${LF(fHz)}" cy="${Yr(A)}" r="6" class="sv-fill-warn"/>`;
  return S.svg(840, 262, b + r, '左：目标和实际倾角；右：跟上的幅度随目标频率下降');
}

/* ---------- page 4: damping (chapter 7's PD, Kp 6) ---------- */
function figDamp(kd, lag) {
  const s = altSim(6, kd, 0, 6, lag), pk = peak(s), z = kd / (2 * Math.sqrt(6));
  const ZX = v => 60 + Math.min(v, 2) / 2 * 500;
  const ruler = `<line x1="60" y1="286" x2="560" y2="286" class="sv-l-ink" style="stroke-width:1"/>` +
    [[0, '一直晃'], [0.4, '过冲 25%'], [0.7, '5%'], [1, '刚好不冲'], [1.6, '慢吞吞']].map(([v, t]) => `<line x1="${ZX(v)}" y1="281" x2="${ZX(v)}" y2="291" class="sv-l-ink" style="stroke-width:1"/>` + S.text(ZX(v), 306, `${v}`, 'sv-s') + S.text(ZX(v), 274, t, 'sv-s')).join('') +
    S.text(12, 290, 'ζ', 'sv-t', 'start') + `<polygon points="${ZX(z)},284 ${ZX(z) - 7},${296} ${ZX(z) + 7},${296}" class="sv-fill-b"/>`;
  return plotFig({ title: '第 7 章的 P + D：从 1.0 m 飞到 1.5 m（纵轴：高度 m）', x: [0, 6], y: [0.4, 2.6], xt: [0, 1, 2, 3, 4, 5, 6], yt: [0.5, 1, 1.5, 2, 2.5], h: 312,
    series: [{ pts: s, c: 'b', label: `Kd ${kd}` }], hl: [{ v: 1.5, c: 'warn', label: '目标' }],
    ann: (X, Y) => (pk[1] > 1.51 ? `<circle cx="${X(pk[0]).toFixed(1)}" cy="${Y(pk[1]).toFixed(1)}" r="5" class="sv-fill-bad"/>` + S.text(X(pk[0]) + 6, Y(pk[1]) - 10, `最高 ${f2(pk[1])} m`, 'sv-s bad', 'start') : ''),
    extra: ruler });
}

/* ---------- page 5: shower ---------- */
const shF = shower(0.9, 40), shS = shower(0.3, 40);
const figShower = (() => {
  const P0 = 300, P1 = 592, PX = t => P0 + t / 40 * (P1 - P0), PY = v => 250 - v / 70 * 210;
  const pipe = [[60, 262], [60, 60], [200, 60], [200, 92]];
  let b = g('sh-valve', `<circle cx="60" cy="262" r="15" class="sv-box"/>` + `<line x1="60" y1="262" x2="71" y2="252" class="sv-l-warn" style="stroke-width:3"/>` + S.text(84, 266, '阀门：人手拧', 'sv-s', 'start')) +
    g('sh-pipe', `<polyline points="${pipe.map(p => p.join(',')).join(' ')}" class="sv-l-b" style="fill:none;stroke-width:7;stroke-linejoin:round;opacity:.35"/>` +
      `<polyline points="${pipe.map(p => p.join(',')).join(' ')}" class="sv-l-b pipe" style="fill:none;stroke-width:1.5"/>` +
      S.text(72, 160, '水管：水要走 2 秒', 'sv-s b', 'start')) +
    g('sh-head', `<path d="M180 92 L220 92 L212 104 L188 104 Z" class="sv-fill-ink"/>` +
      [186, 196, 206, 214].map((x, i) => `<line x1="${x}" y1="110" x2="${x - 4 + i * 2}" y2="${132 + (i % 2) * 8}" class="sv-l-b" stroke-dasharray="3 4"/>`).join('') +
      `<circle cx="200" cy="176" r="12" class="sv-box"/><line x1="200" y1="188" x2="200" y2="232" class="sv-l-ink" style="stroke-width:2"/>` +
      S.text(216, 214, '人：冷还是烫', 'sv-s', 'start')) +
    `<rect x="${P0}" y="40" width="${P1 - P0}" height="210" class="sv-box"/>` +
    [20, 60].map(v => `<line x1="${P0}" y1="${PY(v)}" x2="${P1}" y2="${PY(v)}" class="sv-l-grid"/>` + S.text(P0 - 6, PY(v) + 4, v + '°', 'sv-s', 'end')).join('') +
    [0, 10, 20, 30].map(t => S.text(PX(t), 266, t + 's', 'sv-s')).join('') + S.text(P0, 28, '人感觉到的水温（°C）', 'sv-t', 'start') +
    `<line x1="${P0}" y1="${PY(40)}" x2="${P1}" y2="${PY(40)}" class="sv-l-warn" stroke-dasharray="5 4"/>` + S.text(P0 - 6, PY(40) + 4, '想要 40°', 'sv-s warn', 'end') +
    S.text(P1, 28, '性急', 'sv-s bad', 'end') + `<line x1="${P1 - 52}" y1="24" x2="${P1 - 34}" y2="24" class="sv-l-bad"/>` +
    S.text(P1 - 62, 28, '耐心', 'sv-s acc', 'end') + `<line x1="${P1 - 114}" y1="24" x2="${P1 - 96}" y2="24" class="sv-l-acc" style="stroke-width:2.6"/>` +
    g('sh-bad', `<polyline points="${shF.map(p => PX(p[0]).toFixed(1) + ',' + PY(p[1]).toFixed(1)).join(' ')}" class="sv-l-bad trace" style="fill:none"/>`) +
    g('sh-ok', `<polyline points="${shS.map(p => PX(p[0]).toFixed(1) + ',' + PY(p[1]).toFixed(1)).join(' ')}" class="sv-l-acc trace" style="fill:none;stroke-width:2.6"/>`);
  return S.svg(600, 280, b, '洗澡水：阀门拧了，水要 2 秒后才到；拧得太猛就忽冷忽热');
})();

/* ---------- page 7: margins vs delay, and delay margin vs gain ---------- */
const DLS = [], GMS = [];
for (let d = 0; d <= 0.3001; d += 0.005) { const m = margins(6, 4, d); DLS.push([d * 1000, Math.min(m.gm, 7)]); }
for (let k = 0.5; k <= 3.0001; k += 0.05) { const m = margins(6 * k, 4 * k, 0); GMS.push([k, m.dm * 1000]); }
const MSEL = { 0: margins(6, 4, 0), 50: margins(6, 4, 0.05), 100: margins(6, 4, 0.1), 200: margins(6, 4, 0.2) };
function figMargin(dms) {
  const m = MSEL[dms];
  const left = S.plot(0, 0, 410, 250, { title: '增益最多还能放大几倍', x: [0, 300], y: [0, 7], xu: '', xt: [0, 100, 200, 300], yt: [0, 1, 2, 4, 6],
    series: [{ pts: DLS, c: 'acc' }] }) +
    `<rect x="44" y="${26 + (7 - 1) / 7 * 198}" width="358" height="${1 / 7 * 198}" class="sv-fill-bad" opacity=".14"/>` + S.text(396, 216, '低于 1 倍：已经在晃', 'sv-s bad', 'end') +
    S.text(223, 268, '额外的测量延迟（ms）', 'sv-s');
  const X1 = d => 44 + d / 300 * 358, Y1 = v => 224 - Math.min(v, 7) / 7 * 198;
  const mark = `<circle cx="${X1(dms)}" cy="${Y1(Math.min(m.gm, 7))}" r="6" class="sv-fill-warn"/>` + (isFinite(m.gm) ? S.text(X1(dms) + 9, Y1(m.gm) - 6, `× ${f1(m.gm)}`, 'sv-nw', 'start') : S.text(X1(110), Y1(5.6), '0 ms：无穷倍', 'sv-nw', 'start') + S.text(X1(110), Y1(5.6) + 18, '（不加延迟时，只加增益不会晃）', 'sv-s', 'start'));
  const right = `<g transform="translate(430 0)">` + S.plot(0, 0, 410, 250, { title: '还能再忍的延迟（ms）', x: [0.5, 3], y: [0, 450], xu: '', xt: [0.5, 1, 2, 3], yt: [0, 100, 200, 300, 400],
    series: [{ pts: GMS, c: 'b' }] }) + S.text(223, 268, '两个增益一起乘的倍数（1 = 第 7 章）', 'sv-s') +
    `<circle cx="${44 + (1 - 0.5) / 2.5 * 358}" cy="${224 - 262 / 450 * 198}" r="5" class="sv-fill-b"/>` + S.text(44 + 0.5 / 2.5 * 358 + 8, 224 - 262 / 450 * 198 - 8, '262 ms', 'sv-nb', 'start') +
    `<circle cx="${44 + 1.5 / 2.5 * 358}" cy="${224 - 145 / 450 * 198}" r="5" class="sv-fill-b"/>` + S.text(44 + 1.5 / 2.5 * 358 + 8, 224 - 145 / 450 * 198 - 8, '×2：145 ms', 'sv-nb', 'start') + '</g>';
  return S.svg(840, 276, (left + mark + right).replace(/<polyline points="([^"]*)" class="sv-l-(acc|b)"\/>/g, '<polyline points="$1" class="sv-l-$2 trace"/>'), '稳定裕度：延迟越大，增益能放大的倍数越小；增益越大，能忍的延迟越少');
}
/* Bode plot of the 100 ms case (K.more) */
const figBode = (() => {
  const m = MSEL[100], LX = w => 60 + (Math.log10(w) - Math.log10(0.5)) / 2 * 520;
  const YM = db => 30 + (40 - db) / 80 * 130, YP = p => 200 + (-90 - p) / 270 * 130;
  let a = [], p = [];
  for (let e = Math.log10(0.5); e <= 1.70001; e += 0.01) { const w = Math.pow(10, e), r = Lw(w, 6, 4, 0.1); a.push([LX(w), YM(20 * Math.log10(r[0]))]); p.push([LX(w), YP(Math.max(r[1], -360))]); }
  const pl = (pts, c) => `<polyline points="${pts.map(q => q[0].toFixed(1) + ',' + K.clamp(q[1], 30, 330).toFixed(1)).join(' ')}" class="sv-l-${c}" style="fill:none"/>`;
  const xs = [0.5, 1, 2, 5, 10, 20, 50];
  let b = `<rect x="60" y="30" width="520" height="130" class="sv-box"/><rect x="60" y="200" width="520" height="130" class="sv-box"/>` +
    xs.map(w => `<line x1="${LX(w)}" y1="30" x2="${LX(w)}" y2="330" class="sv-l-grid"/>` + S.text(LX(w), 346, w, 'sv-s')).join('') + S.text(580, 362, '频率 ω（rad/s，对数刻度）', 'sv-s', 'end') +
    [40, 20, 0, -20, -40].map(v => S.text(54, YM(v) + 4, v, 'sv-s', 'end')).join('') + S.text(60, 20, '放大倍数（dB；0 dB = 1 倍，20 dB = 10 倍）', 'sv-t', 'start') +
    [-90, -180, -270, -360].map(v => S.text(54, YP(v) + 4, v + '°', 'sv-s', 'end')).join('') + S.text(60, 190, '相位（落后多少度）', 'sv-t', 'start') +
    `<line x1="60" y1="${YM(0)}" x2="580" y2="${YM(0)}" class="sv-l-ink" style="stroke-width:1"/><line x1="60" y1="${YP(-180)}" x2="580" y2="${YP(-180)}" class="sv-l-bad" stroke-dasharray="5 4"/>` +
    pl(a, 'acc') + pl(p, 'b') +
    `<line x1="${LX(m.wc)}" y1="${YP(-180)}" x2="${LX(m.wc)}" y2="${YP(-180 + m.pm)}" class="sv-l-warn" style="stroke-width:3"/>` + S.text(LX(m.wc) - 6, YP(-180 + m.pm / 2) + 4, `相位裕度 ${m.pm.toFixed(0)}°`, 'sv-nw', 'end') +
    `<line x1="${LX(m.wc)}" y1="30" x2="${LX(m.wc)}" y2="160" class="sv-l-warn" stroke-dasharray="3 3" style="stroke-width:1"/>` +
    `<line x1="${LX(m.w180)}" y1="${YM(0)}" x2="${LX(m.w180)}" y2="${YM(20 * Math.log10(1 / m.gm))}" class="sv-l-warn" style="stroke-width:3"/>` + S.text(LX(m.w180) + 6, YM(-5), `增益裕度 ${(20 * Math.log10(m.gm)).toFixed(1)} dB = × ${f1(m.gm)}`, 'sv-nw', 'start') +
    `<line x1="${LX(m.w180)}" y1="200" x2="${LX(m.w180)}" y2="330" class="sv-l-warn" stroke-dasharray="3 3" style="stroke-width:1"/>`;
  return S.svg(600, 370, b, '伯德图：第 7 章的 PD 加 100 ms 延迟');
})();

/* ---------- page 8: inner loop r times faster than the outer loop (K = 8) ---------- */
const RS = [0.5, 1, 1.5, 2, 3.1, 4, 6, 10];
const ideal = []; for (let t = 0; t <= 1.6001; t += 0.01) ideal.push([t, step1(KATT, t)]);
function figSep(r) {
  const s = sepSim(KATT, 1 / (r * KATT), 1.6), pk = peak(s), z = Math.sqrt(r) / 2;
  return plotFig({ title: '外环（姿态环 K = 8）：倾角从 0 跳到 10°（纵轴：倾角 °）', x: [0, 1.6], y: [0, 14], xt: [0, 0.25, 0.5, 0.75, 1, 1.5], yt: [0, 5, 10],
    series: [{ pts: ideal, c: 'soft', dash: 1, label: '内环无限快' }, { pts: s, c: 'acc', label: `内环快 ${r} 倍` }], hl: [{ v: 10, c: 'warn', label: '目标' }],
    ann: (X, Y) => (pk[1] > 10.05 ? `<circle cx="${X(pk[0]).toFixed(1)}" cy="${Y(pk[1]).toFixed(1)}" r="5" class="sv-fill-bad"/>` + S.text(X(pk[0]) + 8, Y(pk[1]) - 6, `过冲 ${f1((pk[1] - 10) * 10)}%`, 'sv-s bad', 'start') : '') +
      S.text(585, 160, `ζ = √${r} ÷ 2 = ${f2(z)}`, 'sv-nb', 'end') });
}

/* ---------- page 9: walkthrough figures (attitude loop K 8, rate loop 25) ---------- */
const WTAU = 1 / KATT, WBW = KATT / TWO_PI, WF = follow(KATT, WBW), WR = KRATE / KATT, WZ = 1 / (2 * Math.sqrt(KATT / KRATE));
const WTI = 1 / KRATE, WWC = Math.sqrt((-1 + Math.sqrt(1 + 4 * WTI * WTI * KATT * KATT)) / (2 * WTI * WTI)), WPM = 90 - Math.atan(WWC * WTI) * 180 / Math.PI, WDM = WPM * Math.PI / 180 / WWC;
const wPlot = (marks3) => { const pts = []; for (let t = 0; t <= 0.6001; t += 0.005) pts.push([t, step1(KATT, t)]);
  return plotFig({ w: 820, ph: 230, title: '姿态环 K = 8：想要的倾角从 0 跳到 10°（纵轴：倾角 °）', x: [0, 0.6], y: [0, 12], xt: [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6], yt: [0, 5, 10],
    series: [{ pts, c: 'acc' }], hl: [{ v: 10, c: 'warn', label: '目标 10°' }],
    ann: (X, Y) => `<circle cx="${X(0.125)}" cy="${Y(6.32)}" r="6" class="sv-fill-warn"/>` + S.text(X(0.125) + 10, Y(6.32) + 18, '0.125 s：6.3°（63%）', 'sv-nw', 'start') +
      (marks3 ? `<circle cx="${X(0.375)}" cy="${Y(9.5)}" r="6" class="sv-fill-acc"/>` + S.text(X(0.375) + 10, Y(9.5) + 20, '0.375 s：9.5°（95%）', 'sv-n', 'start') : '') }); };
const wBW = (() => { const s = figBW(KATT, 1.27); return s; })();
const wSep = S.svg(820, 220,
  pop(S.box(40, 60, 200, 70, '姿态环（外环）', 'K = 8 /s → 带宽 8 rad/s', 'hl'), 0.1) + S.arrow(240, 95, 300, 95, { c: 'acc' }) +
  pop(S.box(300, 60, 220, 70, '角速度环（内环）', 'K = 25 /s → τᵢ = 0.04 s', 'px'), 0.3) +
  S.text(660, 70, 'r = 25 ÷ 8 = 3.1 倍', 'sv-t') + S.text(660, 104, `ζ = √3.1 ÷ 2 ≈ ${f2(WZ)}`, 'sv-nb') + S.text(660, 138, `过冲约 ${f2(overshoot(WZ))}%`, 'sv-n') +
  S.text(410, 190, '第 8 章的经验“快 3–10 倍”，这里正好在下限附近', 'sv-s'), '内环比外环快几倍');
const wPM = S.svg(820, 220,
  S.text(30, 40, '① 找出“绕一圈不放大也不缩小”的频率：', 'sv-t', 'start') + S.text(560, 40, `ω = ${f2(WWC)} rad/s（约 ${f2(WWC / TWO_PI)} Hz）`, 'sv-n', 'start') +
  S.text(30, 84, '② 在这个频率上，回路一共落后：', 'sv-t', 'start') + S.text(560, 84, `90° + ${f1(90 - WPM)}° = ${f1(180 - WPM)}°`, 'sv-n', 'start') +
  S.text(30, 128, '③ 离推反（180°）还差：', 'sv-t', 'start') + S.text(560, 128, `相位裕度 ${f1(WPM)}°`, 'sv-nw', 'start') +
  S.text(30, 172, '④ 换成时间：', 'sv-t', 'start') + S.text(560, 172, `${f1(WPM)}° ÷ ${f2(WWC)} rad/s ≈ ${Math.round(WDM * 1000)} ms`, 'sv-nw', 'start'), '相位裕度换成延迟裕度');
const wRate = S.svg(820, 220,
  `<line x1="40" y1="120" x2="780" y2="120" class="sv-l-ink" style="stroke-width:1"/>` +
  Array.from({ length: 34 }, (_, i) => `<line x1="${40 + i * 22}" y1="108" x2="${40 + i * 22}" y2="132" class="sv-l-warn" style="stroke-width:1.5"/>`).join('') +
  S.text(40, 96, '橙色竖线：姿态环每 5 ms 算一次（200 Hz）', 'sv-s warn', 'start') +
  `<rect x="40" y="150" width="${167 / 5 * 22}" height="22" rx="4" class="sv-fill-acc" opacity=".55"/>` + S.text(48, 166, `还能忍的延迟 ${Math.round(WDM * 1000)} ms`, 'sv-t', 'start') +
  `<rect x="40" y="184" width="11" height="16" rx="2" class="sv-fill-bad"/>` + S.text(58, 197, '平均多等半拍 2.5 ms', 'sv-s bad', 'start') +
  S.text(780, 40, `1.27 Hz 的回路，算 200 Hz：每个来回算约 ${Math.round(200 / WBW)} 次`, 'sv-t', 'end'), '计算频率和带宽');
const walkSteps = [
  { svg: wPlot(false), t: `<b>时间常数</b>：姿态环 K = 8 /s，τ = 1 ÷ 8 = <b>${WTAU.toFixed(3)} s</b>。过了 τ，走完差距的 63%：<b>6.3°</b>。` },
  { svg: wPlot(true), t: `<b>3 个时间常数</b>：<b>${(3 * WTAU).toFixed(3)} s</b> 时走完 95%，到 <b>9.5°</b>。差不多就算到了。` },
  { svg: wBW, t: `<b>带宽</b>：一阶回路的带宽就是 K = 8 rad/s，÷ 6.28 = <b>${f2(WBW)} Hz</b>，每秒来回约 1.27 次。` },
  { svg: wBW, t: `<b>目标就按 1.27 Hz 摆 ±10°</b>：只摆到 ±<b>${f1(10 * WF.A)}°</b>（71%），落后 <b>45°</b>，也就是 <b>${Math.round(WF.ph / (TWO_PI * WBW) * 1000)} ms</b>。` },
  { svg: wSep, t: `<b>内环够快吗</b>：角速度环 25 /s，是姿态环的 <b>${f1(WR)}</b> 倍；阻尼比 ζ ≈ <b>${f2(WZ)}</b>，过冲约 <b>${f2(overshoot(WZ))}%</b>。` },
  { svg: wPM, t: `<b>离晃起来多远</b>：相位裕度 <b>${f1(WPM)}°</b>，换成时间约 <b>${Math.round(WDM * 1000)} ms</b>：再多这么多延迟才会开始晃。` },
  { svg: wRate, t: `<b>算得够勤吗</b>：PX4 姿态环 200 Hz，每 <b>5 ms</b> 一次，平均多等 <b>2.5 ms</b>，远小于 ${Math.round(WDM * 1000)} ms。` },
];

/* ---------- page 10: compute rate vs bandwidth (log axis, Hz) ---------- */
const LH = f => 120 + (Math.log10(f) + 1) / 4 * 650;
const ROWS = [['角速度环', KRATE, 800], ['姿态环', KATT, 200], ['位置环', 1.2, 100]];
const figRates = S.svg(820, 250,
  `<line x1="120" y1="214" x2="770" y2="214" class="sv-l-ink"/>` + [0.1, 1, 10, 100, 1000].map(f => `<line x1="${LH(f)}" y1="209" x2="${LH(f)}" y2="219" class="sv-l-ink"/>` + S.text(LH(f), 236, f + ' Hz', 'sv-s')).join('') +
  S.text(770, 200, '对数刻度 →', 'sv-s', 'end') +
  ROWS.map(([n, k, hz], i) => { const y = 40 + i * 56, bw = k / TWO_PI;
    return pop(S.text(10, y + 5, n, 'sv-t', 'start') + `<line x1="${LH(bw)}" y1="${y}" x2="${LH(hz)}" y2="${y}" class="sv-l-grid" style="stroke-width:2"/>` +
      `<circle cx="${LH(bw)}" cy="${y}" r="8" class="sv-fill-acc"/>` + S.text(LH(bw), y - 14, `带宽 ${f2(bw)} Hz`, 'sv-s acc') +
      `<circle cx="${LH(hz)}" cy="${y}" r="8" class="sv-fill-warn"/>` + S.text(LH(hz), y - 14, `算 ${hz} 次/秒`, 'sv-s warn') +
      S.text((LH(bw) + LH(hz)) / 2, y + 20, '× ' + Math.round(hz / bw), 'sv-n'), 0.2 + i * 0.3); }).join(''),
  '每个环的计算频率比它的带宽高一两百倍以上');

const TX_1 = '\\dot{\\theta} = \\qc{k}{acc}{K}\\,(\\qc{td}{warn}{\\theta_d} - \\theta),\\qquad \\tau = \\frac{1}{\\qc{k}{acc}{K}}';
const TX_Z = '\\zeta = \\frac{\\cb{K_d}}{2\\sqrt{\\cacc{K_p}}}';
const TX_R = 'r = \\frac{\\text{内环带宽}}{\\text{外环带宽}} = \\frac{1/\\tau_i}{K},\\qquad \\zeta = \\frac{\\sqrt{r}}{2}';

el.innerHTML = `
<div id="hook9"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>“稳定”“不稳定”“临界稳定”各是什么意思？</li>
<li>一个控制环“快不快”怎么量？时间常数和带宽是什么？</li>
<li>延迟为什么会让飞机晃起来？内环为什么要比外环快几倍？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c4">第 4 章</a> 电机延迟 · <a href="#c6">第 6 章</a> 各环频率 · <a href="#c7">第 7 章</a> PID · <a href="#c8">第 8 章</a> 级联</p>
${K.more('展开：封面上的飞机在做什么', `<p>封面的飞机由一个最简单的姿态环驱动：想要的俯仰角来回摆 ±10°，每 8 秒在“慢”（每秒 0.3 个来回）和“快”（每秒 2.5 个来回）之间切换。慢的时候它几乎完全跟上；快的时候只摆一半不到，还明显落后。这一章就讲为什么。封面四个数：姿态环（第 8 章，增益 8）的时间常数 0.125 s 和带宽 1.27 Hz；第 7 章的高度 PD 最多能忍约 262 ms 的测量延迟；内环至少要比外环快约 3 倍。</p>`)}

<h2>稳定：碗里的球</h2>
<p class="lead1">回顾第 7、8 章：有的设置推一下就回来，有的越晃越大。先给这两种情况起个名字。</p>
<div id="stStab"></div>
${K.more('展开：用数学怎么说', `<p>把“偏离目标多少”记作 e。推一下以后，e 随时间的变化大致是几种“形状”叠加：e<sup>σt</sup> 这样指数变化的包络（e 是自然常数 2.718，e<sup>σt</sup> 在 σ &lt; 0 时随时间越来越小、σ &gt; 0 时越来越大）乘上一个来回摆的部分。所有形状的 σ 都小于 0 就是<span class="term">稳定</span>；有一个大于 0 就是<span class="term">不稳定</span>；最大的正好等于 0（摆动不增不减）是<span class="term">临界稳定</span>。课本里这些 σ 叫“特征根的实部”，第 8 章展开里的特征多项式就是用来求它们的。</p>
<p>稳定是“回路”的性质，不是飞机单独的性质：同一架飞机，换一组增益，就可以从碗变成山顶。还要注意：稳定不等于“不晃”。第 7 章 K<sub>d</sub> = 2 时冲过头 27% 再回来，也是稳定的。</p>`)}

<h2>快不快：时间常数</h2>
<p class="lead1">最简单的回路：差得越多改得越快，越接近改得越慢。它有多快，用一个数就能说清。</p>
<p>例子：第 8 章的姿态环增益 K = 8 /s。想要的倾角跳到 10° 时，差 10°，它就按 8 × 10 = 80°/s 去追；追到只差 5° 时，速度降到 40°/s；越接近越慢。写成公式：</p>
<div class="formula" id="fx1">${tex(TX_1)}</div>
<p class="legend">θ：现在的倾角；θ<sub>d</sub>：想要的倾角（d 指 desired，“想要的”）；θ 上面一点：θ 每秒变多少；K：增益（第 7 章：误差乘的系数），单位 1/s。</p>
<div id="figTau"></div>
<p><span class="term">时间常数</span> τ = 1/K 的意思：过了 τ 秒，走完差距的 63%；过了 3τ，走完 95%，基本算到了。像这样只有一个“慢环节”、跳一下以后平滑靠近、不冲过头的回路，叫<span class="term">一阶回路</span>。试一试：把 K 拖到 2 和 20，看橙点（τ）怎么左右移动。</p>
${K.more('展开：为什么是 63%；更多一阶回路的例子', `<p>这个式子说：剩下的差距每秒按 K 倍的速度缩小，所以差距随时间按 e<sup>−Kt</sup> 缩小（e<sup>−x</sup> 是一条从 1 平滑降到 0 的曲线）。t = τ = 1/K 时剩下 e<sup>−1</sup> ≈ 37%，也就是走完了 63%；3τ 时剩 5%，走完 95%。</p>
<p>第 8 章的姿态环（增益 8）在角速度环“说到就到”时就是这样：τ = 0.125 s。位置环（增益 1.2）在速度环“说到就到”时也是：τ = 0.83 s。第 4 章的电机也是一阶的，τ = 30 ms。</p>`)}

<h2>带宽：能跟多快的目标</h2>
<p class="lead1">目标不再只跳一次，而是来回摆。摆得越快，回路越跟不上。</p>
<div id="prBW"></div>
<div id="figBW"></div>
<p class="legend">Hz：每秒来回几次。<span class="term">相位滞后</span>：实际比目标落后多少，用角度表示，一个来回 = 360°。<span class="term">带宽</span>：跟上的幅度掉到约 71% 时的频率；一阶回路的带宽正好是 K（单位 rad/s，除以 6.28 换成 Hz）。<b>rad/s</b> 是数“来回”的另一种单位：一个来回 = 6.28 rad（转一圈的弧度），所以 1 Hz = 6.28 rad/s，K = 8 rad/s 就是 8 ÷ 6.28 = 1.27 Hz。</p>
${K.more('展开：rad/s 和 Hz；带宽为什么用 71%', `<p>来回摆可以想成一个点在圆上转：转一圈是一个来回，一圈 = 2π 弧度（rad）≈ 6.28 rad。所以 1 Hz（每秒一个来回）= 6.28 rad/s。控制课本里习惯用 rad/s，记作 ω。</p>
<p>一阶回路 θ' = K(θ<sub>d</sub> − θ) 跟随频率 ω 的正弦目标，稳定后幅度是目标的 1/√(1 + (ω/K)²)，落后 arctan(ω/K)。ω = K 时幅度是 1/√2 ≈ 71%（功率减半，工程上叫 −3 dB），落后 45°。这个频率就定义为带宽。它不是“完全跟不上”的边界，而是“开始明显跟不上”的标志。</p>
<p>注意：跟不上不等于不稳定。目标摆得太快时回路只是摆得小、落后多，它仍然是稳定的。</p>`)}

<h2>阻尼：冲过头多少</h2>
<p class="lead1">回到<a href="#c7">第 7 章</a>的高度 P + D：P 像弹簧，D 像刹车。两者的比例决定冲过头多少。</p>
<div class="formula" id="fxZ">${tex(TX_Z)}</div>
<p class="legend"><span class="term">阻尼比</span> ζ（希腊字母，读“泽塔”）：刹车 K<sub>d</sub> 相对弹簧 K<sub>p</sub> 有多强。<span class="term">过冲</span>：冲过目标的部分占这一步的百分比。</p>
<p>用话说：刹车越大，ζ 越大，冲得越少。ζ = 0 没有刹车，一直晃；ζ = 1 刚好不冲过头；ζ 再大就慢吞吞。图下方的刻度把 ζ 和过冲对应起来，蓝三角是现在的 ζ。拖 K<sub>d</sub> 看蓝三角移动。</p>
<div id="figDamp"></div>
${K.more('展开：过冲公式；为什么 K<sub>d</sub> = 0 时有没有电机延迟差这么多', `<p>没有电机延迟时，第 7 章的高度回路是 z'' = K<sub>p</sub>(z<sub>d</sub> − z) − K<sub>d</sub> z'（弹簧 + 刹车），这叫<span class="term">二阶</span>回路。它的“固有频率”ω<sub>n</sub> = √K<sub>p</sub> = 2.45 rad/s，阻尼比 ζ = K<sub>d</sub> / (2√K<sub>p</sub>)。阶跃的过冲只由 ζ 决定：过冲 = e<sup>−πζ/√(1−ζ²)</sup>（ζ &lt; 1 时）。ζ = 0.2 / 0.4 / 0.5 / 0.7 / 0.9 / 1 对应约 53% / 25% / 16% / 4.6% / 0.15% / 0。</p>
<p>K<sub>d</sub> = 0 时 ζ = 0：没有延迟时它在 1.0 和 2.0 m 之间一直晃（临界稳定，“稳定”一页的无摩擦碗）；加上 30 ms 的电机延迟，推力总是晚到一点，摆动越来越大（不稳定，山顶）。下一页专门讲延迟。</p>
<p>K<sub>d</sub> = 2 时有延迟的过冲 27%，比公式的 24.5% 多一点；K<sub>d</sub> = 4（ζ = 0.82）时约 1%。ζ 大于 1 不冲过头，但走得慢（K<sub>d</sub> = 8 时约 4 s 才稳）。很多控制器把 ζ 取在 0.7–1 之间。</p>`)}

<h2>延迟：洗澡水忽冷忽热</h2>
<p class="lead1">拧了阀门，热水要几秒后才到。性急的人就会忽冷忽热。</p>
<div id="stShower"></div>
<p><b>飞机上一样</b>：电机要约 30 ms 才出力（第 4 章），传感器读数、滤波和计算也要时间。修正晚到太多，误差已经反向了它还在往原方向推，帮了倒忙，于是越晃越大。办法也一样：减小增益（拧慢点），或者减小延迟（缩短水管）。</p>
${K.more('展开：延迟为什么会让回路晃——用“相位”说', `<p>一个回路里，修正动作总是在“反着误差推”。如果误差在来回摆，而修正晚到了半个来回（落后 180°），它就正好跟误差同方向推，帮了倒忙。延迟 D 在频率 f 上造成的滞后是 360° × f × D：同样 2 秒的延迟，对慢的摆动没什么影响，对快的摆动就是一大截。</p>
<p>这个洗澡模型里，人每秒按“差几度 × k”拧阀门，水管延迟 2 s。可以算出：k 小于 π/(2 × 2 s) ≈ 0.785 /s 才稳定。性急 k = 0.9 超过了，于是在阀门的两头（10 °C 和 60 °C）之间来回撞；耐心 k = 0.3 最高到 42.4 °C，约 10 秒后稳在 40 ± 1 °C。临界时的摆动周期约是延迟的 4 倍（这里约 8 秒）。</p>
<p>飞机上的延迟来自：电机（第 4 章，约 30 ms）、传感器滤波、状态估计、通信和计算。办法和洗澡一样：要么减小增益（拧慢点），要么减小延迟（缩短水管）。</p>`)}

<h2>动手：给回路加延迟</h2>
<div id="prDelay"></div>
<div id="d9"></div>

<h2>稳定裕度：离晃还有多远</h2>
<p class="lead1">“现在稳定”还不够，还要知道离晃起来有多远：增益还能放大几倍？还能多忍多少延迟？</p>
<p>想知道离晃有多远，可以问两个问题：① 把增益再放大几倍会开始晃？② 再多加多少延迟会开始晃？下面左图回答①：横轴是额外加的测量延迟，纵轴是增益还能放大几倍。右图回答②：横轴是把 K<sub>p</sub>、K<sub>d</sub> 一起放大的倍数，纵轴是还能再忍的延迟。点下面的按钮换延迟。</p>
<div id="figMargin"></div>
<p class="legend">回忆“带宽”一页：<b>相位</b>就是用角度表示“落后多少”，一个来回 = 360°；落后 180°（半个来回）时，修正正好推反（洗澡水）。<span class="term">增益裕度</span>：增益再放大几倍会开始晃。<span class="term">相位裕度</span>：在回路“绕一圈不放大也不缩小”的那个频率上，离推反（落后 180°）还差几度；除以那个频率就换成<span class="term">延迟裕度</span>（还能多忍几毫秒）。</p>
${K.more('展开：伯德图（Bode 图）——裕度在图上长什么样', `<p>伯德图把“信号绕回路一圈后，放大了几倍、落后了几度”画成随频率变化的两条曲线。上图放大倍数用分贝（dB）：dB = 20 × log<sub>10</sub>(倍数)，0 dB 就是 1 倍。下图是相位。读法：在上图曲线穿过 0 dB 的频率，看下图离 −180° 还差多少，就是相位裕度；在下图曲线穿过 −180° 的频率，看上图离 0 dB 还差多少，就是增益裕度。</p>
<figure class="svgfig">${figBode}<figcaption>第 7 章的 PD（K<sub>p</sub> 6、K<sub>d</sub> 4，电机 30 ms）再加 100 ms 测量延迟：相位裕度 ${MSEL[100].pm.toFixed(0)}°（在 ${f2(MSEL[100].wc)} rad/s），增益裕度 × ${f1(MSEL[100].gm)}（在 ${f2(MSEL[100].w180)} rad/s）。</figcaption></figure>
<p>经验值（Åström & Murray 等教材）：增益裕度 2–5 倍（6–14 dB），相位裕度 30°–60°。这些数是经验，不是定理。这一页的数字都由同一个模型算出：回路传递函数（描述“信号绕回路一圈怎么变”的式子，s 表示变化的快慢）L(s) = (K<sub>d</sub>s + K<sub>p</sub>)e<sup>−sD</sup> / (s²(0.03s + 1))。</p>`)}

<h2>内环要快几倍</h2>
<p class="lead1"><a href="#c8">第 8 章</a>说内环要快 3–10 倍。现在能算出为什么：外环眼里，内环就是一段延迟。</p>
<div id="prSep"></div>
<div class="formula">${tex(TX_R)}</div>
<p>用话说：内环比外环快的倍数 r 越大，ζ 越大，冲得越少。r = 1 时 ζ = 0.5，过冲 16%；r = 4 时 ζ = 1，正好不冲。</p>
<p class="legend">外环增益 K，内环当成时间常数 τ<sub>i</sub> 的一阶回路（“时间常数”一页），它的带宽是 1/τ<sub>i</sub>。r：内环比外环快几倍。</p>
<div id="figSep"></div>
${K.more('展开：这个公式怎么来；和第 8 章演示的关系', `<p>外环说“想要的角速度 = K × 角度误差”，内环用时间常数 τ<sub>i</sub> 慢慢跟上。合起来是 τ<sub>i</sub>θ'' + θ' + Kθ = Kθ<sub>d</sub>，正好是“阻尼”一页的“弹簧 + 刹车”，阻尼比 ζ = 1/(2√(Kτ<sub>i</sub>)) = √r / 2。所以 r = 1 时 ζ = 0.5，过冲 16%；r = 2 时 ζ = 0.71，4.3%；r = 4 时 ζ = 1，正好不冲。这就是“内环快 3–4 倍以上”的一个来源；更多倍（第 8 章说 3–10 倍）是给电机延迟、滤波、限幅等没算进来的东西留余量。</p>
<p>这个理想模型里，r 再小也只是越来越晃，不会发散。第 8 章的演示里内环 × 0.2 时越摆越大，是因为那里还有电机延迟和限幅，相当于又多了一段延迟（“延迟”和“动手”两页）。</p>`)}

<h2>用数字走一遍</h2>
<div id="walk9"></div>

<h2>真实系统与前后章</h2>
<p class="lead1">越往里的环越快；每个环都比自己的带宽算得勤一两百倍。延迟主要来自电机和传感器滤波（去噪声的处理）。</p>
${K.fig(figRates, '青点：本课模型各环的带宽（增益 ÷ 6.28）；橙点：PX4 在 Pixhawk 上的计算频率（<a href="#c6">第 6 章</a>）。')}
${K.more('展开：飞机上的延迟从哪来；PX4 里的相关参数', `<ul>
<li><b>电机</b>：从指令到推力约几十毫秒（第 4 章用 30 ms 的一阶延迟）。这是角速度环里最大的一段。</li>
<li><b>陀螺仪滤波</b>：PX4 先用低通滤波去掉振动噪声，再交给角速度环。<span class="mono">IMU_GYRO_CUTOFF</span> 出厂 40 Hz（二阶滤波，低频时相当于约 5.6 ms 延迟）；D 项用的角加速度另有 <span class="mono">IMU_DGYRO_CUTOFF</span> 20 Hz（约 11 ms）。截止频率调低，噪声小了，延迟却大了，能用的增益也就小了。</li>
<li><b>计算</b>：每次算完要等到下一次才更新，平均多等半拍：800 Hz 约 0.6 ms，200 Hz 约 2.5 ms，100 Hz 约 5 ms。</li>
<li><b>估计和通信</b>：位置来自 EKF2（PX4 的状态估计模块，第 5 章），offboard 指令经过 MAVLink 或 uXRCE-DDS（第 6 章），都会再加几到几十毫秒。外环带宽低，所以影响小。</li>
<li>PX4 调参指南建议从里往外调：先角速度环，再姿态环，最后位置环（第 8 章）。</li>
</ul><p>参数出厂值核对自 PX4 v1.18（记录在项目仿真的 PX4 参数表中；本地 PX4 源码节选不含传感器模块，滤波器的等效延迟是按二阶巴特沃斯滤波算的）。</p>`)}
${K.ours('', '')}
<div id="rel9"></div>

<h2>记住三件事 + 小测验</h2>
<div id="key9"></div>
<div id="q9"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>K. J. Åström, R. M. Murray, 2008（第 2 版 2021）. <i>Feedback Systems: An Introduction for Scientists and Engineers</i>. Princeton University Press（作者主页免费下载）。稳定性、频率响应、增益裕度和相位裕度（Loop Analysis 一章）。</li>
<li>G. F. Franklin, J. D. Powell, A. Emami-Naeini, 2019. <i>Feedback Control of Dynamic Systems</i>, 8th ed. Pearson. 时间常数、阻尼比与过冲、伯德图。</li>
<li>S. Skogestad, I. Postlethwaite, 2005. <i>Multivariable Feedback Control: Analysis and Design</i>, 2nd ed. Wiley. 带宽的定义、延迟对可达带宽的限制。</li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3):20–32. 四旋翼的时间尺度分离。</li>
<li>PX4 User Guide: Multicopter PID Tuning Guide，<a href="https://docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html" target="_blank" rel="noopener">docs.px4.io</a>。真机上从里往外调。</li>
</ul>
<p class="credits"><b>素材来源：</b>封面 3D 模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）。所有图都由本章代码按文中模型绘制。图标：Tabler Icons（MIT）。公式排版：KaTeX（MIT）。</p>`;
K.texAll(el);
el.querySelectorAll('.legend').forEach(p => { p.style.cssText = 'font-size:14px;color:var(--soft);margin:.3em 0 .6em'; });

/* ---------- page 0: cover — the X500 pitching after a sine target (first-order attitude loop, K = 8) ---------- */
const hk = K.hook(el.querySelector('#hook9'), { title: '第 9 章 · 稳定性与带宽',
  lead: '稳不稳、快不快：每个控制环都要先过这两关。',
  stats: [{ v: 0.125, unit: 's', label: '姿态环时间常数', dec: 3 }, { v: 1.27, unit: 'Hz', label: '姿态环带宽', dec: 2 },
    { v: 262, unit: 'ms', label: '第 7 章 PD 能忍的延迟' }, { v: 3, unit: '倍以上', label: '内环比外环快' }],
  visual: 'x500', model3d: { spin: 0, bob: false, view: { az: -1.57, el: 0.22, dist: 1.3 }, hud: s => `<span>${s && s.hudTxt ? s.hudTxt : '姿态环实时驱动'}</span>` } });
if (hk.viewer) {
  let t = 0, th = 0, seg = 0;
  K.loop(dt => { if (!hk.el.offsetParent) return;
    K.sub(dt, 0.002, h => { t += h; if (t > 8) { t = 0; seg = 1 - seg; } const fz = seg ? 2.5 : 0.3; th += KATT * (10 * Math.sin(TWO_PI * fz * t) - th) * h; });
    const fz = seg ? 2.5 : 0.3, A = follow(KATT, fz).A;
    hk.viewer.set({ pitch: th, roll: 0, yaw: 0, thrust: [0.55, 0.55, 0.55, 0.55],
      hudTxt: `目标 ±10°，每秒 ${fz} 个来回 → 实际只摆 ±${f1(10 * A)}°` });
  });
}

/* ---------- page 1: stability stage ---------- */
K.stage(el.querySelector('#stStab'), { title: '推一下，看它回不回来', svg: figStab, steps: [
  { t: '<b>碗底</b>：推一下，晃几下又回到原处。这叫<b>稳定</b>。', on: '.s-a', dot: '.s-a polyline.rsp' },
  { t: '<b>山顶</b>：推一下就滚走，越偏越远。这叫<b>不稳定</b>。', on: '.s-b', dot: '.s-b polyline.rsp' },
  { t: '<b>无摩擦的碗</b>：一直晃，不变大也不变小。这叫<b>临界稳定</b>，是两者的分界。', on: '.s-c', dot: '.s-c polyline.rsp' },
  { t: '<b>飞机上</b>：第 7 章 P + D 像碗；只用 P、电机又慢 30 ms 像山顶；第 8 章一个 PD 直接出力矩也像山顶。', on: ['.s-a', '.s-b', '.s-c'] },
] });

/* ---------- live figures with one slider ---------- */
function live(box, o) {
  const fig = K.h(`<figure class="svgfig" style="max-width:${o.mw || 760}px"><div class="lv"></div><figcaption></figcaption></figure>`);
  box.appendChild(fig);
  const ctl = K.box(box, 'controls');
  let first = true;   /* only the first render draws its traces in; later re-renders (slider moves) show them at once */
  const draw = () => { const r = o.draw(); fig.querySelector('.lv').innerHTML = first ? r.svg : r.svg.replace(/ draw"/g, '"'); first = false; fig.querySelector('figcaption').innerHTML = r.cap; glow(fig); if (o.after) o.after(); };
  const api = o.build(ctl, draw);
  draw();
  return api;
}
/* page 2: time constant */
let tauLink = null;
live(el.querySelector('#figTau'), { mw: 680,
  build: (ctl, draw) => ({ k: K.slider(ctl, { id: 'c9-k', label: '增益 K（1/s）', min: 2, max: 20, step: 0.5, value: 8, fmt: v => v.toFixed(1) + ' /s', on: draw }) }),
  draw: () => { const k = +el.querySelector('#c9-k').value; return { svg: figTau(k),
    cap: `K = ${k} /s → 时间常数 τ = 1 ÷ ${k} = <b>${(1 / k).toFixed(3)} s</b>。K 越大越快。姿态环 K = 8：0.125 s。` }; },
  after: () => { if (!K.link) return; if (tauLink && tauLink.clear) tauLink.clear(); tauLink = K.link(el.querySelector('#fx1'), { k: '#figTau .trace', td: '#figTau .sv-l-warn' }); } });

/* page 3: bandwidth */
let bwK = KATT;
const bwApi = live(el.querySelector('#figBW'), { mw: 840,
  build: (ctl, draw) => {
    const seg = K.seg(ctl, { label: '哪个环', options: [['8', '姿态环 K = 8'], ['1.2', '位置环 K = 1.2']], value: '8', on: v => { bwK = +v; draw(); } });
    const fr = K.slider(ctl, { id: 'c9-f', label: '目标每秒来回几次', min: 0, max: FREQS.length - 1, step: 1, value: 4, fmt: v => FREQS[v] + ' Hz', on: draw });
    return { seg, fr };
  },
  draw: () => { const fz = FREQS[+el.querySelector('#c9-f').value], r = follow(bwK, fz);
    return { svg: figBW(bwK, fz), cap: `每秒 ${fz} 个来回：跟上 <b>${Math.round(r.A * 100)}%</b>，落后 <b>${Math.round(r.ph * 180 / Math.PI)}°</b>（约 ${Math.round(r.ph / (TWO_PI * fz) * 1000)} ms）。把滑块往右拖，看青线变小、往右挪。` }; } });
K.predict(el.querySelector('#prBW'), { q: '姿态环（K = 8，时间常数 0.125 s）去追一个每秒来回 1.27 次、±10° 的目标。它能摆多大？',
  options: ['正好 ±10°，一点不差', '约 ±7°，而且晚一点', '约 ±1°，几乎不动', '越摆越大，失控'], answer: 1,
  hint: '目标一个来回只有 0.8 s，而回路走完 63% 要 0.125 s：来得及走完，但走不满。',
  reveal: '对：只摆到 ±7.1°（71%），落后 45°（约 98 ms）。1.27 Hz 正是这个环的带宽。下面拖频率看看。',
  onReveal: () => { bwApi.seg.set('8'); bwApi.fr.set(7); } });

/* page 4: damping */
let dLag = true;
live(el.querySelector('#figDamp'), { mw: 640,
  build: (ctl, draw) => ({ kd: K.slider(ctl, { id: 'c9-kd', label: 'K<sub>d</sub> 刹车（K<sub>p</sub> = 6）', min: 0, max: 8, step: 0.5, value: 2, fmt: v => v.toFixed(1), on: draw }),
    lag: K.seg(ctl, { label: '电机延迟 30 ms', options: [['1', '有'], ['0', '没有（理想）']], value: '1', on: v => { dLag = v === '1'; draw(); } }) }),
  draw: () => { const kd = +el.querySelector('#c9-kd').value, z = kd / (2 * Math.sqrt(6)), s = altSim(6, kd, 0, 6, dLag), os = (peak(s)[1] - 1.5) / 0.5 * 100;
    const verdict = kd === 0 ? (dLag ? '越晃越大：不稳定' : '一直晃：临界稳定') : `过冲 <b>${Math.max(0, os).toFixed(0)}%</b>`;
    return { svg: figDamp(kd, dLag), cap: `ζ = ${kd} ÷ (2 × √6) = <b>${f2(z)}</b>（下方刻度的蓝三角）；${verdict}。试试 K<sub>d</sub> = 0 时切换电机延迟。` }; } });

/* page 5: shower stage */
K.stage(el.querySelector('#stShower'), { title: '洗澡水的 2 秒延迟', svg: figShower, steps: [
  { t: '<b>太冷</b>（20 °C），往热的方向拧。', on: ['.sh-valve', '.sh-head'], dot: '.sh-pipe .pipe' },
  { t: '<b>热水还在管子里</b>：2 秒后才到。还是冷，于是再拧一大把。', on: ['.sh-pipe'], dot: '.sh-pipe .pipe' },
  { t: '<b>热水到了</b>：一下子太烫，赶紧往冷拧；冷水又要 2 秒才到。', on: ['.sh-head', '.sh-bad'], dot: '.sh-bad polyline' },
  { t: '<b>性急</b>（红）：越拧越猛，在 10 °C 和 60 °C 之间来回撞。修正总是晚到半拍。', on: '.sh-bad', dot: '.sh-bad polyline' },
  { t: '<b>办法</b>：拧慢一点（青，约 10 秒稳在 40 °C），或者把水管缩短（减小延迟）。', on: '.sh-ok', dot: '.sh-ok polyline' },
] });

/* ---------- page 6: the delay demo ---------- */
const d = K.demo(el.querySelector('#d9'), '动手', '给第 7 章的高度回路加延迟',
  '目标每 6 秒在 1.0 m 和 1.5 m 之间跳一次。先点“加 0.2 s”，再点“加 0.3 s”；然后点“增益 ×2 + 0.15 s”。');
const cv = K.canvas(d, 0.36, 250);
if (K.glow) K.glow(cv);
const tl = K.telemetry(d, [
  { key: 'D', label: '测量延迟', unit: 'ms', fmt: v => v.toFixed(0) },
  { key: 'dm', label: '还能再忍的延迟', unit: 'ms', fmt: v => v.toFixed(0), warn: v => v < 0 ? 'bad' : v < 60 ? 'warn' : 'ok' },
  { key: 'gm', label: '增益还能放大', unit: '倍', fmt: v => typeof v === 'number' ? v.toFixed(1) : v, warn: v => typeof v !== 'number' ? 'ok' : v < 1 ? 'bad' : v < 2 ? 'warn' : 'ok' },
  { key: 'st', label: '判断', warn: v => v === '不稳定' ? 'bad' : v === '快晃了' ? 'warn' : 'ok' },
  { key: 'e', label: '高度误差', unit: 'cm', fmt: v => v.toFixed(0) },
]);
const ctl = K.box(d, 'controls');
const sD = K.slider(ctl, { id: 'c9-dD', label: '测量延迟（传感器读数晚到多久）', min: 0, max: 400, step: 10, value: 0, fmt: v => v + ' ms', on: () => { mg = null; } });
const sG = K.slider(ctl, { id: 'c9-dG', label: '增益倍数（K<sub>p</sub> 6、K<sub>d</sub> 4 一起乘）', min: 0.5, max: 3, step: 0.1, value: 1, fmt: v => '× ' + v.toFixed(1), on: () => { mg = null; } });
const pr = K.box(ctl, 'btnrow');
[['无延迟', 0, 1], ['加 0.2 s', 200, 1], ['加 0.3 s', 300, 1], ['增益 ×2 + 0.15 s', 150, 2]].forEach(([n, dd, gg]) => K.btn(pr, n, () => { sD.set(dd); sG.set(gg); reset(); }));
const br = K.box(ctl, 'btnrow');
K.btn(br, '推一下（向上 1 m/s）', () => { st.vz += 1; }, 'primary');
K.btn(br, '重来', () => reset());
K.box(d, 'try', '<b>试一试</b>“加 0.2 s”时还稳，但冲过头更多；“加 0.3 s”时越晃越大。再看：同样 0.15 s，增益 ×1 时还能再忍 112 ms，×2 时已经晃起来了。读数栏的“还能再忍的延迟”“增益还能放大”下一页细讲：数越小，离晃起来越近；负数表示已经在晃。');
const BUF = 256, ring = new Array(BUF).fill(null);
let st, t, zr, ri, nextSw, mg = null;
const hb = K.buf(12);
function reset() { st = { z: 1.0, vz: 0, T: W }; t = 0; zr = 1.5; ri = 0; nextSw = 6; ring.fill(null); hb.clear(); }
reset();
K.predict(el.querySelector('#prDelay'), { q: '第 7 章调好的 P + D（K<sub>p</sub> 6、K<sub>d</sub> 4）本来几乎不冲过头。如果高度读数晚到 0.3 秒，飞机会怎样？',
  options: ['一样稳，只是晚 0.3 秒到', '多冲一点，然后稳住', '上下晃，越晃越大', '停在半路'], answer: 2,
  hint: '想想洗澡水：修正晚到太多，就会在误差已经反向时还在推。',
  reveal: '对：0.3 s 超过了它能忍的约 262 ms，最高冲到 2.3 m 左右，越晃越大。下面的实验台已经设成“加 0.3 s”。',
  onReveal: () => { sD.set(300); sG.set(1); reset(); } });
K.loop(dt => {
  if (!d.offsetParent) return;
  const kg = sG.v, nd = Math.round(sD.v / 1000 / H);
  if (!mg) { const m = margins(6 * kg, 4 * kg, sD.v / 1000); mg = { dm: m.dm * 1000, gm: m.gm }; }
  K.sub(Math.min(dt, 0.05), H, h => {
    t += h; if (t >= nextSw) { nextSw += 6; zr = zr > 1.25 ? 1.0 : 1.5; }
    ring[ri % BUF] = [st.z, st.vz]; const m = ring[(ri - nd + BUF * 4) % BUF] || ring[0] || [st.z, st.vz]; ri++;
    const Tc = K.clamp(W + M * (6 * kg * (zr - m[0]) - 4 * kg * m[1]), 0, TMAX);
    st.T += (Tc - st.T) * Math.min(1, h / TAU); st.vz += (st.T / M - K.g) * h; st.z += st.vz * h;
    if (st.z < 0) { st.z = 0; if (st.vz < 0) st.vz = 0; }
    if (st.z > 4.5) { st.z = 4.5; if (st.vz > 0) st.vz = 0; }
  });
  hb.push(t, st.z, zr);
  const c = K.col(), o = cv.fit(), ctx = o.ctx, wS = Math.round(o.w * 0.26);
  const v = K.view(wS, o.h, -1.1, 1.1, -0.1, 3.2, 10);
  K.grid(ctx, v, c, 1);
  ctx.strokeStyle = c.warn; ctx.setLineDash([6, 5]); ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(v.X(-1.1), v.Y(zr)); ctx.lineTo(v.X(1.1), v.Y(zr)); ctx.stroke(); ctx.setLineDash([]);
  K.text(ctx, '目标', v.X(-1.05), v.Y(zr) - 5, c.warn);
  const f = st.T / TMAX; K.drawQuad(ctx, v.X(0), v.Y(Math.min(st.z, 3.1)), 0, v.s * 1.4, { thrust: [f, f] });
  K.plot(ctx, wS, 0, o.w - wS, o.h, { title: '高度', unit: 'm', x: K.win(t, 12), y: [0, 3], series: [{ buf: hb, i: 2, color: c.warn, dash: [6, 4], label: '目标' }, { buf: hb, i: 1, color: c.acc, label: '实际' }], xfmt: x => x.toFixed(0) + 's' });
  tl.set({ D: sD.v, dm: mg.dm, gm: isFinite(mg.gm) ? mg.gm : '无穷', st: mg.dm < 0 ? '不稳定' : mg.dm < 60 ? '快晃了' : '稳定', e: (zr - st.z) * 100 });
});
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>第 7 章的高度模型：只有竖直方向，2.74 kg，电机 30 ms 一阶延迟，推力限制在 0–52.4 N；控制器是 P + D（K<sub>p</sub> 6、K<sub>d</sub> 4 乘“增益倍数”）加悬停前馈 m·g，没有积分；“测量延迟”让控制器读到的高度和速度是若干毫秒之前的真实值，没有噪声；每 2 ms 算一次；高度限制在 0–4.5 m 以免飞出画面。“还能再忍的延迟”和“增益还能放大”按同一个模型的频率响应算出（下一页），负数表示已经不稳定。');

/* ---------- page 7: margins ---------- */
{
  const box = el.querySelector('#figMargin');
  const fig = K.h(`<figure class="svgfig" style="max-width:840px"><div class="lv"></div><figcaption></figcaption></figure>`);
  const ctlM = K.box(box, 'controls'); box.insertBefore(fig, ctlM);
  const show = v => { const m = MSEL[v]; fig.querySelector('.lv').innerHTML = figMargin(+v); glow(fig);
    fig.querySelector('figcaption').innerHTML = `第 7 章的 PD 再加 ${v} ms 延迟：增益还能放大 <b>${isFinite(m.gm) ? '× ' + f1(m.gm) : '无穷倍'}</b>；相位裕度 <b>${m.pm.toFixed(0)}°</b>，还能再忍 <b>${Math.round(m.dm * 1000)} ms</b>。`; };
  K.seg(ctlM, { label: '额外延迟', options: [[0, '0'], [50, '50 ms'], [100, '100 ms'], [200, '200 ms']], value: 0, on: show });
  show(0);
}

/* ---------- page 8: separation ---------- */
const sepApi = live(el.querySelector('#figSep'), { mw: 640,
  build: (ctl, draw) => ({ r: K.slider(ctl, { id: 'c9-r', label: '内环比外环快几倍 r', min: 0, max: RS.length - 1, step: 1, value: 4, fmt: v => RS[v] + ' 倍', on: draw }) }),
  draw: () => { const r = RS[+el.querySelector('#c9-r').value], z = Math.sqrt(r) / 2;
    return { svg: figSep(r), cap: `r = ${r}：ζ = <b>${f2(z)}</b>，过冲 <b>${f1(overshoot(z))}%</b>。灰色虚线是内环无限快时（“时间常数”一页的一阶回路）。` }; } });
K.predict(el.querySelector('#prSep'), { q: '姿态环增益 8；角速度环和它一样快（r = 1，带宽都是 8 rad/s）。想要的倾角跳 10°，会怎样？',
  options: ['和内环无限快一样，不冲过头', '能稳住，但冲过头约 16%', '一定越晃越大', '一动不动'], answer: 1,
  hint: '内环慢，相当于给外环加了一段延迟；延迟会让它冲过头，但这个模型里只有一段一阶延迟。',
  reveal: '对：ζ = √1 ÷ 2 = 0.5，过冲约 16%。r = 3.1（本课模型）时只有 0.3%。拖滑块试试。',
  onReveal: () => sepApi.r.set(1) });

/* ---------- page 9: walkthrough ---------- */
K.steps(el.querySelector('#walk9'), { title: '把第 8 章的姿态环（增益 8，角速度环 25）体检一遍', steps: walkSteps });

/* ---------- page 10: links ---------- */
K.tiles(el.querySelector('#rel9'), [
  { title: '第 7 章 · PID', text: 'K<sub>d</sub> 就是阻尼；增益太大和延迟一起会晃。', href: '#c7', go: '回顾第 7 章' },
  { title: '第 8 章 · 级联', text: '“内环快 3–10 倍”：ζ = √r ÷ 2 给出了下限。', href: '#c8', go: '回顾第 8 章' },
  { title: '第 10 章 · 状态反馈与 LQR', text: '不再一个环一个环手调：一次算出所有状态的增益，还自带稳定裕度。', href: '#c10', go: '下一章' },
]);

/* ---------- page 11: tiles + quiz ---------- */
K.tiles(el.querySelector('#key9'), [
  { icon: 'target', title: '稳定 = 推一下会回来', text: '碗底稳定，山顶不稳定，一直晃是临界稳定。稳定也可以冲过头。' },
  { icon: 'clock', stat: { v: 0.125, unit: 's' }, title: '快不快：τ = 1/K，带宽 ≈ K rad/s', text: '目标比带宽快，回路就摆得小、落后多。' },
  { icon: 'alert-triangle', title: '延迟吃掉裕度', text: '增益翻倍，能忍的延迟约减半；内环至少快约 3 倍（ζ = √r ÷ 2）。' },
  { title: '下一章：状态反馈与 LQR', text: '把增益一次算出来，而不是一个环一个环地试。', href: '#c10', go: '去第 10 章' },
]);
K.quiz(el.querySelector('#q9'), 'c9', [
  { q: '说一个控制回路“稳定”，意思是？', o: ['它永远不动', '被推一下以后，偏差会越来越小，回到原处', '它一点都不会冲过头', '它反应很快'], a: 1,
    e: '稳定看的是“推一下会不会回来”。会冲过头也可以是稳定的：第 7 章 K<sub>d</sub> = 2 时冲过头 27%，最后还是回到 1.5 m。反应快不快是另一回事（时间常数、带宽）。',
    h: '想想碗底的球：它会晃几下，但最后回来。' },
  { q: '一阶回路（θ 每秒变化 = K × (θ<sub>d</sub> − θ)），K = 4 /s。时间常数 τ 是多少？', o: ['4 s', '0.25 s', '0.63 s', '2.5 s'], a: 1,
    e: 'τ = 1/K = 0.25 s：过了 0.25 s 走完 63%，0.75 s 走完 95%。0.63 是“63%”这个比例，不是时间；4 是增益本身。',
    h: '时间常数是增益的倒数。' },
  { q: '姿态环带宽约 1.27 Hz。目标改成每秒来回 5 次（5 Hz），会怎样？', o: ['完全跟上', '只摆到约四分之一，而且落后很多', '摆得比目标还大', '马上变得不稳定'], a: 1,
    e: '5 Hz 远高于带宽：只跟上约 25%，落后约 76°。但它仍然是稳定的，只是“跟不上”；跟不上和不稳定是两回事，所以“马上变得不稳定”不对。',
    h: '看“带宽”一页右边那条曲线：频率越高，跟上的幅度越小。' },
  { q: '为什么延迟会让回路晃起来？', o: ['延迟让电机变弱', '修正到得太晚：等它起作用时误差可能已经反向，变成帮倒忙', '延迟让增益变小', '延迟只会让反应慢一点，永远不会晃'], a: 1,
    e: '就像洗澡水：热水 2 秒后才到，人已经又拧了一大把，于是太烫；反过来又太冷。修正落后半个来回（180°）时正好推反。“动手”一页：第 7 章的 PD 加 0.3 s 延迟就越晃越大。“只会让反应慢一点”是常见的直觉，但修正一旦晚到半个来回，就从帮忙变成捣乱。',
    h: '回想洗澡水忽冷忽热的原因。' },
  { q: '第 7 章的 PD（K<sub>p</sub> 6、K<sub>d</sub> 4）最多能忍约 262 ms 延迟。两个增益一起翻倍后，大约还能忍多少？', o: ['约 520 ms', '约 260 ms，不变', '约 145 ms', '0 ms，一加延迟就晃'], a: 2,
    e: '增益越大，回路要对付的摆动越快，同样的延迟落后的角度就越多：×2 时只能忍约 145 ms（“稳定裕度”一页右图）。“约 520 ms”方向反了：增益大不会让它更能忍。所以增益不能无限加，延迟越大，能用的增益越小。',
    h: '增益大了，回路对付的摆动更快还是更慢？同样的延迟落后得多还是少？' },
  { q: '外环增益 K，内环当成时间常数 τ<sub>i</sub> 的一阶回路，r = 内环比外环快几倍。r = 1 时（在这个模型里）会怎样？', o: ['和内环无限快一样，不冲过头', '能稳住，但冲过头约 16%（ζ = 0.5）', '一定越晃越大', '一动不动'], a: 1,
    e: 'ζ = √r ÷ 2 = 0.5，过冲约 16%。这个理想模型里 r 再小也不会发散；真实飞机还有电机延迟和限幅，r 太小时就会发散（第 8 章的演示）。所以经验上要快 3 倍以上。',
    h: '用 ζ = √r ÷ 2 算一算，再查“阻尼”一页的刻度。' },
]);
} });

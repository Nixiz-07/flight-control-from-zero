/* Chapter 15 · 增量与自适应：INDI、MRAC、L1.
   The demo model (K._c15) is defined outside render so tests_basics/c15/numbers.js can recompute every number in node.
   One vertical axis of the course demo aircraft (2.74 kg, Tmax 52.4 N = 1.95 x weight, motor lag 30 ms), position PD
   Kp = Kd = 3 shared by every method (the same PD as chapter 14), accelerometer noise 1 m/s^2 per 2 ms sample. */
(function () {
  const M = 2.74, G = K.g, TMAX = 1.95 * 2.74 * K.g, TAU = 0.03, H = 0.002, KP = 3, KD = 3, NOISE = 1.0, TAUV = 1.0, AS = 10, LAM = 1;
  const PAY = 0.6, PULL = 6, TH_MIN = 0.5, TH_MAX = 8;
  function rng(seed) { let s = seed >>> 0; return () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ t >>> 15, t | 1); t ^= t + Math.imul(t ^ t >>> 7, t | 61); return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
  const gauss = R => () => { let u = 0, v = 0; while (!u) u = R(); while (!v) v = R(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const lpa = (fc, h) => 1 - Math.exp(-2 * Math.PI * fc * h);                       /* discrete first-order low-pass gain */
  const l1gain = h => { const e = Math.exp(-AS * h); return AS * e / (1 - e); };     /* Phi^-1 e^{A_s Ts}, A_s = -a_s */
  /* reference altitude [z, v, a]: hover at 2 m; scenario 'mass' also flies min-jerk steps 2 -> 3 -> 2 m (1.5 s each) every 4 s from t = 4 s */
  function refAt(t, sc) {
    if (sc !== 'mass' || t < 4) return [2, 0, 0];
    const D = 1.5, k = Math.floor((t - 4) / 4), tl = (t - 4) - 4 * k, up = k % 2 === 0, z0 = up ? 2 : 3, dz = up ? 1 : -1;
    if (tl >= D) return [z0 + dz, 0, 0];
    const s = tl / D;
    return [z0 + dz * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5), dz * (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4) / D, dz * (60 * s - 180 * s ** 2 + 120 * s ** 3) / D / D];
  }
  /* the vehicle: altitude z, vertical speed vz, real thrust T (first-order lag to the command), true mass m */
  class Veh {
    constructor() { this.reset(); }
    reset() { this.z = 2; this.vz = 0; this.T = M * G; this.m = M; this.a = 0; }
    step(h, Tc, d) { this.T += (clamp(Tc, 0, TMAX) - this.T) * Math.min(1, h / TAU); this.a = (this.T + d) / this.m - G; this.vz += this.a * h; this.z += this.vz * h; }
  }
  /* one controller; mode 'ndi' | 'dob' | 'indi' | 'indic' | 'l1' | 'mrac'. All: a_want = a_ref + Kp e + Kd e'.
     ndi : T = m^ (g + a_want)                                      (chapter 11: the model inverted, nothing estimated)
     dob : T = m^ (g + a_want) - d^, d^ = LPF[m^ (a_meas + g) - T_cmd(prev)]   (chapter 14's observer, commanded thrust)
     indi: T = LPF(T_meas) + m^ (a_want - LPF(a_meas))              (real thrust from rotor speed, the same filter on both)
     indic: T = T_cmd(prev) + m^ (a_want - LPF(a_meas))             (the mistake: last command, unfiltered -> not in sync)
     l1  : predictor v^' = T_meas/m^ - g + s^ - a_s (v^ - v), s^ = -k (v^ - v) every tick, T = m^ (g + a_want - C(s) s^)
     mrac: reference model z_m'' = a_ref + Kp (r - z_m) + Kd (r' - v_m); s = (v - v_m) + LAM (z - z_m);
           th^' = -gam s (g + a_want), th^ in [0.5, 8] kg; T = th^ (g + a_want)
     est: ndi -; dob / indi / l1: the estimated extra force (N, + up); mrac: th^ (kg) */
  class Ctl {
    constructor(mode, o) { this.mode = mode; this.o = o || {}; this.reset(); }
    reset() { this.dh = 0; this.Tf = M * G; this.af = 0; this.vh = 0; this.sf = 0; this.zm = 2; this.vm = 0; this.th = this.o.mhat || M; this.Tc = M * G; this.est = this.mode === 'mrac' ? this.th : 0; }
    /* s: sensors {z, vz (true, for the PD), am (accelerometer, gravity added back), vm (velocity estimate), Tm (real thrust)}; r: [z, v, a] */
    cmd(h, s, r, o) {
      const md = this.mode, mh = this.o.mhat || o.mhat || M, fc = this.o.fc || o.fc || 4, al = lpa(fc, h);
      const aw = r[2] + KP * (r[0] - s.z) + KD * (r[1] - s.vz);
      let Tc = mh * (G + aw);
      if (md === 'dob') { this.dh += (mh * (s.am + G) - this.Tc - this.dh) * al; Tc -= this.dh; this.est = this.dh; }
      else if (md === 'indi') { this.Tf += (s.Tm - this.Tf) * al; this.af += (s.am - this.af) * al; Tc = this.Tf + mh * (aw - this.af); this.est = mh * (this.af + G) - this.Tf; }
      else if (md === 'indic') { this.af += (s.am - this.af) * al; Tc = this.Tc + mh * (aw - this.af); this.est = 0; }
      else if (md === 'l1') {
        const k = l1gain(h), er = this.vh - s.vm, sg = -k * er;
        this.vh += h * (s.Tm / mh - G + sg - AS * er); this.sf += (sg - this.sf) * al;
        Tc -= mh * this.sf; this.est = mh * this.sf;
      } else if (md === 'mrac') {
        const gam = this.o.gam != null ? this.o.gam : o.gam;
        const am = r[2] + KP * (r[0] - this.zm) + KD * (r[1] - this.vm); this.vm += am * h; this.zm += this.vm * h;
        const sv = (s.vm - this.vm) + LAM * (s.z - this.zm);
        this.th = clamp(this.th - gam * sv * (G + aw) * h, TH_MIN, TH_MAX); Tc = this.th * (G + aw); this.est = this.th;
      }
      this.Tc = clamp(Tc, 0, TMAX); return this.Tc;
    }
  }
  /* sensor noise shared by every vehicle: accelerometer white noise, velocity-estimate error = integrated noise corrected over ~1 s */
  class World {
    constructor(seed) { this.Rn = seed == null ? null : gauss(rng(seed)); this.reset(); }
    reset() { this.t = 0; this.nv = 0; }
    tick(h, noise) { this.t += h; const na = noise ? NOISE * (this.Rn ? this.Rn() : K.randn()) : 0; this.nv += (na - this.nv / TAUV) * h; return { na, nv: this.nv }; }
  }
  /* scenario at time t (event at `at`): extra mass (kg) and external force (N, + up); 'pay' = the payload while hovering only */
  const event = (sc, t, at) => t < at ? [0, 0] : sc === 'mass' || sc === 'pay' ? [PAY, 0] : [0, -PULL];
  /* offline side-by-side run. modes: 'ndi' or {mode, mhat, gam, fc}; o: {sc: 'step' | 'mass', fc, gam, noise, T, at, every, seed, t0}.
     returns per method: mean |error| (cm, after t0), thrust-command jitter (RMS of dT/dt, N/s), peak error (cm, signed),
     trace [t, error cm, est, T command N, z, z_ref] */
  function run(modes, o) {
    const W = new World(o.seed || 1), V = modes.map(() => new Veh()), C = modes.map(m => typeof m === 'string' ? new Ctl(m) : new Ctl(m.mode, m));
    const st = modes.map(() => ({ se: 0, sj: 0, n: 0, pk: 0, tr: [] }));
    const N = Math.round(o.T / H), every = o.every || 10, at = o.at == null ? 1 : o.at, t0 = o.t0 == null ? 0 : o.t0;
    for (let k = 0; k < N; k++) {
      const w = W.tick(H, o.noise !== false), t = W.t, r = refAt(t, o.sc), ev = event(o.sc, t, at);
      V.forEach((v, i) => {
        v.m = M + ev[0];
        const prev = C[i].Tc, Tc = C[i].cmd(H, { z: v.z, vz: v.vz, am: v.a + w.na, vm: v.vz + w.nv, Tm: v.T }, r, o);
        v.step(H, Tc, ev[1]);
        const q = st[i], e = v.z - r[0];
        if (t > t0) { q.se += Math.abs(e); q.sj += ((Tc - prev) / H) ** 2; q.n++; }
        if (Math.abs(e) > Math.abs(q.pk)) q.pk = e;
        if (k % every === 0) q.tr.push([t, e * 100, C[i].est, Tc, v.z, r[0]]);
      });
    }
    return st.map(q => ({ err: q.se / q.n * 100, jit: Math.sqrt(q.sj / q.n), pk: q.pk * 100, tr: q.tr }));
  }
  /* the ideal INDI iteration of the walkthrough (no filter, no lag: one measurement, one correction per round) */
  function rounds(mhat, m, n) {
    let T = mhat * G; const out = [[T, T / m - G]];
    for (let i = 0; i < n; i++) { const a = T / m - G; T += mhat * (0 - a); out.push([T, T / m - G]); }
    return out;
  }
  K._c15 = { M, G, TMAX, TAU, H, KP, KD, NOISE, TAUV, AS, LAM, PAY, PULL, TH_MIN, TH_MAX, rng, gauss, lpa, l1gain, refAt, Veh, Ctl, World, event, run, rounds };
})();

K.add({ id: 'c15', num: 15, title: '增量与自适应：INDI、MRAC、L1', sub: '模型总有错：只补“还差多少”，或者边飞边改模型', render(el) {
const S = K.S, Z = K._c15, M = Z.M, G = Z.G, H = Z.H;
const f1 = (v, d) => (+v).toFixed(d == null ? 2 : d);
const mm = v => (+v).toFixed(2).replace('-', '−');
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const pop = (svg, d) => `<g class="pop" style="--d:${d}s">${svg}</g>`;
const ln = (x1, y1, x2, y2, c, o) => { o = o || {};
  return `<line x1="${(+x1).toFixed(1)}" y1="${(+y1).toFixed(1)}" x2="${(+x2).toFixed(1)}" y2="${(+y2).toFixed(1)}" pathLength="1" class="sv-l-${c}${o.draw === false ? '' : ' draw'}${o.cls ? ' ' + o.cls : ''}"${o.dash ? ' stroke-dasharray="5 4"' : ''} style="--d:${o.d || 0.3}s${o.w ? ';stroke-width:' + o.w : ''}"${o.head === false ? '' : ` marker-end="url(#AH-${c === 'ok' ? 'acc' : c})"`}/>`; };
const pl = (pts, c, o) => { o = o || {};
  return `<polyline points="${pts.map(p => p.join(',')).join(' ')}" pathLength="1" class="sv-l-${c} draw${o.cls ? ' ' + o.cls : ''}"${o.dash ? ' stroke-dasharray="5 4"' : ''} style="fill:none;--d:${o.d || 0.3}s${o.w ? ';stroke-width:' + o.w : ''}" marker-end="url(#AH-${c})"/>`; };
/* K.S.plot series -> glowing traces that draw in (dashed ones stay plain) */
const glowSvg = s => s.replace(/<polyline points="([^"]*)" class="sv-l-(acc|b|soft|warn|ok|bad|ink)"( stroke-dasharray="6 4")?\/>/g, (m, p, c, d) => d ? `<polyline points="${p}" class="sv-l-${c}"${d} style="stroke-width:1.6"/>` : `<polyline points="${p}" pathLength="1" class="sv-l-${c} trace draw" style="--d:.3s"/>`);
const glow = box => { if (K.glow && box) K.glow(box.querySelector('svg') || box); };
const tex = s => K.tex ? K.tex(s, { display: true }) : s;
const stage = (sel, o) => K.stage ? K.stage(el.querySelector(sel), o) : (el.querySelector(sel).innerHTML = K.fig(o.svg, ''));
const tr = (run, j) => run.tr.map(p => [p[0], p[j]]);

/* ---------- numbers: hover with an unknown 0.6 kg payload ---------- */
const MT = M + Z.PAY, W0 = M * G, WT = MT * G, GAP = WT - W0, SAG = GAP / (M * Z.KP), RATIO = 1 - M / MT;
const RD = Z.rounds(M, MT, 8);   /* [T, a] per round */
const KL1 = Z.l1gain(H), L1SS = Math.exp(-Z.AS * H), L1SS8 = Math.exp(-Z.AS * 0.008);
const PULLSAG = Z.PULL / (M * Z.KP);

/* ---------- offline runs (all deterministic, seed 1) ---------- */
const R1 = Z.run([{ mode: 'ndi' }, { mode: 'indi' }], { sc: 'pay', T: 8, noise: false });
const RB = Z.run([{ mode: 'ndi' }, { mode: 'indi', mhat: MT / 2 }, { mode: 'indi', mhat: M }, { mode: 'indi', mhat: MT * 2 }], { sc: 'pay', T: 6, noise: true, t0: 1 });
const RS = Z.run([{ mode: 'indi' }, { mode: 'dob' }, { mode: 'indic' }], { sc: 'step', T: 5, noise: false, every: 2 });
const RE = Z.run([{ mode: 'dob' }, { mode: 'indi' }], { sc: 'step', T: 3, noise: false, every: 2 });
const GAMS = [0.1, 1, 4];
const RG = Z.run(GAMS.map(gm => ({ mode: 'mrac', gam: gm })), { sc: 'mass', T: 12, noise: false });
const RL = Z.run([{ mode: 'mrac', gam: 4 }, { mode: 'mrac', gam: 1 }, { mode: 'l1' }], { sc: 'mass', T: 12, noise: false });
const ndiEnd = R1[0].tr[R1[0].tr.length - 1][1];
const R3 = Z.run(['dob', 'indi', 'l1'], { sc: 'mass', T: 12, noise: true, fc: 4 });   /* the demo's three estimators, one noise draw */

/* ---------- page 1: what NDI gives vs what is needed ---------- */
const figGap = (() => {
  const X0 = 40, Y0 = 220, sc = 5.2, bw = 70, X1 = X0 + 110;
  const bar = (x, v, c, t1, t2, d) => pop(`<rect x="${x}" y="${(Y0 - v * sc).toFixed(1)}" width="${bw}" height="${(v * sc).toFixed(1)}" rx="4" class="sv-fill-${c}" opacity=".85"/>` +
    `<text x="${x + bw / 2}" y="${(Y0 - v * sc + 24).toFixed(1)}" text-anchor="middle" class="sv-t" style="fill:#fff">${f1(v)} N</text>` + S.text(x + bw / 2, Y0 + 18, t1, 'sv-s') + S.text(x + bw / 2, Y0 + 34, t2, 'sv-s'), d);
  return S.svg(400, 260,
    `<line x1="20" y1="${Y0}" x2="390" y2="${Y0}" class="sv-l-ink" style="stroke-width:1.5"/>` +
    g('b-need', bar(X0, WT, 'warn', '实际需要', `${f1(MT)} kg × g`, 0.2)) +
    g('b-ndi', bar(X1, W0, 'acc', 'NDI 给的', `${M} kg × g`, 0.4)) +
    g('b-gap', pop(`<rect x="${X1}" y="${(Y0 - WT * sc).toFixed(1)}" width="${bw}" height="${(GAP * sc).toFixed(1)}" rx="4" class="sv-fill-bad" opacity=".22"/>` +
      S.text(X1 + bw + 8, Y0 - WT * sc + GAP * sc / 2 + 5, `少 ${f1(GAP)} N`, 'sv-t bad', 'start'), 0.7)) +
    g('b-pd', pop(`<rect x="262" y="96" width="128" height="80" rx="8" class="sv-box"/>` + S.text(326, 118, '只能靠 PD 补', 'sv-t') +
      S.text(326, 142, `偏 ${f1(SAG * 100, 0)} cm`, 'sv-t bad') + S.text(326, 164, `${f1(GAP)} ÷ (${M} × 3)`, 'sv-s'), 1.0)),
    'NDI 按以为的质量给推力，比实际需要少 5.89 N');
})();
const figNdiTrace = (w, h) => S.svg(w, h, glowSvg(S.plot(0, 0, w, h, { title: '高度误差（cm），第 1 秒挂上 0.6 kg', x: [0, 8], y: [-90, 10], xu: 's', yt: [-80, -40, 0],
  series: [{ pts: tr(R1[0], 1), c: 'soft', label: 'NDI（只用模型）' }] })) + pop(S.text(w - 16, h - 40, `停在 ${f1(ndiEnd, 0)} cm，回不去`, 'sv-nb bad', 'end'), 0.9), 'NDI 挂货后的高度误差');

/* ---------- page 2: INDI block diagram ---------- */
const figIndi = S.svg(460, 300,
  g('n-ref', S.box(6, 14, 140, 50, '想要的加速度', 'a要（来自 PD）')) +
  g('n-imu', S.box(6, 100, 140, 50, '测到的加速度', 'a测（加速度计）')) +
  g('n-act', S.box(6, 196, 140, 56, '现在的推力', 'T测（电机转速算）', 'b')) +
  g('n-sub', S.box(184, 56, 124, 54, '还差多少', 'm̂ ×（a要 − a测）', 'hl')) +
  g('n-add', S.box(334, 128, 120, 54, '新推力', 'T测 + 增量')) +
  g('n-plane', S.box(334, 232, 120, 50, '飞机', '')) +
  ln(146, 39, 182, 74, 'warn', { cls: 'a-ref' }) + ln(146, 125, 182, 94, 'acc', { cls: 'a-imu' }) +
  pl([[308, 83], [394, 83], [394, 126]], 'acc', { cls: 'a-inc' }) + S.text(352, 76, '增量 ΔT', 'sv-s acc') +
  ln(146, 224, 332, 162, 'b', { cls: 'a-act' }) +
  ln(394, 182, 394, 230, 'soft', { cls: 'a-out' }) +
  pl([[334, 270], [24, 270], [24, 254]], 'soft', { cls: 'a-fb', dash: 1 }) + S.text(180, 290, '下一刻再测一次', 'sv-s') +
  pop(S.text(244, 140, '只用到 m̂', 'sv-t'), 0.8),
  'INDI：在现在的推力上，只补还差的那点加速度');

/* ---------- page 3: walkthrough figures (820 wide) ---------- */
function wk(T, a, pay, lines, needLine) {
  const cx = 150, cy = 100, s = 2.1;
  let b = S.quad(cx, cy, 0, 64, {}) + ln(cx, cy - 14, cx, cy - 14 - T * s, 'acc', { w: 3.5, draw: false }) + S.text(cx + 10, cy - 20 - T * s + 14, 'T = ' + f1(T) + ' N', 'sv-n', 'start');
  const mg = (pay ? MT : M) * G;
  b += ln(cx - 30, cy + 10, cx - 30, cy + 10 + mg * s, 'ink', { w: 2.5, draw: false }) + S.text(cx - 38, cy + 6 + mg * s, '重力 ' + f1(mg) + ' N', 'sv-s', 'end');
  if (pay) b += `<line x1="${cx + 8}" y1="${cy + 8}" x2="${cx + 8}" y2="${cy + 50}" class="sv-l-ink" style="stroke-width:1.5"/><rect x="${cx - 8}" y="${cy + 50}" width="32" height="24" rx="3" class="sv-fill-warn" opacity=".85"/>` + S.text(cx + 8, cy + 92, '货 0.6 kg', 'sv-s warn');
  if (Math.abs(a) > 0.005) b += ln(cx + 70, cy, cx + 70, cy - a * 30, 'bad', { w: 3, draw: false }) + S.text(cx + 80, cy - a * 15 + 4, 'a = ' + mm(a) + ' m/s²', 'sv-s bad', 'start');
  else b += S.text(cx + 76, cy + 4, 'a = 0', 'sv-s', 'start');
  lines.forEach((l, i) => { b += S.text(360, 50 + i * 34, l[0], l[1] || 'sv-t', 'start'); });
  if (needLine) b += `<line x1="${cx + 40}" y1="${(cy - 14 - WT * s).toFixed(1)}" x2="${cx + 120}" y2="${(cy - 14 - WT * s).toFixed(1)}" class="sv-l-warn" stroke-dasharray="4 3"/>` + S.text(cx + 124, cy - 10 - WT * s, '需要 ' + f1(WT) + ' N', 'sv-s warn', 'start');
  return S.svg(820, 240, b, 'INDI 每一轮的推力和加速度');
}
const [T0, A0] = RD[0], [T1, A1] = RD[1], [T2, A2] = RD[2], TN = RD[RD.length - 1][0];
const wk1 = wk(W0, 0, false, [['悬停：控制器以为 m̂ = ' + M + ' kg'], ['推力 = ' + M + ' × 9.81 = ' + f1(W0) + ' N', 'sv-n'], ['推力正好等于重力，加速度 0', 'sv-s']]);
const wk2 = wk(T0, A0, true, [['挂上 0.6 kg：真实质量 ' + f1(MT) + ' kg'], ['推力还是 ' + f1(T0) + ' N，不够了', 'sv-n'], ['加速度计测到 a测 = ' + f1(T0) + ' ÷ ' + f1(MT) + ' − 9.81 = ' + mm(A0), 'sv-s']], true);
const wk3 = wk(T1, A1, true, [['第 1 轮：还差 0 − (' + mm(A0) + ') = ' + f1(-A0) + ' m/s²'], ['增量 = ' + M + ' × ' + f1(-A0) + ' = ' + f1(T1 - T0) + ' N', 'sv-nb'], ['新推力 ' + f1(T0) + ' + ' + f1(T1 - T0) + ' = ' + f1(T1) + ' N', 'sv-n'], ['再测：a测 = ' + mm(A1) + ' m/s²，还差一点', 'sv-s']], true);
const wk4 = wk(T2, A2, true, [['第 2 轮：增量 = ' + M + ' × ' + f1(-A1) + ' = ' + f1(T2 - T1) + ' N'], ['新推力 ' + f1(T2) + ' N', 'sv-n'], ['剩下的差每轮 × ' + f1(RATIO) + '（= 1 − ' + M + ' ÷ ' + f1(MT) + '）', 'sv-nb'], ['m̂ 估小了，所以每轮只补上 82%', 'sv-s']], true);
const wk5 = wk(TN, 0, true, [['几轮以后：推力 ' + f1(TN) + ' N'], ['= ' + f1(MT) + ' × 9.81，正好托住货', 'sv-n'], ['没有人告诉控制器多了 0.6 kg', 'sv-nb'], ['m̂ 错了，只是补得慢一点', 'sv-s']], true);
const wk6 = wk(W0, 0, true, [['对比 NDI（第 11 章）：不测加速度'], ['推力按 m̂ 算：还是 ' + f1(W0) + ' N', 'sv-n'], ['少的 ' + f1(GAP) + ' N 只能靠 PD：偏 ' + f1(SAG * 100, 0) + ' cm', 'sv-t bad'], ['偏到 ' + M + ' × 3 × 误差 = ' + f1(GAP) + ' N 才停', 'sv-s']], true);

/* ---------- page 4: INDI with a wrong m^ (noise on) ---------- */
const figRobust = (() => {
  const W = 820, Hh = 230, w2 = W / 2;
  const L = [{ c: 'soft', label: 'NDI', dash: 1 }, { c: 'b', label: 'm̂ 小一半' }, { c: 'acc', label: `m̂ = ${M}` }, { c: 'ok', label: 'm̂ 大一倍' }];
  const left = glowSvg(S.plot(0, 0, w2 - 6, Hh, { title: '高度误差（cm），第 1 秒挂上 0.6 kg', x: [0, 6], y: [-80, 10], xu: 's', yt: [-80, -40, 0], series: RB.map((r, i) => ({ pts: tr(r, 1), c: L[i].c, dash: L[i].dash })) }));
  const right = glowSvg(S.plot(w2 + 6, 0, w2 - 6, Hh, { title: '推力指令（N）', x: [0, 6], y: [20, 45], xu: 's', yt: [20, 30, 40], series: RB.slice(1).map((r, i) => ({ pts: tr(r, 3), c: L[i + 1].c })) }));
  const leg = L.map((l, i) => S.text(60 + i * 190, Hh + 20, '— ' + l.label, 'sv-s ' + (l.c === 'soft' ? '' : l.c), 'start')).join('');
  return S.svg(W, Hh + 30, left + right + leg, 'm̂ 估错时 INDI 的高度误差和推力指令');
})();

/* ---------- page 5: the actuator term must be in sync ---------- */
const figSync = (() => {
  const W = 820, Hh = 220, w2 = W / 2;
  const left = glowSvg(S.plot(0, 0, w2 - 6, Hh, { title: '高度误差（cm），第 1 秒被往下拽 6 N', x: [0, 5], y: [-30, 10], xu: 's', yt: [-30, -20, -10, 0],
    series: [{ pts: tr(RS[2], 1), c: 'bad' }, { pts: tr(RS[1], 1), c: 'b' }, { pts: tr(RS[0], 1), c: 'acc' }] }));
  const right = glowSvg(S.plot(w2 + 6, 0, w2 - 6, Hh, { title: '推力指令（N）', x: [0, 5], y: [0, 55], xu: 's', yt: [0, 25, 50],
    series: [{ pts: tr(RS[2], 3), c: 'bad' }, { pts: tr(RS[1], 3), c: 'b' }, { pts: tr(RS[0], 3), c: 'acc' }] }));
  const leg = S.text(10, Hh + 20, '— INDI：真实推力（转速）+ 同一滤波', 'sv-s acc', 'start') + S.text(300, Hh + 20, '— 指令推力 + 同一滤波', 'sv-s b', 'start') +
    S.text(530, Hh + 20, '— 上一刻指令，不同步', 'sv-s bad', 'start');
  return S.svg(W, Hh + 30, left + right + leg, '执行器那一项和加速度对不上时间，推力在 0 和最大值之间乱跳');
})();
const syncPk = RS.map(r => r.pk), syncJit = RS.map(r => r.jit);
const syncLate = (() => { const v = RS[2].tr.filter(p => p[0] > 3.5); return v.reduce((a, p) => a + p[1], 0) / v.length; })();

/* ---------- page 6: outer-loop INDI = the observer ---------- */
const figEq = S.svg(820, 210, glowSvg(S.plot(0, 0, 820, 210, { title: '估出来的外力（N），第 1 秒被往下拽 6 N', x: [0, 3], y: [-8, 2], xu: 's', yt: [-6, -3, 0],
  hl: [{ v: -Z.PULL, c: 'bad', label: '真实 −6 N' }],
  series: [{ pts: tr(RE[0], 2), c: 'b', label: '第 14 章观测器的估计' }, { pts: tr(RE[1], 2), c: 'acc', label: 'INDI 里藏着的估计' }] })), '两种说法估出的外力几乎重合');
const eqDiff = Math.max(...RE[0].tr.map((p, i) => Math.abs(p[2] - RE[1].tr[i][2])));

/* ---------- page 7: MRAC block diagram ---------- */
const figMrac = S.svg(460, 300,
  g('n-r', S.box(6, 120, 90, 50, '目标高度', 'r')) +
  g('n-model', S.box(130, 14, 150, 54, '参考模型（榜样）', '理想飞机该怎么飞', 'px')) +
  g('n-ctl', S.box(130, 120, 150, 54, '控制器', 'θ̂ ×（g + a要）')) +
  g('n-plane', S.box(130, 226, 150, 50, '真飞机', '真实质量未知')) +
  g('n-law', S.box(316, 120, 120, 54, '自适应律', '调 θ̂，快慢 = γ', 'hl')) +
  g('n-cmp', S.box(316, 226, 120, 50, '比较', 'e = z − z榜样', 'hl')) +
  pl([[96, 145], [112, 145], [112, 41], [128, 41]], 'warn', { cls: 'a-rm' }) + ln(96, 145, 128, 145, 'soft', { cls: 'a-rc' }) +
  ln(205, 174, 205, 224, 'soft', { cls: 'a-cp' }) +
  pl([[280, 41], [450, 41], [450, 251], [438, 251]], 'warn', { cls: 'a-zm' }) + S.text(444, 100, 'z榜样', 'sv-s warn', 'end') +
  ln(280, 251, 314, 251, 'acc', { cls: 'a-z' }) + S.text(296, 244, 'z', 'sv-s acc') +
  ln(376, 226, 376, 176, 'acc', { cls: 'a-e' }) + S.text(384, 206, 'e', 'sv-s acc', 'start') +
  ln(316, 147, 282, 147, 'acc', { cls: 'a-th' }) + S.text(299, 138, 'θ̂', 'sv-s acc'),
  'MRAC：比较真飞机和参考模型，用误差在线调参数 θ̂');

/* ---------- page 8: adaptation gain (MRAC) ---------- */
const thEnd = RG.map(r => r.tr[r.tr.length - 1][2]);
const thSd = RG.map(r => { const v = r.tr.filter(p => p[0] > 8).map(p => p[2]), mu = v.reduce((a, b) => a + b, 0) / v.length; return Math.sqrt(v.reduce((a, b) => a + (b - mu) ** 2, 0) / v.length); });
const GC = ['b', 'acc', 'bad'];
function figGamma(i) {
  const W = 820, Hh = 220, w2 = W / 2, r = RG[i];
  const left = glowSvg(S.plot(0, 0, w2 - 6, Hh, { title: '高度误差（cm）', x: [0, 12], y: [-40, 40], xu: 's', yt: [-40, -20, 0, 20, 40], series: [{ pts: tr(r, 1), c: GC[i] }] }));
  const right = glowSvg(S.plot(w2 + 6, 0, w2 - 6, Hh, { title: '学到的质量 θ̂（kg）', x: [0, 12], y: [0, 8.5], xu: 's', yt: [0, 2, 4, 6, 8],
    hl: [{ v: MT, c: 'warn', label: `真实 ${f1(MT)} kg` }], series: [{ pts: tr(r, 2), c: GC[i] }] }));
  return S.svg(W, Hh, left + right, 'γ = ' + GAMS[i] + ' 时 MRAC 的误差和学到的质量');
}

/* ---------- page 9: L1 block diagram + MRAC (fast) vs L1 ---------- */
const figL1 = S.svg(460, 300,
  g('n-pred', S.box(6, 20, 140, 54, '预测器', '模型 + σ̂ → 预测速度')) +
  g('n-meas', S.box(6, 120, 140, 50, '测到的速度 v', '来自状态估计')) +
  g('n-err', S.box(176, 70, 110, 54, '预测误差', '预测 − 测到')) +
  g('n-ad', S.box(320, 20, 134, 54, '快速自适应', '每 2 ms 更新 σ̂', 'hl')) +
  g('n-lpf', S.box(320, 120, 134, 54, '低通 C(s)', '只放过慢的部分')) +
  g('n-ctl', S.box(320, 226, 134, 50, '控制器', '推力里减掉它')) +
  ln(146, 47, 174, 88, 'soft', { cls: 'a-p' }) + ln(146, 145, 174, 108, 'soft', { cls: 'a-m' }) +
  ln(286, 88, 318, 56, 'acc', { cls: 'a-e' }) +
  pl([[387, 20], [387, 8], [76, 8], [76, 18]], 'acc', { cls: 'a-back', dash: 1 }) + S.text(233, 24, 'σ̂ 回到预测器', 'sv-s') +
  ln(387, 74, 387, 118, 'acc', { cls: 'a-s' }) + S.text(395, 100, 'σ̂（快、毛）', 'sv-s acc', 'start') +
  ln(387, 174, 387, 224, 'b', { cls: 'a-o' }) + S.text(395, 204, '平滑的估计', 'sv-s b', 'start') +
  pop(S.text(160, 232, 'σ̂：估出的', 'sv-t') + S.text(160, 252, '“多出来的加速度”', 'sv-t'), 0.8),
  'L1：估计环跑得很快，送去控制之前再过一道低通');
const figL1vs = S.svg(820, 220, glowSvg(S.plot(0, 0, 820, 220, { title: '高度误差（cm），第 1 秒挂上 0.6 kg，之后上下飞', x: [0, 12], y: [-40, 40], xu: 's', yt: [-40, -20, 0, 20, 40],
  series: [{ pts: tr(RL[0], 1), c: 'bad', label: 'MRAC γ = 4（学得猛）' }, { pts: tr(RL[1], 1), c: 'ink', label: 'MRAC γ = 1' }, { pts: tr(RL[2], 1), c: 'ok', label: 'L1（快学 + 低通 4 Hz）' }] })), 'MRAC 学得猛会振荡，L1 学得更快却很平稳');

/* ---------- page 11: relations ---------- */
const figRel = S.svg(820, 250,
  pop(S.box(320, 92, 180, 66, '第 15 章', 'INDI · MRAC · L1', 'hl'), 0.2) +
  [[10, 8, '第 11 章 NDI', '反算要完整模型', 0.3, '#c11'], [10, 176, '第 14 章 观测器', '外环 INDI 展开就是它', 0.4, '#c14'], [320, 0, '第 13 章 微分平坦', 'Tal & Karaman：平坦 + INDI', 0.35, '#c13'],
   [630, 8, '第 16 章 MPC', 'NMPC + INDI、L1 + NMPC', 0.5, '#c16'], [630, 176, '第 17 章 机械臂', '臂的力前馈 + INDI 估其余', 0.6, '#c17'], [320, 184, '后面：学习型自适应', 'Neural-Fly：学出基函数', 0.7, '#papers']]
    .map(([x, y, t, s, d]) => pop(S.box(x, y, 180, 58, t, s, 'b'), d)).join('') +
  ln(190, 40, 318, 108, 'b', { d: 0.5 }) + ln(190, 202, 318, 142, 'b', { d: 0.6 }) + ln(410, 58, 410, 90, 'b', { d: 0.55 }) +
  ln(502, 108, 628, 40, 'acc', { d: 0.7 }) + ln(502, 142, 628, 202, 'acc', { d: 0.8 }) + ln(410, 160, 410, 182, 'acc', { d: 0.9 }),
  '本章和其他章的关系');

/* ---------- formulas ---------- */
const TX_NDI = '\\cacc{T} = \\qc{mh}{bad}{\\hat m}\\,\\big(g + \\cwarn{a_{\\text{要}}}\\big)';
const TX_INDI = '\\qc{new}{ink}{T_{\\text{新}}} = \\qc{act}{b}{T_{\\text{测}}} + \\qc{inc}{acc}{\\hat m\\,\\big(\\qc{ref}{warn}{a_{\\text{要}}} - \\qc{imu}{acc}{a_{\\text{测}}}\\big)}';
const TX_WHY = '\\begin{aligned}\\text{现在：}\\quad m\\,\\cacc{a_{\\text{测}}} &= \\cb{T_{\\text{测}}} - m g + \\cbad{d}\\\\ \\text{下一刻（想要）：}\\quad m\\,\\cwarn{a_{\\text{要}}} &= T_{\\text{新}} - m g + \\cbad{d}\\\\ \\text{相减：}\\quad T_{\\text{新}} &= \\cb{T_{\\text{测}}} + m\\,\\big(\\cwarn{a_{\\text{要}}} - \\cacc{a_{\\text{测}}}\\big)\\;\\approx\\; \\cb{T_{\\text{测}}} + \\cbad{\\hat m}\\,\\big(\\cwarn{a_{\\text{要}}} - \\cacc{a_{\\text{测}}}\\big)\\end{aligned}';
const TX_EQ = '\\underbrace{\\cb{T_{\\text{测}}} + \\hat m\\,(a_{\\text{要}} - a_{\\text{测}})}_{\\text{INDI}} \\;=\\; \\hat m\\,(g + a_{\\text{要}}) \\;-\\; \\underbrace{\\cacc{\\big[\\,\\hat m\\,(a_{\\text{测}} + g) - T_{\\text{测}}\\,\\big]}}_{\\text{第 14 章的 }\\hat d}';
const TX_MRAC = '\\qc{law}{acc}{\\dot{\\hat\\theta}} = -\\,\\qc{gam}{bad}{\\gamma}\\;\\cdot\\;\\qc{err}{acc}{s}\\;\\cdot\\;(g + a_{\\text{要}}),\\qquad \\qc{err2}{acc}{s} = \\dot e + e,\\quad e = z - \\qc{zm}{warn}{z_{\\text{榜样}}}';
const TX_L1 = '\\qc{ad}{acc}{\\hat\\sigma = -k\\,(\\hat v - v)},\\qquad T = \\hat m\\,\\big(g + a_{\\text{要}} - \\qc{lpf}{b}{C(s)\\,\\hat\\sigma}\\big)';

const STYLE = '<style>.sv-l-ok{stroke:var(--ok);stroke-width:2.2;fill:none}.sv-s.ok,.sv-nb.ok{fill:var(--ok)}.c15-legend{display:flex;flex-wrap:wrap;gap:4px 14px;font-size:13.5px;color:var(--soft);margin:4px 0 0}'
  + '.c15-gl{font-size:14.5px;line-height:1.65;max-width:74ch;margin:8px 0;padding:6px 12px;border-left:3px solid var(--accent);background:var(--tint);border-radius:0 8px 8px 0}'
  + '.c15-gl::before{content:"名词";display:inline-block;font:600 11.5px/1.6 var(--f-mono);color:var(--accent);margin-right:8px;letter-spacing:.06em}.c15-gl.leg::before{content:"符号"}.c15-gl b{color:var(--accent)}</style>';
const gl = (html, leg) => `<p class="c15-gl${leg ? ' leg' : ''}">${html}</p>`;   /* visible term / symbol box */

el.innerHTML = `${STYLE}
<div id="hook"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>模型算错了（比如不知道挂了货），INDI 为什么还能飞准？它要测什么？</li>
<li>MRAC 怎么“边飞边学”？学得太猛为什么会振荡？</li>
<li>L1 怎样做到“学得快、用得稳”？它们和第 14 章的观测器是什么关系？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c4">第 4 章</a> 动力学（牛顿第二定律、电机滞后）· <a href="#c7">第 7 章</a> PID · <a href="#c11">第 11 章</a> NDI（用模型反算推力）· <a href="#c14">第 14 章</a> 扰动观测器、低通滤波</p>

<h2>模型总有算错的时候</h2>
<p class="lead1">第 11 章的 NDI 用模型反算推力。可模型里的质量 m̂ 只是控制器“以为”的，挂上货它也不知道。</p>
${gl('<b>NDI</b>（非线性动态逆，<a href="#c11">第 11 章</a>讲过）：先由 PD 定“想要的加速度” a<sub>要</sub>，再用模型反算推力：推力 = 以为的质量 × (g + a<sub>要</sub>)。<b>m̂</b>（读作 m-hat，“帽子”表示估计值）：控制器以为的质量。g = 9.81 m/s²。本章只看竖直方向，推力向上。')}
<div class="figrow"><div><div class="formula" id="fxNdi">${tex(TX_NDI)}</div><div id="pr1"></div></div>
${K.fig(figGap, `挂货后需要 ${f1(WT)} N，NDI 只给 ${f1(W0)} N：少的只能靠 PD 偏一段距离来补。`)}</div>
<p class="try" data-chip="本章">两条出路：<b>只算“还差多少”</b>（INDI，不怕模型错），或者<b>边飞边改模型</b>（叫<b>自适应控制</b>：飞行中根据测量自动调整控制器里的参数，如 MRAC、L1）。</p>
${K.more('展开：数字怎么来的、还有哪些模型误差', `<p>NDI 的英文是 nonlinear dynamic inversion。</p>
<p>数字：以为 m̂ = ${M} kg，给推力 ${M} × 9.81 = ${f1(W0)} N；挂上 0.6 kg 后真实质量 ${f1(MT)} kg，需要 ${f1(WT)} N，少 ${f1(GAP)} N。PD 的力 = m̂ × Kp × 误差（Kp = 3，和第 14 章同一个 PD），所以误差要到 ${f1(GAP)} ÷ (${M} × 3) = ${f1(SAG, 3)} m 才停（第 7 章：比例控制的稳态误差）。</p>
<p>其他常见的模型误差：电池电压下降（同样的指令推力变小）、推力系数不准、重心偏、风和阻力（第 14 章）。自适应控制的英文是 adaptive control。</p>`)}

<h2>INDI：只算还差多少</h2>
<p class="lead1">像调淋浴水温：不用知道热水器的公式，水凉了就再拧一点。INDI 只算推力要“再加多少”。</p>
${gl('<b>INDI</b> = 增量非线性动态逆（incremental NDI）。“动态逆”就是 NDI 的反算；“增量”指不从零算推力，而是在<b>测到的</b>当前推力上加一个修正。')}
<div id="stIndi"></div>
<div class="formula" id="fxIndi">${tex(TX_INDI)}</div>
<p class="c15-legend"><span>T<sub>测</sub>：现在真实的推力</span><span>a<sub>测</sub>：测到的加速度</span><span>a<sub>要</sub>：想要的加速度</span><span>m̂：以为的质量</span></p>
${K.more('展开：INDI 从哪里来', `<p>INDI 最早、最常见的用法在<b>角速度环</b>：用测到的角加速度和电机转速修正力矩（Smeur、Chu、de Croon 2016，512 Hz，小型四旋翼）。Tal 和 Karaman（2021）把它也用在<b>外环</b>（加速度 → 推力向量这一层），再和第 13 章的微分平坦结合，跟踪很激进的轨迹。本章讲的是外环这一层，只看竖直方向。</p>`)}

<h2>INDI，用数字走一遍</h2>
<p class="lead1">用上一页的式子，一轮一轮算：控制器不知道挂了货，推力怎么自己补上去？</p>
<div id="walk"></div>
${K.more('展开：真实的 INDI 不是“一轮一轮”的', `<p>为了看清楚，这里把 INDI 画成“测一次、改一次”的一轮一轮，而且假设推力立刻到位。真实的 INDI 每 2 ms（或更快）算一次；加速度计很吵，测量要过低通滤波（第 14 章），电机也有约 30 ms 的滞后（第 4 章），所以补上去是连续、平滑的。下一页的仿真包含了滤波、电机滞后和噪声，结论一样：最后推力 = ${f1(WT)} N。</p>
<p>每轮剩下的差 × (1 − m̂/m) = 1 − ${M}/${f1(MT)} = ${f1(RATIO, 3)}。如果 m̂ 正好等于真实质量，一轮就补完；m̂ 偏小补得慢，m̂ 偏大会补过头（这个理想算法里 m̂ 超过真实质量的 2 倍就会越补越乱；有滤波时情况不同，见下一页）。</p>`)}

<h2>不怕模型算错</h2>
<p class="lead1">把“现在”和“下一刻”两个式子相减：看不见的力 d 和重力都消掉了，只剩质量。真实质量不知道，就用以为的 m̂ 代替。</p>
<div class="formula" id="fxWhy">${tex(TX_WHY)}</div>
${gl('<b>m</b> 真实质量（控制器不知道）· <b>d</b> 所有看不见的力（风、货物多出来的重量……，第 14 章的“扰动”）· <b>T<sub>新</sub></b> 下一刻要给的推力。只要 d 在几毫秒里几乎不变，两式一减它就没了。所以说 INDI 对模型误差<b>鲁棒</b>（robust：模型有误差，性能仍然好）。', 1)}
<div id="pr4"></div>
${K.more('展开：为什么 m̂ 还重要、这个推导靠什么假设', `<p>真实质量 m 没有出现在最终的式子里，控制器只用 m̂ 把“还差的加速度”换算成力：m̂ 只决定每次补多少，不决定最后补到哪。</p>
<p>上面的仿真（加速度计噪声开着，第 1 秒挂上 0.6 kg）：m̂ 小一半时最大下沉 ${f1(-RB[1].pk, 1)} cm，m̂ = ${M} kg 时 ${f1(-RB[2].pk, 1)} cm，m̂ 大一倍时 ${f1(-RB[3].pk, 1)} cm；推力指令的抖动（每秒变化量的均方根）分别是 ${f1(RB[1].jit, 0)}、${f1(RB[2].jit, 0)}、${f1(RB[3].jit, 0)} N/s。m̂ 越大，测量噪声被放大得越多。三种情况最后都回到目标高度；NDI 停在 ${f1(RB[0].tr[RB[0].tr.length - 1][1], 0)} cm。</p>`)}

<h2>INDI 要测两样东西</h2>
<p class="lead1">一是加速度，二是现在真实的推力（由电机转速算）。两者要过同一个低通滤波器（第 14 章），时间才对得上。</p>
${K.fig(figSync, `推力若用“上一刻的指令”又不同步滤波：电机还没跟上就再加一次，指令在 0 和 52.4 N 之间乱跳，高度偏 ${f1(-syncLate, 0)} cm 回不来。`)}
${K.more('展开：为什么要“对得上时间”、真机上怎么测推力', `<p>INDI 的前提是：T<sub>测</sub> 和 a<sub>测</sub> 描述的是<b>同一个时刻</b>。加速度计读数要低通滤波（变慢了几十毫秒），那推力也要过<b>同一个</b>滤波器，两者才“对得齐”（Smeur 等 2016 特别强调这一点）。上一刻的指令推力电机还没执行到位（第 4 章：电机滞后约 30 ms），加速度计还没看到它的效果，INDI 就以为“还不够”，再加一次，于是来回过冲：图里红线的推力在 0 和最大推力之间打，平均推力也不对，高度停在约 ${f1(-syncLate, 0)} cm 以下回不来；指令抖动 ${f1(syncJit[2], 0)} N/s（INDI 只有 ${f1(syncJit[0], 0)} N/s）。</p>
<p>真机上“现在的推力”一般从<b>电机转速</b>算（推力 ≈ 系数 × 转速²，第 3 章）：Smeur 等（2016）用 512 Hz 的转速反馈；Tal 和 Karaman（2021）的飞控 2 kHz 运行，用电调测转速。蓝线说明另一条路也行：指令推力也过同一个滤波器（它就是下一页要讲的“观测器”）。</p>`)}
${K.ours('', '')}

<h2>外环 INDI ≈ 扰动观测器</h2>
<p class="lead1">把 INDI 的式子展开，方括号里正是第 14 章观测器估的外力 d̂：同一件事，两种说法。</p>
<div class="formula">${tex(TX_EQ)}</div>
${K.fig(figEq, `头 0.1 秒观测器快一点（最大差 ${f1(eqDiff, 1)} N：它用的指令推力比电机真实推力早约 30 ms），之后两条线重合。`)}
${K.more('展开：怎么展开的、什么时候两者不一样', `<p>第 14 章的扰动观测器：d̂ = 低通[ m̂·a<sub>测</sub> − 已知的力 ]，已知的力 = 推力 − 重力，再从推力里减掉 d̂：T = m̂(g + a<sub>要</sub>) − d̂。把 d̂ 代进去，m̂g 一加一减抵消，剩下 T<sub>测</sub> + m̂(a<sub>要</sub> − a<sub>测</sub>)：正是 INDI（两边用同一个低通）。所以在外环，“INDI”和“扰动观测器 + 推力里减掉 d̂”是同一个算法，第 14 章“截止频率越高越快、也越抖”的权衡在这里完全一样。</p>
<p>两者的差别：INDI 用测到的推力，观测器常用指令推力（电机滞后造成一点差别）；在角速度环里，INDI 直接用电机转速反馈，和常见的观测器写法差得更多。</p>`)}

<h2>MRAC：跟着榜样学</h2>
<p class="lead1">另一条路：边飞边改模型参数。先给一个“榜样”——参考模型，它说明理想中飞机该怎么飞。</p>
${gl('<b>MRAC</b> = 模型参考自适应控制（model reference adaptive control）。<b>参考模型</b>：电脑里跑的一架“理想飞机”（质量正好、没有外力、同一个 PD），对同样的目标飞出“理想高度” z<sub>榜样</sub>。真飞机和它不一样，就说明控制器里的参数不对，于是改参数。')}
<div id="stMrac"></div>
<div class="formula" id="fxMrac">${tex(TX_MRAC)}</div>
<p>用一句话说：θ̂ 每秒改多少 = −γ × s × (g + a<sub>要</sub>)。飞得比榜样低（s &lt; 0），θ̂ 就变大，推力跟着变大；γ 越大改得越快。</p>
<p class="c15-legend"><span>θ̂：学到的质量</span><span>γ：自适应增益（学多快）</span><span>e：真飞机比榜样高多少</span><span>s = ė + e：误差加上误差的变化速度</span><span>θ̂ 上的点：每秒的变化量</span></p>
${K.more('展开：MIT 规则、这条自适应律从哪来', `<p>最早的调参办法叫 <span class="term">MIT 规则</span>（1958 年前后由 MIT 仪器实验室提出）：参数沿着“让误差平方变小”的方向挪一小步，挪的速度 = γ × 误差 × 灵敏度（参数变一点，误差变多少）。这里推力 = θ̂ × (g + a<sub>要</sub>)，所以灵敏度正比于 (g + a<sub>要</sub>)。本章用的是它的稳妥版本：误差用 s = ė + e（ė 是误差的变化速度），这是用李雅普诺夫方法（一种证明稳定的办法）推出的标准形式。符号：飞得比榜样低（e &lt; 0），θ̂ 就变大，推力跟着变大。</p>
<p>这里 θ̂ 只有一个：“以为的质量”。被往下拽的力也会被它当成“更重”一起学进去。PX4 里也有类似的东西：悬停推力估计器在线估“悬停要多少油门”（见“在真实系统里”）。</p>`)}

<h2>学得太猛会振荡</h2>
<p class="lead1">γ 越大学得越快。可调得太猛，θ̂ 会冲过头，飞机跟着上下振荡。</p>
<div id="pr8"></div>
<div class="svgfig" id="gbox"><div class="gsw"></div><div class="gfig"></div><p class="gcap" style="font-size:14px;color:var(--soft);margin:0"></p></div>
${K.more('展开：为什么会振荡，和“模型里没写的动态”', `<p>同一个仿真（第 1 秒挂上 0.6 kg，第 4 秒开始在 2 m 和 3 m 之间上下飞，没有噪声）：γ = 0.1 时最大误差 ${f1(Math.abs(RG[0].pk), 0)} cm，学得慢；γ = 1 时 ${f1(Math.abs(RG[1].pk), 0)} cm，θ̂ 停在 ${f1(thEnd[1])} kg；γ = 4 时 θ̂ 在 ${Z.TH_MIN} 到 ${Z.TH_MAX} kg 的限幅之间来回打（第 8 秒后标准差 ${f1(thSd[2], 1)} kg），推力在 0 和最大值之间跳。这个模型里 γ = 2 还稳，2.5 开始振荡，3 以上振荡很大。</p>
<p>把电机滞后从 30 ms 改成 2 ms 再算，γ = 4、8 都很稳。是“控制器设计时没考虑的动态”（这里是电机滞后）让太猛的学习失稳。Rohrs 等（1985）用一个经典反例说明了这件事：没建模的动态 + 很大的自适应增益，MRAC 会失稳。这也是后来 L1 想解决的问题。</p>`)}

<h2>L1：快学，慢用</h2>
<p class="lead1">L1 像一个学得极快的 MRAC：但学到的东西先过低通滤波，只把慢的部分送去控制。</p>
<div id="stL1"></div>
<div class="formula" id="fxL1">${tex(TX_L1)}</div>
${gl('<b>σ̂</b>（读作 sigma-hat）：估出的“多出来的加速度”（挂货、被拽都算）· <b>v̂</b> 预测器算的速度 · <b>v</b> 测到的速度 · <b>k</b> 很大的修正增益：预测比测到的快多少，σ̂ 就往反方向改多少 · <b>C(s)</b> 一个低通滤波器的写法（这里截止 4 Hz；s 和 MRAC 那页的 s 无关）· 第二个式子：推力里减掉滤波后的 σ̂。名字里的 L1 是证明里用的一种“衡量信号大小”的数学方式，和“第一层”无关。', 1)}
${K.fig(figL1vs, `L1 的估计每 2 ms 更新一次，比 γ = 4 的 MRAC 快得多，却最平稳（最大误差 ${f1(Math.abs(RL[2].pk), 1)} cm）。`)}
${K.more('展开：L1 的来历、数字', `<p><span class="term">L1 自适应控制</span>由 Hovakimyan 和 Cao 提出，三件套就是上面图里的预测器、快速自适应律、低通 C(s)。</p>
<p>关键思路：MRAC 里“学多快”和“稳不稳”绑在一起（上一页）；L1 让估计尽量快，再由 C(s) 决定送出去的控制有多平滑，两件事分开设计。论文给出了在一定假设下的稳定性和误差界。本章用的“分段常值”自适应律每 T<sub>s</sub> = ${H * 1000} ms 更新一次，相当于增益 k = a<sub>s</sub>e<sup>−a<sub>s</sub>T<sub>s</sub></sup> ÷ (1 − e<sup>−a<sub>s</sub>T<sub>s</sub></sup>) ≈ ${f1(KL1, 0)} /s（预测器参数 a<sub>s</sub> = ${Z.AS} /s）。它对恒定扰动的稳态估计是真实值的 e<sup>−a<sub>s</sub>T<sub>s</sub></sup> = ${f1(L1SS * 100, 1)}%，所以仿真里 L1 会留下 1–2 cm 的小误差：这是这种律本身的性质，不是错误。</p>
<p>L1Quad（Wu 等，2025）把 L1 同时加在几何控制（第 12 章）的力和力矩上，挂偏心重物、断桨都能继续飞。代价：参数多（a<sub>s</sub>、C(s)、更新周期），要会调。</p>`)}

<h2>动手：五种方法同场比</h2>
<p class="lead1">把这一章和第 14 章的方法放进同一个世界：五架一样的飞机，同一件意外，同样的噪声。</p>
<div id="pr10"></div>
<div id="demo"></div>

<h2>和前后章的关系</h2>
<p class="lead1">INDI 从第 11 章的 NDI 来，外环版本就是第 14 章的观测器；它们还能和 MPC、学习方法组合。</p>
${K.fig(figRel, '蓝框是其他章，亮框是本章。')}
<div id="tlRel"></div>
${K.more('展开：其他你会在论文里看到的方法（反步法、滑模控制）', `<p><span class="term">反步法</span>（backstepping）：把系统拆成一串“一级推一级”的子系统（位置 ← 速度 ← 姿态 ← 角速度，和第 8 章的级联很像），从最外一级开始，每一级先假装下一级是能直接指挥的输入，设计它该是多少，再往里一步一步“退”回真正的输入；每一步都用李雅普诺夫函数（一种“能量”，保证它一直下降就稳定）保证稳定。常和自适应律结合（Krstić 等 1995 的教科书）。</p>
<p><span class="term">滑模控制</span>（sliding mode control）：先定义一个“滑模面”，比如 s = ė + λe = 0（在这个面上误差会自己按指数衰减到 0），再用一个很“硬”的切换控制把状态推到面上，并一直压在面上。好处：只要扰动不超过已知的上界，就能完全抵消；毛病：控制在两边来回切换，产生高频<span class="term">抖振</span>（chattering），电机受不了，所以实际都会把切换平滑化（Utkin 1977 的综述）。</p>`)}

<h2>在真实系统里</h2>
<p class="lead1">原版 PX4 没有 INDI、MRAC、L1；它在线“学”的只有悬停推力。更快的方法要自己在外环加。</p>
<div id="tlReal"></div>
${K.more('展开：PX4 的悬停推力估计器（v1.18）', `<p>模块 <span class="mono">mc_hover_thrust_estimator</span>：用一个只有一个状态的卡尔曼滤波器（第 5 章）在线估计“悬停需要多少归一化推力”。它的模型是 竖直加速度 = g × 推力 ÷ 悬停推力 − g（<span class="mono">zero_order_hover_thrust_ekf.cpp</span>），和本章 MRAC 只学“以为的质量”是同一个想法：在线改一个模型参数，只是方法是卡尔曼滤波而不是 MRAC。初值是参数 <span class="mono">MPC_THR_HOVER</span>（默认 0.5）；估计有效时，位置控制器用它当“零加速度”的推力基准（<span class="mono">MulticopterPositionControl.cpp</span>）。相关参数：<span class="mono">HTE_HT_NOISE</span>（默认 0.0036，越大估得越快）、<span class="mono">HTE_ACC_GATE</span>（默认 3.0）。</p>
<p>我们在 PX4 v1.18 源码的 <span class="mono">mc_pos_control</span>、<span class="mono">mc_att_control</span>、<span class="mono">mc_rate_control</span> 里没有找到 INDI、L1 或 MRAC；角速度环是 PID（如 <span class="mono">MC_ROLLRATE_P</span> 0.15、<span class="mono">MC_ROLLRATE_I</span> 0.2）。只用 CTBR 接口时，PX4 的位置控制器不工作，悬停推力估计器也就不参与。</p>`)}
${K.ours('', K.more('展开：论文里的对比（Neural-Fly 风洞实验）', `<p>O'Connell 等（2022，Science Robotics）在风洞里飞 8 字（约 2.6 kg 四旋翼，原版 PX4 姿态环，外环 50 Hz）：12.1 m/s 风中位置误差（RMS）Neural-Fly 9.4 cm、INDI 10.7 cm、L1 22.7 cm、只用非线性控制器 23.9 cm；无风时 L1 4.6 cm、INDI 7.3 cm。没有一种方法在所有风速下都最好。不同论文的绝对数字（平台、风洞、指标）不能直接比较。</p>`))}

<h2>记住三件事 + 小测验</h2>
<div id="tlKey"></div>
<div id="quiz"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>E. J. J. Smeur, Q. Chu, G. C. H. E. de Croon, 2016. Adaptive Incremental Nonlinear Dynamic Inversion for Attitude Control of Micro Air Vehicles. <i>Journal of Guidance, Control, and Dynamics</i>, doi:10.2514/1.G001490. —— 角速度环 INDI，用转速反馈，强调滤波同步。</li>
<li>E. J. J. Smeur, G. C. H. E. de Croon, Q. Chu, 2018. Cascaded Incremental Nonlinear Dynamic Inversion for MAV Disturbance Rejection. <i>Control Engineering Practice</i> 73:79–90. —— 级联 INDI，风洞里抗风。</li>
<li>E. Tal, S. Karaman, 2021. Accurate Tracking of Aggressive Quadrotor Trajectories Using Incremental Nonlinear Dynamic Inversion and Differential Flatness. <i>IEEE Transactions on Control Systems Technology</i> 29(3):1203–1218. —— 外环 INDI + 微分平坦（第 13 章）。</li>
<li>K. J. Åström, B. Wittenmark, 1995. <i>Adaptive Control</i>, 2nd ed. Addison-Wesley. —— 自适应控制教科书：MIT 规则、MRAC。</li>
<li>C. E. Rohrs, L. Valavani, M. Athans, G. Stein, 1985. Robustness of Continuous-Time Adaptive Control Algorithms in the Presence of Unmodeled Dynamics. <i>IEEE Transactions on Automatic Control</i> 30(9):881–889. —— 没建模的动态让自适应失稳的经典反例。</li>
<li>N. Hovakimyan, C. Cao, 2010. <i>L1 Adaptive Control Theory: Guaranteed Robustness with Fast Adaptation</i>. SIAM. —— L1 自适应控制的教科书。</li>
<li>Z. Wu, S. Cheng, P. Zhao, A. Gahlawat, K. A. Ackerman, A. Lakshmanan, C. Yang, J. Yu, N. Hovakimyan, 2025. L1Quad: L1 Adaptive Augmentation of Geometric Control for Agile Quadrotors with Performance Guarantees. <i>IEEE Transactions on Control Systems Technology</i> 33(2):597–612（arXiv 2302.07208）。</li>
<li>M. O'Connell, G. Shi, X. Shi, K. Azizzadenesheli, A. Anandkumar, Y. Yue, S.-J. Chung, 2022. Neural-Fly Enables Rapid Learning for Agile Flight in Strong Winds. <i>Science Robotics</i> 7(66):eabm6597. —— 学出风力的基函数，在线只调系数；和 INDI、L1 的风洞对比。</li>
<li>M. Krstić, I. Kanellakopoulos, P. Kokotović, 1995. <i>Nonlinear and Adaptive Control Design</i>. Wiley. —— 反步法。V. I. Utkin, 1977. Variable Structure Systems with Sliding Modes. <i>IEEE Transactions on Automatic Control</i> 22(2):212–222. —— 滑模控制。</li>
</ul>
<p class="credits"><b>素材来源：</b>封面 3D 模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）。图标：Tabler Icons（MIT）。公式排版：KaTeX（MIT）。本章图表均由页面代码现场计算绘制。</p>`;

if (K.texAll) K.texAll(el);

/* ---------- page 0: hook — the X500 with an unknown payload ---------- */
const hk = K.hook ? K.hook(el.querySelector('#hook'), {
  title: '第 15 章 · 增量与自适应',
  lead: '模型总有错：只补“还差多少”，或者边飞边改模型。',
  stats: [{ v: Z.PAY, unit: 'kg', label: '控制器不知道的货', dec: 1 }, { v: Math.round(SAG * 100), unit: 'cm', label: '只用模型（NDI）会沉' },
          { v: 0, unit: 'cm', label: 'INDI 的稳态误差' }, { v: 3, unit: '种', label: 'INDI · MRAC · L1' }],
  visual: 'x500', model3d: { arrows: true, spin: 0, bob: true, view: { az: -0.6, el: 0.25, dist: 1.4 },
    hud: () => `<span>推力 <b>${f1(WT)} N</b> = ${f1(MT)} kg × g</span>` } }) : null;
if (hk && hk.viewer) {
  hk.viewer.set({ thrust: [0.63, 0.63, 0.63, 0.63] });
  hk.viewer.arrow('load', { dir: [0, 0, 1], frame: 'world', origin: [0, 0, 0.12], length: 0.3, color: 'bad', label: '+0.6 kg' });
}

/* ---------- page 1 ---------- */
if (K.predict) K.predict(el.querySelector('#pr1'), { q: `控制器以为飞机 ${M} kg，实际挂了 0.6 kg 的货（${f1(MT)} kg）。只用 NDI + PD 悬停，会怎样？`,
  options: ['完全不受影响', `下沉约 ${f1(SAG * 100, 0)} cm，停住回不去`, '一直往下掉到地面', '上下来回振荡'], answer: 1,
  hint: 'NDI 少给的推力只能靠 PD 补：PD 的力和误差成正比。',
  reveal: box => { box.innerHTML = K.fig(figNdiTrace(460, 190), `偏到 PD 的力 = ${f1(GAP)} N 才停。不会一直掉：偏得越多，PD 给的力越大。`); glow(box); } });
if (K.link) K.link(el.querySelector('#fxNdi'), { mh: '.b-ndi' });

/* ---------- page 2 ---------- */
stage('#stIndi', { title: 'INDI 的一次更新', svg: figIndi, steps: [
  { t: '<b>测现在</b>：加速度计测到 a测；电机转速算出现在真实的推力 T测。', on: ['.n-imu', '.n-act'] },
  { t: '<b>比较</b>：想要的 a要（来自 PD）减去测到的 a测，就是还差的加速度。', on: ['.n-ref', '.n-imu', '.n-sub'], dot: ['.a-ref line', '.a-imu line'] },
  { t: '<b>换成力</b>：还差的加速度 × m̂ = 要补的推力（增量 ΔT）。', on: '.n-sub', dot: '.a-inc polyline' },
  { t: '<b>新推力 = 现在的推力 + 增量</b>。下一刻再测一次，再补。', on: ['.n-add', '.n-act', '.n-plane'], dot: ['.a-act line', '.a-out line', '.a-fb polyline'] },
] });
if (K.link) K.link(el.querySelector('#fxIndi'), { act: '.n-act', ref: '.n-ref', imu: '.n-imu', inc: '.n-sub', new: '.n-add' });

/* ---------- page 3: walkthrough ---------- */
K.steps(el.querySelector('#walk'), { title: `挂上 0.6 kg 的货，INDI 怎么把推力补上（理想情况：每轮测一次、补一次，推力立刻到位）`, steps: [
  { svg: wk1, t: `悬停，控制器以为 ${M} kg：推力 <b>${f1(W0)} N</b>，加速度 <b>0.00 m/s²</b>。` },
  { svg: wk2, t: `挂上货（真实 ${f1(MT)} kg），推力还是 <b>${f1(T0)} N</b>，测到加速度 <b>${mm(A0)} m/s²</b>：开始往下掉。` },
  { svg: wk3, t: `第 1 轮：还差 ${f1(-A0)} m/s² × ${M} kg = ${f1(T1 - T0)} N。推力 <b>${f1(T1)} N</b>，加速度 <b>${mm(A1)} m/s²</b>。` },
  { svg: wk4, t: `第 2 轮：再补 ${f1(T2 - T1)} N。推力 <b>${f1(T2)} N</b>，加速度 <b>${mm(A2)} m/s²</b>。每轮剩下的差只剩 ${f1(RATIO * 100, 0)}%。` },
  { svg: wk5, t: `几轮以后推力 <b>${f1(TN)} N</b> = ${f1(MT)} × 9.81，加速度 <b>0.00 m/s²</b>。m̂ 错了，只是补得慢。` },
  { svg: wk6, t: `对比 NDI：推力一直按 m̂ 算，<b>${f1(W0)} N</b>，加速度要等下沉 ${f1(SAG * 100, 0)} cm、PD 补上以后才回到 <b>0.00 m/s²</b>。` },
] });

/* ---------- page 4 ---------- */
if (K.predict) K.predict(el.querySelector('#pr4'), { q: '挂上 0.6 kg 以后，如果 INDI 里的 m̂ 估得很离谱（只有真实质量的一半，或是两倍），最后会怎样？',
  options: ['停在偏低处', '回到目标高度', '一直上下振荡', '掉到地上'], answer: 1,
  hint: '看上面的式子：相减以后，最终的推力和 m̂ 有关系吗？m̂ 只决定每次补多少。',
  reveal: box => { box.innerHTML = K.fig(figRobust, `四条线都开着加速度计噪声。m̂ 小：补得慢、多沉一点；m̂ 大：补得猛，推力更抖。INDI 最后都回到 0，NDI 停在下面。`); glow(box); } });

/* ---------- page 7: MRAC ---------- */
stage('#stMrac', { title: 'MRAC 怎么边飞边学', svg: figMrac, steps: [
  { t: '<b>榜样</b>：参考模型是电脑里一架“理想飞机”，按同一个目标飞出理想高度 z榜样。', on: ['.n-r', '.n-model'], dot: '.a-rm polyline' },
  { t: '<b>真飞机</b>：控制器用学到的质量 θ̂ 算推力，飞出真实高度 z。', on: ['.n-ctl', '.n-plane'], dot: ['.a-rc line', '.a-cp line'] },
  { t: '<b>比较</b>：e = z − z榜样。飞得比榜样低，说明 θ̂ 估小了。', on: '.n-cmp', dot: ['.a-zm polyline', '.a-z line'] },
  { t: '<b>调参数</b>：θ̂ 往让 e 变小的方向挪一小步；挪多快由 γ 决定。', on: ['.n-law', '.n-ctl'], dot: ['.a-e line', '.a-th line'] },
] });
if (K.link) K.link(el.querySelector('#fxMrac'), { law: '.n-law', gam: '.n-law', err: '.n-cmp', err2: '.n-cmp', zm: '.n-model' });

/* ---------- page 8: gamma figure with a switch (starts at gamma = 1); the predict reveal switches it to gamma = 4 ---------- */
const gswitch = (() => {
  const box = el.querySelector('#gbox'), fig = box.querySelector('.gfig'), cap = box.querySelector('.gcap');
  const caps = [`γ = 0.1：学得慢，最大误差 ${f1(Math.abs(RG[0].pk), 0)} cm。`, `γ = 1：几秒就学到 θ̂ ≈ ${f1(thEnd[1], 1)} kg（真实 ${f1(MT)} kg），误差小。`, `γ = 4：θ̂ 冲过头，在 ${Z.TH_MIN}–${Z.TH_MAX} kg 的限幅间来回打，高度一直振荡。`];
  const show = v => { const i = +v; fig.innerHTML = figGamma(i); cap.textContent = caps[i]; glow(fig); };
  const api = K.seg(box.querySelector('.gsw'), { label: '自适应增益（第 1 秒挂上 0.6 kg，第 4 秒起上下飞）', options: [['0', 'γ = 0.1 慢'], ['1', 'γ = 1 合适'], ['2', 'γ = 4 太猛']], value: '1', on: show });
  show(1); return api;
})();
if (K.predict) K.predict(el.querySelector('#pr8'), { q: '下图是 γ = 1。如果把 γ 调到 4（学得快 4 倍），会怎样？',
  options: ['学得更快，误差更小', '学过头，θ̂ 和高度来回振荡', '完全不学了', '和 γ = 1 一模一样'], answer: 1,
  hint: '电机有 30 ms 滞后：θ̂ 改了，推力要过一会儿才变，误差也要再过一会儿才变小。',
  reveal: '对：下图已切到 γ = 4。θ̂ 改了，电机过一会儿才跟上，误差还没变小，θ̂ 又继续改，于是冲过头、来回振荡。',
  onReveal: () => gswitch.set('2') });

/* ---------- page 9: L1 ---------- */
stage('#stL1', { title: 'L1 的三件套', svg: figL1, steps: [
  { t: '<b>预测器</b>：像 MRAC 的榜样，但带着当前估计 σ̂，预测下一刻的速度 v̂。', on: '.n-pred' },
  { t: '<b>比较</b>：预测的 v̂ 和测到的 v 差多少。', on: ['.n-err', '.n-meas'], dot: ['.a-p line', '.a-m line'] },
  { t: `<b>快速自适应</b>：每 2 ms 更新 σ̂（相当于增益 ${f1(KL1, 0)} /s），几乎一步就把误差抵消。`, on: '.n-ad', dot: ['.a-e line', '.a-back polyline'] },
  { t: '<b>低通 C(s)</b>：只把 σ̂ 里慢的部分送去控制。学得快，指令却平滑。', on: ['.n-lpf', '.n-ctl'], dot: ['.a-s line', '.a-o line'] },
] });
if (K.link) K.link(el.querySelector('#fxL1'), { ad: '.n-ad', lpf: '.n-lpf' });
el.querySelectorAll('figure.svgfig').forEach(f => { if (/trace/.test(f.innerHTML)) glow(f); });

/* ---------- page 10: predict + live demo ---------- */
const MODES = [['ndi', 'NDI 只用模型', 'soft'], ['dob', '观测器', 'b'], ['indi', 'INDI', 'acc'], ['l1', 'L1', 'ok'], ['mrac', 'MRAC', 'ink']];
const dm = K.demo(el.querySelector('#demo'), '动手', '五架一样的飞机，同一件事、同样的传感器噪声',
  '① 先看“挂上 0.6 kg”：NDI 沉下去，另外四架回到橙线。② 把 MRAC 的 γ 拉到 3 以上，看它上下振荡。③ 把截止频率拉到 15 Hz，看推力曲线变“毛”。④ 换成“被往下拽 6 N”再比一次。');
const cA = K.canvas(dm, 0.3, 220), cB = K.canvas(dm, 0.28, 190);
if (K.glow) K.glow(cB);
const tl = K.telemetry ? K.telemetry(dm, [
  { key: 'ndi', label: 'NDI 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 20 ? 'bad' : v > 5 ? 'warn' : 'ok' },
  { key: 'dob', label: '观测器 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 20 ? 'bad' : v > 5 ? 'warn' : 'ok' },
  { key: 'indi', label: 'INDI 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 20 ? 'bad' : v > 5 ? 'warn' : 'ok' },
  { key: 'l1', label: 'L1 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 20 ? 'bad' : v > 5 ? 'warn' : 'ok' },
  { key: 'mrac', label: 'MRAC 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 20 ? 'bad' : v > 5 ? 'warn' : 'ok' },
  { key: 'th', label: 'MRAC 学到的质量', unit: 'kg', fmt: v => v.toFixed(2), bar: [0, 8] },
]) : null;
const ctl = K.box(dm, 'controls');
const world = new Z.World(null), vehs = MODES.map(() => new Z.Veh()), ctls = MODES.map(m => new Z.Ctl(m[0]));
const hb = K.buf(8), eb = K.buf(4);
const reset = () => { world.reset(); vehs.forEach(v => v.reset()); ctls.forEach(c => c.reset()); hb.clear(); eb.clear(); };
const sc = K.seg(ctl, { label: '发生什么', options: [['mass', '挂上 0.6 kg + 上下飞'], ['step', '被往下拽 6 N']], value: 'mass', on: reset });
const sF = K.slider(ctl, { id: 'c15-f', label: '截止频率（观测器 / INDI / L1 共用）', min: 1, max: 20, step: 0.5, value: 4, fmt: v => v.toFixed(1) + ' Hz' });
const sG = K.slider(ctl, { id: 'c15-g', label: 'MRAC 自适应增益 γ', min: 0.1, max: 5, step: 0.1, value: 1, fmt: v => v.toFixed(1) });
const nz = K.seg(ctl, { label: '加速度计噪声', options: [['1', '1 m/s²'], ['0', '无']], value: '1' });
K.btn(K.box(ctl, 'btnrow'), '重来（第 1 秒出事）', reset, 'primary');
const ro = tl ? null : K.box(dm, 'readout');
if (K.predict) K.predict(el.querySelector('#pr10'), { q: '下面同时飞观测器、INDI、L1（同一个截止频率 4 Hz）。挂货以后，三条高度曲线会怎样？',
  options: ['差别很大，L1 明显最好', '彼此只差几厘米，都回到目标', 'INDI 明显最差', '只有观测器能回到目标'], answer: 1,
  hint: '回想：外环 INDI 展开就是观测器；L1 学到的东西也过同样 4 Hz 的低通。',
  reveal: `对：离线跑同一组噪声，最大偏差 观测器 ${f1(Math.abs(R3[0].pk), 1)} cm、INDI ${f1(Math.abs(R3[1].pk), 1)} cm、L1 ${f1(Math.abs(R3[2].pk), 1)} cm；NDI 沉 ${f1(SAG * 100, 0)} cm。真正不同的是 NDI（不估）和 MRAC（学参数，快慢由 γ 定）。下面已经重来一次。`,
  onReveal: reset });
K.loop(dt => {
  if (!dm.offsetParent) return;
  const o = { fc: sF.v, gam: sG.v }, S0 = sc.v, noise = nz.v === '1';
  K.sub(Math.min(dt, 0.05), H, h => {
    const w = world.tick(h, noise), t = world.t, r = Z.refAt(t, S0), ev = Z.event(S0, t, 1);
    vehs.forEach((v, i) => {
      v.m = M + ev[0];
      const Tc = ctls[i].cmd(h, { z: v.z, vz: v.vz, am: v.a + w.na, vm: v.vz + w.nv, Tm: v.T }, r, o);
      v.step(h, Tc, ev[1]);
      if (!isFinite(v.z) || Math.abs(v.z - 2) > 6) { v.reset(); ctls[i].reset(); }
    });
    eb.push(t, ...vehs.map(v => Math.abs(v.z - r[0])));
  });
  const t = world.t, r = Z.refAt(t, S0), ev = Z.event(S0, t, 1);
  hb.push(t, ...vehs.map(v => (v.z - r[0]) * 100), ...ctls.map(c => c.Tc));
  const c = K.col(), col = k => c[k];
  /* lanes: one column per method, altitude to scale */
  const a = cA.fit(), ctx = a.ctx, n = MODES.length, cw = a.w / n, top = 26, bot = 30, Y = z => a.h - bot - (z - 0.9) / (3.5 - 0.9) * (a.h - top - bot);
  MODES.forEach((m, i) => {
    const x = (i + 0.5) * cw, v = vehs[i], y = Y(v.z);
    ctx.strokeStyle = c.grid; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo((i + 1) * cw, 6); ctx.lineTo((i + 1) * cw, a.h - 6); ctx.stroke();
    ctx.strokeStyle = c.warn; ctx.lineWidth = 1.5; ctx.setLineDash([5, 4]); ctx.beginPath(); ctx.moveTo(x - cw * 0.4, Y(r[0])); ctx.lineTo(x + cw * 0.4, Y(r[0])); ctx.stroke(); ctx.setLineDash([]);
    if (ev[0] > 0) { ctx.strokeStyle = c.soft; ctx.beginPath(); ctx.moveTo(x, y + 4); ctx.lineTo(x, y + 18); ctx.stroke(); ctx.fillStyle = c.warn; ctx.fillRect(x - 7, y + 18, 14, 11); }
    if (ev[1] < 0) K.arrow(ctx, x + 22, y, x + 22, y + 26, c.bad, 2);
    K.drawQuad(ctx, x, y, 0, Math.min(cw * 0.8, 96), { color: col(m[2]) });
    K.text(ctx, m[1], x, 16, col(m[2]), '600 12.5px "Noto Sans SC", sans-serif', 'center');
    K.text(ctx, ((v.z - r[0]) * 100).toFixed(1) + ' cm', x, a.h - 10, c.soft, '11.5px "JetBrains Mono", monospace', 'center');
  });
  /* scopes */
  const b = cB.fit(), Wn = K.win(t, 8), w2 = b.w / 2;
  K.plot(b.ctx, 0, 0, w2, b.h, { title: '高度误差', unit: 'cm', x: Wn, y: S0 === 'mass' ? [-90, 40] : [-90, 20], xfmt: x => x.toFixed(0) + 's',
    series: MODES.map((m, i) => ({ buf: hb, i: 1 + i, color: col(m[2]), w: i ? 2 : 1.5, dash: i ? null : [5, 4] })) });
  K.plot(b.ctx, w2, 0, w2, b.h, { title: '推力指令', unit: 'N', x: Wn, y: [0, 55], xfmt: x => x.toFixed(0) + 's',
    hl: [{ v: Z.TMAX, color: c.bad, label: '最大推力' }],
    series: MODES.map((m, i) => ({ buf: hb, i: 6 + i, color: col(m[2]), w: i ? 1.6 : 1.3, dash: i ? null : [5, 4] })) });
  const N = eb.d.length || 1, mean = j => eb.d.reduce((s, p) => s + p[j], 0) / N * 100;
  const vals = { ndi: mean(1), dob: mean(2), indi: mean(3), l1: mean(4), mrac: mean(5), th: ctls[4].th };
  if (tl) tl.set(vals);
  else ro.innerHTML = `<span>误差 NDI <b>${vals.ndi.toFixed(1)}</b> · 观测器 <b>${vals.dob.toFixed(1)}</b> · INDI <b>${vals.indi.toFixed(1)}</b> · L1 <b>${vals.l1.toFixed(1)}</b> · MRAC <b>${vals.mrac.toFixed(1)} cm</b></span><span>MRAC θ̂ <b>${vals.th.toFixed(2)} kg</b></span>`;
});
K.box(dm, 'assume', `<b>这个实验做了哪些简化：</b>只看竖直方向（一维）；示例飞机 ${M} kg、最大推力 ${f1(Z.TMAX, 1)} N、电机一阶滞后 30 ms；五架飞机用同一个位置 PD（Kp = Kd = 3），PD 读真实高度和速度；控制器都以为质量是 ${M} kg；加速度计只有白噪声（每 2 ms 一个样本，1 m/s²），没有零偏和延迟；L1 和 MRAC 用的速度测量误差 = 加速度噪声的积分、约 1 s 纠正一次；观测器用指令推力，INDI 和 L1 用真实推力（相当于有转速反馈）；MRAC 只学一个参数（以为的质量，限制在 ${Z.TH_MIN}–${Z.TH_MAX} kg）。误差是最近 4 秒的平均。比真机乐观，不能从这里推出某种方法绝对更好。`);

/* ---------- tiles ---------- */
if (K.tiles) {
  K.tiles(el.querySelector('#tlRel'), [
    { title: '第 11 章：NDI', text: '反算要完整模型；INDI 只算增量', href: '#c11', go: '回顾第 11 章' },
    { title: '第 14 章：扰动观测器', text: '外环 INDI 展开就是它', href: '#c14', go: '回顾第 14 章' },
    { title: '第 16 章：MPC', text: '和 INDI、L1 组合起来用', href: '#c16', go: '去第 16 章' },
  ]);
  K.tiles(el.querySelector('#tlReal'), [
    { icon: 'cpu', title: 'INDI、MRAC、L1 不在原版 PX4 里', text: '要在机载电脑的外环（CTBR 之上）自己加' },
    { icon: 'gauge', stat: { v: 0.5, unit: '' }, title: '悬停推力估计器', text: 'MPC_THR_HOVER 只是初值，PX4 飞行中在线修正它' },
    { icon: 'engine', title: '真机 INDI 要电机转速', text: 'CTBR 接口（第 6 章：只发角速度 + 总推力）不给，只能用模型推算' },
    { icon: 'wind', title: '强风里看得见外力的方法占优', text: '风洞：INDI、Neural-Fly 好于只靠积分（论文数据见下）' },
  ]);
  K.tiles(el.querySelector('#tlKey'), [
    { icon: 'target', title: 'INDI：在“现在”上只补差值', text: '两个时刻相减，看不见的力 d 消掉，只要 m̂。要测加速度和真实推力，并同步滤波。' },
    { icon: 'refresh', title: 'MRAC：跟着榜样在线调参数', text: 'γ 越大学得越快；太大 + 没建模的电机滞后 → 振荡。' },
    { icon: 'wave-sine', title: 'L1：快学，慢用', text: '估计极快，低通后再用。外环 INDI、L1 和第 14 章的观测器本质相近。' },
  ]);
}

/* ---------- quiz ---------- */
K.quiz(el.querySelector('#quiz'), 'c15', [
  { q: 'INDI 每一步算的是什么？', o: ['用完整模型算出整个推力', '在测到的现在推力上，还要加多少（增量）', '风速和风向', '电机温度'], a: 1,
    e: 'T新 = T测 + m̂(a要 − a测)：在现在的推力上补“还差的加速度 × m̂”。用完整模型算整个推力是第 11 章的 NDI，模型错了就会偏。', h: '名字里的“增量”是什么意思？' },
  { q: `控制器以为 ${M} kg，实际挂货后 ${f1(MT)} kg。悬停足够久以后，INDI 的高度误差大约是？`, o: [`约 ${f1(SAG * 100, 0)} cm`, '约 0：回到目标高度', '一直往下掉', '上下振荡'], a: 1,
    e: `两个时刻相减，看不见的力消掉了；m̂ 错只影响每次补多少（每轮剩下的差 × ${f1(RATIO)}）。${f1(SAG * 100, 0)} cm 是 NDI 的结果：它不测加速度，只能靠 PD 偏出来补。`, h: '最终推力的式子里还有 m̂ 吗？' },
  { q: '外环 INDI 拿不到电机转速，改用“指令推力，也过同一个低通滤波器”。它就变成了？', o: ['MRAC', '第 14 章的扰动观测器 + 推力里减掉 d̂', 'L1 自适应', 'PID 的微分项'], a: 1,
    e: '把 INDI 展开：m̂(g + a要) − [m̂(a测 + g) − T]，方括号就是观测器估的 d̂。如果指令推力不滤波、直接用上一刻的值，时间对不上，推力会在 0 和最大值之间乱跳。', h: '看“外环 INDI ≈ 扰动观测器”那一页的式子。' },
  { q: 'MRAC 里的参考模型是什么？', o: ['真实飞机的精确模型', '电脑里一架“理想飞机”，说明希望飞机怎么飞', '风的模型', 'PX4 的参数表'], a: 1,
    e: '参考模型是“榜样”：同一个目标下理想的高度。真飞机和它的差 e 用来调参数 θ̂。如果我们有真实飞机的精确模型，就不需要自适应了。', h: '“榜样”。' },
  { q: '在有 30 ms 电机滞后的模型里，把 MRAC 的 γ 从 1 调到 4，会怎样？', o: ['学得更快、更准', 'θ̂ 冲过头，高度来回振荡', '没有影响', '飞机变重'], a: 1,
    e: '参数改了，推力要过一会儿才变，误差还没变小，参数又继续改，于是冲过头。电机滞后改成 2 ms 时 γ = 4 也稳：是没建模的动态让太猛的学习失稳（Rohrs 1985）。', h: '电机滞后让“改了参数”和“看到效果”之间有时间差。' },
  { q: 'L1 和“把 γ 调得很大的 MRAC”最主要的区别是？', o: ['L1 不需要传感器', 'L1 估得很快，但只把估计里慢的部分（低通后）送去控制', 'L1 用神经网络', 'L1 只能用于固定翼'], a: 1,
    e: '预测器 + 快速自适应律 + 低通 C(s)：估计可以很快，送出去的控制由 C(s) 保持平滑，所以学得快不再意味着振荡。L1 和神经网络无关；学习型自适应（Neural-Fly）是另一类方法。' },
]);
} });

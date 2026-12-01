/* 第 15 章 · 增量与自适应：INDI、MRAC、L1 — film tour (engine: src/film.js; manual: FILM_GUIDE.md; storyboard: storyboards/c15film.md).
   Content source: src/c15.js (readability-reviewed, fact-checked text, numbers, demos, quiz, K.more), storyboards/c15.md,
   tests_basics/c15/numbers.js.  The chapter's model K._c15 is copied VERBATIM from src/c15.js into the ENGINE block below
   (that file is not built any more), so every number matches the reviewed chapter.  tests_visual/films/c15/numbers_c15.js
   evals the ENGINE block of THIS file, compares it with src/c15.js and recomputes every number shown.

   Model: one vertical axis of the course demo aircraft (2.74 kg, Tmax 52.4 N = 1.95 × weight, motor lag 30 ms, step 2 ms),
   the same position PD as chapter 14 (Kp = Kd = 3) for every method, accelerometer noise 1 m/s² per 2 ms sample.
   Numbers: +0.6 kg -> needs 32.77 N, NDI gives 26.88 N, 5.89 N short, PD offset 5.89 / (2.74 × 3) = 0.716 m (sim: −71.6 cm);
   ideal INDI rounds 26.88 -> 31.71 -> 32.58 -> 32.77 N (a = −1.76, −0.32, −0.06 m/s²), gap × 0.18 per round;
   wrong m̂ (1.67 / 2.74 / 6.68 kg): dips 6.3 / 3.7 / 1.7 cm, jitter 42 / 69 / 169 N/s; unsynced INDI 23 cm low, 1378 N/s;
   INDI = observer (max diff 2.0 N in the first 0.1 s); MRAC γ 0.1 / 1 / 4: peaks 29 / 7.6 / 27 cm, θ̂ 3.30 kg, sd 2.7 kg;
   L1 k = 495 /s, steady estimate 98.0 %; MRAC γ 4 / γ 1 / L1 peaks 27.3 / 7.6 / 4.8 cm; demo predict 2.3 / 3.7 / 4.4 cm. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;

/*ENGINE*/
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
/*END ENGINE*/
  K._c15 = { M, G, TMAX, TAU, H, KP, KD, NOISE, TAUV, AS, LAM, PAY, PULL, TH_MIN, TH_MAX, rng, gauss, lpa, l1gain, refAt, Veh, Ctl, World, event, run, rounds };

  /* the line colour 'ok' (L1 in every figure) is not one of the shared sv- classes */
  if (typeof document !== 'undefined' && !document.getElementById('c15-sv')) {
    const css = document.createElement('style'); css.id = 'c15-sv';
    css.textContent = '.sv-l-ok{stroke:var(--ok);stroke-width:2.2;fill:none}.sv-s.ok{fill:var(--ok)}';
    document.head.appendChild(css);
  }

  const f0 = v => (+v).toFixed(0), f1 = v => (+v).toFixed(1), f2 = v => (+v).toFixed(2), mm = v => (+v).toFixed(2).replace('-', '−');
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const tr = (r, j, k) => r.tr.filter((p, i) => !k || i % k === 0).map(p => [p[0], p[j]]);

  /* ---------------- the chapter's numbers (tests_visual/films/c15/numbers_c15.js recomputes them) ---------------- */
  const MT = M + PAY, W0 = M * G, WT = MT * G, GAP = WT - W0, SAG = GAP / (M * KP), RATIO = 1 - M / MT, PAYN = PAY * G;
  const RD = rounds(M, MT, 8), [T0, A0] = RD[0], [T1, A1] = RD[1], [T2, A2] = RD[2], TN = RD[RD.length - 1][0];
  const KL1 = l1gain(H), L1SS = Math.exp(-AS * H), L1SS8 = Math.exp(-AS * 0.008);
  /* offline runs (deterministic, seed 1): the same calls as src/c15.js */
  const R1 = run([{ mode: 'ndi' }, { mode: 'indi' }], { sc: 'pay', T: 8, noise: false });
  const RB = run([{ mode: 'ndi' }, { mode: 'indi', mhat: MT / 2 }, { mode: 'indi', mhat: M }, { mode: 'indi', mhat: MT * 2 }], { sc: 'pay', T: 6, noise: true, t0: 1 });
  const RS = run([{ mode: 'indi' }, { mode: 'dob' }, { mode: 'indic' }], { sc: 'step', T: 5, noise: false, every: 2 });
  const RE = run([{ mode: 'dob' }, { mode: 'indi' }], { sc: 'step', T: 3, noise: false, every: 2 });
  const GAMS = [0.1, 1, 4];
  const RG = run(GAMS.map(gm => ({ mode: 'mrac', gam: gm })), { sc: 'mass', T: 12, noise: false });
  const RL = run([{ mode: 'mrac', gam: 4 }, { mode: 'mrac', gam: 1 }, { mode: 'l1' }], { sc: 'mass', T: 12, noise: false });
  const R3 = run(['dob', 'indi', 'l1'], { sc: 'mass', T: 12, noise: true, fc: 4 });
  const ndiEnd = R1[0].tr[R1[0].tr.length - 1][1];
  const dip = RB.map(r => -r.pk), jit = RB.map(r => r.jit);
  const syncLate = (() => { const v = RS[2].tr.filter(p => p[0] > 3.5); return v.reduce((a, p) => a + p[1], 0) / v.length; })();
  const syncJit = RS.map(r => r.jit);
  const eqDiff = Math.max(...RE[0].tr.map((p, i) => Math.abs(p[2] - RE[1].tr[i][2])));
  const thEnd = RG.map(r => r.tr[r.tr.length - 1][2]);
  const thSd = RG.map(r => { const v = r.tr.filter(p => p[0] > 8).map(p => p[2]), mu = v.reduce((a, b) => a + b, 0) / v.length; return Math.sqrt(v.reduce((a, b) => a + (b - mu) ** 2, 0) / v.length); });
  const gpk = RG.map(r => Math.abs(r.pk)), lpk = RL.map(r => Math.abs(r.pk)), p3 = R3.map(r => Math.abs(r.pk));

  /* ---------------- figures (≤ 520 units wide, text ≥ 12 px) ---------------- */
  /* K.S.plot frame + each series in its own <g class> so beats can light it */
  function plotG(X0, Y0, W, Hh, o) {
    const pl = X0 + 44, pr = X0 + W - 8, pt = Y0 + 26, pb = Y0 + Hh - 26;
    const sx = v => pl + (v - o.x[0]) / (o.x[1] - o.x[0]) * (pr - pl), sy = v => pb - (Math.max(o.y[0], Math.min(o.y[1], v)) - o.y[0]) / (o.y[1] - o.y[0]) * (pb - pt);
    let b = S.plot(X0, Y0, W, Hh, Object.assign({}, o, { series: [] }));
    (o.series || []).forEach(se => { b += `<g class="${se.cls || 'sr'}"><polyline points="${se.pts.map(p => sx(p[0]).toFixed(1) + ',' + sy(p[1]).toFixed(1)).join(' ')}" class="sv-l-${se.c}"${se.dash ? ' stroke-dasharray="6 4"' : ''}/></g>`; });
    return { b, sx, sy };
  }
  /* legend row: short coloured line + label */
  const leg = (x, y, c, t, dash) => `<line x1="${x}" y1="${y - 4}" x2="${x + 22}" y2="${y - 4}" class="sv-l-${c}" style="stroke-width:3"${dash ? ' stroke-dasharray="5 3"' : ''}/>` + S.text(x + 28, y, t, 'sv-s', 'start');

  /* NDI with the unknown payload: the altitude error settles at −72 cm */
  const figNdi = () => {
    const P = plotG(0, 0, 520, 250, { title: '高度误差（cm），0 = 目标高度', x: [0, 8], y: [-90, 10], xu: 's', xt: [0, 2, 4, 6, 8], yt: [-80, -60, -40, -20, 0],
      hl: [{ v: 0, c: 'warn' }], series: [{ pts: tr(R1[0], 1), c: 'bad', cls: 's-ndi' }] });
    return S.svg(520, 250, P.b +
      g('p-pay', `<line x1="${P.sx(1).toFixed(1)}" y1="26" x2="${P.sx(1).toFixed(1)}" y2="224" class="sv-l-soft" stroke-dasharray="3 3"/>` + S.text(P.sx(1) + 6, 44, '第 1 秒挂上 0.6 kg', 'sv-s', 'start')) +
      g('p-end', `<text x="${P.sx(7.8).toFixed(1)}" y="${(P.sy(ndiEnd) - 12).toFixed(1)}" text-anchor="end" class="sv-t" style="fill:var(--bad)">停在 ${f0(ndiEnd)} cm，回不去</text>`),
    'NDI 挂货后的高度误差');
  };

  /* INDI block diagram */
  const figIndi = S.svg(460, 300,
    g('n-ref', S.box(6, 14, 140, 50, '想要的加速度', 'a要（来自 PD）')) +
    g('n-imu', S.box(6, 100, 140, 50, '测到的加速度', 'a测（加速度计）')) +
    g('n-act', S.box(6, 196, 140, 56, '现在的推力', 'T测（由转速算）', 'b')) +
    g('n-sub', S.box(166, 56, 150, 54, '还差多少', 'm̂ ×（a要 − a测）', 'hl')) +
    g('n-add', S.box(334, 128, 120, 54, '新推力', 'T测 + 增量')) +
    g('n-plane', S.box(334, 232, 120, 50, '飞机', '')) +
    g('a-ref', S.arrow(146, 39, 164, 70, { c: 'warn' })) + g('a-imu', S.arrow(146, 125, 164, 98, { c: 'acc' })) +
    g('a-inc', S.path([[316, 83], [394, 83], [394, 126]], { c: 'acc' }) + S.text(350, 76, '增量 ΔT', 'sv-s acc')) +
    g('a-act', S.arrow(146, 224, 332, 162, { c: 'b' })) +
    g('a-out', S.arrow(394, 182, 394, 230, {})) +
    g('a-fb', S.path([[334, 270], [24, 270], [24, 254]], { dash: 1 }) + S.text(180, 290, '下一刻再测一次', 'sv-s')) +
    S.text(240, 140, '只用到 m̂', 'sv-t'),
    'INDI：在现在的推力上，只补还差的那点加速度');

  /* INDI with a wrong m̂ (noise on): altitude error and thrust command */
  const figRobust = () => {
    const L = [{ c: 'soft', t: 'NDI', dash: 1, k: 'r-ndi' }, { c: 'b', t: `m̂ 小一半（${f2(MT / 2)} kg）`, k: 'r-lo' }, { c: 'acc', t: `m̂ = ${M} kg`, k: 'r-mid' }, { c: 'ok', t: `m̂ 大一倍（${f2(MT * 2)} kg）`, k: 'r-hi' }];
    const A = plotG(0, 0, 520, 220, { title: '高度误差（cm）', x: [0, 6], y: [-80, 10], xu: 's', yt: [-80, -60, -40, -20, 0], hl: [{ v: 0, c: 'warn' }],
      series: RB.map((r, i) => ({ pts: tr(r, 1), c: L[i].c, dash: L[i].dash, cls: L[i].k })) });
    const B = plotG(0, 220, 520, 200, { title: '推力指令（N）', x: [0, 6], y: [20, 45], xu: 's', yt: [20, 30, 40],
      series: RB.slice(1).map((r, i) => ({ pts: tr(r, 3), c: L[i + 1].c, cls: 't' + L[i + 1].k.slice(1) })) });
    return S.svg(520, 470, A.b + B.b + leg(50, 442, L[0].c, L[0].t, 1) + leg(230, 442, L[1].c, L[1].t) + leg(50, 464, L[2].c, L[2].t) + leg(230, 464, L[3].c, L[3].t), 'm̂ 估错时 INDI 的高度误差和推力指令');
  };

  /* the actuator term must be in sync: INDI (real thrust, same filter), commanded thrust + same filter, last command unsynced */
  const figSync = () => {
    const A = plotG(0, 0, 520, 220, { title: '高度误差（cm），第 1 秒被往下拽 6 N', x: [0, 5], y: [-30, 10], xu: 's', yt: [-30, -20, -10, 0], hl: [{ v: 0, c: 'warn' }],
      series: [{ pts: tr(RS[2], 1), c: 'bad', cls: 's-bad' }, { pts: tr(RS[1], 1), c: 'b', cls: 's-dob' }, { pts: tr(RS[0], 1), c: 'acc', cls: 's-indi' }] });
    const B = plotG(0, 220, 520, 200, { title: '推力指令（N）', x: [0, 5], y: [0, 55], xu: 's', yt: [0, 25, 50],
      series: [{ pts: tr(RS[2], 3), c: 'bad', cls: 't-bad' }, { pts: tr(RS[1], 3), c: 'b', cls: 't-dob' }, { pts: tr(RS[0], 3), c: 'acc', cls: 't-indi' }] });
    return S.svg(520, 470, A.b + B.b + leg(30, 442, 'acc', 'INDI：真实推力 + 同一滤波') + leg(290, 442, 'b', '指令推力 + 同一滤波') + leg(30, 464, 'bad', '上一刻的指令，不同步'), '执行器那一项和加速度对不上时间，推力在 0 和最大值之间乱跳');
  };

  /* outer-loop INDI = the observer: both estimates of the 6 N pull */
  const figEq = () => {
    const A = plotG(0, 0, 520, 230, { title: '估出来的外力（N）', x: [0, 3], y: [-8, 2], xu: 's', yt: [-6, -3, 0],
      hl: [{ v: -PULL, c: 'bad', label: `真实 −${PULL} N` }], series: [{ pts: tr(RE[0], 2), c: 'b', cls: 'e-dob' }, { pts: tr(RE[1], 2), c: 'acc', cls: 'e-indi' }] });
    return S.svg(520, 262, A.b + leg(40, 254, 'b', '第 14 章观测器的估计') + leg(280, 254, 'acc', 'INDI 里藏着的估计'), '两种说法估出的外力几乎重合');
  };

  /* MRAC block diagram */
  const figMrac = S.svg(460, 300,
    g('n-r', S.box(6, 120, 90, 50, '目标高度', 'r')) +
    g('n-model', S.box(130, 14, 150, 54, '参考模型（榜样）', '理想飞机该怎么飞', 'px')) +
    g('n-ctl', S.box(130, 120, 150, 54, '控制器', 'θ̂ ×（g + a要）')) +
    g('n-plane', S.box(130, 226, 150, 50, '真飞机', '真实质量未知')) +
    g('n-law', S.box(316, 120, 120, 54, '自适应律', '调 θ̂，快慢 = γ', 'hl')) +
    g('n-cmp', S.box(316, 226, 120, 50, '比较', 'e = z − z榜样', 'hl')) +
    g('a-rm', S.path([[96, 145], [112, 145], [112, 41], [128, 41]], { c: 'warn' })) + g('a-rc', S.arrow(96, 145, 128, 145, {})) +
    g('a-cp', S.arrow(205, 174, 205, 224, {})) +
    g('a-zm', S.path([[280, 41], [450, 41], [450, 251], [438, 251]], { c: 'warn' }) + S.text(444, 100, 'z榜样', 'sv-s warn', 'end')) +
    g('a-z', S.arrow(280, 251, 314, 251, { c: 'acc' }) + S.text(296, 244, 'z', 'sv-s acc')) +
    g('a-e', S.arrow(376, 226, 376, 176, { c: 'acc' }) + S.text(384, 206, 'e', 'sv-s acc', 'start')) +
    g('a-th', S.arrow(316, 147, 282, 147, { c: 'acc' }) + S.text(299, 138, 'θ̂', 'sv-s acc')),
    'MRAC：比较真飞机和参考模型，用误差在线调参数 θ̂');

  /* L1 block diagram */
  const figL1 = S.svg(460, 300,
    g('n-pred', S.box(6, 20, 140, 54, '预测器', '模型 + σ̂ → v̂')) +
    g('n-meas', S.box(6, 120, 140, 50, '测到的速度 v', '来自状态估计')) +
    g('n-err', S.box(176, 70, 110, 54, '预测误差', 'v̂ − v')) +
    g('n-ad', S.box(320, 20, 134, 54, '快速自适应', '每 2 ms 更新 σ̂', 'hl')) +
    g('n-lpf', S.box(320, 120, 134, 54, '低通 C(s)', '只放过慢的部分')) +
    g('n-ctl', S.box(320, 226, 134, 50, '控制器', '推力里减掉它')) +
    g('a-p', S.arrow(146, 47, 174, 88, {})) + g('a-m', S.arrow(146, 145, 174, 108, {})) +
    g('a-e', S.arrow(286, 88, 318, 56, { c: 'acc' })) +
    g('a-back', S.path([[387, 20], [387, 8], [76, 8], [76, 18]], { c: 'acc', dash: 1 }) + S.text(233, 26, 'σ̂ 回到预测器', 'sv-s')) +
    g('a-s', S.arrow(387, 74, 387, 118, { c: 'acc' }) + S.text(380, 100, 'σ̂（快、毛）', 'sv-s acc', 'end')) +
    g('a-o', S.arrow(387, 174, 387, 224, { c: 'b' }) + S.text(380, 204, '平滑的估计', 'sv-s b', 'end')) +
    S.text(150, 236, 'σ̂：估出的', 'sv-t') + S.text(150, 258, '“多出来的加速度”', 'sv-t'),
    'L1：估计环跑得很快，送去控制之前再过一道低通');

  /* MRAC (fast) vs MRAC vs L1 */
  const figL1vs = () => {
    const A = plotG(0, 0, 520, 240, { title: '高度误差（cm），第 1 秒挂上 0.6 kg，之后上下飞', x: [0, 12], y: [-40, 40], xu: 's', yt: [-40, -20, 0, 20, 40],
      series: [{ pts: tr(RL[0], 1), c: 'bad', cls: 'v-m4' }, { pts: tr(RL[1], 1), c: 'b', cls: 'v-m1' }, { pts: tr(RL[2], 1), c: 'ok', cls: 'v-l1' }] });
    return S.svg(520, 294, A.b + leg(20, 264, 'bad', 'MRAC γ = 4（学得猛）') + leg(270, 264, 'b', 'MRAC γ = 1') + leg(20, 288, 'ok', 'L1（快学 + 低通 4 Hz）'), 'MRAC 学得猛会振荡，L1 学得更快却很平稳');
  };

  /* ---------------- demos ---------------- */
  /* γ switch (plate): the offline MRAC runs, error and learned mass */
  const GC = ['b', 'acc', 'bad'];
  function gamDemo(box, api) {
    const d = K.demo(box, '动手', 'MRAC：自适应增益 γ', '');
    const ctl = K.box(d, 'controls');
    const cE = K.canvas(d, 0.34, 150), cT = K.canvas(d, 0.34, 150);
    if (K.glow) { K.glow(cE); K.glow(cT); }
    const cap = K.box(d, 'legend', ''), seen = new Set();
    const CAPS = [`<b>γ = 0.1</b>（蓝）：学得慢，θ̂ 要十几秒才爬到 3.3 kg，最大误差 ${f0(gpk[0])} cm。`,
      `<b>γ = 1</b>（青）：几秒就学到 θ̂ ≈ ${f2(thEnd[1])} kg（真实 ${f2(MT)} kg），最大误差 ${f1(gpk[1])} cm。`,
      `<b>γ = 4</b>（红）：θ̂ 冲过头，在 ${TH_MIN}–${TH_MAX} kg 的限幅之间来回打，高度一直振荡（最大误差 ${f0(gpk[2])} cm）。`];
    let i = 1;
    const pick = v => { i = +v; seen.add(i); cap.innerHTML = CAPS[i] + ' 橙色虚线 = 真实质量 3.34 kg。横轴：时间（s）。';
      if (seen.size === 3) api.done('看到了：γ 太小学得慢，γ 太大学过头、来回振荡。'); };
    K.seg(ctl, { label: '自适应增益 γ', options: [['0', 'γ = 0.1 慢'], ['1', 'γ = 1 合适'], ['2', 'γ = 4 太猛']], value: '1', on: pick });
    pick(1);
    K.box(d, 'assume', `<b>简化：</b>只看竖直方向，没有噪声；第 1 秒挂上 0.6 kg，第 4 秒起每 4 秒在 2 m 和 3 m 之间上下飞一次（每次 1.5 s）；电机滞后 30 ms；MRAC 只学一个参数 θ̂（以为的质量），限制在 ${TH_MIN}–${TH_MAX} kg。`);
    api.loop(() => {
      const c = K.col(), r = RG[i], col = c[GC[i]];
      const a = cE.fit(); K.plot(a.ctx, 0, 0, a.w, a.h, { title: '高度误差', unit: 'cm', x: [0, 12], y: [-40, 40], xfmt: x => x.toFixed(0) + 's', series: [{ pts: r.tr, i: 1, color: col }] });
      const b = cT.fit(); K.plot(b.ctx, 0, 0, b.w, b.h, { title: '学到的质量 θ̂', unit: 'kg', x: [0, 12], y: [0, 8.5], xfmt: x => x.toFixed(0) + 's', hl: [{ v: MT, color: c.warn }], series: [{ pts: r.tr, i: 2, color: col }] });
    });
  }

  /* five methods side by side (plate): the live model of src/c15.js */
  const MODES = [['ndi', 'NDI 只用模型', 'soft'], ['dob', '观测器', 'b'], ['indi', 'INDI', 'acc'], ['l1', 'L1', 'ok'], ['mrac', 'MRAC', 'ink']];
  function fiveDemo(box, api) {
    const dm = K.demo(box, '动手', '五架一样的飞机，同一件事、同样的传感器噪声', '');
    const cA = K.canvas(dm, 0.3, 190), cB = K.canvas(dm, 0.26, 140), cC = K.canvas(dm, 0.26, 140);
    if (K.glow) { K.glow(cB); K.glow(cC); }
    const warnE = v => v > 20 ? 'bad' : v > 5 ? 'warn' : 'ok';
    const tl = K.telemetry(dm, [
      { key: 'ndi', label: 'NDI 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: warnE }, { key: 'dob', label: '观测器 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: warnE },
      { key: 'indi', label: 'INDI 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: warnE }, { key: 'l1', label: 'L1 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: warnE },
      { key: 'mrac', label: 'MRAC 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: warnE }, { key: 'th', label: 'MRAC 学到的质量', unit: 'kg', fmt: v => v.toFixed(2), bar: [0, 8] }]);
    const ctl = K.box(dm, 'controls');
    const world = new World(null), vehs = MODES.map(() => new Veh()), ctls = MODES.map(m => new Ctl(m[0]));
    const hb = K.buf(8), eb = K.buf(4);
    let gT = 0;
    const reset = () => { world.reset(); vehs.forEach(v => v.reset()); ctls.forEach(c => c.reset()); hb.clear(); eb.clear(); gT = 0; };
    const sc = K.seg(ctl, { label: '发生什么', options: [['mass', '挂上 0.6 kg + 上下飞'], ['step', '被往下拽 6 N']], value: 'mass', on: reset });
    const sF = K.slider(ctl, { id: 'f15-f', label: '截止频率（观测器 / INDI / L1 共用）', min: 1, max: 20, step: 0.5, value: 4, fmt: v => v.toFixed(1) + ' Hz' });
    const sG = K.slider(ctl, { id: 'f15-g', label: 'MRAC 自适应增益 γ', min: 0.1, max: 5, step: 0.1, value: 1, fmt: v => v.toFixed(1) });
    const nz = K.seg(ctl, { label: '加速度计噪声', options: [['1', '1 m/s²'], ['0', '无']], value: '1' });
    K.btn(K.box(ctl, 'btnrow'), '重来（第 1 秒出事）', reset, 'primary');
    K.box(dm, 'legend', '上：五条跑道，飞机按比例画出高度；橙色虚线 = 目标高度，橙色小方块 = 挂上的货，红箭头 = 往下拽的 6 N；跑道下面是现在的误差。中：高度误差（cm），下：推力指令（N），横轴时间（s），线的颜色和跑道上的名字一致，NDI 是虚线；红色虚线 = 最大推力 52.4 N。读数：最近 4 秒的平均误差。');
    K.box(dm, 'assume', `<b>简化：</b>只看竖直方向（一维）；示例飞机 ${M} kg、最大推力 ${f1(TMAX)} N、电机一阶滞后 30 ms；五架飞机用同一个位置 PD（K<sub>p</sub> = K<sub>d</sub> = 3），PD 读真实高度和速度；控制器都以为质量是 ${M} kg；加速度计只有白噪声（每 2 ms 一个样本，1 m/s²），没有零偏和延迟；L1 和 MRAC 用的速度测量误差 = 加速度噪声的积分、约 1 s 纠正一次；观测器用指令推力，INDI 和 L1 用真实推力（相当于有转速反馈）；MRAC 只学一个参数（以为的质量，限制在 ${TH_MIN}–${TH_MAX} kg）。比真机乐观，不能从这里推出某种方法绝对更好。`);
    api.loop(dt => {
      const o = { fc: sF.v, gam: sG.v }, S0 = sc.v, noise = nz.v === '1';
      K.sub(Math.min(dt, 0.05), H, h => {
        const w = world.tick(h, noise), t = world.t, r = refAt(t, S0), ev = event(S0, t, 1);
        vehs.forEach((v, i) => {
          v.m = M + ev[0];
          const Tc = ctls[i].cmd(h, { z: v.z, vz: v.vz, am: v.a + w.na, vm: v.vz + w.nv, Tm: v.T }, r, o);
          v.step(h, Tc, ev[1]);
          if (!isFinite(v.z) || Math.abs(v.z - 2) > 6) { v.reset(); ctls[i].reset(); }
        });
        eb.push(t, ...vehs.map(v => Math.abs(v.z - r[0])));
      });
      const t = world.t, r = refAt(t, S0), ev = event(S0, t, 1);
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
      const Wn = K.win(t, 8);
      const b = cB.fit(); K.plot(b.ctx, 0, 0, b.w, b.h, { title: '高度误差', unit: 'cm', x: Wn, y: S0 === 'mass' ? [-90, 40] : [-90, 20], xfmt: x => x.toFixed(0) + 's',
        series: MODES.map((m, i) => ({ buf: hb, i: 1 + i, color: col(m[2]), w: i ? 2 : 1.5, dash: i ? null : [5, 4] })) });
      const e = cC.fit(); K.plot(e.ctx, 0, 0, e.w, e.h, { title: '推力指令', unit: 'N', x: Wn, y: [0, 55], xfmt: x => x.toFixed(0) + 's', hl: [{ v: TMAX, color: c.bad, label: '最大推力' }],
        series: MODES.map((m, i) => ({ buf: hb, i: 6 + i, color: col(m[2]), w: i ? 1.6 : 1.3, dash: i ? null : [5, 4] })) });
      const N = eb.d.length || 1, mean = j => eb.d.reduce((s, p) => s + p[j], 0) / N * 100;
      tl.set({ ndi: mean(1), dob: mean(2), indi: mean(3), l1: mean(4), mrac: mean(5), th: ctls[4].th });
      if (sG.v >= 3 && t > 5) { gT += dt; if (gT > 3) api.done('看到了：γ ≥ 3 时 MRAC 上下振荡，推力在 0 和最大值之间跳；观测器、INDI、L1 三架一直贴着目标。'); } else gT = 0;
    });
  }

  /* ---------------- the film ---------------- */
  const hov = { totA: 1, tot: W0, wt: 1 };
  K.film({
    id: 'c15', num: 15, part: 2, title: '增量与自适应：INDI、MRAC、L1', sub: '模型总有错：只补“还差多少”，或者边飞边改模型', minutes: 20,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c16', num: 16, title: '模型预测控制 MPC' },
    state: { tot: W0, totA: 0, wt: 0, ld: 0, netA: 0, zA: 0 },
    cams: {
      hero: { caz: PI + 0.8, cel: 0.22, cdist: 3.6, cty: -0.12 }, rearW: { caz: PI + 0.35, cel: 0.12, cdist: 3.8, cty: -0.12 },
      calm: { caz: PI + 0.55, cel: 0.26, cdist: 3.5, cty: -0.12 }, wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.4, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f1(s.tot)} N`, legend: '总推力' },
        { id: 'wt', dir: [0, 0, -1], N: W0, op: 'wt', color: 'bad', w: 0.011, label: `重量 ${f1(W0)} N`, lpad: 0.07, legend: '飞机的重量（2.74 kg）' },
        { id: 'ld', at: [0, 0.18, -0.37], dir: [0, 0, -1], N: PAYN, op: 'ld', color: 'warn', w: 0.01, label: `+0.6 kg：${f1(PAYN)} N`, lpad: 0.05, loff: [0, 0.22, 0.04], legend: '货的重量（0.6 kg）' },
        { id: 'net', at: [0, -0.34, 0], dir: s => [0, 0, s.tot >= WT ? 1 : -1], N: s => Math.abs(WT - s.tot), op: s => s.netA * (Math.abs(WT - s.tot) > 0.15 ? 1 : 0), color: 'b', w: 0.009,
          label: s => `还缺 ${f2(WT - s.tot)} N`, lpad: 0.05, legend: '推力比总重量少多少' },
      ],
      lines: [
        { id: 'str', frame: 'body', pts: [[0, 0.18, -0.03], [0, 0.18, -0.25]], op: 'ld', color: 'soft' },
        { id: 'box', frame: 'body', pts: [[0, 0.11, -0.25], [0, 0.25, -0.25], [0, 0.25, -0.37], [0, 0.11, -0.37], [0, 0.11, -0.25]], op: 'ld', color: 'warn' },
        { id: 'zt', pts: [[0.35, -0.9, 0], [0.35, 0.9, 0]], dash: true, op: 'zA', color: 'warn', legend: '目标高度（虚线）' },
      ],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', id: 'cover', kick: '第 15 章', say: '模型算错了，还能飞准吗？', toc: '模型算错了，还能飞准吗？',
        sub: '这一章回答三个问题：① 模型算错了（比如不知道挂了货），INDI 为什么还能飞准？它要测什么？② MRAC 怎么“边飞边学”？学得太猛为什么会振荡？③ L1 怎样做到“学得快、用得稳”？它们和第 14 章的观测器是什么关系？',
        note: `画面：X500 下面挂了一个 0.6 kg 的货（橙色方框和箭头），可控制器不知道。要托住它，推力得是 ${f2(MT)} kg × 9.81 = ${f2(WT)} N。点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 4 章（牛顿第二定律、电机滞后）、第 7 章（PID）、第 11 章（NDI：用模型反算推力）、第 14 章（扰动观测器、低通滤波）。`,
        st: { cam: 'hero', totA: 1, tot: WT, wt: 1, ld: 1 },
        beats: [{ at: 0.2, set: { caz: PI + 1.15 }, dur: 8, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: '<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。挂着的货是示意（橙色方框）。所有力的箭头用同一个比例尺（每牛顿 2.8 cm）。机身的动作是示意；本章的曲线和数字来自一个只看竖直方向的仿真模型（见各个实验的“简化”说明）。</p>' }] },

      /* ---------- 模型总有算错的时候 ---------- */
      { sec: '模型总有算错的时候', id: 'ndiF', type: 'formula', kick: '第 11 章的做法', say: 'NDI：推力 = 以为的质量 ×（g + 想要的加速度）。', small: 1, toc: '式子：NDI 用模型反算推力',
        tex: '\\cacc{T} = \\cbad{\\hat m}\\,\\big(g + \\cwarn{a_{\\text{要}}}\\big)',
        sym: [['T', '总推力（N）。本章只看竖直方向，推力向上'], ['\\hat m', '控制器“以为”的质量（读作 m-hat，“帽子”表示估计值）'], ['g', '重力加速度 9.81 m/s²'], ['a_{\\text{要}}', '想要的加速度（m/s²）：由 PD（第 7 章）按高度误差算出']],
        sub: '第 11 章讲过：<b>NDI</b>（非线性动态逆）先由 PD 定“想要的加速度”，再用模型反算推力。悬停时 a<sub>要</sub> = 0，推力就是 m̂ × g。问题是：m̂ 只是控制器“以为”的，挂上货它也不知道。',
        st: Object.assign({ cam: 'hero' }, hov) },
      { id: 'gap', type: 'count', kick: '挂上 0.6 kg', say: `要 ${f1(WT)} N，NDI 只给 ${f1(W0)} N：少 ${f1(GAP)} N。`, toc: `挂货：少 ${f1(GAP)} N`,
        sub: `控制器以为 ${M} kg，给推力 ${M} × 9.81 = ${f2(W0)} N（青色箭头）。挂上 0.6 kg 的货后，真实质量 ${f2(MT)} kg，要 ${f2(WT)} N 才托得住（红色和橙色两根向下的箭头加起来）。`,
        read: [ro('NDI 给的推力', W0, 2, 'N', 'acc', '2.74 × 9.81 ='), ro('真实需要', WT, 2, 'N', 'bad', '3.34 × 9.81 ='), ro('少了', GAP, 2, 'N', 'warn', '32.77 − 26.88 =')],
        st: Object.assign({ cam: 'rearW' }, hov),
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, set: { ld: 1 }, dur: 0.8, show: '.r1' }, { at: 2.2, show: '.r2' }] },
      { id: 'sagq', kick: '停一下，想一想', type: 'pause', say: '只用 NDI + PD 悬停，会怎样？',
        sub: '四个选项：A 完全不受影响；B 下沉一段，停住回不去；C 一直往下掉到地面；D 上下来回振荡。提示：NDI 少给的推力只能靠 PD 补，而 PD 的力和误差成正比。',
        think: { a: `B：下沉约 ${f0(SAG * 100)} cm，停住回不去。`, why: `不会一直掉：偏得越多，PD 给的力越大；偏到 PD 的力正好补上 ${f2(GAP)} N，就停在那里。画面里橙色虚线是目标高度。` },
        st: Object.assign({ cam: 'rearW', cfol: 0, ld: 1, zA: 1 }, hov),
        beats: [{ click: true, reveal: 1, set: { h: -SAG, tot: WT }, dur: 2.2, e: 'out' }] },
      { id: 'sagfig', kick: 'PD 怎么补', say: `偏到 PD 的力 = ${f2(GAP)} N 才停：约 ${f0(SAG * 100)} cm。`, small: 1, toc: `NDI：停在 −${f0(SAG * 100)} cm`,
        fig: figNdi, figCap: '横轴：时间（s）；纵轴：高度误差（cm），0（橙色虚线）= 目标高度。灰色竖虚线 = 第 1 秒挂上 0.6 kg。红线 = 只用 NDI + PD。', glow: 1,
        sub: `PD 的力 = m̂ × K<sub>p</sub> × 误差（K<sub>p</sub> = 3，和第 14 章同一个 PD）。所以误差要到 ${f2(GAP)} ÷ (${M} × 3) = ${(SAG).toFixed(3)} m 才停。这就是第 7 章讲过的<b>稳态误差</b>：只有比例项时，最后一直差着的那一截。`,
        beats: [{ at: 0.8, on: ['.s-ndi', '.p-pay'], focus: { t: '.p-pay', label: '挂上货' } }, { at: 2.4, on: ['.s-ndi', '.p-end'], focus: { t: '.p-end', label: `${f0(ndiEnd)} cm` } }, { at: 4.2, on: null, focus: null }],
        more: [{ t: '数字怎么来的、还有哪些模型误差', html: `<p>NDI 的英文是 nonlinear dynamic inversion。</p>
<p>数字：以为 m̂ = ${M} kg，给推力 ${M} × 9.81 = ${f2(W0)} N；挂上 0.6 kg 后真实质量 ${f2(MT)} kg，需要 ${f2(WT)} N，少 ${f2(GAP)} N。PD 的力 = m̂ × Kp × 误差（Kp = 3，和第 14 章同一个 PD），所以误差要到 ${f2(GAP)} ÷ (${M} × 3) = ${SAG.toFixed(3)} m 才停（第 7 章：比例控制的稳态误差）。仿真里最后停在 ${f1(ndiEnd)} cm。</p>
<p>其他常见的模型误差：电池电压下降（同样的指令推力变小）、推力系数不准、重心偏、风和阻力（第 14 章）。</p>` }] },
      { id: 'ways', kick: '两条出路', say: '只补“还差多少”，或者边飞边改模型。', toc: '两条出路：INDI / 自适应',
        sub: '第一条路是 <b>INDI</b>：不怕模型错。第二条路叫<b>自适应控制</b>（adaptive control）：飞行中根据测量，自动调整控制器里的参数，比如 MRAC、L1。下面三格依次亮起，就是本章的三个方法。',
        chips: [{ t: 'INDI', s: '只算还差多少，不怕模型错' }, { t: 'MRAC', s: '跟着“榜样”在线改参数' }, { t: 'L1', s: '学得极快，但只用慢的部分' }], chipCols: 3,
        st: Object.assign({ cam: 'hero', ld: 1 }, hov, { tot: WT }),
        beats: [{ at: 0.6, chip: 0 }, { at: 1.4, chip: [0, 1] }, { at: 2.2, chip: [0, 1, 2] }, { at: 0.2, set: { caz: PI + 1.2 }, dur: 8, e: 'io', amb: 1 }] },

      /* ---------- INDI ---------- */
      { sec: 'INDI：只算还差多少', id: 'shower', kick: '一个比喻', say: '像调淋浴水温：水凉了，就再拧一点。', toc: 'INDI：像调淋浴水温',
        sub: '你不用知道热水器的公式，只看“现在”和“想要”差多少。<b>INDI</b> = 增量非线性动态逆（incremental NDI）。“动态逆”就是第 11 章 NDI 的反算；“增量”指不从零算推力，而是在<b>测到的</b>当前推力上加一个修正。',
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }),
        beats: [{ at: 0.2, set: { caz: PI + 0.5 }, dur: 8, e: 'io', amb: 1 }] },
      { id: 'indifig', kick: 'INDI 的一次更新', say: '测现在 → 比一比 → 换成力 → 加上去。', small: 1, toc: 'INDI 的框图',
        fig: figIndi, figCap: '从左往右读。橙 = 想要的加速度（来自 PD），青 = 测到的加速度和要补的增量，蓝 = 现在真实的推力，灰色虚线 = 下一刻再测一次。',
        cap: '<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.n-imu', '.n-act'], focus: { t: '.n-imu, .n-act', label: '测现在' }, cap: '<b>测现在</b>：加速度计测到 a<sub>测</sub>；电机转速算出现在真实的推力 T<sub>测</sub>。' },
          { click: true, on: ['.n-ref', '.n-imu', '.n-sub', '.a-ref', '.a-imu'], focus: { t: '.n-sub', label: '比一比' }, cap: '<b>比一比</b>：想要的 a<sub>要</sub>（来自 PD）减去测到的 a<sub>测</sub>，就是还差的加速度。' },
          { click: true, on: ['.n-sub', '.a-inc'], focus: { t: '.a-inc', label: '换成力' }, cap: '<b>换成力</b>：还差的加速度 × m̂ = 要补的推力，叫<b>增量</b> ΔT（Δ 读“德尔塔”，表示“变化量”）。' },
          { click: true, on: ['.n-add', '.n-act', '.n-plane', '.a-act', '.a-out', '.a-fb'], focus: { t: '.n-add', label: '加上去' }, cap: '<b>新推力 = 现在的推力 + 增量</b>。下一刻再测一次，再补。整个过程只用到一个模型参数 m̂。' }] },
      { id: 'indiF', type: 'formula', kick: 'INDI 的式子', say: '新推力 = 现在的推力 + m̂ ×（想要的 − 测到的加速度）。', small: 1, toc: '式子：T新 = T测 + m̂(a要 − a测)',
        tex: 'T_{\\text{新}} = \\cb{T_{\\text{测}}} + \\hat m\\,\\big(\\cwarn{a_{\\text{要}}} - \\cacc{a_{\\text{测}}}\\big)',
        sym: [['T_{\\text{新}}', '下一刻要给的推力（N）'], ['T_{\\text{测}}', '现在真实的推力（N），由电机转速算（第 3 章：推力 ≈ 系数 × 转速²）'], ['a_{\\text{测}}', '加速度计测到的加速度（第 5 章，m/s²）'], ['a_{\\text{要}}', '想要的加速度（来自 PD）'], ['\\hat m', '以为的质量（kg）']],
        sub: '括号里是“还差的加速度”，乘 m̂ 换成力，就是要补的推力。和第 11 章比：NDI 从零算整个推力，每一项都靠模型；INDI 只算增量，剩下的交给测量。',
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }),
        more: [{ t: 'INDI 从哪里来', html: '<p>INDI 最早、最常见的用法在<b>角速度环</b>：用测到的角加速度和电机转速修正力矩（Smeur、Chu、de Croon 2016，512 Hz，小型四旋翼）。Tal 和 Karaman（2021）把它也用在<b>外环</b>（加速度 → 推力向量这一层），再和第 13 章的微分平坦结合，跟踪很激进的轨迹。本章讲的是外环这一层，只看竖直方向。</p>' }] },
      { id: 'w0', type: 'count', kick: '用数字走一遍', say: `挂上货：推力还是 ${f2(T0)} N，测到 ${mm(A0)} m/s²。`, toc: '走一遍：挂上货',
        sub: `理想情况：每轮测一次、补一次，推力立刻到位。控制器以为 m̂ = ${M} kg，不知道多了 0.6 kg。蓝箭头 = 推力比总重量少多少，所以飞机开始往下加速。`,
        read: [ro('推力', T0, 2, 'N', 'acc'), ro('真实重量', WT, 2, 'N', 'bad', '3.34 × 9.81 ='), ro('测到的加速度', A0, 2, 'm/s²', 'b', '26.88 ÷ 3.34 − 9.81 =')],
        st: Object.assign({ cam: 'rearW', ld: 1, netA: 1 }, hov, { tot: T0 }),
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.8, show: '.r2' }] },
      { id: 'rounds', type: 'count', kick: '一轮一轮补', say: '每一轮：还差多少 × m̂，加到推力上。', toc: `一轮一轮：${f2(T0)} → ${f2(TN)} N`,
        cap: '<b>点一下</b>，补一轮。',
        read: [ro('推力', T0, 2, 'N', 'acc', '', s => s.tot), ro('测到的加速度', A0, 2, 'm/s²', 'b', '', s => { const v = s.tot / MT - G; return Math.abs(v) < 0.005 ? 0 : v; })],
        st: Object.assign({ cam: 'rearW', ld: 1, netA: 1 }, hov, { tot: T0 }),
        beats: [{ at: 0.3, show: '.r0, .r1' },
          { click: true, set: { tot: T1 }, dur: 1.0, cap: `<b>第 1 轮</b>：还差 0 − (${mm(A0)}) = ${f2(-A0)} m/s²，增量 = ${M} × ${f2(-A0)} = ${f2(T1 - T0)} N。推力 ${f2(T0)} + ${f2(T1 - T0)} = <b>${f2(T1)} N</b>；再测：a = ${mm(A1)} m/s²，还差一点。` },
          { click: true, set: { tot: T2 }, dur: 0.8, cap: `<b>第 2 轮</b>：增量 = ${M} × ${f2(-A1)} = ${f2(T2 - T1)} N，推力 <b>${f2(T2)} N</b>，a = ${mm(A2)} m/s²。每轮剩下的差只有上一轮的 ${f0(RATIO * 100)}%。` },
          { click: true, set: { tot: TN }, dur: 0.8, cap: `<b>几轮以后</b>：推力 <b>${f2(TN)} N</b> = ${f2(MT)} × 9.81，正好托住货，a = 0。没有人告诉控制器多了 0.6 kg。` }] },
      { id: 'ratio', type: 'count', kick: '为什么只补 82%', say: `每轮剩下的差 × ${f2(RATIO)}：m̂ 估小了，只是补得慢。`, small: 1, toc: `每轮剩下 × ${f2(RATIO)}`,
        sub: `m̂ = ${M} kg 比真实的 ${f2(MT)} kg 小，“还差的加速度 × m̂”就比真正缺的力小一点：每轮只补上 ${f0(100 - RATIO * 100)}%。如果 m̂ 正好等于真实质量，一轮就补完。对比 NDI：推力一直按 m̂ 算（${f2(W0)} N），只能等下沉 ${f0(SAG * 100)} cm、让 PD 补上。`,
        read: [ro('每轮剩下', RATIO * 100, 0, '%', 'warn', '1 − 2.74 ÷ 3.34 ='), ro('最后的推力', TN, 2, 'N', 'acc', '3.34 × 9.81 =')],
        st: Object.assign({ cam: 'rearW', ld: 1, netA: 1 }, hov, { tot: TN }),
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }],
        more: [{ t: '真实的 INDI 不是“一轮一轮”的', html: `<p>为了看清楚，这里把 INDI 画成“测一次、改一次”的一轮一轮，而且假设推力立刻到位。真实的 INDI 每 2 ms（或更快）算一次；加速度计很吵，测量要过低通滤波（第 14 章），电机也有约 30 ms 的滞后（第 4 章），所以补上去是连续、平滑的。后面的仿真包含了滤波、电机滞后和噪声，结论一样：最后推力 = ${f2(WT)} N。</p>
<p>每轮剩下的差 × (1 − m̂/m) = 1 − ${M}/${f2(MT)} = ${RATIO.toFixed(3)}。如果 m̂ 正好等于真实质量，一轮就补完；m̂ 偏小补得慢，m̂ 偏大会补过头（这个理想算法里 m̂ 超过真实质量的 2 倍就会越补越乱；有滤波时情况不同，见@{robust}）。</p>` }] },

      /* ---------- 不怕模型算错 ---------- */
      { sec: '不怕模型算错', id: 'rwm', kick: '一个常见的担心', rw: { from: '模型算错了，INDI 就不行？', to: 'm̂ 错了只影响补多快：最后照样回到目标。' }, toc: 'm̂ 错了：照样回到目标',
        sub: '下面三幕看为什么：把“现在”和“下一刻”两个式子相减。',
        st: Object.assign({ cam: 'rearW', cfol: 0, ld: 1, zA: 1 }, hov, { tot: WT, h: -0.06 }),
        beats: [{ at: 0.8, strike: 1 }, { at: 1.5, type: 1 }, { at: 2.0, set: { h: 0 }, dur: 1.6 }] },
      { id: 'why', type: 'formula', kick: '为什么不怕', say: '“现在”和“下一刻”相减：看不见的力 d 和重力都消掉了。', small: 1, toc: '式子：两个时刻相减',
        tex: ['\\text{现在：}\\quad m\\,\\cacc{a_{\\text{测}}} = \\cb{T_{\\text{测}}} - m g + \\cbad{d}', '\\text{下一刻：}\\quad m\\,\\cwarn{a_{\\text{要}}} = T_{\\text{新}} - m g + \\cbad{d}', '\\text{相减：}\\quad T_{\\text{新}} = \\cb{T_{\\text{测}}} + m\\,\\big(\\cwarn{a_{\\text{要}}} - \\cacc{a_{\\text{测}}}\\big)'],
        sym: [['m', '真实质量（控制器不知道）'], ['d', '所有看不见的力：风、货物多出来的重量……（第 14 章的“扰动”）'], ['T_{\\text{新}}', '下一刻要给的推力']],
        sub: '每一行都是牛顿第二定律：质量 × 加速度 = 推力 − 重力 + 看不见的力。只要 d 在几毫秒里几乎不变，两式一减它就没了。剩下的式子里只有质量 m；真实质量不知道，就用以为的 m̂ 代替。所以说 INDI 对模型误差<b>鲁棒</b>（robust：模型有误差，性能仍然好）。',
        st: { cam: 'calm', ld: 1, totA: 1, tot: WT, wt: 1 },
        more: [{ t: '为什么 m̂ 还重要、这个推导靠什么假设', html: `<p>真实质量 m 没有出现在最终的式子里，控制器只用 m̂ 把“还差的加速度”换算成力：m̂ 只决定每次补多少，不决定最后补到哪。推导假设 d 在一拍（几毫秒）里几乎不变，而且 T<sub>测</sub>、a<sub>测</sub> 是同一时刻的（@{two}）。</p>
<p>仿真（加速度计噪声开着，第 1 秒挂上 0.6 kg）：m̂ 小一半时最大下沉 ${f1(dip[1])} cm，m̂ = ${M} kg 时 ${f1(dip[2])} cm，m̂ 大一倍时 ${f1(dip[3])} cm；推力指令的抖动（每秒变化量的均方根）分别是 ${f0(jit[1])}、${f0(jit[2])}、${f0(jit[3])} N/s。m̂ 越大，测量噪声被放大得越多。三种情况最后都回到目标高度；NDI 停在 ${f0(RB[0].tr[RB[0].tr.length - 1][1])} cm。</p>` }] },
      { id: 'mhatq', kick: '停一下，想一想', type: 'pause', say: 'm̂ 估得很离谱（真实的一半，或两倍），最后会怎样？', small: 1,
        sub: '挂上 0.6 kg 以后。四个选项：A 停在偏低处；B 回到目标高度；C 一直上下振荡；D 掉到地上。提示：看上一幕的式子，相减以后，最后的推力和 m̂ 有关系吗？',
        think: { a: 'B：回到目标高度。', why: 'm̂ 只决定每次补多少，不决定最后补到哪：只要还差，就继续补。下一幕看仿真。' },
        st: Object.assign({ cam: 'rearW', cfol: 0, ld: 1, zA: 1 }, hov, { tot: WT }) },
      { id: 'robust', kick: '仿真：m̂ 估错', say: 'm̂ 小：补得慢、多沉一点；m̂ 大：补得猛，更抖。', small: 1, toc: '仿真：m̂ 小一半 / 大一倍',
        fig: figRobust, figCap: '上：高度误差（cm），橙色虚线 = 目标；下：推力指令（N）。横轴：时间（s）。第 1 秒挂上 0.6 kg，加速度计噪声开着。线的颜色见图下方。', glow: 1,
        cap: '同一个仿真：滤波、电机滞后 30 ms、噪声都有。<b>点一下</b>，一组一组看。',
        beats: [
          { click: true, on: ['.r-ndi'], focus: { t: '.r-ndi', label: 'NDI' }, cap: `<b>灰色虚线 = NDI</b>：停在约 ${f0(RB[0].tr[RB[0].tr.length - 1][1])} cm，回不去。` },
          { click: true, on: ['.r-lo', '.r-mid', '.r-hi'], cap: `<b>三条 INDI 线</b>都回到 0。最大下沉：m̂ 小一半 ${f1(dip[1])} cm，m̂ = ${M} kg ${f1(dip[2])} cm，m̂ 大一倍 ${f1(dip[3])} cm。` },
          { click: true, on: ['.t-lo', '.t-mid', '.t-hi'], cap: `<b>代价</b>：m̂ 越大，测量噪声被放大得越多，推力指令越抖：每秒变化量的均方根（平方、平均、再开方，一种“平均有多大”的量法）${f0(jit[1])}、${f0(jit[2])}、${f0(jit[3])} N/s。` },
          { click: true, on: null, cap: '结论：m̂ 只决定每次补多少，不决定最后补到哪。' }] },

      /* ---------- 要测两样东西 ---------- */
      { sec: '要测两样东西', id: 'two', kick: 'INDI 要测什么', say: '要测两样：加速度，和现在真实的推力。', toc: '要测：加速度 + 真实推力',
        sub: '第 14 章讲过：<b>低通滤波</b> = 只放过慢的变化、滤掉快速抖动，代价是变慢几十毫秒。加速度计很吵，要滤波；推力也要过<b>同一个</b>滤波器，两者才描述同一个时刻。',
        chips: [{ t: '加速度 a测', s: '加速度计（第 5 章）' }, { t: '真实推力 T测', s: '由电机转速算（第 3 章）' }, { t: '同一个低通', s: '两者时间才对得上' }], chipCols: 3,
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }),
        beats: [{ at: 0.5, chip: 0 }, { at: 1.3, chip: [0, 1] }, { at: 2.1, chip: [0, 1, 2] }],
        more: [{ t: '为什么要“对得上时间”、真机上怎么测推力', html: `<p>INDI 的前提是：T<sub>测</sub> 和 a<sub>测</sub> 描述的是<b>同一个时刻</b>。加速度计读数要低通滤波（变慢了几十毫秒），那推力也要过<b>同一个</b>滤波器，两者才“对得齐”（Smeur 等 2016 特别强调这一点）。</p>
<p>真机上“现在的推力”一般从<b>电机转速</b>算（推力 ≈ 系数 × 转速²，第 3 章）：Smeur 等（2016）用 512 Hz 的转速反馈；Tal 和 Karaman（2021）的飞控 2 kHz 运行，用电调测转速。</p>` }] },
      { id: 'sync', kick: '对不上时间会怎样', say: '推力用“上一刻的指令”、又不同步：在 0 和 52.4 N 之间乱跳。', small: 1, toc: '不同步：推力乱跳',
        fig: figSync, figCap: '第 1 秒被往下拽 6 N（没有噪声）。上：高度误差（cm）；下：推力指令（N）；横轴：时间（s）。线的颜色见图下方。', glow: 1,
        cap: '三种 INDI 写法，只差在“现在的推力”从哪来。<b>点一下</b>，一组一组看。',
        beats: [
          { click: true, on: ['.s-bad', '.t-bad'], focus: { t: '.t-bad', label: '乱跳' }, cap: `<b>红线：上一刻的指令，不滤波</b>。电机还没跟上（约 30 ms，第 4 章），加速度计还没看到效果，INDI 以为“还不够”，再加一次：来回过冲。高度停在约 ${f0(-syncLate)} cm 以下回不来，指令抖动 ${f0(syncJit[2])} N/s。` },
          { click: true, on: ['.s-indi', '.s-dob', '.t-indi', '.t-dob'], focus: null, cap: `<b>青线</b>（真实推力 + 同一滤波）和<b>蓝线</b>（指令推力 + 同一滤波）都只偏几厘米，抖动只有 ${f0(syncJit[0])} 和 ${f0(syncJit[1])} N/s。蓝线说明：指令推力也过同一个滤波器，同样能用。它就是下一幕的“观测器”。` },
          { click: true, on: null, cap: '记住：INDI 里的“现在的推力”和“测到的加速度”必须是同一时刻的。' }] },
      { id: 'eq', type: 'formula', kick: '外环 INDI ≈ 扰动观测器', say: '把 INDI 展开：方括号里正是第 14 章观测器估的外力。', small: 1, toc: '式子：外环 INDI = 观测器',
        tex: ['T_{\\text{新}} = \\cb{T_{\\text{测}}} + \\hat m\\,(a_{\\text{要}} - a_{\\text{测}})', '= \\hat m\\,(g + a_{\\text{要}}) - \\cacc{\\big[\\,\\hat m\\,(a_{\\text{测}} + g) - T_{\\text{测}}\\,\\big]}'],
        sym: [['\\hat m\\,(g + a_{\\text{要}})', '第 11 章 NDI 的推力'], ['[\\ \\ldots\\ ]', '第 14 章观测器估的外力 d̂（d-hat）：测到的“质量 × 加速度”里，推力和重力解释不了的那部分']],
        sub: '第二行就是第 14 章的做法：先按模型给推力，再减掉估出的外力 d̂。同一件事，两种说法；所以第 14 章“截止频率越高越快、也越抖”的权衡在这里完全一样。',
        fig: figEq, figCap: `第 1 秒被往下拽 6 N。红色虚线 = 真实 −6 N。头 0.1 秒观测器快一点（最大差 ${f1(eqDiff)} N：它用的指令推力比电机真实推力早约 30 ms），之后两条线重合。`, glow: 1,
        more: [{ t: '怎么展开的、什么时候两者不一样', html: '<p>第 14 章的扰动观测器：d̂ = 低通[ m̂·a<sub>测</sub> − 已知的力 ]，已知的力 = 推力 − 重力，再从推力里减掉 d̂：T = m̂(g + a<sub>要</sub>) − d̂。把 d̂ 代进去，m̂g 一加一减抵消，剩下 T<sub>测</sub> + m̂(a<sub>要</sub> − a<sub>测</sub>)：正是 INDI（两边用同一个低通）。所以在外环，“INDI”和“扰动观测器 + 推力里减掉 d̂”是同一个算法。</p><p>两者的差别：INDI 用测到的推力，观测器常用指令推力（电机滞后造成一点差别）；在角速度环里，INDI 直接用电机转速反馈，和常见的观测器写法差得更多。</p>' }] },

      /* ---------- MRAC ---------- */
      { sec: 'MRAC：跟着榜样学', id: 'mrac', kick: '另一条路', say: '边飞边改模型参数：先给一个“榜样”。', toc: 'MRAC：先给一个榜样',
        sub: '<b>MRAC</b> = 模型参考自适应控制（model reference adaptive control）。<b>参考模型</b>：电脑里跑的一架“理想飞机”（质量正好、没有外力、同一个 PD），对同样的目标飞出“理想高度” z<sub>榜样</sub>。真飞机和它不一样，就说明控制器里的参数不对，于是改参数。',
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }),
        beats: [{ at: 0.2, set: { caz: PI + 1.2 }, dur: 8, e: 'io', amb: 1 }] },
      { id: 'mracfig', kick: 'MRAC 怎么边飞边学', say: '榜样 → 真飞机 → 比一比 → 调参数。', small: 1, toc: 'MRAC 的框图',
        fig: figMrac, figCap: '橙 = 参考模型（榜样）和它飞出的理想高度 z榜样；青 = 真实高度 z、误差 e 和学到的参数 θ̂；亮框 = 自适应的部分。',
        cap: '<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.n-r', '.n-model', '.a-rm'], focus: { t: '.n-model', label: '榜样' }, cap: '<b>榜样</b>：参考模型是电脑里一架“理想飞机”，按同一个目标飞出理想高度 z<sub>榜样</sub>。' },
          { click: true, on: ['.n-ctl', '.n-plane', '.a-rc', '.a-cp'], focus: { t: '.n-ctl', label: '真飞机' }, cap: '<b>真飞机</b>：控制器用学到的质量 θ̂（读“西塔-hat”）算推力 θ̂ ×（g + a<sub>要</sub>），飞出真实高度 z。' },
          { click: true, on: ['.n-cmp', '.a-zm', '.a-z'], focus: { t: '.n-cmp', label: '比一比' }, cap: '<b>比一比</b>：e = z − z<sub>榜样</sub>。飞得比榜样低，说明 θ̂ 估小了。' },
          { click: true, on: ['.n-law', '.n-ctl', '.a-e', '.a-th'], focus: { t: '.n-law', label: '调参数' }, cap: '<b>调参数</b>：θ̂ 往让 e 变小的方向挪一小步；挪多快由 γ（读“伽马”）决定。' }] },
      { id: 'mracF', type: 'formula', kick: 'MRAC 的式子', say: 'θ̂ 每秒改多少 = −γ × s ×（g + a要）。', small: 1, toc: '式子：MRAC 的自适应律',
        tex: ['\\dot{\\hat\\theta} = -\\,\\cbad{\\gamma}\\cdot \\cacc{s}\\cdot (g + a_{\\text{要}})', '\\cacc{s} = \\dot e + e,\\qquad e = z - \\cwarn{z_{\\text{榜样}}}'],
        sym: [['\\hat\\theta', '学到的质量（kg）：这里只学一个参数，“以为的质量”'], ['\\dot{\\hat\\theta}', 'θ̂ 每秒变多少（字母上面一点 = 每秒的变化量）'], ['\\gamma', '自适应增益：学多快'], ['e', '真飞机比榜样高多少（m）'], ['s', 'ė + e：误差加上误差的变化速度']],
        sub: '飞得比榜样低（s < 0），θ̂ 就变大，推力 θ̂ ×（g + a<sub>要</sub>）跟着变大；γ 越大改得越快。被往下拽的力也会被 θ̂ 当成“更重”一起学进去。',
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }),
        more: [{ t: 'MIT 规则、这条自适应律从哪来', html: '<p>最早的调参办法叫 <b>MIT 规则</b>（1958 年前后由 MIT 仪器实验室提出）：参数沿着“让误差平方变小”的方向挪一小步，挪的速度 = γ × 误差 × 灵敏度（参数变一点，误差变多少）。这里推力 = θ̂ × (g + a<sub>要</sub>)，所以灵敏度正比于 (g + a<sub>要</sub>)。本章用的是它的稳妥版本：误差用 s = ė + e（ė 是误差的变化速度），这是用李雅普诺夫方法（一种证明稳定的办法）推出的标准形式。符号：飞得比榜样低（e &lt; 0），θ̂ 就变大，推力跟着变大。</p><p>这里 θ̂ 只有一个：“以为的质量”。PX4 里也有类似的东西：悬停推力估计器在线估“悬停要多少油门”（@{px4}）。</p>' }] },
      { id: 'gamq', kick: '停一下，想一想', type: 'pause', say: 'γ 从 1 调到 4（学得快 4 倍），会怎样？',
        sub: '四个选项：A 学得更快，误差更小；B 学过头，θ̂ 和高度来回振荡；C 完全不学了；D 和 γ = 1 一模一样。提示：电机有 30 ms 滞后，θ̂ 改了，推力要过一会儿才变，误差也要再过一会儿才变小。',
        think: { a: 'B：学过头，θ̂ 和高度来回振荡。', why: 'θ̂ 改了，电机过一会儿才跟上，误差还没变小，θ̂ 又继续改，于是冲过头、来回振荡。下一幕自己切换看。' },
        st: Object.assign({ cam: 'rearW', cfol: 0, ld: 1, zA: 1 }, hov, { tot: WT }),
        beats: [{ click: true, reveal: 1 }, { at: 0.1, set: { h: 0.22 }, dur: 0.5 }, { at: 0.6, set: { h: -0.2 }, dur: 0.5 }, { at: 1.1, set: { h: 0.18 }, dur: 0.5 }, { at: 1.6, set: { h: -0.16 }, dur: 0.5 }, { at: 2.1, set: { h: 0 }, dur: 0.5 }] },
      { id: 'gamdemo', kick: '动手', type: 'demo', place: 'plate', say: '切换 γ，看误差和学到的质量。', toc: '动手：γ 慢 / 合适 / 太猛',
        task: `<ol><li>先看 <b>γ = 1</b>（默认）：几秒就学到 θ̂ ≈ ${f2(thEnd[1])} kg（真实 ${f2(MT)} kg），最大误差 ${f1(gpk[1])} cm。</li><li>切到 <b>γ = 0.1</b>：学得慢，最大误差 ${f0(gpk[0])} cm。</li><li>切到 <b>γ = 4</b>：θ̂ 冲过头，在 ${TH_MIN}–${TH_MAX} kg 之间来回打，高度一直振荡。</li></ol>`,
        st: { cam: 'calm' }, mount: gamDemo },
      { id: 'lag', kick: '为什么会振荡', say: '是没建模的电机滞后，让太猛的学习失稳。', small: 1, toc: '振荡的原因：没建模的滞后',
        sub: '<b>没建模的动态</b> = 控制器设计时没考虑的动态，这里是电机滞后。同一个模型里：γ = 2 还稳，2.5 开始振荡，3 以上振荡很大；把电机滞后从 30 ms 改成 2 ms 再算，γ = 4、8 都很稳。Rohrs 等（1985）用一个经典反例说明了这件事：没建模的动态 + 很大的自适应增益，MRAC 会失稳。这也是 L1 想解决的问题。',
        chips: [{ t: 'γ = 2', s: '稳' }, { t: 'γ = 2.5', s: '开始振荡' }, { t: 'γ ≥ 3', s: '振荡很大' }, { t: '滞后 2 ms', s: 'γ = 4、8 都稳' }], chipCols: 4,
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }),
        beats: [{ at: 0.5, chip: 0 }, { at: 1.2, chip: [0, 1] }, { at: 1.9, chip: [0, 1, 2] }, { at: 2.6, chip: [0, 1, 2, 3] }],
        more: [{ t: '三种 γ 的数字', html: `<p>同一个仿真（第 1 秒挂上 0.6 kg，第 4 秒开始在 2 m 和 3 m 之间上下飞，没有噪声）：γ = 0.1 时最大误差 ${f0(gpk[0])} cm，学得慢；γ = 1 时 ${f1(gpk[1])} cm，θ̂ 停在 ${f2(thEnd[1])} kg；γ = 4 时 θ̂ 在 ${TH_MIN} 到 ${TH_MAX} kg 的限幅之间来回打（第 8 秒后标准差 ${f1(thSd[2])} kg），推力在 0 和最大值之间跳。</p>` }] },

      /* ---------- L1 ---------- */
      { sec: 'L1：快学，慢用', id: 'l1', kick: '第三条路', say: 'L1 像学得极快的 MRAC：学到的先过低通，只用慢的部分。', small: 1, toc: 'L1：快学，慢用',
        sub: 'L1 估的是 <b>σ̂</b>（读作 sigma-hat）：“多出来的加速度”，挂货、被拽都算。名字里的 L1 是证明里用的一种“衡量信号大小”的数学方式，和“第一层”无关。L1 自适应控制由 Hovakimyan 和 Cao 提出。',
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }),
        beats: [{ at: 0.2, set: { caz: PI + 0.5 }, dur: 8, e: 'io', amb: 1 }] },
      { id: 'l1fig', kick: 'L1 的三件套', say: '预测器、快速自适应、低通：估得快，用得稳。', small: 1, toc: 'L1 的框图',
        fig: figL1, figCap: '青 = 快速估出的 σ̂（又快又“毛”，毛 = 带着很多小抖动）；蓝 = 低通后平滑的估计；虚线 = σ̂ 回到预测器；亮框 = 快速自适应。',
        cap: '<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.n-pred'], focus: { t: '.n-pred', label: '预测器' }, cap: '<b>预测器</b>：像 MRAC 的榜样，但带着当前估计 σ̂，预测下一刻的速度 v̂。' },
          { click: true, on: ['.n-err', '.n-meas', '.n-pred', '.a-p', '.a-m'], focus: { t: '.n-err', label: '比一比' }, cap: '<b>比一比</b>：预测的 v̂ 和测到的 v 差多少。' },
          { click: true, on: ['.n-ad', '.a-e', '.a-back'], focus: { t: '.n-ad', label: '快速自适应' }, cap: `<b>快速自适应</b>：每 2 ms 更新 σ̂（相当于增益 ${f0(KL1)} /s），几乎一步就把预测误差抵消。` },
          { click: true, on: ['.n-lpf', '.n-ctl', '.a-s', '.a-o'], focus: { t: '.n-lpf', label: '低通' }, cap: '<b>低通 C(s)</b>：只把 σ̂ 里慢的部分送去控制。学得快，指令却平滑。' }] },
      { id: 'l1F', type: 'formula', kick: 'L1 的式子', say: 'σ̂ 往“预测 − 测到”的反方向改；推力里减掉低通后的 σ̂。', small: 1, toc: '式子：L1',
        tex: ['\\cacc{\\hat\\sigma} = -k\\,(\\hat v - v)', 'T = \\hat m\\,\\big(g + a_{\\text{要}} - \\cb{C(s)\\,\\hat\\sigma}\\big)'],
        sym: [['\\hat\\sigma', '估出的“多出来的加速度”（m/s²）'], ['\\hat v', '预测器算的速度（m/s）'], ['v', '测到的速度（来自状态估计，第 5 章）'], ['k', `很大的修正增益：这里每 2 ms 更新一次，相当于 ${f0(KL1)} /s`], ['C(s)', '一个低通滤波器的写法（这里截止 4 Hz；这个 s 和 MRAC 式子里的 s 无关）']],
        sub: '预测得比测到的快，说明有一股看不见的力往下拉，σ̂ 就往负的方向改。第二行：按模型给推力，再减掉低通后的 σ̂ 对应的那份。MRAC 里“学多快”和“稳不稳”绑在一起；L1 把它们分开设计。',
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }),
        more: [{ t: 'L1 的来历、数字', html: `<p><b>L1 自适应控制</b>由 Hovakimyan 和 Cao 提出，三件套就是框图里的预测器、快速自适应律、低通 C(s)。</p>
<p>关键思路：MRAC 里“学多快”和“稳不稳”绑在一起（@{lag}）；L1 让估计尽量快，再由 C(s) 决定送出去的控制有多平滑，两件事分开设计。论文给出了在一定假设下的稳定性和误差界。本章用的“分段常值”自适应律每 T<sub>s</sub> = ${H * 1000} ms 更新一次，相当于增益 k = a<sub>s</sub>e<sup>−a<sub>s</sub>T<sub>s</sub></sup> ÷ (1 − e<sup>−a<sub>s</sub>T<sub>s</sub></sup>) ≈ ${f0(KL1)} /s（预测器参数 a<sub>s</sub> = ${AS} /s）。它对恒定扰动的稳态估计是真实值的 e<sup>−a<sub>s</sub>T<sub>s</sub></sup> = ${f1(L1SS * 100)}%，所以仿真里 L1 会留下 1–2 cm 的小误差：这是这种律本身的性质，不是错误。</p>
<p>L1Quad（Wu 等，2025）把 L1 同时加在几何控制（第 12 章）的力和力矩上，挂偏心重物、断桨都能继续飞。代价：参数多（a<sub>s</sub>、C(s)、更新周期），要会调。</p>` }] },
      { id: 'l1vs', kick: '比一比', say: `L1 最大误差 ${f1(lpk[2])} cm；γ = 4 的 MRAC ${f1(lpk[0])} cm。`, toc: 'L1 对 MRAC',
        fig: figL1vs, figCap: '横轴：时间（s）；纵轴：高度误差（cm）。第 1 秒挂上 0.6 kg，第 4 秒起上下飞，没有噪声。线的颜色见图下方。', glow: 1,
        sub: `L1 的估计每 2 ms 更新一次，比 γ = 4 的 MRAC 快得多，却最平稳。γ = 1 的 MRAC 最大误差 ${f1(lpk[1])} cm。`,
        beats: [{ at: 0.8, on: ['.v-m4'] }, { at: 2.0, on: ['.v-m1'] }, { at: 3.2, on: ['.v-l1'] }, { at: 4.4, on: null }] },

      /* ---------- 五种方法同场比 ---------- */
      { sec: '五种方法同场比', id: 'fiveq', kick: '停一下，想一想', type: 'pause', say: '观测器、INDI、L1 用同一个 4 Hz 低通。挂货以后，谁最好？', small: 1,
        sub: '四个选项：A 差别很大，L1 明显最好；B 彼此只差几厘米，都回到目标；C INDI 明显最差；D 只有观测器能回到目标。提示：外环 INDI 展开就是观测器（@{eq}）；L1 学到的东西也过同样 4 Hz 的低通。',
        think: { a: 'B：彼此只差几厘米，都回到目标。', why: `离线跑同一组噪声，最大偏差：观测器 ${f1(p3[0])} cm、INDI ${f1(p3[1])} cm、L1 ${f1(p3[2])} cm；NDI 沉 ${f0(SAG * 100)} cm。真正不同的是 NDI（不估）和 MRAC（学参数，快慢由 γ 定）。下一幕自己试。` },
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }) },
      { id: 'five', kick: '动手', type: 'demo', place: 'plate', say: '五架一样的飞机：同一件意外，同样的噪声。', small: 1, toc: '动手：五种方法同场比',
        task: '<ol><li>先看“挂上 0.6 kg”：NDI 沉下去，另外四架回到橙色虚线。</li><li>把 MRAC 的 γ 拉到 3 以上，看它上下振荡。</li><li>把截止频率拉到 15 Hz，看推力曲线变“毛”（抖动变多）。</li><li>换成“被往下拽 6 N”再比一次。</li></ol>',
        st: { cam: 'calm' }, mount: fiveDemo },

      /* ---------- 前后章与真实系统 ---------- */
      { sec: '前后章与真实系统', id: 'rel', kick: '和前后章的关系', say: 'INDI 从第 11 章的 NDI 来，外环版本就是第 14 章的观测器。', small: 1, toc: '和前后章的关系',
        sub: '它们还能和后面的方法组合。下面六格是本章和其他章的联系。',
        chips: [{ t: '第 11 章 NDI', s: '反算要完整模型；INDI 只算增量' }, { t: '第 13 章 微分平坦', s: 'Tal 和 Karaman：平坦 + INDI' }, { t: '第 14 章 观测器', s: '外环 INDI 展开就是它' },
          { t: '第 16 章 MPC', s: '可以和 INDI、L1 组合' }, { t: '第 17 章 机械臂', s: '臂的力前馈 + INDI 估其余' }, { t: '学习型自适应', s: 'Neural-Fly：先离线学风力的样子，在线只调几个系数' }], chipCols: 3,
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }),
        beats: [{ at: 0.5, chip: [0, 1, 2] }, { at: 1.5, chip: [0, 1, 2, 3, 4, 5] }],
        more: [{ t: '其他你会在论文里看到的方法（反步法、滑模控制）', html: '<p><b>反步法</b>（backstepping）：把系统拆成一串“一级推一级”的子系统（位置 ← 速度 ← 姿态 ← 角速度，和第 8 章的级联很像），从最外一级开始，每一级先假装下一级是能直接指挥的输入，设计它该是多少，再往里一步一步“退”回真正的输入；每一步都用李雅普诺夫函数（一种“能量”，保证它一直下降就稳定）保证稳定。常和自适应律结合（Krstić 等 1995 的教科书）。</p><p><b>滑模控制</b>（sliding mode control）：先定义一个“滑模面”，比如 s = ė + λe = 0（在这个面上误差会自己按指数衰减到 0），再用一个很“硬”的切换控制把状态推到面上，并一直压在面上。好处：只要扰动不超过已知的上界，就能完全抵消；毛病：控制在两边来回切换，产生高频<b>抖振</b>（chattering），电机受不了，所以实际都会把切换平滑化（Utkin 1977 的综述）。</p>' }] },
      { id: 'px4', kick: '在真实系统里', say: '原版 PX4 没有 INDI、MRAC、L1；它在线“学”的只有悬停推力。', small: 1, toc: 'PX4 里有什么',
        sub: '<b>PX4</b>（最常用的开源飞控软件，第 6 章）。更快的方法要在机载电脑的外环自己加。',
        chips: [{ t: '不在原版 PX4 里', s: 'INDI、MRAC、L1 要在机载电脑的外环（CTBR 之上）自己加' }, { t: '悬停推力估计器', s: 'MPC_THR_HOVER（默认 0.5）只是初值，PX4 飞行中在线修正它' },
          { t: '真机 INDI 要电机转速', s: 'CTBR 接口（第 6 章：只发角速度 + 总推力）不给，只能用模型推算' }, { t: '强风里看得见外力的方法占优', s: '风洞实验：INDI、Neural-Fly 好于只靠积分' }], chipCols: 2,
        st: Object.assign({ cam: 'calm', ld: 1 }, hov, { tot: WT }),
        beats: [{ at: 0.5, chip: 0 }, { at: 1.2, chip: [0, 1] }, { at: 1.9, chip: [0, 1, 2] }, { at: 2.6, chip: [0, 1, 2, 3] }],
        more: [{ t: 'PX4 的悬停推力估计器（v1.18）', html: '<p>模块 <span class="mono">mc_hover_thrust_estimator</span>：用一个只有一个状态的卡尔曼滤波器（第 5 章）在线估计“悬停需要多少归一化推力”。它的模型是 竖直加速度 = g × 推力 ÷ 悬停推力 − g（<span class="mono" style="overflow-wrap:anywhere">zero_order_hover_thrust_ekf.cpp</span>），和本章 MRAC 只学“以为的质量”是同一个想法：在线改一个模型参数，只是方法是卡尔曼滤波而不是 MRAC。初值是参数 <span class="mono">MPC_THR_HOVER</span>（默认 0.5）；估计有效时，位置控制器用它当“零加速度”的推力基准（<span class="mono" style="overflow-wrap:anywhere">MulticopterPositionControl.cpp</span>）。相关参数：<span class="mono">HTE_HT_NOISE</span>（默认 0.0036，越大估得越快）、<span class="mono">HTE_ACC_GATE</span>（默认 3.0）。</p><p>我们在 PX4 v1.18 源码的 <span class="mono">mc_pos_control</span>、<span class="mono">mc_att_control</span>、<span class="mono">mc_rate_control</span> 里没有找到 INDI、L1 或 MRAC；角速度环是 PID（如 <span class="mono">MC_ROLLRATE_P</span> 0.15、<span class="mono">MC_ROLLRATE_I</span> 0.2）。只用 CTBR 接口时，PX4 的位置控制器不工作，悬停推力估计器也就不参与。</p>' },
          K.ours('', '') ? { t: '我们的估计器家族和基准结果', html: K.ours('', '') }
            : { t: '论文里的对比（Neural-Fly 风洞实验）', html: '<p>O\'Connell 等（2022，Science Robotics）在风洞里飞 8 字（约 2.6 kg 四旋翼，原版 PX4 姿态环，外环 50 Hz）：12.1 m/s 风中位置误差（RMS）Neural-Fly 9.4 cm、INDI 10.7 cm、L1 22.7 cm、只用非线性控制器 23.9 cm；无风时 L1 4.6 cm、INDI 7.3 cm。没有一种方法在所有风速下都最好。不同论文的绝对数字（平台、风洞、指标）不能直接比较。</p>' }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: 'INDI 每一步算的是什么？',
        o: ['用完整模型算出整个推力', '在测到的现在推力上，还要加多少（增量）', '风速和风向', '电机温度'], a: 1,
        e: 'T新 = T测 + m̂(a要 − a测)：在现在的推力上补“还差的加速度 × m̂”。容易选的“用完整模型算出整个推力”是第 11 章的 NDI：模型错了就会偏。',
        w: { 0: `那是第 11 章的 NDI：模型错了（比如不知道挂了货）就会偏，沉约 ${f0(SAG * 100)} cm。`, 2: 'INDI 不估风速风向：风的效果已经包含在测到的加速度里。', 3: '和电机温度无关；INDI 要测的是加速度和真实推力。' },
        h: '名字里的“增量”是什么意思？（@{indiF}）', st: { cam: 'calm', totA: 1, tot: WT, wt: 1, ld: 1 } },
      { type: 'quiz', q: `控制器以为 ${M} kg，实际挂货后 ${f2(MT)} kg。悬停足够久以后，INDI 的高度误差大约是？`,
        o: [`约 ${f0(SAG * 100)} cm`, '约 0：回到目标高度', '一直往下掉', '上下振荡'], a: 1,
        e: `两个时刻相减，看不见的力消掉了；m̂ 错只影响每次补多少（每轮剩下的差 × ${f2(RATIO)}）。容易选的“约 ${f0(SAG * 100)} cm”是 NDI 的结果：它不测加速度，只能靠 PD 偏出来补。`,
        w: { 0: `${f0(SAG * 100)} cm 是 NDI 的结果：它不测加速度，只能靠 PD 偏出来补。`, 2: `INDI 每一轮都把还差的补上，推力最后到 ${f2(WT)} N，正好托住。`, 3: `m̂ 比真实质量小，只会补得慢一点，不会振荡：每轮剩下的差 × ${f2(RATIO)}。` },
        h: '最后推力的式子里还有 m̂ 吗？（@{why}）', st: { cam: 'rearW', cfol: 0, totA: 1, tot: WT, wt: 1, ld: 1, zA: 1 } },
      { type: 'quiz', q: '外环 INDI 拿不到电机转速，改用“指令推力，也过同一个低通滤波器”。它就变成了？',
        o: ['MRAC', '第 14 章的扰动观测器 + 推力里减掉 d̂', 'L1 自适应', 'PID 的微分项'], a: 1,
        e: '把 INDI 展开：m̂(g + a要) − [m̂(a测 + g) − T]，方括号就是观测器估的 d̂。容易选的“MRAC”学的是模型参数，不是这个式子。另外，如果指令推力不滤波、直接用上一刻的值，时间对不上，推力会在 0 和最大值之间乱跳。',
        w: { 0: 'MRAC 学的是模型参数（以为的质量 θ̂），要一个参考模型，不是这个式子。', 2: 'L1 有预测器、快速自适应律和低通三件套，结构不同。', 3: 'PID 的微分项看误差变化得多快，和估计外力无关。' },
        h: '看@{eq}的式子。', st: { cam: 'calm', totA: 1, tot: WT, wt: 1, ld: 1 } },
      { type: 'quiz', q: 'MRAC 里的参考模型是什么？',
        o: ['真实飞机的精确模型', '电脑里一架“理想飞机”，说明希望飞机怎么飞', '风的模型', 'PX4 的参数表'], a: 1,
        e: '参考模型是“榜样”：同一个目标下理想的高度。真飞机和它的差 e 用来调参数 θ̂。容易选的“真实飞机的精确模型”不对：如果有真实飞机的精确模型，就不需要自适应了。',
        w: { 0: '如果有真实飞机的精确模型，就不需要自适应了。参考模型是“希望它怎么飞”，不是“它真实怎么飞”。', 2: '参考模型不描述风，它描述理想中飞机该怎么飞。', 3: 'PX4 的参数表是飞控的设置，不是飞行的榜样。' },
        h: '“榜样”（@{mrac}）。', st: { cam: 'calm', totA: 1, tot: WT, wt: 1, ld: 1 } },
      { type: 'quiz', q: '在有 30 ms 电机滞后的模型里，把 MRAC 的 γ 从 1 调到 4，会怎样？',
        o: ['学得更快、更准', 'θ̂ 冲过头，高度来回振荡', '没有影响', '飞机变重'], a: 1,
        e: '参数改了，推力要过一会儿才变，误差还没变小，参数又继续改，于是冲过头。电机滞后改成 2 ms 时 γ = 4 也稳：是没建模的动态让太猛的学习失稳（Rohrs 1985）。容易选的“学得更快、更准”只在没有滞后时成立。',
        w: { 0: '学得太猛反而振荡：θ̂ 改了，推力要过 30 ms 才变，误差还没变小又继续改（@{gamdemo}）。', 2: 'γ 决定 θ̂ 改得多快，当然有影响。', 3: '飞机的真实质量不变；变的是控制器“学到的质量” θ̂。' },
        h: '电机滞后让“改了参数”和“看到效果”之间有时间差。', st: { cam: 'rearW', cfol: 0, totA: 1, tot: WT, wt: 1, ld: 1, zA: 1 } },
      { type: 'quiz', q: 'L1 和“把 γ 调得很大的 MRAC”最主要的区别是？',
        o: ['L1 不需要传感器', 'L1 估得很快，但只把估计里慢的部分（低通后）送去控制', 'L1 用神经网络', 'L1 只能用于固定翼'], a: 1,
        e: '预测器 + 快速自适应律 + 低通 C(s)：估计可以很快，送出去的控制由 C(s) 保持平滑，所以学得快不再意味着振荡。容易选的“L1 用神经网络”不对：L1 和神经网络无关；学习型自适应（Neural-Fly）是另一类方法。',
        w: { 0: 'L1 要测速度：预测器的预测要和测到的速度比。', 2: 'L1 和神经网络无关；学习型自适应（如 Neural-Fly）是另一类方法。', 3: '本章的例子就是四旋翼（竖直方向）；L1 也用在真实四旋翼上。' },
        h: '回想@{l1fig}的三件套。', st: { cam: 'calm', totA: 1, tot: WT, wt: 1, ld: 1 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 15 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>INDI：在“现在”上只补差值</b>。两个时刻相减，看不见的力 d 消掉，只要 m̂；要测加速度和真实推力，并同步滤波。', '<b>MRAC：跟着榜样在线调参数</b>。γ 越大学得越快；太大 + 没建模的电机滞后 → 振荡。', '<b>L1：快学，慢用</b>。估计极快，低通后再用。外环 INDI、L1 和第 14 章的观测器本质相近。'],
        sub: '下一章（第 16 章 · 模型预测控制 MPC）：先预测未来一小段，再挑最好的一串动作，只执行第一步。',
        st: { cam: 'wide', totA: 0, wt: 0, ld: 1 },
        beats: [{ at: 0.2, set: { caz: PI + 1.6 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与模型来源', html: `<ul>
<li>E. J. J. Smeur, Q. Chu, G. C. H. E. de Croon, 2016. Adaptive Incremental Nonlinear Dynamic Inversion for Attitude Control of Micro Air Vehicles. <i>Journal of Guidance, Control, and Dynamics</i>, doi:10.2514/1.G001490. 角速度环 INDI，用转速反馈，强调滤波同步。</li>
<li>E. J. J. Smeur, G. C. H. E. de Croon, Q. Chu, 2018. Cascaded Incremental Nonlinear Dynamic Inversion for MAV Disturbance Rejection. <i>Control Engineering Practice</i> 73:79–90. 级联 INDI，风洞里抗风。</li>
<li>E. Tal, S. Karaman, 2021. Accurate Tracking of Aggressive Quadrotor Trajectories Using Incremental Nonlinear Dynamic Inversion and Differential Flatness. <i>IEEE Transactions on Control Systems Technology</i> 29(3):1203–1218. 外环 INDI + 微分平坦（第 13 章）。</li>
<li>K. J. Åström, B. Wittenmark, 1995. <i>Adaptive Control</i>, 2nd ed. Addison-Wesley. 自适应控制教科书：MIT 规则、MRAC。</li>
<li>C. E. Rohrs, L. Valavani, M. Athans, G. Stein, 1985. Robustness of Continuous-Time Adaptive Control Algorithms in the Presence of Unmodeled Dynamics. <i>IEEE Transactions on Automatic Control</i> 30(9):881–889. 没建模的动态让自适应失稳的经典反例。</li>
<li>N. Hovakimyan, C. Cao, 2010. <i>L1 Adaptive Control Theory: Guaranteed Robustness with Fast Adaptation</i>. SIAM. L1 自适应控制的教科书。</li>
<li>Z. Wu, S. Cheng, P. Zhao, A. Gahlawat, K. A. Ackerman, A. Lakshmanan, C. Yang, J. Yu, N. Hovakimyan, 2025. L1Quad: L1 Adaptive Augmentation of Geometric Control for Agile Quadrotors with Performance Guarantees. <i>IEEE Transactions on Control Systems Technology</i> 33(2):597–612（arXiv 2302.07208）。</li>
<li>M. O'Connell, G. Shi, X. Shi, K. Azizzadenesheli, A. Anandkumar, Y. Yue, S.-J. Chung, 2022. Neural-Fly Enables Rapid Learning for Agile Flight in Strong Winds. <i>Science Robotics</i> 7(66):eabm6597. 学出风力的基函数，在线只调系数；和 INDI、L1 的风洞对比。</li>
<li>M. Krstić, I. Kanellakopoulos, P. Kokotović, 1995. <i>Nonlinear and Adaptive Control Design</i>. Wiley. 反步法。V. I. Utkin, 1977. Variable Structure Systems with Sliding Modes. <i>IEEE Transactions on Automatic Control</i> 22(2):212–222. 滑模控制。</li></ul>
<p><b>模型来源：</b>X500 三维模型：PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause（桨缩放到 10 英寸）。本章的图和曲线都由本章代码按文中模型现场计算绘制。公式排版：KaTeX（MIT）。</p>` }] },
    ],
  });
})();

/* 第 9 章 · 稳定性与带宽 — film tour (engine: src/film.js; manual: FILM_GUIDE.md; storyboard: storyboards/c9film.md).
   Content source: src/c9.js (readability-reviewed text, numbers, demos, quiz, K.more), storyboards/c9.md, tests_basics/c9b/numbers.js.
   Numbers recomputed in node: tests_visual/films/c9/numbers.mjs.

   Models (the same as src/c9.js):
   - first-order loop θ' = K (θ_d − θ): the attitude loop of chapter 8, K = 8 /s (rate loop assumed instant) -> τ 0.125 s, bandwidth 8 rad/s = 1.27 Hz;
     at 1.27 Hz: 71 %, 45°, 98 ms; 0.3 Hz: 97 %; 2.5 Hz: 45 %; 5 Hz: 25 %, 76°.  Position loop K = 1.2 -> 0.19 Hz.
   - chapter 7's altitude PD (2.74 kg, Tmax 52.4 N, motor lag 30 ms, Kp 6, Kd 4, feed-forward m g) + a pure measurement delay D:
     delay margin 262 ms (crossover 4.21 rad/s, phase margin 63°); +50/100/200 ms -> gain margin 5.6 / 2.9 / 1.4, 212 / 162 / 62 ms;
     both gains x0.5 / x2 / x3 -> 395 / 145 / 97 ms.  0.3 s -> unstable (peak ~2.3 m).
   - outer P (K = 8) on an inner first-order lag τ_i = 1 / (r K): ζ = √r / 2; r 0.5 / 1 / 2 / 3.1 / 4 -> 30 / 16 / 4.3 / 0.3 / 0 %.
   - shower: valve u' = k (40 − T), T(t) = u(t − 2 s), valve 10…60 °C; k 0.9 (impatient) / 0.3 (patient, max 42.4 °C, ±1 °C after 10.3 s).
   - walkthrough: attitude 8 on rate 25: r 3.1, ζ 0.88, crossover 7.65 rad/s, phase margin 73°, 167 ms; 200 Hz -> 5 ms, half a step 2.5 ms. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;
  const G = K.g, M = 2.74, W = M * G, TMAX = 1.95 * W, TAU = 0.03, H = 0.002, KATT = 8, KRATE = 25, TWO_PI = 2 * PI;
  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const RMq = () => /[?&]rm\b/.test(location.search) || !!(window.matchMedia && matchMedia('(prefers-reduced-motion: reduce)').matches);

  /* ---------------- models ---------------- */
  const step1 = (k, t) => 10 * (1 - Math.exp(-k * t));
  const follow = (k, fHz) => { const w = TWO_PI * fHz; return { A: 1 / Math.hypot(1, w / k), ph: Math.atan(w / k) }; };
  const overshoot = z => z >= 1 ? 0 : Math.exp(-PI * z / Math.sqrt(1 - z * z)) * 100;
  const peak = s => s.reduce((a, p) => p[1] > a[1] ? p : a, s[0]);
  /* chapter 7's altitude loop (motor lag on/off), PD on a measurement delayed by D seconds; target 1.0 -> 1.5 m */
  function altSim(kp, kd, D, dur, lag) {
    const st = { z: 1.0, vz: 0, T: W }, nd = Math.round(D / H), hist = [], out = [[0, 1]];
    for (let n = 1; n <= Math.round(dur / H); n++) {
      hist.push([st.z, st.vz]); const m = hist[Math.max(0, hist.length - 1 - nd)];
      const Tc = K.clamp(W + M * (kp * (1.5 - m[0]) - kd * m[1]), 0, TMAX);
      st.T += (Tc - st.T) * (lag ? Math.min(1, H / TAU) : 1); st.vz += (st.T / M - G) * H; st.z += st.vz * H;
      if (st.z < 0) { st.z = 0; if (st.vz < 0) st.vz = 0; }
      if (n % 10 === 0) out.push([n * H, st.z]);
    }
    return out;
  }
  /* margins of that loop: L(jω) = (Kd jω + Kp) e^{-jωD} / ((jω)² (τ jω + 1)); frequency sweep */
  function Lw(w, kp, kd, D) { return [Math.hypot(kp, kd * w) / (w * w * Math.hypot(1, TAU * w)), (Math.atan2(kd * w, kp) - w * D - PI - Math.atan(TAU * w)) * 180 / PI]; }
  function margins(kp, kd, D) {
    let wc = null, w180 = null, p = null;
    for (let w = 0.05; w < 300; w *= 1.001) { const c = Lw(w, kp, kd, D); if (p) { if (p[0] >= 1 && c[0] < 1 && wc == null) wc = w; if (p[1] > -180 && c[1] <= -180 && w180 == null) w180 = w; } p = c; }
    const pm = 180 + Lw(wc, kp, kd, D)[1];
    return { wc, pm, dm: pm * PI / 180 / wc, w180, gm: w180 ? 1 / Lw(w180, kp, kd, D)[0] : Infinity };
  }
  /* outer P (gain k) on an inner first-order lag ti: θ' = ω, ω' = (k (θd − θ) − ω) / ti; θd = 10° */
  function sepSim(k, ti, dur) { let th = 0, w = 0; const h = 0.0005, out = [[0, 0]];
    for (let n = 1; n <= Math.round(dur / h); n++) { w += (k * (10 - th) - w) / ti * h; th += w * h; if (n % 20 === 0) out.push([n * h, th]); } return out; }
  /* shower: valve u' = k (40 − T), the head gets the valve's water 2 s later; valve between 10 and 60 °C */
  function shower(k, dur) { const h = 0.01, nd = 200, us = []; let u = 20; const out = [];
    for (let n = 0; n <= dur / h; n++) { us.push(u); const T = us[Math.max(0, us.length - 1 - nd)]; u = K.clamp(u + k * (40 - T) * h, 10, 60); if (n % 10 === 0) out.push([n * h, T]); } return out; }

  const M0 = margins(6, 4, 0), MSEL = { 0: M0, 50: margins(6, 4, 0.05), 100: margins(6, 4, 0.1), 200: margins(6, 4, 0.2) };
  const M300 = margins(6, 4, 0.3), MX2 = margins(12, 8, 0), MH = margins(3, 2, 0), M150 = margins(6, 4, 0.15), M2_150 = margins(12, 8, 0.15);
  const DM0 = Math.round(M0.dm * 1000), DMX2 = Math.round(MX2.dm * 1000);
  const FA = f => follow(KATT, f), A03 = FA(0.3).A, A25 = FA(2.5).A, A05 = FA(0.5).A, WBW = KATT / TWO_PI, AB = FA(WBW), A5 = FA(5);
  const lagMs = (k, f) => follow(k, f).ph / (TWO_PI * f) * 1000;
  /* walkthrough: attitude loop 8 on rate loop 25 */
  const WR = KRATE / KATT, WZ = 1 / (2 * Math.sqrt(KATT / KRATE)), WTI = 1 / KRATE;
  const WWC = Math.sqrt((-1 + Math.sqrt(1 + 4 * WTI * WTI * KATT * KATT)) / (2 * WTI * WTI)), WLAG = Math.atan(WWC * WTI) * 180 / PI, WPM = 90 - WLAG, WDM = WPM * PI / 180 / WWC;

  /* ---------------- live stage models (driven from a scene's `link`, real time) ---------------- */
  /* attitude: pitch follows tgt + amp·sin(2π fz t) through a first-order loop (gain K), optionally behind an inner lag (ratio r) */
  const ATT = (() => {
    let th = 0, w = 0, ph = 0, last = 0, cfg = { K: KATT, r: 0, slow: 1 };
    return {
      reset(c) { cfg = Object.assign({ K: KATT, r: 0, slow: 1 }, c || {}); th = 0; w = 0; ph = 0; last = 0; },
      link(s) {
        const now = performance.now() / 1000, dt = last ? Math.min(0.05, now - last) * cfg.slow : 0; last = now;
        if (RMq()) {   /* reduced motion: a still picture (sine: target at its peak; step: settled) */
          const fo = follow(cfg.K, s.fz || 1e-6);
          s.tg = s.tgt + s.amp; s.pitch = s.tgt + (s.fz > 0 ? s.amp * fo.A * Math.cos(fo.ph) : s.amp); return;
        }
        K.sub(dt, 0.002, hh => {
          ph += TWO_PI * s.fz * hh;
          const tg = s.tgt + s.amp * Math.sin(ph);
          if (cfg.r > 0) { const ti = 1 / (cfg.r * cfg.K); w += (cfg.K * (tg - th) - w) / ti * hh; th += w * hh; } else th += cfg.K * (tg - th) * hh;
        });
        s.tg = s.tgt + s.amp * Math.sin(ph); s.pitch = th;
      },
    };
  })();
  /* altitude: chapter 7's PD (Kp 6, Kd 4, both × s.kg), the height reading s.dly ms late; target 1.5 m (h = 0 on the stage) */
  const ALT = (() => {
    let st = { z: 1, vz: 0, T: W }, ring = [], last = 0, held = false;
    return {
      reset(z0) { st = { z: z0 == null ? 1 : z0, vz: 0, T: W }; ring = []; last = 0; held = false; },
      link(s) {
        const now = performance.now() / 1000; let dt = last ? Math.min(0.05, now - last) : 0; last = now;
        if (s.run < 0.5) { s.h = st.z - 1.5; return; }
        if (RMq()) { if (held) { s.h = st.z - 1.5; return; } dt = 8; held = true; }
        const nd = Math.round(s.dly / 1000 / H);
        K.sub(dt, H, () => {
          ring.push([st.z, st.vz]); if (ring.length > 400) ring.shift();
          const m = ring[Math.max(0, ring.length - 1 - nd)];
          const Tc = K.clamp(W + M * (6 * s.kg * (1.5 - m[0]) - 4 * s.kg * m[1]), 0, TMAX);
          st.T += (Tc - st.T) * Math.min(1, H / TAU); st.vz += (st.T / M - G) * H; st.z += st.vz * H;
          if (st.z < 0) { st.z = 0; if (st.vz < 0) st.vz = 0; } if (st.z > 4.5) { st.z = 4.5; if (st.vz > 0) st.vz = 0; }
        });
        s.h = K.clamp(st.z - 1.5, -1.2, 1.6);
      },
    };
  })();
  const attReset = c => ({ at: 0, fn: () => ATT.reset(c) });
  const altReset = z0 => ({ at: 0, fn: () => ALT.reset(z0) });

  /* ---------------- figures (all ≤ 560 units wide, text ≥ 12 px) ---------------- */
  /* response plot 540 × 250; `ann(X, Y)` adds drawing in plot coordinates */
  function resp(o) {
    const X0 = 44, X1 = 532, Y0 = 26, Y1 = 224;
    const X = t => X0 + (t - o.x[0]) / (o.x[1] - o.x[0]) * (X1 - X0), Y = v => Y1 - (K.clamp(v, o.y[0], o.y[1]) - o.y[0]) / (o.y[1] - o.y[0]) * (Y1 - Y0);
    const b = S.plot(0, 0, 540, 250, { title: o.title, x: o.x, y: o.y, xu: o.xu == null ? 's' : o.xu, xt: o.xt, yt: o.yt, series: o.series || [], hl: o.hl });
    return S.svg(540, o.h || 250, b + (o.ann ? o.ann(X, Y) : '') + (o.extra || ''), o.label || o.title);
  }
  const poly = (pts, X, Y, c, extra) => `<polyline points="${pts.map(p => X(p[0]).toFixed(1) + ',' + Y(p[1]).toFixed(1)).join(' ')}" class="sv-l-${c}" style="fill:none${extra || ''}"/>`;

  /* ball in a bowl / on a hill / in a frictionless bowl (560 wide) */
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
        `<polyline points="${pts.map(p => p[0].toFixed(1) + ',' + p[1].toFixed(1)).join(' ')}" class="sv-l-${c}" style="fill:none"/>` +
        (out ? S.text(pts[pts.length - 1][0] - 4, 160, '飞走了', 'sv-s bad', 'end') : ''));
    });
    return S.svg(560, 292, b, '碗底的球推一下会回来（稳定）；山顶的球会滚走（不稳定）；无摩擦的碗一直晃（临界稳定）');
  })();

  /* time constant: attitude step 0 -> 10° through a first-order loop of gain k */
  function figTau(k) {
    const tau = 1 / k, pts = []; for (let t = 0; t <= 1.6001; t += 0.01) pts.push([t, step1(k, t)]);
    return resp({ title: '想要的倾角从 0 跳到 10°（纵轴：倾角 °）', x: [0, 1.6], y: [0, 12], xt: [0, 0.25, 0.5, 0.75, 1, 1.5], yt: [0, 5, 6.3, 10],
      series: [{ pts, c: 'acc', label: `K = ${k} /s` }], hl: [{ v: 10, c: 'warn', label: '目标 10°' }],
      ann: (X, Y) => (tau <= 1.6 ? g('m-tau', `<line x1="${X(tau)}" y1="${Y(0)}" x2="${X(tau)}" y2="${Y(6.32)}" class="sv-l-warn" stroke-dasharray="3 3" style="stroke-width:1.2"/><circle cx="${X(tau)}" cy="${Y(6.32)}" r="5" class="sv-fill-warn"/>` +
        S.text(X(tau) + 8, Y(6.32) + 18, `τ = ${tau.toFixed(3)} s：到 63%`, 'sv-nw', 'start')) : '') +
        (3 * tau <= 1.6 ? g('m-3tau', `<circle cx="${X(3 * tau)}" cy="${Y(9.5)}" r="5" class="sv-fill-acc"/>` + S.text(X(3 * tau) + 6, Y(9.5) + 18, '3τ：95%', 'sv-s', 'start')) : '') });
  }

  /* share of the swing that is followed vs target frequency (log axis 0.05 … 5 Hz), 540 × 230 */
  const FREQS = [0.05, 0.1, 0.19, 0.3, 0.5, 0.7, 1, 1.27, 2, 3, 5];
  const LF = f => 60 + (Math.log10(f) - Math.log10(0.05)) / 2 * 466, Yr = v => 186 - v * 150;
  function figRatio(k, fHz) {
    const A = follow(k, fHz).A, bw = k / TWO_PI;
    let r = `<rect x="60" y="36" width="466" height="150" class="sv-box"/>` + S.text(60, 20, '跟上的幅度 = 实际摆幅 ÷ 目标摆幅', 'sv-t', 'start') +
      [0, 0.5, 0.71, 1].map(v => `<line x1="60" y1="${Yr(v)}" x2="526" y2="${Yr(v)}" class="sv-l-grid"/>` + S.text(54, Yr(v) + 4, Math.round(v * 100) + '%', 'sv-s', 'end')).join('') +
      [0.1, 0.3, 1, 3].map(f => S.text(LF(f), 204, f + ' Hz', 'sv-s')).join('') + S.text(526, 224, '目标每秒来回几次（Hz，对数刻度）→', 'sv-s', 'end');
    const cv = []; for (let e = -1.301; e <= 0.7; e += 0.02) { const f = Math.pow(10, e); cv.push([LF(f), Yr(follow(k, f).A)]); }
    r += `<polyline points="${cv.map(p => p[0].toFixed(1) + ',' + p[1].toFixed(1)).join(' ')}" class="sv-l-acc" style="fill:none"/>`;
    if (bw >= 0.05 && bw <= 5) r += `<line x1="${LF(bw)}" y1="36" x2="${LF(bw)}" y2="186" class="sv-l-b" stroke-dasharray="4 4" style="stroke-width:1.2"/>` + S.text(LF(bw) + (bw > 1 ? -6 : 6), bw > 1 ? 178 : 56, `带宽 ${f2(bw)} Hz`, 'sv-nb', bw > 1 ? 'end' : 'start');
    r += `<circle cx="${LF(fHz)}" cy="${Yr(A)}" r="6" class="sv-fill-warn"/>`;
    return S.svg(540, 230, r, '跟上的幅度随目标频率下降');
  }

  /* damping ruler (formula scene): ζ -> overshoot, and where chapter 7's Kd values sit (Kp 6) */
  const ZX = v => 50 + Math.min(v, 2) / 2 * 470;
  const figZeta = S.svg(540, 214,
    S.text(10, 20, '阻尼比 ζ 和过冲（K<tspan baseline-shift="sub" font-size="80%">p</tspan> = 6）', 'sv-t', 'start') +
    `<line x1="${ZX(0)}" y1="110" x2="${ZX(2)}" y2="110" class="sv-l-ink" style="stroke-width:1.5"/>` +
    [[0, '一直晃', '过冲 100%'], [0.4, '过冲 25%', ''], [0.7, '5%', ''], [1, '刚好不冲', '0'], [1.6, '慢吞吞', '']].map(([v, t, t2]) =>
      `<line x1="${ZX(v)}" y1="104" x2="${ZX(v)}" y2="116" class="sv-l-ink" style="stroke-width:1.2"/>` + S.text(ZX(v), 132, String(v), 'sv-s') + S.text(ZX(v), 92, t, 'sv-s', v === 0 ? 'start' : 'middle')).join('') +
    S.text(ZX(2), 132, 'ζ →', 'sv-s', 'end') +
    g('z-sp', `<rect x="${ZX(0.7)}" y="98" width="${ZX(1) - ZX(0.7)}" height="24" rx="4" class="sv-fill-ok" style="fill:var(--ok)" opacity=".22"/>` + S.text((ZX(0.7) + ZX(1)) / 2, 62, '常用 0.7–1', 'sv-s acc')) +
    [0, 2, 4, 8].map(kd => [kd, 'K<tspan baseline-shift="sub" font-size="80%">d</tspan> ' + kd]).map(([kd, t]) => { const z = kd / (2 * Math.sqrt(6)), x = ZX(z);
      return g('z-' + kd, `<polygon points="${x},146 ${x - 8},160 ${x + 8},160" class="sv-fill-b"/>` + S.text(x, 180, t, 'sv-nb', kd === 0 ? 'start' : 'middle') + S.text(x, 200, 'ζ = ' + f2(z), 'sv-s', kd === 0 ? 'start' : 'middle')); }).join(''),
    '阻尼比越大，冲过头越少；第 7 章的 Kd 0、2、4、8 落在刻度上的位置');

  /* damping demo: chapter 7's PD, Kp 6 (540 × 316: response + ζ ruler) */
  const ZD = v => 60 + Math.min(v, 2) / 2 * 460;
  function figDamp(kd, lag) {
    const s = altSim(6, kd, 0, 6, lag), pk = peak(s), z = kd / (2 * Math.sqrt(6));
    const ruler = `<line x1="60" y1="290" x2="520" y2="290" class="sv-l-ink" style="stroke-width:1"/>` +
      [[0, '一直晃'], [0.4, '过冲 25%'], [0.7, '5%'], [1, '刚好不冲'], [1.6, '慢吞吞']].map(([v, t]) => `<line x1="${ZD(v)}" y1="285" x2="${ZD(v)}" y2="295" class="sv-l-ink" style="stroke-width:1"/>` + S.text(ZD(v), 310, `${v}`, 'sv-s') + S.text(ZD(v), 278, t, 'sv-s', v === 0 ? 'start' : 'middle')).join('') +
      S.text(14, 294, 'ζ', 'sv-t', 'start') + `<polygon points="${ZD(z)},288 ${ZD(z) - 7},300 ${ZD(z) + 7},300" class="sv-fill-b"/>`;
    return resp({ title: '第 7 章的 P + D：从 1.0 m 飞到 1.5 m（纵轴：高度 m）', x: [0, 6], y: [0.4, 2.6], xt: [0, 1, 2, 3, 4, 5, 6], yt: [0.5, 1, 1.5, 2, 2.5], h: 318,
      series: [{ pts: s, c: 'b', label: `Kd ${kd}` }], hl: [{ v: 1.5, c: 'warn', label: '目标' }],
      ann: (X, Y) => (pk[1] > 1.51 ? `<circle cx="${X(pk[0]).toFixed(1)}" cy="${Y(pk[1]).toFixed(1)}" r="5" class="sv-fill-bad"/>` + S.text(X(pk[0]) + 8, Y(pk[1]) + 4, `最高 ${f2(pk[1])} m`, 'sv-s bad', 'start') : ''),
      extra: ruler });
  }

  /* shower: valve -> 2 s pipe -> person; felt temperature over 40 s (540 × 280) */
  const shF = shower(0.9, 40), shS = shower(0.3, 40);
  const figShower = (() => {
    const P0 = 296, P1 = 532, PX = t => P0 + t / 40 * (P1 - P0), PY = v => 250 - v / 70 * 210;
    const pipe = [[50, 262], [50, 60], [190, 60], [190, 92]];
    return S.svg(540, 280,
      g('sh-valve', `<circle cx="50" cy="262" r="15" class="sv-box"/>` + `<line x1="50" y1="262" x2="61" y2="252" class="sv-l-warn" style="stroke-width:3"/>` + S.text(72, 266, '阀门：人手拧', 'sv-s', 'start')) +
      g('sh-pipe', `<polyline points="${pipe.map(p => p.join(',')).join(' ')}" class="sv-l-b" style="fill:none;stroke-width:7;stroke-linejoin:round;opacity:.35"/>` +
        `<polyline points="${pipe.map(p => p.join(',')).join(' ')}" class="sv-l-b" style="fill:none;stroke-width:1.5"/>` +
        S.text(60, 160, '水管：', 'sv-s b', 'start') + S.text(60, 178, '水要走 2 秒', 'sv-s b', 'start')) +
      g('sh-head', `<path d="M170 92 L210 92 L202 104 L178 104 Z" class="sv-fill-ink"/>` +
        [176, 186, 196, 204].map((x, i) => `<line x1="${x}" y1="110" x2="${x - 4 + i * 2}" y2="${132 + (i % 2) * 8}" class="sv-l-b" stroke-dasharray="3 4"/>`).join('') +
        `<circle cx="190" cy="176" r="12" class="sv-box"/><line x1="190" y1="188" x2="190" y2="226" class="sv-l-ink" style="stroke-width:2"/>` +
        S.text(190, 246, '人：冷还是烫', 'sv-s')) +
      `<rect x="${P0}" y="40" width="${P1 - P0}" height="210" class="sv-box"/>` +
      [20, 60].map(v => `<line x1="${P0}" y1="${PY(v)}" x2="${P1}" y2="${PY(v)}" class="sv-l-grid"/>` + S.text(P0 - 6, PY(v) + 4, v + '°', 'sv-s', 'end')).join('') +
      [0, 10, 20, 30].map(t => S.text(PX(t), 266, t + 's', 'sv-s')).join('') + S.text(P0, 28, '人感觉到的水温（°C）', 'sv-t', 'start') +
      `<line x1="${P0}" y1="${PY(40)}" x2="${P1}" y2="${PY(40)}" class="sv-l-warn" stroke-dasharray="5 4"/>` + S.text(P0 - 6, PY(40) + 4, '40°', 'sv-s warn', 'end') +
      g('sh-bad', `<polyline points="${shF.map(p => PX(p[0]).toFixed(1) + ',' + PY(p[1]).toFixed(1)).join(' ')}" class="sv-l-bad" style="fill:none"/>` + S.text(P1 - 4, PY(64) , '性急', 'sv-s bad', 'end')) +
      g('sh-ok', `<polyline points="${shS.map(p => PX(p[0]).toFixed(1) + ',' + PY(p[1]).toFixed(1)).join(' ')}" class="sv-l-acc" style="fill:none;stroke-width:2.6"/>` + S.text(P1 - 4, PY(40) - 8, '耐心', 'sv-s acc', 'end')),
      '洗澡水：阀门拧了，水要 2 秒后才到；拧得太猛就忽冷忽热');
  })();

  /* margins: (left) gain margin vs extra delay; (right) delay margin vs gain multiplier — each 540 × 280 */
  const DLS = [], GMS = [];
  for (let d = 0; d <= 0.3001; d += 0.005) { const m = margins(6, 4, d); DLS.push([d * 1000, Math.min(m.gm, 7)]); }
  for (let k = 0.5; k <= 3.0001; k += 0.05) { const m = margins(6 * k, 4 * k, 0); GMS.push([k, m.dm * 1000]); }
  const X1g = d => 44 + d / 300 * 488, Y1g = v => 224 - Math.min(v, 7) / 7 * 198;
  function figGM(dms) {
    const m = MSEL[dms];
    return S.svg(540, 280, S.plot(0, 0, 540, 250, { title: '增益最多还能放大几倍', x: [0, 300], y: [0, 7], xu: '', xt: [0, 50, 100, 150, 200, 250], yt: [0, 1, 2, 4, 6], series: [{ pts: DLS, c: 'acc' }] }) +
      `<rect x="44" y="${Y1g(1)}" width="488" height="${Y1g(0) - Y1g(1)}" class="sv-fill-bad" opacity=".14"/>` + S.text(526, Y1g(1) + 18, '低于 1 倍：已经在晃', 'sv-s bad', 'end') +
      S.text(288, 272, '额外的测量延迟（ms）', 'sv-s') +
      `<circle cx="${X1g(dms)}" cy="${Y1g(Math.min(m.gm, 7))}" r="6" class="sv-fill-warn"/>` +
      (isFinite(m.gm) ? S.text(X1g(dms) + 9, Y1g(m.gm) - 8, `× ${f1(m.gm)}`, 'sv-nw', 'start') : S.text(X1g(95), Y1g(5.6), '0 ms：无穷倍（只加增益不会晃）', 'sv-nw', 'start')),
      '延迟越大，增益能放大的倍数越小');
  }
  const X2g = k => 44 + (k - 0.5) / 2.5 * 488, Y2g = v => 224 - v / 450 * 198;
  const figDM = S.svg(540, 280, S.plot(0, 0, 540, 250, { title: '还能再忍的延迟（ms）', x: [0.5, 3], y: [0, 450], xu: '', xt: [0.5, 1, 2, 3], yt: [0, 100, 200, 300, 400], series: [{ pts: GMS, c: 'b' }] }) +
    S.text(288, 272, '两个增益一起乘的倍数（1 = 第 7 章）', 'sv-s') +
    g('g-h', `<circle cx="${X2g(0.5)}" cy="${Y2g(MH.dm * 1000)}" r="5" class="sv-fill-b"/>` + S.text(X2g(0.5) + 10, Y2g(MH.dm * 1000) + 4, `×0.5：${Math.round(MH.dm * 1000)} ms`, 'sv-nb', 'start')) +
    g('g-1', `<circle cx="${X2g(1)}" cy="${Y2g(DM0)}" r="6" class="sv-fill-warn"/>` + S.text(X2g(1) + 10, Y2g(DM0) - 8, `×1：${DM0} ms`, 'sv-nw', 'start')) +
    g('g-2', `<circle cx="${X2g(2)}" cy="${Y2g(DMX2)}" r="6" class="sv-fill-bad"/>` + S.text(X2g(2) + 10, Y2g(DMX2) - 10, `×2：${DMX2} ms`, 'sv-s bad', 'start')),
    '增益越大，能忍的延迟越少');
  /* Bode plot of the 100 ms case (drawer, 540 wide) */
  const figBode = (() => {
    const m = MSEL[100], LX = w => 60 + (Math.log10(w) - Math.log10(0.5)) / 2 * 466;
    const YM = db => 30 + (40 - db) / 80 * 130, YP = p => 200 + (-90 - p) / 270 * 130;
    const a = [], p = [];
    for (let e = Math.log10(0.5); e <= 1.70001; e += 0.01) { const w = Math.pow(10, e), r = Lw(w, 6, 4, 0.1); a.push([LX(w), YM(20 * Math.log10(r[0]))]); p.push([LX(w), YP(Math.max(r[1], -360))]); }
    const pl = (pts, c) => `<polyline points="${pts.map(q => q[0].toFixed(1) + ',' + K.clamp(q[1], 30, 330).toFixed(1)).join(' ')}" class="sv-l-${c}" style="fill:none"/>`;
    return S.svg(540, 370, `<rect x="60" y="30" width="466" height="130" class="sv-box"/><rect x="60" y="200" width="466" height="130" class="sv-box"/>` +
      [0.5, 1, 2, 5, 10, 20, 50].map(w => `<line x1="${LX(w)}" y1="30" x2="${LX(w)}" y2="330" class="sv-l-grid"/>` + S.text(LX(w), 346, w, 'sv-s')).join('') + S.text(526, 364, '频率 ω（rad/s，对数刻度）', 'sv-s', 'end') +
      [40, 20, 0, -20, -40].map(v => S.text(54, YM(v) + 4, v, 'sv-s', 'end')).join('') + S.text(60, 20, '放大倍数（dB；0 dB = 1 倍，20 dB = 10 倍）', 'sv-t', 'start') +
      [-90, -180, -270, -360].map(v => S.text(54, YP(v) + 4, v + '°', 'sv-s', 'end')).join('') + S.text(60, 190, '相位（落后多少度）', 'sv-t', 'start') +
      `<line x1="60" y1="${YM(0)}" x2="526" y2="${YM(0)}" class="sv-l-ink" style="stroke-width:1"/><line x1="60" y1="${YP(-180)}" x2="526" y2="${YP(-180)}" class="sv-l-bad" stroke-dasharray="5 4"/>` +
      pl(a, 'acc') + pl(p, 'b') +
      `<line x1="${LX(m.wc)}" y1="${YP(-180)}" x2="${LX(m.wc)}" y2="${YP(-180 + m.pm)}" class="sv-l-warn" style="stroke-width:3"/>` + S.text(LX(m.wc) - 6, YP(-180 + m.pm / 2) + 4, `相位裕度 ${m.pm.toFixed(0)}°`, 'sv-nw', 'end') +
      `<line x1="${LX(m.wc)}" y1="30" x2="${LX(m.wc)}" y2="160" class="sv-l-warn" stroke-dasharray="3 3" style="stroke-width:1"/>` +
      `<line x1="${LX(m.w180)}" y1="${YM(0)}" x2="${LX(m.w180)}" y2="${YM(20 * Math.log10(1 / m.gm))}" class="sv-l-warn" style="stroke-width:3"/>` + S.text(LX(m.w180) + 6, YM(-5), `增益裕度 ${(20 * Math.log10(m.gm)).toFixed(1)} dB = × ${f1(m.gm)}`, 'sv-nw', 'start') +
      `<line x1="${LX(m.w180)}" y1="200" x2="${LX(m.w180)}" y2="330" class="sv-l-warn" stroke-dasharray="3 3" style="stroke-width:1"/>`, '伯德图：第 7 章的 PD 加 100 ms 延迟');
  })();

  /* inner loop r times faster than the outer loop (K = 8) */
  const RS = [0.5, 1, 1.5, 2, 3.1, 4, 6, 10];
  const ideal = []; for (let t = 0; t <= 1.6001; t += 0.01) ideal.push([t, step1(KATT, t)]);
  function figSep(r) {
    const s = sepSim(KATT, 1 / (r * KATT), 1.6), pk = peak(s), z = Math.sqrt(r) / 2;
    return resp({ title: '姿态环 K = 8：倾角从 0 跳到 10°（纵轴 °）', x: [0, 1.6], y: [0, 14], xt: [0, 0.25, 0.5, 0.75, 1, 1.5], yt: [0, 5, 10],
      series: [{ pts: ideal, c: 'soft', dash: 1, label: '内环无限快' }, { pts: s, c: 'acc', label: `快 ${r} 倍` }], hl: [{ v: 10, c: 'warn' }],
      ann: (X, Y) => (pk[1] > 10.05 ? `<circle cx="${X(pk[0]).toFixed(1)}" cy="${Y(pk[1]).toFixed(1)}" r="5" class="sv-fill-bad"/>` + S.text(X(pk[0]) + 8, Y(pk[1]) - 6, `过冲 ${f1((pk[1] - 10) * 10)}%`, 'sv-s bad', 'start') : '') +
        S.text(526, 200, `ζ = √${r} ÷ 2 = ${f2(z)}`, 'sv-nb', 'end') });
  }

  /* walkthrough: attitude step with τ and 3τ marked */
  const wStep = []; for (let t = 0; t <= 0.6001; t += 0.005) wStep.push([t, step1(KATT, t)]);
  const figWalk = resp({ title: '姿态环 K = 8：想要的倾角从 0 跳到 10°（纵轴 °）', x: [0, 0.6], y: [0, 12], xt: [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6], yt: [0, 5, 10],
    series: [{ pts: wStep, c: 'acc' }], hl: [{ v: 10, c: 'warn', label: '目标 10°' }],
    ann: (X, Y) => g('w-tau', `<circle cx="${X(0.125)}" cy="${Y(6.32)}" r="6" class="sv-fill-warn"/>` + S.text(X(0.125) + 10, Y(6.32) + 18, '0.125 s：6.3°（63%）', 'sv-nw', 'start')) +
      g('w-3tau', `<circle cx="${X(0.375)}" cy="${Y(9.5)}" r="6" class="sv-fill-acc"/>` + S.text(X(0.375) + 4, Y(9.5) + 26, '0.375 s：9.5°（95%）', 'sv-n', 'start')) });

  /* compute rate vs bandwidth (log axis, Hz), 540 × 250 */
  const LH = f => 100 + (Math.log10(f) + 1) / 4 * 420;
  const ROWS = [['角速度环', KRATE, 800, 'r-rate'], ['姿态环', KATT, 200, 'r-att'], ['位置环', 1.2, 100, 'r-pos']];
  const figRates = S.svg(540, 250,
    `<line x1="100" y1="214" x2="520" y2="214" class="sv-l-ink"/>` + [0.1, 1, 10, 100, 1000].map(f => `<line x1="${LH(f)}" y1="209" x2="${LH(f)}" y2="219" class="sv-l-ink"/>` + S.text(LH(f), 236, f + ' Hz', 'sv-s')).join('') +
    ROWS.map(([n, k, hz, cls], i) => { const y = 44 + i * 58, bw = k / TWO_PI;
      return g(cls, S.text(8, y + 5, n, 'sv-t', 'start') + `<line x1="${LH(bw)}" y1="${y}" x2="${LH(hz)}" y2="${y}" class="sv-l-grid" style="stroke-width:2"/>` +
        `<circle cx="${LH(bw)}" cy="${y}" r="8" class="sv-fill-acc"/>` + S.text(LH(bw), y - 14, `带宽 ${f2(bw)} Hz`, 'sv-s acc') +
        `<circle cx="${LH(hz)}" cy="${y}" r="8" class="sv-fill-warn"/>` + S.text(LH(hz) + 4, y - 14, `算 ${hz} 次/秒`, 'sv-s warn', 'end') +
        S.text((LH(bw) + LH(hz)) / 2, y + 22, '× ' + Math.round(hz / bw), 'sv-n')); }).join(''),
    '每个环的计算频率比它的带宽高一两百倍以上');

  const TX_1 = '\\dot{\\theta} = \\cacc{K}\\,(\\cwarn{\\theta_d} - \\theta),\\qquad \\tau = \\frac{1}{\\cacc{K}}';
  const TX_Z = '\\zeta = \\frac{\\cb{K_d}}{2\\sqrt{\\cacc{K_p}}}';
  const TX_R = 'r = \\frac{1/\\tau_i}{K},\\qquad \\zeta = \\frac{\\sqrt{r}}{2}';

  /* ---------------- demos ---------------- */
  /* one slider (or seg) redraws one figure on the plate */
  function liveFig(box, api, c) {
    const d = K.demo(box, '动手', c.title, '');
    const view = K.box(d, 'lview'), ctl = K.box(d, 'controls'), seen = new Set();
    const draw = () => { const r = c.draw(); view.innerHTML = K.fig(r.svg, r.cap); if (K.glow) K.glow(view); seen.add(r.key); const m = c.done(seen); if (m) api.done(m); };
    c.build(ctl, draw); draw();
    if (c.legend) K.box(d, 'legend', c.legend);
    if (c.assume) K.box(d, 'assume', c.assume);
  }
  function tauDemo(box, api) {
    let sk;
    liveFig(box, api, { title: '时间常数：拖动增益 K',
      build: (ctl, draw) => { sk = K.slider(ctl, { id: 'c9-k', label: '增益 K（1/s）', min: 2, max: 20, step: 0.5, value: 8, fmt: v => v.toFixed(1) + ' /s', on: draw }); },
      draw: () => { const k = sk.v; return { key: k, svg: figTau(k), cap: `K = ${k} /s → 时间常数 τ = 1 ÷ ${k} = <b>${(1 / k).toFixed(3)} s</b>。K 越大越快。姿态环 K = 8：0.125 s。` }; },
      done: seen => seen.has(2) && seen.has(20) ? '看到了：K = 2 时 τ = 0.5 s，曲线慢慢爬；K = 20 时 τ = 0.05 s，几乎一下就到。τ = 1 ÷ K。' : '',
      legend: '横轴：时间（s）；纵轴：倾角（°）。青色曲线 = 实际倾角，橙色虚线 = 目标 10°，橙点 = 过了 τ 秒到 63%，青点 = 3τ 到 95%。',
      assume: '<b>简化：</b>只看姿态环本身：倾角每秒改 K × 还差多少；角速度环（第 8 章的内环）当作“说到就到”；没有电机延迟。' });
  }
  /* bandwidth on the shared stage: the X500's pitch follows a ±10° sine through a first-order loop */
  function bwDemo(box, api) {
    const d = K.demo(box, '动手', '跟一个来回摆的目标', '');
    const ctl = K.box(d, 'controls');
    const tl = K.telemetry(d, [{ key: 'A', label: '跟上', unit: '%', fmt: v => v.toFixed(0), warn: v => v >= 70 ? 'ok' : v >= 40 ? 'warn' : 'bad' },
      { key: 'ph', label: '落后', unit: '°', fmt: v => v.toFixed(0) }, { key: 'ms', label: '落后', unit: 'ms', fmt: v => v.toFixed(0) }]);
    const view = K.box(d, 'lview'), seen = new Set();
    let k = KATT, th = 0, ph = 0;
    const draw = () => { const f = FREQS[fr.v], r = follow(k, f); view.innerHTML = figRatio(k, f);
      tl.set({ A: r.A * 100, ph: r.ph * 180 / PI, ms: r.ph / (TWO_PI * f) * 1000 }); seen.add(k + '@' + f);
      if (seen.has('8@0.1') && seen.has('8@5')) api.done('看到了：0.1 Hz 几乎完全跟上；5 Hz 只跟上约 25%、落后约 76°，但飞机照样稳稳地摆，没有失控。'); };
    K.seg(ctl, { label: '哪个环', options: [['8', '姿态环 K = 8'], ['1.2', '位置环 K = 1.2']], value: '8', on: v => { k = +v; draw(); } });
    const fr = K.slider(ctl, { id: 'c9-f', label: '目标每秒来回几次', min: 0, max: FREQS.length - 1, step: 1, value: 4, fmt: v => FREQS[v] + ' Hz', on: draw });
    draw();
    K.box(d, 'legend', '三维图：橙色箭头 = 想要的机头朝向（目标，±10° 来回摆），青色箭头 = 实际的机头朝向。小图：横轴是目标频率，纵轴是跟上的幅度，橙点 = 现在的频率，蓝色虚线 = 带宽。');
    K.box(d, 'assume', '<b>简化：</b>一阶回路：倾角每秒改 K × 还差多少，角速度环当作“说到就到”。“位置环”那一档也用机头俯仰来示意，只为看“跟上多少”。读数是稳定以后的值。');
    api.set({ aA: 1, amp: 10, fz: 0, tgt: 0 });
    api.loop(dt => {
      const f = FREQS[fr.v];
      K.sub(dt, 0.002, h => { ph += TWO_PI * f * h; th += k * (10 * Math.sin(ph) - th) * h; });
      api.set({ pitch: th, tg: 10 * Math.sin(ph) });
    });
  }
  function dampDemo(box, api) {
    let sk, lag = true; const lagSeen = new Set();
    liveFig(box, api, { title: '阻尼：拖动 K<sub>d</sub>（刹车）',
      build: (ctl, draw) => {
        sk = K.slider(ctl, { id: 'c9-kd', label: 'K<sub>d</sub> 刹车（K<sub>p</sub> = 6）', min: 0, max: 8, step: 0.5, value: 2, fmt: v => v.toFixed(1), on: draw });
        K.seg(ctl, { label: '电机延迟 30 ms', options: [['1', '有'], ['0', '没有（理想）']], value: '1', on: v => { lag = v === '1'; draw(); } });
      },
      draw: () => { const kd = sk.v, z = kd / (2 * Math.sqrt(6)), s = altSim(6, kd, 0, 6, lag), os = (peak(s)[1] - 1.5) / 0.5 * 100;
        if (kd === 0) lagSeen.add(lag);
        const verdict = kd === 0 ? (lag ? '越晃越大：不稳定（像山顶）' : '一直晃：临界稳定（像无摩擦的碗）') : `过冲 <b>${Math.max(0, os).toFixed(0)}%</b>`;
        return { key: kd, svg: figDamp(kd, lag), cap: `ζ = ${kd} ÷ (2 × √6) = <b>${f2(z)}</b>（下方刻度的蓝三角）；${verdict}。` }; },
      done: () => lagSeen.size === 2 ? '看到了：Kd = 0 时，没有电机延迟只是一直晃（临界稳定）；加上 30 ms 延迟就越晃越大（不稳定）。下一节专门讲延迟。' : '',
      legend: '横轴：时间（s）；纵轴：高度（m）。蓝线 = 高度，橙色虚线 = 目标 1.5 m，红点 = 最高点。下方刻度：ζ 和过冲的对应，蓝三角 = 现在的 ζ。',
      assume: '<b>简化：</b>第 7 章的高度模型：只有竖直方向，2.74 kg，电机 30 ms 一阶延迟（可关掉），推力 0–52.4 N，K<sub>p</sub> = 6，悬停前馈 m·g，没有积分；控制器读真实的高度和速度。曲线用这个模型离线算。' });
  }
  /* the delay bench (src/c9.js): chapter 7's altitude PD + a measurement delay, margins from the frequency sweep */
  function delayDemo(box, api) {
    const d = K.demo(box, '动手', '给第 7 章的高度回路加延迟', '');
    const cv = K.canvas(d, 0.36, 250);
    if (K.glow) K.glow(cv);
    const tl = K.telemetry(d, [
      { key: 'D', label: '测量延迟', unit: 'ms', fmt: v => v.toFixed(0) },
      { key: 'dm', label: '还能再忍的延迟', unit: 'ms', fmt: v => v.toFixed(0), warn: v => v < 0 ? 'bad' : v < 60 ? 'warn' : 'ok' },
      { key: 'gm', label: '增益还能放大', unit: '倍', fmt: v => typeof v === 'number' ? v.toFixed(1) : v, warn: v => typeof v !== 'number' ? 'ok' : v < 1 ? 'bad' : v < 2 ? 'warn' : 'ok' },
      { key: 'st', label: '判断', warn: v => v === '不稳定' ? 'bad' : v === '快晃了' ? 'warn' : 'ok' },
      { key: 'e', label: '高度误差', unit: 'cm', fmt: v => v.toFixed(0) }]);
    const ctl = K.box(d, 'controls');
    let mg = null;
    const sD = K.slider(ctl, { id: 'c9-dD', label: '测量延迟（读数晚到多久）', min: 0, max: 400, step: 10, value: 0, fmt: v => v + ' ms', on: () => { mg = null; } });
    const sG = K.slider(ctl, { id: 'c9-dG', label: '增益倍数（K<sub>p</sub> 6、K<sub>d</sub> 4 一起乘）', min: 0.5, max: 3, step: 0.1, value: 1, fmt: v => '× ' + v.toFixed(1), on: () => { mg = null; } });
    const pr = K.box(ctl, 'btnrow');
    [['无延迟', 0, 1], ['加 0.2 s', 200, 1], ['加 0.3 s', 300, 1], ['增益 ×2 + 0.15 s', 150, 2]].forEach(([n, dd, gg]) => K.btn(pr, n, () => { sD.set(dd); sG.set(gg); reset(); }));
    const br = K.box(ctl, 'btnrow');
    K.btn(br, '推一下（向上 1 m/s）', () => { st.vz += 1; }, 'primary');
    K.btn(br, '重来', () => reset());
    K.box(d, 'legend', '左边：飞机和橙色虚线（目标高度）。右边：高度曲线，橙色虚线 = 目标，青色 = 实际。目标每 6 秒在 1.0 m 和 1.5 m 之间跳一次。读数“还能再忍的延迟”“增益还能放大”：数越小，离晃起来越近；负数（或小于 1 倍）表示已经在晃。');
    K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>第 7 章的高度模型：只有竖直方向，2.74 kg，电机 30 ms 一阶延迟，推力限制在 0–52.4 N；控制器是 P + D（K<sub>p</sub> 6、K<sub>d</sub> 4 乘“增益倍数”）加悬停前馈 m·g，没有积分；“测量延迟”让控制器读到的高度和速度是若干毫秒之前的真实值，没有噪声；每 2 ms 算一次；高度限制在 0–4.5 m 以免飞出画面。“还能再忍的延迟”和“增益还能放大”按同一个模型的频率响应算出。');
    const BUF = 256, ring = new Array(BUF).fill(null), hb = K.buf(12);
    let st, t, zr, ri, nextSw, badT = 0;
    function reset() { st = { z: 1.0, vz: 0, T: W }; t = 0; zr = 1.5; ri = 0; nextSw = 6; ring.fill(null); hb.clear(); badT = 0; }
    reset();
    api.loop(dt => {
      const kg = sG.v, nd = Math.round(sD.v / 1000 / H);
      if (!mg) { const m = margins(6 * kg, 4 * kg, sD.v / 1000); mg = { dm: m.dm * 1000, gm: m.gm }; }
      K.sub(Math.min(dt, 0.05), H, h => {
        t += h; if (t >= nextSw) { nextSw += 6; zr = zr > 1.25 ? 1.0 : 1.5; }
        ring[ri % BUF] = [st.z, st.vz]; const m = ring[(ri - nd + BUF * 4) % BUF] || ring[0] || [st.z, st.vz]; ri++;
        const Tc = K.clamp(W + M * (6 * kg * (zr - m[0]) - 4 * kg * m[1]), 0, TMAX);
        st.T += (Tc - st.T) * Math.min(1, h / TAU); st.vz += (st.T / M - G) * h; st.z += st.vz * h;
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
      if (mg.dm < 0 && t > 4 && Math.abs(zr - st.z) > 0.25) { badT += dt; if (badT > 0.2) api.done('看到了：延迟超过它能忍的量（读数变成负数），回路就上下晃起来。'); }
    });
  }
  function marginDemo(box, api) {
    let sg;
    liveFig(box, api, { title: '加多少延迟，离晃还有多远',
      build: (ctl, draw) => { sg = K.seg(ctl, { label: '额外的测量延迟', options: [[0, '0'], [50, '50 ms'], [100, '100 ms'], [200, '200 ms']], value: 0, on: draw }); },
      draw: () => { const v = +sg.v, m = MSEL[v];
        return { key: v, svg: figGM(v), cap: `第 7 章的 P + D 再加 ${v} ms 延迟：增益还能放大 <b>${isFinite(m.gm) ? '× ' + f1(m.gm) : '无穷倍'}</b>；还能再忍 <b>${Math.round(m.dm * 1000)} ms</b>（相位裕度 ${m.pm.toFixed(0)}°）。` }; },
      done: seen => [0, 50, 100, 200].every(v => seen.has(v)) ? '看到了：延迟每多 50 ms，余量就少 50 ms；增益能放大的倍数从无穷一路降到 1.4。' : '',
      legend: '横轴：额外加的测量延迟（ms）；纵轴：增益还能放大几倍。青线 = 这个倍数随延迟的变化，橙点 = 现在选的延迟，红色区域（低于 1 倍）= 已经在晃。',
      assume: '<b>简化：</b>和上一个实验同一个模型（第 7 章的高度 P + D，电机 30 ms，测量延迟），按它的频率响应算出。' });
  }
  function sepDemo(box, api) {
    let sr;
    liveFig(box, api, { title: '内环比外环快几倍',
      build: (ctl, draw) => { sr = K.slider(ctl, { id: 'c9-r', label: '内环比外环快几倍 r', min: 0, max: RS.length - 1, step: 1, value: 4, fmt: v => RS[v] + ' 倍', on: draw }); },
      draw: () => { const r = RS[sr.v], z = Math.sqrt(r) / 2; return { key: r, svg: figSep(r), cap: `r = ${r}：ζ = <b>${f2(z)}</b>，过冲 <b>${f1(overshoot(z))}%</b>。` }; },
      done: seen => seen.has(1) && seen.has(0.5) && seen.has(10) ? '看到了：r 越小，冲得越多、晃得越久；r = 10 时几乎和内环无限快一样。' : '',
      legend: '横轴：时间（s）；纵轴：倾角（°）。青线 = 姿态环的倾角，灰色虚线 = 内环无限快时（一阶回路），橙色虚线 = 目标 10°，红点 = 最高点。',
      assume: '<b>简化：</b>外环是增益 8 的姿态环（只用 P）；内环（角速度环）当成一个时间常数 τ<sub>i</sub> = 1 ÷ (r × 8) 的一阶回路；没有电机延迟和限幅。' });
  }

  /* ---------------- the film ---------------- */
  const SIDE = { caz: PI / 2, cel: 0.12, cdist: 2.6, cty: 0.02 };
  K.film({
    id: 'c9', num: 9, part: 2, title: '稳定性与带宽', sub: '稳不稳、快不快：时间常数、带宽、阻尼、延迟和稳定裕度', minutes: 25,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c10', num: 10, title: '状态反馈与 LQR' },
    state: { rot: 0, fz: 0, amp: 0, tgt: 0, tg: 0, aA: 0, zA: 0, kg: 1, dly: 0, run: 0 },
    cams: {
      side: SIDE, sideW: { caz: PI / 2, cel: 0.1, cdist: 4.2, cty: 0, cfol: 0 },
      hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.55, cty: 0.02 },
      wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tgtP', dir: s => [Math.cos(K.rad(s.tg)), 0, Math.sin(K.rad(s.tg))], len: 0.4, op: 'aA', color: 'warn', w: 0.007, label: '目标', lpad: 0.04, legend: '目标：想要的机头朝向' },
        { id: 'actP', frame: 'body', dir: [1, 0, 0], len: 0.4, op: 'aA', color: 'acc', w: 0.007, label: '实际', lpad: 0.04, legend: '实际的机头朝向' },
      ],
      lines: [{ id: 'zt', pts: [[-0.75, 0, 0], [0.75, 0, 0]], dash: true, op: 'zA', color: 'warn', legend: '目标高度 1.5 m（虚线）' }],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', id: 'cover', kick: '第 9 章', say: '慢的目标跟得上，快的就跟不上。', toc: '慢的跟得上，快的跟不上',
        sub: '这一章回答三个问题：① “稳定”“不稳定”“临界稳定”各是什么意思？② 一个控制环“快不快”怎么量？③ 延迟为什么会让飞机晃起来？内环为什么要比外环快几倍？',
        note: '画面：飞机的俯仰角（机头抬起、低下，第 2 章）在追一个来回摆的目标，每秒 0.3 个来回，几乎完全跟上。点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 4 章（电机延迟）、第 6 章（各环频率）、第 7 章（PID）、第 8 章（级联）。',
        model: K.ours('', 'x500'),
        st: { cam: 'side', aA: 1, amp: 10, fz: 0.3, spin: 1, rot: 0 }, v2: 'side',
        link: s => ATT.link(s),
        beats: [attReset(), { at: 0.2, set: { caz: PI / 2 + 0.35, cel: 0.16 }, dur: 8, e: 'io', amb: 1 }, { at: 0.8, show: '.flm-note' }],
        more: [{ t: '封面上的飞机在做什么；三维模型说明', html: `<p>封面的飞机由一个最简单的姿态环驱动（第 8 章，增益 8）：想要的俯仰角来回摆 ±10°。每秒 0.3 个来回时它几乎完全跟上（±${f1(10 * A03)}°）；下一幕目标加快到每秒 2.5 个来回，它只摆 ±${f1(10 * A25)}°，还明显落后。这一章就讲为什么。机身的转动是这个模型实时算出来的，不是动画。</p>
<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。${K.ours('', '')}</p>` }] },
      { id: 'fast', type: 'count', kick: '目标摆快了', say: '每秒来回 2.5 次：只摆一半不到，还落后。', small: 1, toc: '目标摆快了：跟不上',
        sub: '橙色箭头 = 想要的机头朝向（目标），青色箭头 = 实际的机头朝向。目标摆得越快，飞机摆得越小、越晚。这个“快不快”怎么量，就是这一章的一半；另一半是“稳不稳”。',
        read: [ro('目标摆幅 ±', 10, 0, '°', 'warn'), ro('实际摆幅 ±', 10 * A25, 1, '°', 'acc', '', s => 10 * follow(KATT, Math.max(s.fz, 0.01)).A), ro('落后', lagMs(KATT, 2.5), 0, 'ms', 'ink', '', s => lagMs(KATT, Math.max(s.fz, 0.01)))],
        st: { cam: 'side', aA: 1, amp: 10, fz: 0.3, spin: 1, rot: 0 }, v2: 'side',
        link: s => ATT.link(s),
        beats: [{ at: 0.4, show: '.r0' }, { at: 0.8, set: { fz: 2.5 }, dur: 1.6, show: '.r1, .r2' }] },

      /* ---------- 稳定 ---------- */
      { sec: '稳定：推一下回不回来', id: 'bowl', kick: '稳定', say: '推一下，看它回不回来。', toc: '碗底、山顶、无摩擦的碗',
        fig: figStab, figCap: '三个小图。上：地形和球，橙色箭头 = 推一下。下：推完以后“偏离原处多少”随时间的变化。青 = 碗底，红 = 山顶，蓝 = 无摩擦的碗。',
        cap: '回顾第 7、8 章：有的设置推一下就回来，有的越晃越大。先给它们起名字。<b>点一下</b>，一个一个看。', glow: 1,
        beats: [
          { click: true, on: ['.s-a'], focus: { t: '.s-a', label: '碗底' }, cap: '<b>碗底</b>：推一下，晃几下又回到原处（青线越来越小）。这叫<b>稳定</b>。' },
          { click: true, on: ['.s-b'], focus: { t: '.s-b', label: '山顶' }, cap: '<b>山顶</b>：推一下就滚走，越偏越远（红线飞出去）。这叫<b>不稳定</b>。' },
          { click: true, on: ['.s-c'], focus: { t: '.s-c', label: '无摩擦' }, cap: '<b>无摩擦的碗</b>：一直晃，不变大也不变小（蓝线）。这叫<b>临界稳定</b>，是两者的分界。' },
          { click: true, on: ['.s-a', '.s-b', '.s-c'], focus: null, cap: '<b>飞机上</b>：第 7 章的 P + D 像碗底；只用 P、电机又慢 30 ms 像山顶；第 8 章一个 PD 直接出力矩也像山顶。' }],
        more: [{ t: '用数学怎么说', html: `<p>把“偏离目标多少”记作 e。推一下以后，e 随时间的变化大致是几种“形状”叠加：e<sup>σt</sup> 这样指数变化的包络（e 是自然常数 2.718，e<sup>σt</sup> 在 σ &lt; 0 时随时间越来越小、σ &gt; 0 时越来越大）乘上一个来回摆的部分。所有形状的 σ 都小于 0 就是<b>稳定</b>；有一个大于 0 就是<b>不稳定</b>；最大的正好等于 0（摆动不增不减）是<b>临界稳定</b>。课本里这些 σ 叫“特征根的实部”，第 8 章展开里的特征多项式就是用来求它们的。</p>` }] },
      { id: 'osok', kick: '稳定 ≠ 不晃', say: '冲过头再回来，也算稳定。', toc: '稳定也可以冲过头',
        sub: '稳定看的是“最后回不回来”，不是“晃不晃”。第 7 章 K<sub>d</sub> = 2 时冲过头 27%，最后还是回到 1.5 m，它是稳定的。还要注意：稳定是整个<b>回路</b>（飞机 + 控制器，第 7 章的“测 → 比 → 算 → 推”）的性质：同一架飞机，换一组增益，就可以从碗底变成山顶。',
        note: '画面：俯仰目标从 0 跳到 10°（橙色箭头），机头先冲过头约 30%，晃两下停在 10°。用的是后面“内环要快几倍”那一节的模型（内环只有外环一半快）。',
        st: { cam: 'side', aA: 1, spin: 1 }, v2: 'side',
        link: s => ATT.link(s),
        beats: [attReset({ r: 0.5 }), { at: 0.8, set: { tgt: 10 }, dur: 0.05 }, { at: 3.0, show: '.flm-note' }] },

      /* ---------- 时间常数 ---------- */
      { sec: '快不快：时间常数', id: 'tau1', type: 'count', kick: '快不快', say: '差得越多改得越快，越接近改得越慢。', small: 1, toc: '差得越多，改得越快',
        sub: '最简单的回路，例子是第 8 章的姿态环：增益 K = 8 /s（第 7 章讲过：<b>增益</b>就是误差乘的系数）。想要的倾角跳到 10° 时差 10°，它就按 8 × 10 = 80°/s 去追；只差 5° 时降到 40°/s。下面两个读数跟着画面变。',
        note: '画面慢放 5 倍；真实的这一跳只要约 0.4 秒。',
        read: [ro('还差', 10, 1, '°', 'warn', '', s => Math.max(0, s.tgt - s.pitch)), ro('现在每秒改', 80, 0, '°/s', 'acc', '8 × 还差 =', s => 8 * Math.max(0, s.tgt - s.pitch))],
        st: { cam: 'side', aA: 1, spin: 1 }, v2: 'side',
        link: s => ATT.link(s),
        beats: [attReset({ slow: 0.2 }), { at: 0.4, show: '.r0, .r1' }, { at: 1.2, set: { tgt: 10 }, dur: 0.05 }, { at: 1.6, show: '.flm-note' }] },
      { id: 'tauf', type: 'formula', kick: '时间常数', say: '用话说：每秒改多少 = K × 还差多少。', small: 1, toc: '式子：时间常数 τ = 1/K',
        tex: TX_1,
        sym: [['\\theta', '现在的倾角（°）'], ['\\theta_d', '想要的倾角（d 指 desired，“想要的”）'], ['\\dot{\\theta}', 'θ 上面一点：θ 每秒变多少（°/s）'], ['K', '增益，单位 1/s'], ['\\tau', '时间常数（读“套”），单位 s']],
        sub: '<b>时间常数</b> τ = 1/K：过了 τ 秒，走完差距的 63%；过了 3τ，走完 95%，基本算到了。K = 8 时 τ = 0.125 s。像这样只有一个“慢环节”、平滑靠近、不冲过头的回路，叫<b>一阶回路</b>。',
        fig: figTau(8), figCap: '横轴：时间（s）；纵轴：倾角（°）。橙色虚线 = 目标 10°；橙点 = 过了 τ，到 63%；青点 = 3τ，到 95%。', glow: 1,
        beats: [{ at: 0.8, on: ['.m-tau'], focus: { t: '.m-tau', label: 'τ：63%' } }, { at: 2.4, on: ['.m-3tau'], focus: { t: '.m-3tau', label: '3τ：95%' } }, { at: 4.0, on: null, focus: null }],
        more: [{ t: '为什么是 63%；更多一阶回路的例子', html: `<p>这个式子说：剩下的差距每秒按 K 倍的速度缩小，所以差距随时间按 e<sup>−Kt</sup> 缩小（e<sup>−x</sup> 是一条从 1 平滑降到 0 的曲线，e ≈ 2.718）。t = τ = 1/K 时剩下 e<sup>−1</sup> ≈ 37%，也就是走完了 63%；3τ 时剩 5%，走完 95%。</p>
<p>第 8 章的姿态环（增益 8）在角速度环“说到就到”时就是这样：τ = 0.125 s。位置环（增益 1.2）在速度环“说到就到”时也是：τ = 0.83 s。第 4 章的电机也是一阶的，τ = 30 ms。</p>` }] },
      { id: 'taudemo', kick: '动手', type: 'demo', place: 'plate', say: '拖动增益 K，看时间常数怎么变。', toc: '动手：时间常数',
        task: '<ol><li>把 K 拖到 2：橙点（τ）移到 0.5 s，曲线慢慢爬。</li><li>拖到 20：τ = 0.05 s，几乎一下就到。</li><li>记住：K 越大越快，τ = 1 ÷ K。</li></ol>',
        st: { cam: 'hero' }, mount: tauDemo },

      /* ---------- 带宽 ---------- */
      { sec: '带宽：能跟多快的目标', id: 'bw1', type: 'count', kick: '带宽', say: '目标不再只跳一次，而是来回摆。', toc: '目标来回摆',
        sub: '摆得越快，回路越跟不上。<b>Hz</b>（赫兹）= 每秒来回几次。画面里目标每秒来回 0.5 次（0.5 Hz），飞机几乎跟得上。',
        read: [ro('跟上', A05 * 100, 0, '%', 'acc', '实际摆幅 ÷ 目标摆幅 =')],
        st: { cam: 'side', aA: 1, amp: 10, fz: 0.5, spin: 1 }, v2: 'side',
        link: s => ATT.link(s),
        beats: [attReset(), { at: 1.0, show: '.r0' }] },
      { id: 'bwq', kick: '停一下，想一想', type: 'pause', say: '目标每秒来回 1.27 次、±10°：姿态环能摆多大？', small: 1,
        sub: '四个选项：A 正好 ±10°，一点不差；B 约 ±7°，而且晚一点；C 约 ±1°，几乎不动；D 越摆越大，失控。提示：目标一个来回只有 0.8 s，而回路走完 63% 要 0.125 s：来得及走，但走不满。',
        think: { a: `B：只摆到 ±${f1(10 * AB.A)}°（71%），落后 45°（约 ${Math.round(lagMs(KATT, WBW))} ms）。`, why: '1.27 Hz 正是这个环的“带宽”，下一幕解释。画面里的飞机现在就按 1.27 Hz 在追。' },
        st: { cam: 'side', aA: 1, amp: 10, fz: 0.5, spin: 1 }, v2: 'side',
        link: s => ATT.link(s),
        beats: [attReset(), { click: true, reveal: 1, set: { fz: WBW }, dur: 0.8 }] },
      { id: 'bwdef', type: 'count', kick: '带宽的定义', say: '跟上的幅度掉到 71% 时的频率，叫带宽。', small: 1, toc: '带宽：跟上 71% 的频率',
        sub: '<b>相位滞后</b>：实际比目标落后多少，用角度表示，一个来回 = 360°。一阶回路的带宽正好是 K，单位 <b>rad/s</b>（弧度每秒）：数“来回”的另一种单位，一个来回 = 6.28 rad，所以 K = 8 rad/s 就是 8 ÷ 6.28 = 1.27 Hz。带宽不是“完全跟不上”的边界，而是“开始明显跟不上”的标志。',
        read: [ro('带宽', KATT, 0, 'rad/s', 'b', 'K ='), ro('换成 Hz', WBW, 2, 'Hz', 'b', '8 ÷ 6.28 ='), ro('这时跟上', 100 * AB.A, 0, '%', 'acc'), ro('落后', 45, 0, '°', 'ink', `约 ${Math.round(lagMs(KATT, WBW))} ms =`)],
        st: { cam: 'side', aA: 1, amp: 10, fz: WBW, spin: 1 }, v2: 'side',
        link: s => ATT.link(s),
        beats: [attReset(), { at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.8, show: '.r2' }, { at: 2.4, show: '.r3' }],
        more: [{ t: 'rad/s 和 Hz；带宽为什么用 71%', html: `<p>来回摆可以想成一个点在圆上转：转一圈是一个来回，一圈 = 2π 弧度（rad）≈ 6.28 rad。所以 1 Hz（每秒一个来回）= 6.28 rad/s。控制课本里习惯用 rad/s，记作 ω（读“欧米伽”）。</p>
<p>一阶回路 θ' = K(θ<sub>d</sub> − θ) 跟随频率 ω 的正弦目标，稳定后幅度是目标的 1/√(1 + (ω/K)²)，落后 arctan(ω/K)。ω = K 时幅度是 1/√2 ≈ 71%（功率减半，工程上叫 −3 dB），落后 45°。这个频率就定义为带宽。</p>` }] },
      { id: 'bwdemo', kick: '动手', type: 'demo', say: '拖动目标频率，看飞机跟上多少。', toc: '动手：能跟多快',
        task: '<ol><li>把频率拖到 0.1 Hz：几乎完全跟上。</li><li>拖到 1.27 Hz：跟上 71%，落后 45°。</li><li>拖到 5 Hz：只跟上约 25%，落后约 76°；但飞机仍然稳稳地摆，没有失控。</li><li>换成“位置环 K = 1.2”：带宽只有 0.19 Hz，0.5 Hz 就只跟上 36%。</li></ol>',
        st: { cam: 'side', aA: 1, spin: 1 }, v2: 'side', mount: bwDemo },
      { id: 'rw0', kick: '一个常见的误会', rw: { from: '跟不上 → 就是不稳定了？', to: '跟不上只是摆得小、落后多；推一下照样回来，仍然稳定。' }, toc: '跟不上 ≠ 不稳定',
        sub: '“跟不上”说的是快不快（带宽），“稳不稳”说的是推一下回不回来（碗底还是山顶），这是两件事。画面：目标每秒来回 5 次，飞机只摆 ±2.5°，但一直稳稳地摆。',
        st: { cam: 'side', aA: 1, amp: 10, fz: 5, spin: 1 }, v2: 'side',
        link: s => ATT.link(s),
        beats: [attReset(), { at: 1.4, strike: 1 }, { at: 2.1, type: 1 }] },

      /* ---------- 阻尼 ---------- */
      { sec: '阻尼：冲过头多少', id: 'zeta', type: 'formula', kick: '阻尼', say: '刹车相对弹簧越强，冲过头越少。', toc: '式子：阻尼比 ζ',
        tex: TX_Z,
        sym: [['\\zeta', '阻尼比（读“泽塔”）：刹车相对弹簧有多强'], ['K_p', '第 7 章的 P：像弹簧（这里取 6）'], ['K_d', '第 7 章的 D：像刹车'], ['√', '开方：√6 ≈ 2.45']],
        sub: '回到第 7 章的高度 P + D：P 像弹簧，D 像刹车。<b>过冲</b>：冲过目标的部分占这一步的百分比。ζ = 0 没有刹车，一直晃；ζ = 1 刚好不冲过头；再大就慢吞吞。很多控制器把 ζ 取在 0.7–1 之间。',
        fig: figZeta, figCap: '横线是 ζ 的刻度，上面写着对应的过冲；蓝三角 = 第 7 章的 K<sub>d</sub> 0、2、4、8 落在哪。绿色底 = 常用的 0.7–1。',
        beats: [{ at: 0.8, on: ['.z-0'], focus: { t: '.z-0', label: '一直晃' } }, { at: 2.0, on: ['.z-2'], focus: { t: '.z-2', label: '冲 25%' } }, { at: 3.2, on: ['.z-4', '.z-sp'], focus: { t: '.z-4', label: '几乎不冲' } }, { at: 4.4, on: ['.z-8'], focus: { t: '.z-8', label: '慢吞吞' } }, { at: 5.6, on: null, focus: null }],
        more: [{ t: '过冲公式', html: `<p>没有电机延迟时，第 7 章的高度回路是 z'' = K<sub>p</sub>(z<sub>d</sub> − z) − K<sub>d</sub> z'（弹簧 + 刹车），这叫<b>二阶</b>回路。它的“固有频率”ω<sub>n</sub> = √K<sub>p</sub> = 2.45 rad/s，阻尼比 ζ = K<sub>d</sub> / (2√K<sub>p</sub>)。阶跃的过冲只由 ζ 决定：过冲 = e<sup>−πζ/√(1−ζ²)</sup>（ζ &lt; 1 时）。ζ = 0.2 / 0.4 / 0.5 / 0.7 / 0.9 / 1 对应约 ${[0.2, 0.4, 0.5, 0.7, 0.9].map(z => overshoot(z).toFixed(overshoot(z) < 1 ? 2 : overshoot(z) < 10 ? 1 : 0)).join(' / ')} / 0%。</p>
<p>K<sub>d</sub> = 2 时有电机延迟的过冲 27%，比公式的 24.5% 多一点；K<sub>d</sub> = 4（ζ = 0.82）时约 1%。ζ 大于 1 不冲过头，但走得慢（K<sub>d</sub> = 8 时约 4 s 才稳）。</p>` }] },
      { id: 'dampdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖动 Kd（刹车），看过冲怎么变。', toc: '动手：阻尼',
        task: '<ol><li>K<sub>d</sub> = 2：ζ = 0.41，冲过头约 27%（有电机延迟时）。</li><li>K<sub>d</sub> = 4：ζ = 0.82，几乎不冲过头（约 1%）。</li><li>K<sub>d</sub> = 0：先选“没有（理想）”，一直在 1.0–2.0 m 之间晃（临界稳定，像无摩擦的碗）；再选“有”，越晃越大（不稳定，像山顶）。</li></ol>',
        st: { cam: 'hero' }, mount: dampDemo,
        more: [{ t: '为什么 Kd = 0 时，有没有电机延迟差这么多', html: '<p>K<sub>d</sub> = 0 时 ζ = 0：没有延迟时它在 1.0 和 2.0 m 之间一直晃（临界稳定，无摩擦的碗）；加上 30 ms 的电机延迟，推力总是晚到一点，摆动越来越大（不稳定，山顶）。下一节专门讲延迟。</p>' }] },

      /* ---------- 延迟 ---------- */
      { sec: '延迟：洗澡水忽冷忽热', id: 'shower', kick: '延迟', say: '拧了阀门，热水要 2 秒后才到。', toc: '洗澡水的 2 秒延迟',
        fig: figShower, figCap: '左：阀门 → 水管（水要走 2 秒）→ 人。右：人感觉到的水温（横轴秒，纵轴 °C），橙色虚线 = 想要的 40 °C。红 = 性急（拧得猛），青 = 耐心（拧得慢）。',
        cap: '性急的人就会忽冷忽热。<b>点一下</b>，一步一步看。右图横轴是秒，纵轴是水温 °C。', glow: 1,
        beats: [
          { click: true, on: ['.sh-valve', '.sh-head'], focus: { t: '.sh-valve', label: '阀门' }, cap: '<b>太冷</b>（20 °C），往热的方向拧。' },
          { click: true, on: ['.sh-pipe'], focus: { t: '.sh-pipe', label: '2 秒' }, cap: '<b>热水还在管子里</b>：2 秒后才到。还是冷，于是再拧一大把。' },
          { click: true, on: ['.sh-head', '.sh-bad'], focus: { t: '.sh-head', label: '太烫' }, cap: '<b>热水到了</b>：一下子太烫，赶紧往冷拧；冷水又要 2 秒才到。' },
          { click: true, on: ['.sh-bad'], focus: { t: '.sh-bad', label: '性急' }, cap: '<b>性急</b>（红）：越拧越猛，在 10 °C 和 60 °C 之间来回撞。修正总是晚到半拍。' },
          { click: true, on: ['.sh-ok'], focus: { t: '.sh-ok', label: '耐心' }, cap: '<b>办法</b>：拧慢一点（青，约 10 秒稳在 40 °C），或者把水管缩短（减小延迟）。' }],
        more: [{ t: '延迟为什么会让回路晃：用“相位”说', html: `<p>一个回路里，修正动作总是在“反着误差推”。如果误差在来回摆，而修正晚到了半个来回（落后 180°），它就正好跟误差同方向推，帮了倒忙。延迟 D 在频率 f 上造成的滞后是 360° × f × D：同样 2 秒的延迟，对慢的摆动没什么影响，对快的摆动就是一大截。</p>
<p>这个洗澡模型里，人每秒按“差几度 × k”拧阀门，水管延迟 2 s。可以算出：k 小于 π/(2 × 2 s) ≈ 0.785 /s 才稳定。性急 k = 0.9 超过了，于是在阀门的两头（10 °C 和 60 °C）之间来回撞；耐心 k = 0.3 最高到 42.4 °C，约 10 秒后稳在 40 ± 1 °C。临界时的摆动周期约是延迟的 4 倍（这里约 8 秒）。</p>` }] },
      { id: 'delayplane', kick: '飞机上也一样', say: '修正晚到太多，就会帮倒忙。', toc: '飞机上的延迟',
        sub: '电机要约 30 ms 才出力（第 4 章），传感器读数、滤波和计算也要时间。误差已经反向了，修正还在往原方向推，于是越晃越大。办法和洗澡一样：减小增益（拧慢点），或者减小延迟（缩短水管）。',
        st: { cam: 'hero', spin: 1 },
        beats: [{ at: 0.2, set: { caz: PI + 1.2 }, dur: 8, e: 'io', amb: 1 }] },
      { id: 'delayq', kick: '停一下，想一想', type: 'pause', say: '第 7 章调好的 P + D，高度读数晚到 0.3 秒，会怎样？', small: 1,
        sub: '第 7 章的 P + D（K<sub>p</sub> 6、K<sub>d</sub> 4）本来几乎不冲过头。四个选项：A 一样稳，只是晚 0.3 秒到；B 多冲一点，然后稳住；C 上下晃，越晃越大；D 停在半路。提示：想想洗澡水。',
        think: { a: 'C：上下晃，越晃越大。', why: `0.3 s 超过了它能忍的约 ${DM0} ms（下一节细讲），最高冲到约 2.3 m。画面里的飞机正从 1.0 m 飞向 1.5 m（橙色虚线），读数晚到 0.3 s。` },
        read: [ro('高度', 1.0, 2, 'm', 'ink', '', s => s.h + 1.5)],
        st: { cam: 'sideW', zA: 1, dly: 300, spin: 1 }, v2: 'side',
        link: s => ALT.link(s),
        beats: [altReset(1.0), { at: 0.3, show: '.r0' }, { click: true, reveal: 1, set: { run: 1 }, dur: 0.05, fn: () => ALT.reset(1.0) }] },

      /* ---------- 稳定裕度 ---------- */
      { sec: '稳定裕度：离晃还有多远', id: 'margin0', type: 'count', kick: '稳定裕度', say: '“现在稳定”还不够：离晃起来还有多远？', small: 1, toc: '增益裕度、延迟裕度',
        sub: '问两个问题。① <b>增益裕度</b>：增益再放大几倍会开始晃？② <b>延迟裕度</b>：还能再多忍多少毫秒延迟？课本里还有<b>相位裕度</b>：同一件事用角度说，离“落后半个来回（180°），正好推反”还差几度，换成时间就是延迟裕度。第 7 章的 P + D 不加延迟时，增益放大多少倍都不晃，但延迟只能再忍约 262 ms。',
        read: [ro('不加延迟：还能再忍', DM0, 0, 'ms', 'acc'), ro('加 0.3 s 后', Math.round(M300.dm * 1000), 0, 'ms', 'bad', `${DM0} − 300 =`)],
        st: { cam: 'hero', spin: 1 },
        beats: [{ at: 0.6, show: '.r0' }, { at: 1.6, show: '.r1' }] },
      { id: 'delaydemo', kick: '动手', type: 'demo', place: 'plate', say: '给第 7 章的高度回路加延迟。', toc: '动手：加延迟',
        task: '<ol><li>点“加 0.2 s”：还稳，但冲过头更多。</li><li>点“加 0.3 s”：越晃越大，读数“还能再忍的延迟”变成负数。</li><li>点“增益 ×2 + 0.15 s”：一直上下晃；再把增益拖回 × 1.0、点“重来”：同样 0.15 s，还能再忍 112 ms，稳住了。</li></ol>',
        st: { cam: 'hero' }, mount: delayDemo },
      { id: 'margindemo', kick: '动手', type: 'demo', place: 'plate', say: '每多一点延迟，余量就少一点。', toc: '动手：裕度随延迟',
        task: '<ol><li>依次点 0、50、100、200 ms：橙点往右下走，增益还能放大的倍数从无穷降到 5.6、2.9、1.4。</li><li>同时看下面的说明：还能再忍 262 → 212 → 162 → 62 ms，每多 50 ms 延迟，就少 50 ms 余量。</li><li>红色区域（低于 1 倍）= 已经在晃。</li></ol>',
        st: { cam: 'hero' }, mount: marginDemo },
      { id: 'rwgain', kick: '第二个直觉', rw: { from: '增益越大，修得越快越好？', to: '增益越大，能忍的延迟越少：延迟一来，就晃起来。' }, toc: '增益越大越好？',
        sub: '画面：第 7 章的高度回路，读数晚到 150 ms，从 1.0 m 飞向 1.5 m（橙色虚线）。增益 × 1 时冲一下就稳住；两个增益一起 × 2，就一直上下晃。',
        read: [ro('高度', 1.0, 2, 'm', 'ink', '', s => s.h + 1.5)],
        st: { cam: 'sideW', zA: 1, dly: 150, kg: 1, run: 1, spin: 1 }, v2: 'side',
        link: s => ALT.link(s),
        beats: [altReset(1.0), { at: 0.3, show: '.r0' }, { at: 2.6, strike: 1 }, { at: 2.8, set: { kg: 2 }, dur: 0.05, fn: () => ALT.reset(1.0) }, { at: 3.4, type: 1 }] },
      { id: 'gainfig', kick: '为什么', say: `增益翻倍，能忍的延迟从 ${DM0} ms 降到 ${DMX2} ms。`, small: 1, toc: '增益翻倍，能忍的延迟约减半',
        fig: figDM, figCap: '横轴：K<sub>p</sub>、K<sub>d</sub> 一起乘的倍数（1 = 第 7 章）；纵轴：还能再忍的延迟（ms）。',
        sub: '图：横轴是两个增益一起乘的倍数，纵轴是还能再忍的延迟。增益越大，回路要对付的摆动越快；同样的延迟，落后的角度就越多。所以增益不能无限加：延迟越大，能用的增益越小。',
        beats: [{ at: 0.6, on: ['.g-1'], focus: { t: '.g-1', label: '第 7 章' } }, { at: 2.0, on: ['.g-2'], focus: { t: '.g-2', label: '增益 ×2' } }, { at: 3.4, on: ['.g-h'], focus: { t: '.g-h', label: '增益 ×0.5' } }, { at: 4.8, on: null, focus: null }],
        more: [{ t: '伯德图（Bode 图）：裕度在图上长什么样', html: `<p>伯德图把“信号绕回路一圈后，放大了几倍、落后了几度”画成随频率变化的两条曲线。上图放大倍数用分贝（dB）：dB = 20 × log<sub>10</sub>(倍数)，0 dB 就是 1 倍。下图是相位。读法：在上图曲线穿过 0 dB 的频率，看下图离 −180° 还差多少，就是相位裕度；在下图曲线穿过 −180° 的频率，看上图离 0 dB 还差多少，就是增益裕度。</p>
${K.fig(figBode, `第 7 章的 PD（K<sub>p</sub> 6、K<sub>d</sub> 4，电机 30 ms）再加 100 ms 测量延迟：相位裕度 ${MSEL[100].pm.toFixed(0)}°（在 ${f2(MSEL[100].wc)} rad/s），增益裕度 × ${f1(MSEL[100].gm)}（在 ${f2(MSEL[100].w180)} rad/s）。`)}
<p>经验值（Åström &amp; Murray 等教材）：增益裕度 2–5 倍（6–14 dB），相位裕度 30°–60°。这些数是经验，不是定理。这一节的数字都由同一个模型算出：回路传递函数（描述“信号绕回路一圈怎么变”的式子，s 表示变化的快慢）L(s) = (K<sub>d</sub>s + K<sub>p</sub>)e<sup>−sD</sup> / (s²(0.03s + 1))。</p>` }] },

      /* ---------- 内环要快几倍 ---------- */
      { sec: '内环要快几倍', id: 'inner', kick: '内环要快几倍', say: '外环眼里，内环就是一段延迟。', toc: '外环眼里，内环是延迟',
        sub: '第 8 章讲过：<b>级联</b>是一环套一环：外环（姿态环）算出“想要的角速度”，交给内环（角速度环）去实现，经验是内环要快 3–10 倍。内环要花时间才跟上，在外环看来，就像修正晚到了一点。现在能算出为什么要快这么多。',
        st: { cam: 'hero', spin: 1 },
        beats: [{ at: 0.2, set: { caz: PI + 1.2 }, dur: 8, e: 'io', amb: 1 }] },
      { id: 'sepq', kick: '停一下，想一想', type: 'pause', say: '角速度环和姿态环一样快（r = 1），倾角目标跳 10°，会怎样？', small: 1,
        sub: '姿态环增益 8；<b>r</b> = 内环比外环快几倍，这里 r = 1：带宽都是 8 rad/s。四个选项：A 和内环无限快一样，不冲过头；B 能稳住，但冲过头约 16%；C 一定越晃越大；D 一动不动。提示：内环慢，相当于给外环加了一段延迟，但这个模型里只有一段一阶的慢环节。',
        think: { a: 'B：能稳住，但冲过头约 16%。', why: 'ζ = √1 ÷ 2 = 0.5，过冲约 16%（阻尼那一节的刻度）。r = 3.1（本课模型）时只冲 0.3%。画面慢放 4 倍。' },
        st: { cam: 'side', aA: 1, spin: 1 }, v2: 'side',
        link: s => ATT.link(s),
        beats: [attReset({ r: 1, slow: 0.25 }), { click: true, reveal: 1, set: { tgt: 10 }, dur: 0.05, fn: () => ATT.reset({ r: 1, slow: 0.25 }) }] },
      { id: 'sepf', type: 'formula', kick: '内环快几倍', say: '内环快的倍数 r 越大，ζ 越大，冲得越少。', toc: '式子：ζ = √r ÷ 2',
        tex: TX_R,
        sym: [['r', '内环比外环快几倍（带宽之比）'], ['\\tau_i', '内环当成一阶回路时的时间常数，它的带宽是 1/τ_i'], ['K', '外环的增益（这里是姿态环的 8）'], ['\\zeta', '阻尼比，和阻尼那一节同一个意思']],
        sub: '用话说：r = 1 时 ζ = 0.5，过冲 16%；r = 2 时 ζ = 0.71，过冲 4.3%；r = 4 时 ζ = 1，正好不冲。这就是“内环快 3–4 倍以上”的一个来源；第 8 章说 3–10 倍，多出来的是给电机延迟、滤波、限幅这些没算进来的东西留余量。',
        st: { cam: 'hero', spin: 1 },
        more: [{ t: '这个公式怎么来；和第 8 章演示的关系', html: `<p>外环说“想要的角速度 = K × 角度误差”，内环用时间常数 τ<sub>i</sub> 慢慢跟上。合起来是 τ<sub>i</sub>θ'' + θ' + Kθ = Kθ<sub>d</sub>，正好是阻尼那一节的“弹簧 + 刹车”，阻尼比 ζ = 1/(2√(Kτ<sub>i</sub>)) = √r / 2。所以 r = 1 时 ζ = 0.5，过冲 16%；r = 2 时 ζ = 0.71，4.3%；r = 4 时 ζ = 1，正好不冲。</p>
<p>这个理想模型里，r 再小也只是越来越晃，不会发散。第 8 章的演示里内环 × 0.2 时越摆越大，是因为那里还有电机延迟和限幅，相当于又多了一段延迟。</p>` }] },
      { id: 'sepdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖动 r，看内环慢了会怎样。', toc: '动手：内环快几倍',
        task: '<ol><li>r = 1：过冲约 16%。</li><li>r = 3.1（本课模型：角速度环 25 ÷ 姿态环 8）：只冲 0.3%。</li><li>r = 0.5：冲过头约 30%，晃好几下。r = 10：和内环无限快（灰色虚线）几乎重合。</li></ol>',
        st: { cam: 'hero' }, mount: sepDemo },

      /* ---------- 用数字走一遍 ---------- */
      { sec: '用数字走一遍', id: 'w1', kick: '体检 ① 时间常数', say: '姿态环 K = 8：τ = 0.125 s，0.375 s 走完 95%。', small: 1, toc: '体检：时间常数',
        fig: figWalk, figCap: '横轴：时间（s）；纵轴：倾角（°）。橙点 = 1 个 τ，青点 = 3 个 τ。',
        sub: '把第 8 章的姿态环（增益 8，角速度环 25）体检一遍。τ = 1 ÷ 8 = 0.125 s：过了 τ，走完差距的 63%，到 6.3°；3τ = 0.375 s 时走完 95%，到 9.5°，差不多就算到了。',
        beats: [{ at: 0.6, on: ['.w-tau'], focus: { t: '.w-tau', label: '1 个 τ' } }, { at: 2.2, on: ['.w-3tau'], focus: { t: '.w-3tau', label: '3 个 τ' } }, { at: 3.8, on: null, focus: null }] },
      { id: 'w2', type: 'count', kick: '体检 ② 带宽', say: '带宽 8 rad/s = 1.27 Hz：这时只摆 ±7.1°。', small: 1, toc: '体检：带宽',
        sub: '一阶回路的带宽就是 K = 8 rad/s，÷ 6.28 = 1.27 Hz，每秒来回约 1.27 次。目标就按 1.27 Hz 摆 ±10°（画面）：只摆到 71%，落后 45°。',
        read: [ro('带宽', WBW, 2, 'Hz', 'b', '8 ÷ 6.28 ='), ro('摆幅 ±', 10 * AB.A, 1, '°', 'acc', '10 × 71% ='), ro('落后', Math.round(lagMs(KATT, WBW)), 0, 'ms', 'ink', '45° 换成时间：')],
        st: { cam: 'side', aA: 1, amp: 10, fz: WBW, spin: 1 }, v2: 'side',
        link: s => ATT.link(s),
        beats: [attReset(), { at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }] },
      { id: 'w3', type: 'count', kick: '体检 ③ 内环够快吗', say: '角速度环 25 /s，是姿态环的 3.1 倍：过冲只有约 0.3%。', small: 1, toc: '体检：内环快几倍',
        sub: '用 ζ = √r ÷ 2：r = 25 ÷ 8 ≈ 3.1，ζ ≈ 0.88，过冲约 0.3%。第 8 章的经验“快 3–10 倍”，这里正好在下限附近。',
        read: [ro('r', WR, 1, '倍', 'ink', '25 ÷ 8 ='), ro('ζ', WZ, 2, '', 'b', '√3.1 ÷ 2 ='), ro('过冲', overshoot(WZ), 1, '%', 'acc')],
        st: { cam: 'hero', spin: 1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }] },
      { id: 'w4', type: 'count', kick: '体检 ④ 离晃起来多远', say: `相位裕度 ${Math.round(WPM)}°：再多约 ${Math.round(WDM * 1000)} ms 延迟才会开始晃。`, small: 1, toc: '体检：延迟裕度',
        sub: `四步：① 找出信号绕回路一圈“不放大也不缩小”的频率：${f2(WWC)} rad/s。② 在这个频率上，回路一共落后 90° + ${f1(WLAG)}° = ${f1(180 - WPM)}°（90° 来自角速度积累成角度，${f1(WLAG)}° 来自内环）。③ 离推反（180°）还差 ${f1(WPM)}°：这就是相位裕度。④ 换成时间：${f1(WPM)}° 换成弧度 ÷ ${f2(WWC)} rad/s ≈ ${Math.round(WDM * 1000)} ms。`,
        read: [ro('频率', WWC, 2, 'rad/s', 'ink', '①'), ro('一共落后', 180 - WPM, 1, '°', 'ink', `② 90° + ${f1(WLAG)}° =`), ro('相位裕度', WPM, 1, '°', 'warn', `③ 180° − ${f1(180 - WPM)}° =`), ro('延迟裕度', Math.round(WDM * 1000), 0, 'ms', 'acc', '④')],
        st: { cam: 'hero', spin: 1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }, { at: 2.8, show: '.r3' }] },
      { id: 'w5', type: 'count', kick: '体检 ⑤ 算得够勤吗', say: 'PX4 姿态环每秒算 200 次：只多等 2.5 ms。', small: 1, toc: '体检：计算频率',
        sub: `PX4 的姿态环每秒算 200 次（第 6 章），每 5 ms 一次。每次算完要等到下一次才更新，平均多等半拍 2.5 ms，远小于能忍的 ${Math.round(WDM * 1000)} ms。1.27 Hz 的回路，每个来回能算约 ${Math.round(200 / WBW)} 次。`,
        read: [ro('间隔', 5, 0, 'ms', 'ink', '1 ÷ 200 ='), ro('平均多等', 2.5, 1, 'ms', 'bad', '半拍 ='), ro('还能忍', Math.round(WDM * 1000), 0, 'ms', 'acc')],
        st: { cam: 'hero', spin: 1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }] },

      /* ---------- 真实系统 ---------- */
      { sec: '真实飞控', id: 'rates', kick: '真实飞控', say: '越往里的环越快；每个环都比自己的带宽算得勤得多。', small: 1, toc: '计算频率和带宽',
        fig: figRates, figCap: '横轴：频率（Hz，对数刻度，每格 10 倍）。青点：本课模型各环的带宽（增益 ÷ 6.28）；橙点：PX4 在 Pixhawk 上的计算频率（第 6 章）；中间的数 = 两者之比。',
        sub: '青点 = 每个环的带宽，橙点 = PX4 每秒算几次（对数刻度，每格 10 倍）。每个环都比自己的带宽算得勤一两百倍以上。延迟主要来自电机和传感器滤波（去噪声的处理）。',
        beats: [{ at: 0.6, on: ['.r-rate'], focus: { t: '.r-rate', label: '× 201' } }, { at: 1.8, on: ['.r-att'], focus: { t: '.r-att', label: '× 157' } }, { at: 3.0, on: ['.r-pos'], focus: { t: '.r-pos', label: '× 524' } }, { at: 4.2, on: null, focus: null }],
        more: [{ t: '飞机上的延迟从哪来；PX4 里的相关参数', html: `<ul>
<li><b>电机</b>：从指令到推力约几十毫秒（第 4 章用 30 ms 的一阶延迟）。这是角速度环里最大的一段。</li>
<li><b>陀螺仪滤波</b>：PX4 先用低通滤波去掉振动噪声，再交给角速度环。<span class="mono">IMU_GYRO_CUTOFF</span> 出厂 40 Hz（二阶滤波，低频时相当于约 5.6 ms 延迟）；D 项用的角加速度另有 <span class="mono">IMU_DGYRO_CUTOFF</span> 20 Hz（约 11 ms）。截止频率调低，噪声小了，延迟却大了，能用的增益也就小了。</li>
<li><b>计算</b>：每次算完要等到下一次才更新，平均多等半拍：800 Hz 约 0.6 ms，200 Hz 约 2.5 ms，100 Hz 约 5 ms。</li>
<li><b>估计和通信</b>：位置来自 EKF2（PX4 的状态估计模块，第 5 章），offboard 指令经过 MAVLink 或 uXRCE-DDS（第 6 章），都会再加几到几十毫秒。外环带宽低，所以影响小。</li>
<li>PX4 调参指南建议从里往外调：先角速度环，再姿态环，最后位置环（第 8 章）。</li>
</ul><p>参数出厂值核对自 PX4 v1.18（记录在项目仿真的 PX4 参数表中；本地 PX4 源码节选不含传感器模块，滤波器的等效延迟是按二阶巴特沃斯滤波算的）。</p>` }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '说一个控制回路“稳定”，意思是？',
        o: ['它永远不动', '被推一下以后，偏差会越来越小，回到原处', '它一点都不会冲过头', '它反应很快'], a: 1,
        e: '稳定看的是“推一下会不会回来”。会冲过头也可以是稳定的：第 7 章 K<sub>d</sub> = 2 时冲过头 27%，最后还是回到 1.5 m。容易选的“一点都不会冲过头”把“稳定”和“不晃”弄混了；反应快不快是另一回事（时间常数、带宽）。',
        w: { 0: '稳定说的是被推开以后会不会回来，不是不动：目标变了，回路照样要动。', 2: '会冲过头也可以稳定：第 7 章 K<sub>d</sub> = 2 时冲过头 27%，最后还是回到 1.5 m（@{osok}）。', 3: '反应快不快是另一回事，用时间常数和带宽来量。' },
        h: '想想碗底的球：它会晃几下，但最后回来（@{bowl}）。', st: { cam: 'hero', spin: 1 } },
      { type: 'quiz', q: '一阶回路（θ 每秒变化 = K × (θ<sub>d</sub> − θ)），K = 4 /s。时间常数 τ 是多少？',
        o: ['4 s', '0.25 s', '0.63 s', '2.5 s'], a: 1,
        e: 'τ = 1/K = 0.25 s：过了 0.25 s 走完 63%，0.75 s 走完 95%。容易选的 0.63 是“63%”这个比例，不是时间；4 是增益本身。',
        w: { 0: '4 是增益本身（单位 1/s），不是时间。', 2: '0.63 是“走完 63%”这个比例，不是时间。', 3: '时间常数是 1 ÷ K = 1 ÷ 4，不是 10 ÷ 4。' },
        h: '时间常数是增益的倒数（@{tauf}）。', st: { cam: 'hero', spin: 1 } },
      { type: 'quiz', q: '姿态环带宽约 1.27 Hz。目标改成每秒来回 5 次（5 Hz），会怎样？',
        o: ['完全跟上', '只摆到约四分之一，而且落后很多', '摆得比目标还大', '马上变得不稳定'], a: 1,
        e: '5 Hz 远高于带宽：只跟上约 25%，落后约 76°。但它仍然是稳定的，只是“跟不上”。容易选的“马上变得不稳定”把跟不上和不稳定弄混了，这是两回事（@{rw0}）。',
        w: { 0: '5 Hz 远高于带宽 1.27 Hz：只跟上约 25%。', 2: '一阶回路跟来回摆的目标时，摆幅只会变小，不会比目标大。', 3: '跟不上不等于不稳定：它只是摆得小、落后多，仍然稳定（@{rw0}）。' },
        h: '看@{bwdemo}的小图：频率越高，跟上的幅度越小。', st: { cam: 'side', aA: 1, amp: 10, fz: 0 }, v2: 'side' },
      { type: 'quiz', q: '为什么延迟会让回路晃起来？',
        o: ['延迟让电机变弱', '修正到得太晚：等它起作用时误差可能已经反向，变成帮倒忙', '延迟让增益变小', '延迟只会让反应慢一点，永远不会晃'], a: 1,
        e: '就像洗澡水：热水 2 秒后才到，人已经又拧了一大把，于是太烫；反过来又太冷。修正落后半个来回（180°）时正好推反。第 7 章的 PD 加 0.3 s 延迟就越晃越大。容易选的“只会让反应慢一点”是常见的直觉，但修正一旦晚到半个来回，就从帮忙变成捣乱。',
        w: { 0: '延迟不改变电机的力气，只让修正晚到。', 2: '延迟不改变增益本身；它让同样的增益更容易晃。', 3: '这是常见的直觉。可修正一旦晚到半个来回，就从帮忙变成捣乱：第 7 章的 PD 加 0.3 s 就越晃越大（@{delayq}）。' },
        h: '回想洗澡水忽冷忽热的原因（@{shower}）。', st: { cam: 'hero', spin: 1 } },
      { type: 'quiz', q: `第 7 章的 PD（K<sub>p</sub> 6、K<sub>d</sub> 4）最多能忍约 ${DM0} ms 延迟。两个增益一起翻倍后，大约还能忍多少？`,
        o: ['约 520 ms', '约 260 ms，不变', `约 ${DMX2} ms`, '0 ms，一加延迟就晃'], a: 2,
        e: `增益越大，回路要对付的摆动越快，同样的延迟落后的角度就越多：×2 时只能忍约 ${DMX2} ms。容易选的“约 520 ms”方向反了：增益大不会让它更能忍。所以增益不能无限加，延迟越大，能用的增益越小。`,
        w: { 0: '方向反了：增益大不会让它更能忍延迟。', 1: '增益变大后，回路要对付的摆动更快，同样的延迟落后的角度更多，能忍的就变少。', 3: `翻倍后还能忍约 ${DMX2} ms，不是 0：不加延迟时它仍然稳定。` },
        h: '增益大了，回路对付的摆动更快还是更慢？看@{gainfig}。', st: { cam: 'hero', spin: 1 } },
      { type: 'quiz', q: '外环增益 K，内环当成时间常数 τ<sub>i</sub> 的一阶回路，r = 内环比外环快几倍。r = 1 时（在这个模型里）会怎样？',
        o: ['和内环无限快一样，不冲过头', '能稳住，但冲过头约 16%（ζ = 0.5）', '一定越晃越大', '一动不动'], a: 1,
        e: 'ζ = √r ÷ 2 = 0.5，过冲约 16%。这个理想模型里 r 再小也不会发散；真实飞机还有电机延迟和限幅，r 太小时就会发散（第 8 章的演示）。所以经验上要快 3 倍以上。容易选的“一定越晃越大”在这个只有一段一阶慢环节的模型里不会发生。',
        w: { 0: '内环有限快，相当于给外环加了一段延迟，会冲过头：ζ = 0.5。', 2: '这个理想模型里 r 再小也只是越来越晃，不会发散；真实飞机还有电机延迟和限幅，才会发散。', 3: '内环慢不等于不动：它照样会追，只是冲过头。' },
        h: '用 ζ = √r ÷ 2 算一算，再查@{zeta}的刻度。', st: { cam: 'hero', spin: 1 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 9 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>稳定 = 推一下会回来</b>：碗底稳定，山顶不稳定，一直晃是临界稳定；稳定也可以冲过头。', '<b>快不快</b>：时间常数 τ = 1/K，带宽 ≈ K rad/s；目标比带宽快，回路就摆得小、落后多，但不会因此不稳定。', `<b>延迟吃掉裕度</b>：增益翻倍，能忍的延迟约减半（${DM0} → ${DMX2} ms）；内环至少要快约 3 倍（ζ = √r ÷ 2）。`],
        sub: '下一章（第 10 章 · 状态反馈与 LQR）：不再一个环一个环地手调增益，而是一次算出所有状态的增益，还自带稳定裕度。',
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与模型来源', html: `<ul>
<li>K. J. Åström, R. M. Murray, 2008（第 2 版 2021）. <i>Feedback Systems: An Introduction for Scientists and Engineers</i>. Princeton University Press（作者主页免费下载）。稳定性、频率响应、增益裕度和相位裕度（Loop Analysis 一章）。</li>
<li>G. F. Franklin, J. D. Powell, A. Emami-Naeini, 2019. <i>Feedback Control of Dynamic Systems</i>, 8th ed. Pearson. 时间常数、阻尼比与过冲、伯德图。</li>
<li>S. Skogestad, I. Postlethwaite, 2005. <i>Multivariable Feedback Control: Analysis and Design</i>, 2nd ed. Wiley. 带宽的定义、延迟对可达带宽的限制。</li>
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3):20–32. 四旋翼的时间尺度分离。</li>
<li>PX4 User Guide: Multicopter PID Tuning Guide。<span class="mono">docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html</span>（真机上从里往外调）。</li></ul>
<p><b>模型来源：</b>X500 三维模型：PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause（桨缩放到 10 英寸）。${K.ours('', '')}本章的图都由本章代码按文中模型绘制。公式排版：KaTeX（MIT）。</p>` }] },
    ],
  });
})();

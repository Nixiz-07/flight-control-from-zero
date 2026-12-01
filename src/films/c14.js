/* 第 14 章 · 抗干扰：积分、扰动观测器、ESO/ADRC — film tour (engine: src/film.js; manual: FILM_GUIDE.md; storyboard: storyboards/c14film.md).
   Content source: src/c14.js (readability-reviewed, fact-checked text, numbers, demos, quiz, K.more), storyboards/c14.md,
   tests_basics/c14/numbers.js.  The wind-hover model K._c14 is copied VERBATIM from src/c14.js (that file is not built any more),
   so every number matches the reviewed chapter; chapter 15 can reuse K._c14 (modes 'indi' / 'l1' are kept).
   Every number on screen is recomputed in tests_visual/films/c14/numbers_c14.js, which evals the ENGINE block of THIS file.

   Numbers: wind 8 m/s -> 0.06 × 8² = 3.84 N = 14 % of 26.88 N; PD only (Kp 3) offset 3.84 / (2.74 × 3) = 46.7 cm; tilt into
   the wind arctan(3.84 / 26.88) = 8.1°; a = 1.40 m/s²; observer 4 Hz: 4.9 % per 2 ms step, 0.188 N after one step, 2.43 N
   (63 %) after 20 steps = 0.04 s; noise ±0.43 N (4 Hz) / ±1.18 N (30 Hz); integral 2.4 s to 63 %, peak 35 cm; ESO ω_o = 25.1 rad/s,
   β = 75.4 / 1895 / 15875; 20 ms: e 0.17 mm, 0.06 N; 80 ms: e 0.60 mm, 1.24 N (32 %); 0.13 s: e 0.45 mm, 2.43 N; ADRC ω_c 1.5 ->
   Kp 2.25, Kd 3; trade (30 s, seed 1): gust 4 Hz observer 2.60 cm / 146 °/s, 15 Hz 2.23 cm / 526 °/s; steady: integral 0.33 cm,
   observer 1.40 cm, ESO 0.82 cm. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro, up = K.film.up;

/*ENGINE*/
/* ---- the wind-hover model of src/c14.js, copied verbatim (K._c14) ---- */
(function () {
  /* the course demo aircraft (K.Quad: 2.74 kg, Tmax 1.95 x weight, motor lag 30 ms) + the l07 wind-hover model:
     position PD Kp = Kd = 3, integral Ki = 1.5 (clamp +-6 m s), wind force 0.06 v|v| N, accelerometer noise 1 m/s^2 per 2 ms sample */
  const M = 2.74, KP = 3, KD = 3, KI = 1.5, NOISE = 1.0, H = 0.002, CW = 0.06, TAUV = 1.0, AS = 10;
  function rng(seed) { let s = seed >>> 0; return () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ t >>> 15, t | 1); t ^= t + Math.imul(t ^ t >>> 7, t | 61); return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
  const gauss = R => () => { let u = 0, v = 0; while (!u) u = R(); while (!v) v = R(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };
  const lpa = (fc, h) => 1 - Math.exp(-2 * Math.PI * fc * h);          /* discrete first-order low-pass gain */
  const l1gain = h => { const e = Math.exp(-AS * h); return AS * e / (1 - e); };   /* (chapter 15) Phi^-1 e^{A_s Ts}, A_s = -a_s */
  /* linear ESO, bandwidth parameterisation (Gao 2003): all three observer poles at -wo -> beta = 3wo, 3wo^2, wo^3 */
  const esoGains = wo => [3 * wo, 3 * wo * wo, wo * wo * wo];
  /* step response of wo^3/(s+wo)^3 at x = wo t: the share of a constant disturbance the ESO has estimated */
  const esoStep = x => 1 - Math.exp(-x) * (1 + x + x * x / 2);
  class Agent {
    constructor(mode) { this.mode = mode; this.q = new K.Quad({ x: 0, z: 2 }); this.reset(); }
    reset() {
      this.q.reset(0, 2); this.Ix = this.Iz = 0; this.d = [0, 0]; this.Ff = [0, M * K.g]; this.af = [0, 0]; this.vh = [0, 0]; this.sl = [0, 0];
      this.z = [[0, 0, 0], [2, 0, 0]]; this.c3 = [[0, 0, 0], [0, 0, 0]];
      this.Tc = M * K.g; this.prev = 0; this.rate = 0; this.est = 0;
    }
    step(h, Fw, na, nv, fc, np) {
      const q = this.q, m = M, g = K.g, md = this.mode, al = lpa(fc, h);
      const ex = -q.x, ez = 2 - q.z, adx = KP * ex - KD * q.vx, adz = KP * ez - KD * q.vz;
      const axm = q.ax + na[0], azm = q.az + na[1];
      let Fx = m * adx, Fz = m * (g + adz);
      if (md === 'int') {
        this.Ix = K.clamp(this.Ix + ex * h, -6, 6); this.Iz = K.clamp(this.Iz + ez * h, -6, 6);
        Fx += m * KI * this.Ix; Fz += m * KI * this.Iz; this.est = -m * KI * this.Ix;
      } else if (md === 'dob' || md === 'dob3') {
        const r = [m * axm - this.Tc * Math.sin(q.th), m * (azm + g) - this.Tc * Math.cos(q.th)];
        for (let i = 0; i < 2; i++) {
          if (md === 'dob') this.d[i] += (r[i] - this.d[i]) * al;
          else { const c = this.c3[i]; c[0] += (r[i] - c[0]) * al; c[1] += (c[0] - c[1]) * al; c[2] += (c[1] - c[2]) * al; this.d[i] = c[2]; }
        }
        Fx -= this.d[0]; Fz -= this.d[1]; this.est = this.d[0];
      } else if (md === 'eso') {
        const wo = 2 * Math.PI * fc, [b1, b2, b3] = esoGains(wo), y = [q.x + np[0], q.z + np[1]];
        const u = [this.Tc * Math.sin(q.th) / m, this.Tc * Math.cos(q.th) / m - g];
        for (let i = 0; i < 2; i++) {
          const z = this.z[i], e = y[i] - z[0];
          z[0] += h * (z[1] + b1 * e); z[1] += h * (z[2] + u[i] + b2 * e); z[2] += h * (b3 * e);
        }
        Fx -= m * this.z[0][2]; Fz -= m * this.z[1][2]; this.est = m * this.z[0][2];
      } else if (md === 'indi') {
        const Tx = q.T * Math.sin(q.th), Tz = q.T * Math.cos(q.th);
        this.Ff[0] += (Tx - this.Ff[0]) * al; this.Ff[1] += (Tz - this.Ff[1]) * al;
        this.af[0] += (axm - this.af[0]) * al; this.af[1] += (azm - this.af[1]) * al;
        Fx = this.Ff[0] + m * (adx - this.af[0]); Fz = this.Ff[1] + m * (adz - this.af[1]);
        this.est = m * this.af[0] - this.Ff[0];
      } else if (md === 'l1') {
        const k = l1gain(h), vm = [q.vx + nv[0], q.vz + nv[1]];
        const ak = [q.T * Math.sin(q.th) / m, q.T * Math.cos(q.th) / m - g];
        for (let i = 0; i < 2; i++) {
          const er = this.vh[i] - vm[i], sg = -k * er;
          this.vh[i] += h * (ak[i] + sg - AS * er);
          this.sl[i] += (sg - this.sl[i]) * al;
        }
        Fx -= m * this.sl[0]; Fz -= m * this.sl[1]; this.est = m * this.sl[0];
      }
      const [T, thd] = K.geo(q, Fx, Fz, K.rad(50));
      this.rate = (thd - this.prev) / h; this.prev = thd; this.Tc = K.clamp(T, 0, q.Tmax);
      q.step(h, T, K.att(q, thd, 1.5), [Fw, 0]);
    }
  }
  class World {
    constructor(seed, live) { this.live = live; if (!live) { this.Rg = gauss(rng(seed)); this.Rn = gauss(rng(seed + 99)); } this.t = 0; this.ou = 0; this.nv = [0, 0]; this.np = [0, 0]; this.vw = 0; }
    reset() { this.t = 0; this.ou = 0; this.nv = [0, 0]; this.np = [0, 0]; }
    tick(h, o) {
      const rg = this.live ? K.randn : this.Rg, rn = this.live ? K.randn : this.Rn;
      this.t += h;
      this.ou += -this.ou * h / 1.5 + Math.sqrt(2 * h / 1.5) * rg();
      let vw = o.wind * (1 + (o.gust ? 0.3 * this.ou + 0.25 * Math.sin(2 * Math.PI * this.t / 3.7) : 0));
      if (o.stepAt != null && this.t < o.stepAt) vw = 0;
      if (o.extraAt != null && this.t >= o.extraAt && this.t < o.extraAt + o.extraDur) vw += o.extra;
      this.vw = vw;
      const s = o.noise === false ? 0 : NOISE, na = [s * rn(), s * rn()];
      for (let i = 0; i < 2; i++) { this.nv[i] += (na[i] - this.nv[i] / TAUV) * h; this.np[i] += (this.nv[i] - this.np[i] / TAUV) * h; }
      return { na, nv: this.nv.slice(), np: this.np.slice() };
    }
  }
  const windF = (vw, vx) => { const r = vw - vx; return CW * r * Math.abs(r); };
  function run(modes, o) {
    const W = new World(o.seed || 1), ag = modes.map(md => new Agent(md)), st = ag.map(() => ({ se: 0, sj: 0, n: 0, pk: 0, tr: [] }));
    const t0 = o.t0 == null ? 5 : o.t0, N = Math.round(o.T / H), every = o.every || 25;
    for (let k = 0; k < N; k++) {
      const s = W.tick(H, o);
      ag.forEach((a, i) => {
        const Fw = windF(W.vw, a.q.vx); a.step(H, Fw, s.na, s.nv, o.fc || 4, s.np);
        const r = st[i];
        if (W.t > t0) { r.se += Math.hypot(a.q.x, a.q.z - 2); r.sj += a.rate * a.rate; r.n++; }
        r.pk = Math.max(r.pk, a.q.x);
        if (k % every === 0) r.tr.push([W.t, a.q.x * 100, a.est, Fw]);
      });
    }
    return st.map(r => ({ err: r.se / r.n * 100, jit: K.deg(Math.sqrt(r.sj / r.n)), pk: r.pk * 100, tr: r.tr }));
  }
  const TRADE = {
    gust: { dob: [[0.5, 5.69, 22], [1, 4.12, 40], [2, 3.13, 75], [4, 2.60, 146], [8, 2.35, 287], [15, 2.23, 526], [30, 2.16, 1011]],
      eso: [[0.5, 10.18, 9], [1, 7.41, 11], [2, 4.82, 14], [4, 3.18, 20], [8, 2.30, 34], [15, 1.89, 75], [30, 1.66, 250]],
      pd: [43.61, 8], int: [11.25, 8], dob3: [4, 3.68, 20] },
    steady: { dob: [[0.5, 1.28, 18], [1, 1.36, 36], [2, 1.39, 73], [4, 1.40, 144], [8, 1.40, 286], [15, 1.41, 525], [30, 1.41, 1011]],
      eso: [[0.5, 0.53, 0], [1, 0.69, 1], [2, 0.78, 3], [4, 0.82, 9], [8, 0.83, 25], [15, 0.83, 69], [30, 0.84, 247]],
      pd: [46.71, 0], int: [0.33, 0], dob3: [4, 1.39, 9] },
  };
  K._c14 = { M, KP, KD, KI, NOISE, H, CW, TAUV, AS, rng, gauss, lpa, l1gain, esoGains, esoStep, Agent, World, windF, run, TRADE };
})();
/* ---- the chapter's numbers (all from K._c14, as in src/c14.js) ---- */
const Z = K._c14, M = Z.M, H = Z.H, G = K.g;
const W = M * G, FW = Z.CW * 8 * 8, AX = FW / M, A4 = Z.lpa(4, H), A30 = Z.lpa(30, H), D1 = A4 * FW, D20 = FW * (1 - Math.pow(1 - A4, 20));
const SD = f => M * Z.NOISE * Math.sqrt(Z.lpa(f, H) / (2 - Z.lpa(f, H)));
const TILT = K.deg(Math.atan2(FW, W)), OFF = FW / (M * Z.KP);
const WO = 2 * Math.PI * 4, [B1, B2, B3] = Z.esoGains(WO), TAU4 = 1 / WO;
const eT = t => AX * t * t * Math.exp(-WO * t) / 2, z3T = t => AX * Z.esoStep(WO * t);
const X63 = (() => { let a = 0, b = 10; for (let i = 0; i < 60; i++) { const c = (a + b) / 2; if (Z.esoStep(c) < 1 - Math.exp(-1)) a = c; else b = c; } return a; })();
const ESO63 = X63 / WO, TPK = 2 / WO;
const WC = 1.5, KPC = WC * WC, KDC = 2 * WC;
/* the wind step (8 m/s from t = 1 s, steady, NO noise): PD / integral / observer / ESO */
const STEP = Z.run(['pd', 'int', 'dob', 'eso'], { wind: 8, gust: false, noise: false, T: 10, fc: 4, stepAt: 1, t0: 0, every: 5 });
const t63 = r => { const p = r.tr.find(q => q[0] > 1 && q[2] >= 0.632 * FW); return p ? p[0] - 1 : NaN; };
const INT63 = t63(STEP[1]), DOB63 = t63(STEP[2]), ESO63S = t63(STEP[3]);
const TG = Z.TRADE.gust, TS = Z.TRADE.steady, J4 = TG.dob[3], J15 = TG.dob[5];
/*END ENGINE*/

  const f1 = v => (+v).toFixed(1), f2 = v => (+v).toFixed(2), f0 = v => (+v).toFixed(0);
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
  const img = (file, alt, credit, w) => `<figure class="svgfig narrow" style="margin:0"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto;background:#fff;border-radius:8px;padding:6px"><figcaption>${credit}</figcaption></figure>`;
  const ln = (x1, y1, x2, y2, c, o) => { o = o || {};
    return `<line x1="${(+x1).toFixed(1)}" y1="${(+y1).toFixed(1)}" x2="${(+x2).toFixed(1)}" y2="${(+y2).toFixed(1)}" class="sv-l-${c}"${o.dash ? ' stroke-dasharray="5 4"' : ''}${o.w ? ` style="stroke-width:${o.w}"` : ''} marker-end="url(#AH-${c})"/>`; };
  const pl = (pts, c, o) => { o = o || {};
    return `<polyline points="${pts.map(p => p.join(',')).join(' ')}" class="sv-l-${c}"${o.dash ? ' stroke-dasharray="5 4"' : ''} style="fill:none${o.w ? ';stroke-width:' + o.w : ''}" marker-end="url(#AH-${c})"/>`; };
  const range = (a, b, st) => { const r = []; for (let v = a; v <= b + 1e-9; v += st) r.push(v); return r; };
  const sb = (b, x) => `${b}<tspan dy="3" font-size="72%">${x}</tspan><tspan dy="-3">​</tspan>`;    /* SVG subscript */
  const WOs = sb('ω', 'o'), WCs = sb('ω', 'c');
  /* S.plot with its coordinate maps (same mapping as kit.js S.plot) */
  function plotXY(X0, Y0, Wd, Hh, o) {
    const l = X0 + 44, r = X0 + Wd - 8, t = Y0 + 26, b = Y0 + Hh - 26;
    return { b: S.plot(X0, Y0, Wd, Hh, o), X: v => l + (v - o.x[0]) / (o.x[1] - o.x[0]) * (r - l), Y: v => b - (K.clamp(v, o.y[0], o.y[1]) - o.y[0]) / (o.y[1] - o.y[0]) * (b - t), top: t, bot: b };
  }
  const dot = (x, y, c, r) => `<circle cx="${(+x).toFixed(1)}" cy="${(+y).toFixed(1)}" r="${r || 5}" class="sv-fill-${c}"/>`;
  const vdash = (x, y1, y2) => `<line x1="${(+x).toFixed(1)}" y1="${y1}" x2="${(+x).toFixed(1)}" y2="${y2}" class="sv-l-soft" stroke-dasharray="3 3"/>`;

  /* ---------------- figures (≤ 560 units wide) ---------------- */
  /* the forces the controller knows / does not know */
  const QX = 150, QY = 150;
  const figForces = S.svg(460, 300,
    S.quad(QX, QY, 0, 70, {}) +
    g('kT', ln(QX, QY - 14, QX, 46, 'acc', { w: 3.5 }) + S.text(QX + 10, 52, '推力 T（知道）', 'sv-s acc', 'start')) +
    g('kW', ln(QX, QY + 12, QX, 222, 'ink', { w: 3 }) + S.text(QX - 10, 216, '重力 mg（知道）', 'sv-s', 'end')) +
    g('uw', [118, 140, 162].map(y => ln(8, y, 58, y, 'bad', { w: 2.5 })).join('') + S.text(8, 108, '风', 'sv-nb', 'start')) +
    g('ua', `<polyline points="${QX + 6},${QY + 8} ${QX + 30},${QY + 48} ${QX + 64},${QY + 60}" class="sv-l-ink" style="fill:none;stroke-width:3"/><circle cx="${QX + 66}" cy="${QY + 60}" r="6" class="sv-fill-ink"/>` +
      `<path d="M${QX + 86} ${QY + 34} A34 34 0 0 1 ${QX + 80} ${QY + 78}" class="sv-l-bad" style="fill:none;stroke-width:2.5" marker-end="url(#AH-bad)"/>` + S.text(QX + 90, QY + 40, '机械臂甩', 'sv-s bad', 'start')) +
    g('ug', `<line x1="40" y1="282" x2="260" y2="282" class="sv-l-ink" style="stroke-width:3"/>` + [70, 110, 190, 230].map(x => ln(x, 276, x, 252, 'bad', { w: 2 })).join('') + S.text(150, 270, '贴地 / 贴顶的气流', 'sv-s bad')) +
    g('uv', `<rect x="300" y="200" width="40" height="22" rx="3" class="sv-box"/><rect x="304" y="204" width="12" height="14" class="sv-fill-bad"/><rect x="340" y="206" width="4" height="10" class="sv-fill-ink"/>` + S.text(350, 216, '电压下降', 'sv-s bad', 'start')) +
    g('ledger', `<rect x="290" y="20" width="164" height="150" rx="8" class="sv-box"/>` + S.text(372, 44, '控制器的账本', 'sv-t') +
      S.text(302, 74, '✓ 推力 T', 'sv-s acc', 'start') + S.text(302, 98, '✓ 重力 mg', 'sv-s', 'start') + S.text(302, 130, '✗ 其余所有力', 'sv-s bad', 'start') + S.text(302, 152, '合起来记作 d', 'sv-nb', 'start')),
    '控制器只知道推力和重力；风、机械臂、近地气流、电压下降都看不见');

  /* integral: estimate source = the position error */
  const figInt = S.svg(460, 250,
    g('nref', S.box(6, 30, 78, 46, '目标', '悬停点')) +
    `<circle cx="112" cy="53" r="13" class="sv-box"/>` + S.text(112, 58, '−', 'sv-t') + ln(84, 53, 97, 53, 'soft') +
    g('ae', ln(125, 53, 162, 53, 'acc') + S.text(142, 46, 'e', 'sv-nb')) +
    g('npd', S.box(164, 30, 86, 46, 'PD', '比例 + 微分')) +
    g('nint', S.box(164, 112, 86, 50, '∫ 积分', '累加 e', 'hl')) +
    g('aei', pl([[142, 53], [142, 137], [162, 137]], 'acc')) +
    `<circle cx="286" cy="53" r="13" class="sv-box"/>` + S.text(286, 58, '+', 'sv-t') + ln(250, 53, 271, 53, 'soft') +
    g('ai', pl([[250, 137], [286, 137], [286, 68]], 'b')) +
    ln(299, 53, 336, 53, 'soft') + S.text(318, 46, 'F', 'sv-s') +
    g('nplane', S.box(338, 30, 110, 46, '飞机', '加速度 → 位置')) +
    g('awind', ln(393, 2, 393, 28, 'bad', { w: 2.5 }) + S.text(400, 14, '风 d', 'sv-s bad', 'start')) +
    g('afb', pl([[448, 53], [456, 53], [456, 222], [112, 222], [112, 68]], 'soft', { dash: 1 }) + S.text(284, 240, '测到的位置', 'sv-s')) +
    S.text(207, 190, '估计来自：位置误差 e', 'sv-nb'),
    '积分：误差一直在，就一直加力');

  /* disturbance observer: estimate source = the accelerometer */
  const figDob = S.svg(460, 290,
    g('nimu', S.box(30, 20, 112, 50, '加速度计', '测到 a')) +
    g('nkn', S.box(30, 104, 112, 50, '已知的力', '推力 + 重力')) +
    g('ndiff', S.box(176, 60, 120, 54, 'm·a − 已知', '= 没解释掉的力', 'hl')) +
    g('nlpf', S.box(334, 60, 120, 54, '低通滤波', '截止频率 fc')) +
    g('nctl', S.box(334, 196, 120, 50, '控制器', 'F − d̂')) +
    g('nplane', S.box(176, 196, 120, 50, '飞机', '')) +
    g('aimu', ln(142, 45, 174, 76, 'acc') + ln(142, 129, 174, 100, 'soft')) +
    g('adf', ln(296, 87, 332, 87, 'acc')) +
    g('adh', ln(394, 114, 394, 194, 'acc') + S.text(402, 160, 'd̂', 'sv-nb', 'start') + ln(334, 221, 298, 221, 'soft')) +
    g('awind', ln(236, 288, 236, 248, 'bad', { w: 2.5 }) + S.text(244, 280, '风 d', 'sv-s bad', 'start')) +
    g('afb', pl([[176, 221], [14, 221], [14, 45], [28, 45]], 'soft', { dash: 1 }) + S.text(95, 240, '真实运动', 'sv-s')) +
    S.text(236, 172, '估计来自：加速度计', 'sv-nb'),
    '扰动观测器：测到的加速度 × 质量，减去已知的力，滤波后就是 d̂');

  /* ESO: model chain z1 <- z2 <- z3, corrected by e = y - z1 */
  const figEso = S.svg(460, 300,
    g('ncmd', S.box(6, 20, 124, 50, '指令加速度 u', '自己发的推力 ÷ m')) +
    g('nmeas', S.box(6, 214, 124, 50, '测到的位置 y', '来自状态估计')) +
    g('nz3', S.box(170, 20, 120, 50, '总扰动 ẑ₃', '新加的一栏', 'hl')) +
    g('nz2', S.box(170, 110, 120, 50, '速度 ẑ₂', '')) +
    g('nz1', S.box(170, 200, 120, 50, '位置 ẑ₁', '')) +
    g('nerr', S.box(336, 140, 118, 50, '对不上 e', 'e = y − ẑ₁')) +
    g('nctl', S.box(336, 20, 118, 50, '控制力', '减掉 m·ẑ₃')) +
    g('achain', ln(230, 70, 230, 108, 'soft') + ln(230, 160, 230, 198, 'soft') + pl([[68, 70], [68, 135], [168, 135]], 'soft') + S.text(76, 128, 'u', 'sv-nb', 'start')) +
    g('ay', ln(290, 238, 360, 192, 'soft') + pl([[130, 278], [420, 278], [420, 192]], 'acc')) +
    g('abeta', ln(336, 152, 292, 58, 'warn') + S.text(318, 96, 'β₃', 'sv-s warn', 'start') + ln(336, 165, 292, 135, 'warn') + S.text(312, 142, 'β₂', 'sv-s warn', 'start') +
      ln(336, 178, 292, 212, 'warn') + S.text(312, 214, 'β₁', 'sv-s warn', 'start')) +
    g('aout', ln(290, 32, 334, 32, 'acc')) +
    S.text(275, 296, '只用：位置测量 + 自己发的指令', 'sv-nb'),
    'ESO：按模型推算位置、速度和总扰动，用位置对不上的部分去修正这三栏');

  /* ADRC = ESO + PD, two bandwidth knobs */
  const figAdrc = S.svg(460, 250,
    g('nref', S.box(6, 30, 70, 46, '目标', '位置')) +
    `<circle cx="104" cy="53" r="13" class="sv-box"/>` + S.text(104, 58, '−', 'sv-t') + ln(76, 53, 89, 53, 'soft') +
    g('npd', S.box(130, 30, 96, 46, 'PD', '旋钮 ' + WCs, 'b')) + ln(117, 53, 128, 53, 'soft') +
    `<circle cx="254" cy="53" r="13" class="sv-box"/>` + S.text(254, 58, '−', 'sv-t') + ln(226, 53, 239, 53, 'soft') +
    g('nplane', S.box(290, 30, 90, 46, '飞机', '')) + ln(267, 53, 288, 53, 'soft') +
    g('awind', ln(335, 2, 335, 28, 'bad', { w: 2.5 }) + S.text(346, 16, '总扰动', 'sv-s bad', 'start')) +
    g('ay', pl([[380, 53], [440, 53], [440, 153], [402, 153]], 'acc') + S.text(446, 104, 'y', 'sv-nb', 'start')) +
    g('neso', S.box(250, 128, 150, 50, 'ESO', '旋钮 ' + WOs, 'hl')) +
    g('az3', ln(290, 128, 256, 69, 'warn') + S.text(282, 104, 'ẑ₃', 'sv-nb warn', 'start')) +
    g('az12', pl([[250, 153], [104, 153], [104, 68]], 'b', { dash: 1 }) + S.text(176, 146, 'ẑ₁、ẑ₂', 'sv-s b')) +
    S.text(230, 214, 'ADRC = ESO + PD', 'sv-nb') + S.text(230, 236, '两个旋钮：' + WCs + ' 管控制，' + WOs + ' 管估计', 'sv-s'),
    'ADRC：ESO 估出总扰动减掉，再用 PD 按估计的位置和速度去追目标');

  /* wind step: displacement (top) and the integral's estimate (bottom) */
  const figStepInt = (() => {
    const tr = i => STEP[i].tr;
    const P1 = plotXY(0, 0, 520, 210, { title: '被吹偏的距离（cm）', x: [0, 10], y: [-10, 55], xu: ' s', yt: [0, 20, 40], xt: [0, 2, 4, 6, 8, 10],
      series: [{ pts: tr(0).map(p => [p[0], p[1]]), c: 'soft', dash: 1, label: '只用 PD' }, { pts: tr(1).map(p => [p[0], p[1]]), c: 'b', label: 'PD + 积分' }] });
    const P2 = plotXY(0, 226, 520, 210, { title: '积分估出的风力（N）', x: [0, 10], y: [0, 4.5], xu: ' s', yt: [0, 2, +f2(FW)], xt: [0, 2, 4, 6, 8, 10],
      hl: [{ v: FW, c: 'bad', label: '真实风力 ' + f2(FW) + ' N' }], series: [{ pts: tr(1).map(p => [p[0], p[2]]), c: 'b', label: '积分的估计' }] });
    const pk = tr(1).reduce((a, p) => p[1] > a[1] ? p : a, [0, -1e9]);
    return S.svg(520, 460, g('sA', P1.b) + g('mpk', dot(P1.X(pk[0]), P1.Y(pk[1]), 'b') + S.text(P1.X(pk[0]) + 10, P1.Y(pk[1]) + 4, '最多偏 ' + f0(STEP[1].pk) + ' cm', 'sv-s b', 'start')) +
      g('mpd', S.text(P1.X(9.8), P1.Y(OFF * 100) - 8, '只用 PD：停在 ' + f0(OFF * 100) + ' cm', 'sv-s', 'end')) +
      g('sB', P2.b) + g('m63', vdash(P2.X(1 + INT63), P2.top, P2.bot) + dot(P2.X(1 + INT63), P2.Y(0.632 * FW), 'b') + S.text(P2.X(1 + INT63) + 10, P2.Y(0.632 * FW) + 18, '63%：风起后 ' + f1(INT63) + ' s', 'sv-s b', 'start')) +
      S.text(260, 456, '横轴：时间（s）。风在第 1 秒吹起（为看清楚，关掉了传感器噪声）', 'sv-s'),
      '风突然吹起时：被吹偏的距离和积分的估计');
  })();

  /* the same step: all three estimates (drawer of the pause scene) */
  const figStepAll = () => S.svg(520, 250, S.plot(0, 0, 520, 230, { title: '估出的风力（N）', x: [0, 5], y: [0, 4.5], xu: ' s', yt: [0, 2, +f2(FW)], xt: [0, 1, 2, 3, 4, 5],
    hl: [{ v: FW, c: 'bad', label: '真实 ' + f2(FW) + ' N' }],
    series: [{ pts: STEP[1].tr.filter(p => p[0] <= 5).map(p => [p[0], p[2]]), c: 'b', label: '积分' }, { pts: STEP[3].tr.filter(p => p[0] <= 5).map(p => [p[0], p[2]]), c: 'warn', label: 'ESO' },
      { pts: STEP[2].tr.filter(p => p[0] <= 5).map(p => [p[0], p[2]]), c: 'acc', label: '观测器' }] }) + S.text(260, 248, '横轴：时间（s），风在第 1 秒吹起，没有噪声', 'sv-s'), '三种估计追上风力的快慢');

  /* the observer's low-pass, 2 ms steps, with / without noise */
  function figFilt(noise) {
    const R = Z.gauss(Z.rng(7));
    const ser = [30, 4].map(f => { let d = 0; const p = [[0, 0]]; const a = Z.lpa(f, H); for (let k = 1; k <= 200; k++) { const r = FW + (noise ? M * Z.NOISE * R() : 0); d += (r - d) * a; p.push([k * H, d]); } return p; });
    return S.svg(520, 250, S.plot(0, 0, 520, 230, { title: noise ? '加上噪声以后的 d̂（N）' : '没有噪声时 d̂ 怎么长上去（N）', x: [0, 0.4], y: [0, noise ? 8 : 6], xu: ' s', yt: [0, +f2(FW), noise ? 8 : 6], xt: [0, 0.1, 0.2, 0.3, 0.4],
      hl: [{ v: FW, c: 'bad', label: noise ? '' : '真实 ' + f2(FW) + ' N' }],
      series: [{ pts: ser[0], c: 'b', label: '截止 30 Hz' }, { pts: ser[1], c: 'acc', label: '截止 4 Hz' }] }) +
      (noise ? '' : g('m20', dot(44 + 0.04 / 0.4 * 468, 204 - D20 / 6 * 178, 'acc') + S.text(44 + 0.04 / 0.4 * 468 + 10, 204 - D20 / 6 * 178 + 18, '20 步 = 0.04 s：' + f2(D20) + ' N', 'sv-s acc', 'start'))) +
      S.text(260, 248, '横轴：风吹来以后的时间（s），每 0.002 s 算一次', 'sv-s'), noise ? '噪声下的 d̂' : 'd̂ 的收敛');
  }

  /* ESO walkthrough: e(t) (top) and m·z3(t) (bottom), markers at 20 ms / 80 ms / 0.13 s */
  const figEsoWalk = (() => {
    const xs = range(0, 0.3, 0.003);
    const P1 = plotXY(0, 0, 520, 210, { title: '位置猜测差多少 e（mm）', x: [0, 0.3], y: [0, 0.8], xu: ' s', xt: [0, 0.1, 0.2, 0.3], yt: [0, 0.4, 0.8], series: [{ pts: xs.map(t => [t, eT(t) * 1000]), c: 'acc' }] });
    const P2 = plotXY(0, 226, 520, 210, { title: '估出的总扰动 m·ẑ₃（N）', x: [0, 0.3], y: [0, 4.5], xu: ' s', xt: [0, 0.1, 0.2, 0.3], yt: [0, 2, +f2(FW)],
      hl: [{ v: FW, c: 'bad', label: '真实 ' + f2(FW) + ' N' }], series: [{ pts: xs.map(t => [t, M * z3T(t)]), c: 'warn' }] });
    const mk = (cls, t, lab) => g(cls, vdash(P1.X(t), P1.top, P2.bot) + dot(P1.X(t), P1.Y(eT(t) * 1000), 'acc') + dot(P2.X(t), P2.Y(M * z3T(t)), 'warn') +
      S.text(P1.X(t) + 6, P1.top + 14, lab, 'sv-s', 'start'));
    return S.svg(520, 460, P1.b + P2.b + mk('k1', 0.02, '20 ms') + mk('k2', TPK, f0(TPK * 1000) + ' ms') + mk('k3', ESO63, f2(ESO63) + ' s') +
      S.text(260, 456, '横轴：风吹来以后的时间（s）；ESO 设 4 Hz', 'sv-s'), 'ESO 的“对不上”和总扰动估计随时间的变化');
  })();

  /* observer vs ESO: close cousins */
  const chain = (y, c, items, cls) => g(cls, items.map(([x, w, t, s, hl], i) => S.box(x, y, w, 46, t, s, hl ? 'hl' : '') +
    (i < items.length - 1 ? ln(x + w, y + 23, items[i + 1][0] - 2, y + 23, c) : '')).join(''));
  const figCousin = S.svg(520, 420,
    g('rdob', S.text(0, 16, '扰动观测器', 'sv-t acc', 'start') +
      chain(26, 'acc', [[0, 104, '加速度计', 'm·a'], [126, 104, '− 已知的力', '推力 + 重力'], [252, 76, '低通', '1 节', 1]]) + S.text(338, 54, 'd̂', 'sv-nb', 'start')) +
    g('reso', S.text(0, 100, 'ESO', 'sv-t warn', 'start') +
      chain(110, 'warn', [[0, 104, '位置测量', 'y'], [126, 104, '模型 + 修正', 'u 和 e'], [252, 40, '低通', '1', 1], [302, 40, '低通', '2', 1], [352, 40, '低通', '3', 1]]) + S.text(400, 138, 'ẑ₃', 'sv-nb', 'start')) +
    g('rplot', S.plot(0, 170, 520, 230, { title: '估出的风力（N），两者都设 4 Hz', x: [0, 0.3], y: [0, 4.5], xu: ' s', xt: [0, 0.1, 0.2, 0.3], yt: [0, 2, +f2(FW)],
      hl: [{ v: FW, c: 'bad', label: '真实 ' + f2(FW) + ' N' }],
      series: [{ pts: range(0, 0.3, 0.004).map(t => [t, FW * (1 - Math.exp(-WO * t))]), c: 'acc', label: '观测器 1 节' },
               { pts: range(0, 0.3, 0.004).map(t => [t, FW * Z.esoStep(WO * t)]), c: 'warn', label: 'ESO 3 节' }] }) +
      S.text(260, 416, '横轴：风吹来以后的时间（s）', 'sv-s')),
    '扰动观测器和 ESO 的结构对比，以及同为 4 Hz 时它们的反应快慢');

  /* speed vs jitter (offline points, Z.TRADE) */
  function scatter(d, ymax, title, yt, below) {
    const Wd = 520, Hh = 300;
    const P = plotXY(0, 0, Wd, Hh, { title, x: [0, 1100], y: [0, ymax], yt, xt: [0, 250, 500, 750, 1000],
      series: [{ pts: d.dob.map(r => [r[2], r[1]]), c: 'acc', label: '观测器' }, { pts: d.eso.map(r => [r[2], r[1]]), c: 'warn', label: 'ESO' }] });
    let b = P.b;
    d.dob.forEach((r, i) => { b += `<circle cx="${P.X(r[2]).toFixed(1)}" cy="${P.Y(r[1]).toFixed(1)}" r="4.5" class="sv-fill-acc"/>`;
      if (i === 0 || i >= 3) b += S.text(P.X(r[2]) + (i === 0 ? 4 : 0), P.Y(r[1]) + (below ? 20 : -10), r[0] + ' Hz', 'sv-s acc', i === 0 ? 'start' : i === 6 ? 'end' : 'middle'); });
    d.eso.forEach((r, i) => { b += `<rect x="${(P.X(r[2]) - 4).toFixed(1)}" y="${(P.Y(r[1]) - 4).toFixed(1)}" width="8" height="8" transform="rotate(45 ${P.X(r[2]).toFixed(1)} ${P.Y(r[1]).toFixed(1)})" class="sv-fill-warn"/>`;
      if (i === 3 || i === 6) b += S.text(P.X(r[2]) + 8, P.Y(r[1]) + (below ? -8 : 16), r[0] + ' Hz', 'sv-s warn', 'start'); });
    b += g('mint', `<rect x="${(P.X(d.int[1]) - 5).toFixed(1)}" y="${(P.Y(d.int[0]) - 5).toFixed(1)}" width="10" height="10" class="sv-fill-b"/>` +
      S.text(P.X(d.int[1]) + 12, P.Y(d.int[0]) + (d.int[0] > ymax * 0.5 ? 18 : -8), '积分 ' + f2(d.int[0]) + ' cm', 'sv-s b', 'start'));
    b += S.text(P.X(1100) - 6, P.top + 40, '只用 PD：' + f0(d.pd[0]) + ' cm，在图外', 'sv-s', 'end');
    const p4 = (arr, cls, c) => g(cls, `<circle cx="${P.X(arr[2]).toFixed(1)}" cy="${P.Y(arr[1]).toFixed(1)}" r="11" class="sv-l-${c}" style="fill:none;stroke-width:2"/>`);
    b += p4(d.dob[3], 'm4d', 'acc') + p4(d.eso[3], 'm4e', 'warn') + p4(d.dob[5], 'm15', 'acc');
    return S.svg(Wd, Hh + 22, b + S.text(260, Hh + 16, '横轴：指令抖动（°/s），越右越抖；纵轴：平均位置误差（cm），越低越好', 'sv-s'), title);
  }
  const figTradeG = scatter(TG, 12, '有阵风（平均 8 m/s）', [0, 4, 8, 12]);
  const figTradeS = scatter(TS, 2, '平稳的风（8 m/s）', [0, 1, 2], true);

  /* relation to other chapters */
  const RW = 170, RH = 58;
  const figRel = S.svg(540, 300,
    S.box(185, 118, RW, 64, '第 14 章', '估计 d̂，再从力里减掉', 'hl') +
    g('rin', S.box(0, 0, RW, RH, '第 7 章 PID', '积分 = 最慢的 d̂', 'b') + S.box(0, 238, RW, RH, '第 5 章 状态估计', '加速度、位置带噪声', 'b') +
      ln(RW, 40, 183, 128, 'b') + ln(RW, 256, 183, 172, 'b')) +
    g('rout', S.box(370, 0, RW, RH, '第 12 章 SE(3)', 'd̂ 从期望力里减掉', 'b') + S.box(370, 238, RW, RH, '第 16 章 MPC', '把 d̂ 放进预测模型', 'b') +
      S.box(185, 238, RW, RH, '第 17 章 机械臂', '手臂的力也能当扰动', 'b') +
      ln(357, 128, 368, 40, 'acc') + ln(357, 172, 368, 256, 'acc') + ln(270, 184, 270, 236, 'acc')) +
    g('rnext', S.box(185, 0, RW, RH, '下一章：第 15 章', 'INDI、MRAC、L1', '') + ln(270, 116, 270, 60, 'acc')),
    '本章和其他章的关系');

  /* ---------------- formulas ---------------- */
  const TX_F = 'm\\,\\mathbf a = \\qc{thr}{acc}{\\mathbf R\\,T\\,\\mathbf e_z} + \\qc{grav}{ink}{m\\mathbf g} + \\qc{dist}{bad}{\\mathbf d}';
  const TX_INT = '\\mathbf F = m\\big(K_p\\mathbf e + K_d\\dot{\\mathbf e}\\big) + \\qc{int}{b}{m K_i \\textstyle\\int \\mathbf e\\,dt}';
  const TX_DOB = ['\\hat{\\mathbf d} = \\qc{lpf}{acc}{\\text{低通}}\\big[\\,\\qc{imu}{acc}{m\\,\\mathbf a_{\\text{测}}} - \\qc{kn}{ink}{(\\mathbf R T\\mathbf e_z + m\\mathbf g)}\\,\\big]', '\\qc{ctl}{acc}{\\mathbf F = \\mathbf F_{\\text{PD}} - \\hat{\\mathbf d}}'];
  const TX_ESO = ['\\qc{e}{ink}{e = y - \\hat z_1}', '\\qc{z1}{ink}{\\dot{\\hat z}_1 = \\hat z_2 + \\beta_1 e},\\quad \\qc{z2}{ink}{\\dot{\\hat z}_2 = \\hat z_3 + u + \\beta_2 e},\\quad \\qc{z3}{warn}{\\dot{\\hat z}_3 = \\beta_3 e}'];
  const TX_ADRC = ['\\qc{pd}{b}{K_p = \\omega_c^2,\\;K_d = 2\\omega_c}', '\\qc{eso}{warn}{\\beta_1 = 3\\omega_o,\\;\\beta_2 = 3\\omega_o^2,\\;\\beta_3 = \\omega_o^3}'];

  /* ---------------- demo: four methods in the same wind (from src/c14.js) ---------------- */
  function wind4(box, api) {
    const MODES = [['pd', '只用 PD', 'soft'], ['int', '积分', 'b'], ['dob', '观测器', 'acc'], ['eso', 'ESO', 'warn']];
    const d = K.demo(box, '动手', '四架同样的飞机，同一阵风、同样的传感器噪声', '');
    const cA = K.canvas(d, 0.3, 170), cB = K.canvas(d, 0.28, 150);
    const tl = K.telemetry(d, [
      { key: 'fw', label: '真实风力', unit: 'N', fmt: v => v.toFixed(1), bar: [0, 15] },
      { key: 'int', label: '积分 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 8 ? 'warn' : '' },
      { key: 'dob', label: '观测器 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 8 ? 'warn' : '' },
      { key: 'eso', label: 'ESO 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 8 ? 'warn' : '' },
      { key: 'jd', label: '观测器 抖动', unit: '°/s', fmt: v => v.toFixed(0), warn: v => v > 400 ? 'bad' : v > 150 ? 'warn' : 'ok' },
      { key: 'je', label: 'ESO 抖动', unit: '°/s', fmt: v => v.toFixed(0), warn: v => v > 400 ? 'bad' : v > 150 ? 'warn' : 'ok' },
    ]);
    const ctl = K.box(d, 'controls');
    const sW = K.slider(ctl, { id: 'c14-w', label: '平均风速', min: 0, max: 12, step: 0.5, value: 6, fmt: v => v.toFixed(1) + ' m/s' });
    const sF = K.slider(ctl, { id: 'c14-f', label: '估计快慢（观测器的截止频率；ESO 用同一个值）', min: 0.5, max: 30, step: 0.5, value: 4, fmt: v => v.toFixed(1) + ' Hz' });
    const gu = K.seg(ctl, { label: '阵风', options: [['1', '有'], ['0', '无']], value: '1' });
    const nz = K.seg(ctl, { label: '加速度计噪声', options: [['1', '1 m/s²'], ['0', '无']], value: '1' });
    const br = K.box(ctl, 'btnrow');
    const world = new Z.World(0, true), agents = MODES.map(m => new Z.Agent(m[0]));
    const hb = K.buf(8), eb = K.buf(5);
    let gustAt = -1, fastT = 0, seenG = false, seenF = false;
    K.btn(br, '来一阵突风 +6 m/s', () => { gustAt = world.t; }, 'primary');
    K.btn(br, '重来', () => { world.reset(); agents.forEach(a => a.reset()); hb.clear(); eb.clear(); gustAt = -1; });
    K.box(d, 'legend', '上：四条跑道，风从左往右吹，虚线圈 = 悬停点，偏离放大显示。下左：被吹偏的距离（cm）；下右：真实风力（红虚线）和三种估计，横轴秒。颜色：灰 = 只用 PD，蓝 = 积分，青 = 观测器，橙 = ESO。<b>抖动</b> = 倾斜角指令每秒变多少（°/s），越大越抖。');
    K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只看侧面（二维）；风力用简化公式 0.06 × 相对风速²，不是完整的气动模型；四架飞机用同一个位置 PD（K<sub>p</sub> = K<sub>d</sub> = 3），PD 读真实位置和速度，只有扰动估计用带噪声的测量；加速度计只有白噪声（1 m/s²），没有零偏和延迟；观测器读加速度计，ESO 读位置估计（= 真值 + 加速度计噪声积分两次、约 1 s 纠正一次，偏乐观）；两者都用指令推力当“已知的力”。这比真机乐观，不能从这里推出某种方法绝对更好。');
    api.loop(dt => {
      if (!(dt > 0)) return;
      const o = { wind: sW.v, gust: gu.v === '1', noise: nz.v === '1', extra: 6, extraAt: gustAt < 0 ? null : gustAt, extraDur: 2.5 };
      let fwNow = 0;
      K.sub(Math.min(dt, 0.05), H, h => {
        const s = world.tick(h, o);
        agents.forEach(a => { const F = Z.windF(world.vw, a.q.vx); a.step(h, F, s.na, s.nv, sF.v, s.np); if (a.mode === 'dob') fwNow = F; if (Math.abs(a.q.x) > 6) a.reset(); });
        eb.push(world.t, ...agents.map(a => Math.hypot(a.q.x, a.q.z - 2)), agents[2].rate, agents[3].rate);
      });
      hb.push(world.t, ...agents.map(a => a.q.x * 100), fwNow, ...agents.slice(1).map(a => a.est));
      const c = K.col(), col = k => c[k];
      /* lanes */
      const a = cA.fit(), ctx = a.ctx, n = MODES.length, TOP = 20, lh = (a.h - TOP) / n, X0 = a.w * 0.5, sc = a.w * 0.36 / 0.6;
      for (let i = 0; i < 9; i++) { const ph = ((world.t * (0.6 + world.vw * 0.12) + i * 0.29) % 1), y = (i + 0.5) * a.h / 9, x0 = 70 + ph * (a.w - 120); if (world.vw > 0.3) K.arrow(ctx, x0, y, x0 + 10 + world.vw * 2.5, y, c.line, 1.4); }
      MODES.forEach((m, i) => {
        const y = TOP + (i + 0.62) * lh, q = agents[i].q;
        ctx.strokeStyle = c.grid; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(60, y + lh * 0.28); ctx.lineTo(a.w - 10, y + lh * 0.28); ctx.stroke();
        ctx.strokeStyle = c.ink; ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]); ctx.beginPath(); ctx.arc(X0, y, 6, 0, 7); ctx.stroke(); ctx.setLineDash([]);
        K.drawQuad(ctx, X0 + q.x * sc, y + (2 - q.z) * sc, q.th, Math.min(lh * 2.4, 120), { color: col(m[2]) });
        K.text(ctx, m[1], 8, y + 4, col(m[2]), '600 12.5px "Noto Sans SC", sans-serif');
        K.text(ctx, (q.x * 100).toFixed(1) + ' cm', a.w - 10, y - lh * 0.18, c.soft, '11px "JetBrains Mono", monospace', 'right');
      });
      K.text(ctx, '风从左往右吹 · 虚线圈 = 悬停点 · 偏离放大显示（半宽 60 cm）', X0, 14, c.soft, '11px "Noto Sans SC", sans-serif', 'center');
      /* scopes */
      const b = cB.fit(), Wn = K.win(world.t, 8), w2 = b.w / 2;
      K.plot(b.ctx, 0, 0, w2, b.h, { title: '被吹偏的距离', unit: 'cm', x: Wn, y: [-20, 50], xfmt: x => x.toFixed(0) + 's',
        series: MODES.map((m, i) => ({ buf: hb, i: 1 + i, color: col(m[2]), w: i ? 2 : 1.5, dash: i ? null : [5, 4] })) });
      K.plot(b.ctx, w2, 0, w2, b.h, { title: '风力：真实 vs 估计', unit: 'N', x: Wn, y: [-2, 14], xfmt: x => x.toFixed(0) + 's',
        series: [{ buf: hb, i: 5, color: c.bad, dash: [6, 4], w: 2, label: '真实' }].concat(MODES.slice(1).map((m, k) => ({ buf: hb, i: 6 + k, color: col(m[2]), w: 1.8 }))) });
      /* telemetry: mean error and jitter over the last 5 s */
      const N = eb.d.length || 1, mean = j => eb.d.reduce((s, p) => s + p[j], 0) / N * 100, jit = j => K.deg(Math.sqrt(eb.d.reduce((s, p) => s + p[j] * p[j], 0) / N));
      tl.set({ fw: fwNow, int: mean(2), dob: mean(3), eso: mean(4), jd: jit(5), je: jit(6) });
      /* task check: watched a gust for 2.5 s, and ran at ≥ 20 Hz for 1.5 s */
      if (gustAt >= 0 && world.t - gustAt > 2.5) seenG = true;
      if (sF.v >= 20) { fastT += dt; if (fastT > 1.5) seenF = true; } else fastT = 0;
      if (seenG && seenF) api.done('看到了：突风来时，青色（观测器）最先追上红虚线，橙色（ESO）稍慢，蓝色（积分）要好几秒；估计快慢调到 20 Hz 以上，两个“抖动”格明显变大。');
    });
  }

  /* ---------------- stage helpers ---------------- */
  const RMQ = window.matchMedia ? window.matchMedia('(prefers-reduced-motion: reduce)') : { matches: false };
  const now = () => (RMQ.matches ? 0 : performance.now() / 1000);
  /* wind streaks drift from the left (−y) toward the vehicle */
  const streak = (k, u, f) => ({ id: 'ws' + k, at: () => [f, -1.0 + ((now() * 0.45 + k / 3) % 1) * 0.4, u], dir: [0, 1, 0], len: 0.15, op: 'wind', color: 'soft', w: 0.006, legend: k ? undefined : '风（气流，从左往右吹）' });
  const horzV = s => { const u = up(s); return [u[0], u[1], 0]; };
  const horzN = s => { const u = up(s); return s.tot * Math.hypot(u[0], u[1]); };
  const lean = s => { s.tot = W / Math.cos(K.rad(s.roll)); };
  const LEAN = { roll: -TILT, tot: W / Math.cos(K.rad(TILT)) };

  /* ---------------- the film ---------------- */
  K.film({
    id: 'c14', num: 14, part: 2, title: '抗干扰：积分、扰动观测器、ESO/ADRC', sub: '风、载荷、机械臂带来的看不见的力：先估出来，再抵消掉', minutes: 25,
    model: 'x500',
    phys: { m: M, twr: 1.95 }, kf: 0.028,
    next: { id: 'c15', num: 15, title: '增量与自适应：INDI、MRAC、L1' },
    state: { tot: W, totA: 0, wt: 0, wind: 0, wf: 0, maA: 0, dh: 0, dhN: 0, tgA: 0, comp: 0 },
    cams: {
      hero: { caz: PI + 0.7, cel: 0.26, cdist: 2.2, cty: -0.02 },
      rear: { caz: PI, cel: 0.12, cdist: 3.5, cty: 0.1 }, rearW: { caz: PI, cel: 0.12, cdist: 4.2, cty: 0.12 },
      wide: { caz: PI + 1.0, cel: 0.2, cdist: 3.1, cty: -0.3 },
    },
    legends: { rot: '每个桨的推力' },
    overlays: {
      arrows: [
        { id: 'tot', frame: 'body', dir: [0, 0, 1], N: s => s.tot, op: 'totA', color: 'acc', w: 0.011, label: s => `推力 ${f1(s.tot)} N`, legend: '总推力（沿机身朝上）' },
        { id: 'wt', dir: [0, 0, -1], N: W, op: 'wt', color: 'ink', w: 0.01, label: `重力 ${f1(W)} N`, lpad: 0.07, legend: '重力' },
        { id: 'wf', at: [0, -0.52, 0.02], dir: [0, 1, 0], N: FW, op: 'wf', color: 'bad', w: 0.012, label: `风力 ${f2(FW)} N`, lpad: -0.3, loff: [0, -0.02, 0.1], legend: '风推飞机的力（扰动）' },
        { id: 'ma', at: [0, 0.34, 0.04], dir: [0, 1, 0], N: FW, op: 'maA', color: 'warn', w: 0.01, label: `测到 m·a ${f2(FW)} N`, lpad: 0.05, loff: [0, 0.05, 0.1], legend: '加速度计测到的：质量 × 加速度' },
        { id: 'dh', at: [0, -0.52, -0.1], dir: [0, 1, 0], N: s => Math.max(0.001, s.dhN), op: s => s.dh * (s.dhN > 0.02 ? 1 : 0), color: 'b', w: 0.01, label: s => `估计 d̂ ${f2(s.dhN)} N`, lpad: -0.36, loff: [0, 0, -0.1], legend: '控制器对风力的估计 d̂' },
        { id: 'horz', dir: horzV, N: horzN, op: s => s.comp * (horzN(s) > 0.3 ? 0.95 : 0), color: 'warn', w: 0.008, label: s => `推力的水平分量 ${f1(horzN(s))} N`, lpad: 0.04, loff: [0, 0, -0.1], legend: '推力的水平分量（顶住风）' },
        { id: 'tgt', at: s => [-s.x, -s.y, -0.5], dir: [0, 0, 1], len: 0.22, op: 'tgA', color: 'ink', w: 0.007, label: '悬停点', lpad: -0.36, loff: [0, 0, 0], legend: '悬停点（目标）' },
        streak(0, -0.16, 0.05), streak(1, 0.06, -0.05), streak(2, 0.27, 0.02),
      ],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', id: 'cover', kick: '第 14 章', say: '风看不见，但飞机被推的样子会出卖它。', toc: '风看不见，但会出卖自己', model: K.ours('', 'x500'),
        sub: '这一章回答三个问题：① 控制器看不见风，为什么还能把它“估”出来？② 积分、扰动观测器、ESO 的估计各从哪里来？它们是什么关系？③ 估得越快越好吗？快和抖之间怎么取舍？',
        note: '点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。先修：第 4 章（牛顿第二定律）、第 5 章（加速度计和状态估计）、第 7 章（PID 和积分）、第 9 章（带宽）、第 12 章（期望力 F）。',
        st: Object.assign({ cam: 'hero', caz: PI + 0.45, cdist: 3.1, cty: 0.2, rot: 0, totA: 1, wind: 1, wf: 1, spin: 1 }, LEAN), link: lean,
        beats: [{ at: 0.2, set: { caz: PI - 0.2 }, dur: 9, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。${K.ours('', '')}所有力的箭头用同一个比例尺（每牛顿 2.8 cm），所以 ${f2(FW)} N 的风力箭头比 ${f1(W)} N 的重力短得多。灰色短箭头只表示气流，不是力。机身的动作是示意，不是仿真。</p>` }] },

      /* ---------- 看不见的力 ---------- */
      { sec: '控制器看不见的力', id: 'ledger', kick: '控制器知道什么', say: '控制器只认得两种力：自己的推力，和重力。', small: 1, toc: '控制器只认得推力和重力',
        sub: '推力是它自己发出去的指令，重力 = 质量 × 9.81，都算得出来。第 4 章讲过：合力决定加速度。所以控制器心里的账是“推力 + 重力 = 质量 × 加速度”。',
        st: { cam: 'rear', rot: 0.3, totA: 1, wt: 1 },
        beats: [{ at: 0.4, focus: { t: 'arrow:tot', label: '知道' } }, { at: 1.8, focus: { t: 'arrow:wt', label: '知道' } }, { at: 3.2, focus: null }] },
      { id: 'unseen', kick: '还有谁在推', say: '其余推着飞机的力，它都看不见。', small: 1, toc: '扰动：控制器看不见的力',
        fig: figForces, figCap: '侧视示意图。青色 = 推力，和文字同色 = 重力（控制器知道）；红色 = 控制器看不见的力。',
        sub: '<b>扰动</b>：控制器的计算里没有、却真实推着飞机的力，合起来记作 <b>d</b>（disturbance）。',
        cap: '<b>点一下</b>，一样一样看。',
        beats: [
          { click: true, on: ['.kT', '.kW', '.ledger'], focus: { t: '.ledger', label: '账本' }, cap: '<b>知道的</b>：自己给的推力 T，和重力 mg。' },
          { click: true, on: ['.uw', '.ledger'], focus: { t: '.uw', label: '风' }, cap: '<b>风</b>：大小方向一直在变，飞机上没有传感器能直接测“风推了多少牛”。' },
          { click: true, on: ['.ua'], focus: { t: '.ua', label: '机械臂' }, cap: '<b>机械臂</b>甩动时，反作用力推着机身（第 17 章）。' },
          { click: true, on: ['.ug', '.uv'], focus: { t: '.ug, .uv', label: '同样的指令，力却变了' }, cap: '<b>近地气流、电压下降</b>：同样的指令，力却变了。质量、推力系数算得不准，也会表现成一个“额外的力”。' },
          { click: true, on: null, focus: null, cap: '这些力合起来就是<b>扰动 d</b>：控制器的账本里没有它，却实实在在推着飞机。' }],
        more: [{ t: '扰动都有哪些，为什么不能直接测', html: `<p>d 是控制器模型里没有的所有力的总和：风和阵风（大小方向一直在变）；机械臂甩动的反作用力（第 17 章）；贴近地面或天花板时桨下气流被挡（第 4 章的地面效应）；电池电压下降让同样的指令推力变小；质量、推力系数本身算得不准，也会表现成一个“额外的力”。飞机上没有风速计，也没法直接测“风推了多少牛”，只能从“飞机的动作和预期不一样”里反推。</p>` }] },
      { id: 'wind', kick: '全章的例子', type: 'count', say: `8 m/s 的风，推飞机 ${f2(FW)} N。`, toc: `例子：8 m/s 的风 = ${f2(FW)} N`,
        sub: '本章一直用这个例子：飞机悬停，一阵 8 m/s（大约 4 级风）的风从左边吹来。风力用一个简化公式：0.06 × 风速²（牛顿）。红色短箭头就是这个力，和重力箭头用同一个比例尺画。',
        read: [ro('风速', 8, 0, 'm/s', 'ink'), ro('风力', FW, 2, 'N', 'bad', '0.06 × 8² ='), ro('相当于重量的', FW / W * 100, 0, '%', 'bad', `${f2(FW)} ÷ ${f1(W)} =`)],
        note: '0.06 × 风速² 是本章演示用的简化：真实的风力还和飞机形状、迎风面积有关。',
        st: { cam: 'rear', rot: 0.3, totA: 1, wt: 1, spin: 1 },
        beats: [{ at: 0.3, set: { wind: 1 }, dur: 0.6, show: '.r0' }, { at: 1.1, set: { wf: 1 }, dur: 0.6, show: '.r1', focus: { t: 'arrow:wf', label: '风力' } }, { at: 2.3, show: '.r2' }, { at: 3.4, focus: null, show: '.flm-note' }] },
      { id: 'fx', kick: '把它写进方程', type: 'formula', say: '质量 × 加速度 = 推力 + 重力 + 扰动。', toc: '式子：m a = 推力 + 重力 + d',
        tex: TX_F,
        sym: [['m', `质量（${M} kg）`], ['\\mathbf a', '加速度（m/s²）'], ['\\mathbf R\\,T\\,\\mathbf e_z', '推力：大小 T，方向沿机身朝上（R 是机身姿态，第 2 章）'], ['m\\mathbf g', '重力'], ['\\mathbf d', '扰动：控制器不知道的所有力，合起来']],
        sub: '这就是第 4 章的牛顿第二定律，只是多写了一项 d。粗体字母是<b>向量</b>：带方向的箭头，可以首尾相接地加起来。控制器只知道等号右边前两项；这一章要做的，就是把第三项“估”出来，再抵消掉。',
        st: { cam: 'rear', rot: 0.3, totA: 1, wt: 1, wind: 1, wf: 1 } },

      /* ---------- 只用 PD ---------- */
      { sec: '只用 PD 会怎样', id: 'p1', kick: '停一下，想一想', type: 'pause', say: '风一直稳定地吹，只用 PD 悬停，会怎样？', small: 1, toc: '只用 PD：会怎样？',
        sub: '<b>PD</b>（第 7 章讲过）：P 按“偏了多少”出力，D 按“正往哪边跑多快”刹车。四个选项：A 完全不受影响；B 偏一段固定的距离，停住回不去；C 越吹越远，直到飞走；D 马上翻掉。提示：PD 的力 = K<sub>p</sub> × 误差，没有误差，哪来顶风的力？',
        think: { a: `B：偏约 ${f0(OFF * 100)} cm，停住回不去。`, why: `PD 要靠“偏了多少”才出力。偏到 ${f0(OFF * 100)} cm 时，它顶风的力正好等于 ${f2(FW)} N 的风力，就停住了，不会越吹越远；但也回不到悬停点。` },
        st: { cam: 'rearW', cfol: 0, rot: 0.3, totA: 1, wind: 1, wf: 1, tgA: 1, spin: 1 }, link: lean,
        beats: [{ click: true, reveal: 1, set: { y: OFF, roll: -TILT }, dur: 2.4, e: 'out' }] },
      { id: 'offset', kick: '偏多少', type: 'count', say: `偏到 ${f0(OFF * 100)} cm，PD 的力才等于风力。`, toc: `只用 PD：偏 ${f0(OFF * 100)} cm`,
        sub: `K<sub>p</sub> = 3 /s² 的意思：每偏 1 m，PD 要 3 m/s² 的加速度，乘质量就是 ${M} × 3 = ${f1(M * 3)} N 的力。要顶住 ${f2(FW)} N，就得偏 ${f2(FW)} ÷ ${f1(M * 3)} m。飞机还会迎着风歪 ${f1(TILT)}°，让推力有一截朝左。`,
        read: [ro('要顶住的风力', FW, 2, 'N', 'bad'), ro('每偏 1 m 的力', M * Z.KP, 2, 'N', 'ink', `${M} × 3 =`), ro('偏离', OFF * 100, 0, 'cm', 'bad', `${f2(FW)} ÷ ${f2(M * Z.KP)} =`)],
        st: Object.assign({ cam: 'rearW', cfol: 0, rot: 0.3, totA: 1, wind: 1, wf: 1, tgA: 1, comp: 1, y: OFF, spin: 1 }, LEAN), link: lean,
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2', focus: { t: 'arrow:tgt', label: `偏 ${f0(OFF * 100)} cm` } }, { at: 3.6, focus: null }] },

      /* ---------- 积分 ---------- */
      { sec: '积分：偏了再慢慢补', id: 'int', kick: '第一种办法', say: '误差一直在，就一直加力。', toc: '积分：偏了就一直加力',
        sub: '<b>积分</b>（第 7 章讲过）：把误差一点点累加起来。只要还偏着，累加值就一直涨，它带来的力也一直涨，直到把飞机推回悬停点。这个“累加出来的力”，其实就是控制器对风力的估计。',
        st: Object.assign({ cam: 'rearW', cfol: 0, rot: 0.3, totA: 1, wind: 1, wf: 1, tgA: 1, y: OFF, spin: 1 }, LEAN), link: lean,
        beats: [{ at: 0.8, set: { y: 0 }, dur: 4.5, e: 'io' }] },
      { id: 'intfig', kick: '积分的估计从哪来', say: '积分的“估计”，来自位置误差。', small: 1, toc: '积分的估计来自位置误差',
        fig: figInt, figCap: '框图：从左往右是控制，虚线是测量反馈。蓝色 = 积分那一路。e = 位置误差（目标 − 实际）。',
        cap: '<b>点一下</b>，跟着信号走一圈。',
        beats: [
          { click: true, on: ['.awind', '.nplane'], focus: { t: '.awind', label: '风' }, cap: '<b>风推飞机</b>，位置开始偏。' },
          { click: true, on: ['.nref', '.nplane', '.afb', '.ae'], focus: { t: '.ae', label: '误差 e' }, cap: '<b>误差 e 出现</b>：测到的位置和目标比较。' },
          { click: true, on: ['.nint', '.aei'], focus: { t: '.nint', label: '积分' }, cap: '<b>积分一直累加</b> e：只要还偏，力就继续涨。' },
          { click: true, on: ['.nint', '.ai', '.nplane'], focus: { t: '.ai', label: '加到力上' }, cap: `<b>慢慢补上</b>：要先被吹偏，误差才会出现，估计才开始涨。` }] },
      { id: 'intfx', kick: '积分的式子', type: 'formula', say: '总力 = PD 的力 + 积分增益 × 误差的累加。', toc: '式子：F = PD + 积分',
        tex: TX_INT,
        sym: [['\\mathbf F', '控制器要的力（N）'], ['\\mathbf e', '位置误差：目标 − 实际（m）'], ['\\dot{\\mathbf e}', '误差每秒变多少（字母上一点 = 每秒变化）'], ['K_p,\\ K_d,\\ K_i', '三个增益，这里 3、3、1.5'], ['m K_i \\textstyle\\int \\mathbf e\\,dt', '积分项：就是积分对扰动的估计']],
        sub: '∫ 是<b>积分号</b>：∫e dt = 把每一小段时间的误差 × 时长全部加起来。像水龙头一直滴：只要还在滴（还偏着），桶里的水就越攒越多。',
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1 },
        more: [{ t: '积分的单位、积分饱和', html: `<p>单位：∫e dt 是 m·s；K<sub>i</sub> = 1.5 /s³。积分项 m·K<sub>i</sub>·∫e dt 是控制器对扰动 d 的一个<b>估计</b>，只是这个估计要靠“先被吹偏”才能长出来。K<sub>i</sub> 调大能快一点，但会超调、来回晃（第 7、9 章）。积分还要限幅（这里 ±6 m·s），否则大误差时“积满”了退不回来（积分饱和）。</p>` }] },
      { id: 'intstep', kick: '积分有多慢', say: `积分要 ${f1(INT63)} s 才估到 63%，期间被吹偏 ${f0(STEP[1].pk)} cm。`, small: 1, toc: `积分：${f1(INT63)} s 才估到 63%`,
        fig: figStepInt, figCap: '上：被吹偏的距离（cm），灰色虚线 = 只用 PD，蓝色 = PD + 积分。下：积分估出的风力（N），红色虚线 = 真实风力。横轴都是时间（s）。',
        cap: '风在第 1 秒突然吹起。<b>点一下</b>，上下两张图分别看。',
        beats: [
          { click: true, on: ['.sA', '.mpk', '.mpd'], focus: { t: '.mpk', label: `最多 ${f0(STEP[1].pk)} cm` }, cap: `<b>上图</b>：只用 PD 停在 ${f0(OFF * 100)} cm 回不去；加了积分，先被吹偏到 ${f0(STEP[1].pk)} cm，再花好几秒慢慢回到 0。` },
          { click: true, on: ['.sB', '.m63'], focus: { t: '.m63', label: '63%' }, cap: `<b>下图</b>：积分的估计慢慢长上去。“估到 63%”= 估计长到真实值 63% 所用的时间，常用来比快慢：积分要 <b>${f1(INT63)} s</b>。` }] },
      { id: 'rw', kick: '一个直觉', rw: { from: '有了积分，抗风就够了？', to: '阵风来得比积分快：它要先被吹偏、再等几秒。只有风平稳时，它才最准。' }, toc: '积分够用吗？',
        sub: '<b>阵风</b> = 忽大忽小的风。平稳的风里积分其实最准，@{steady}会用数字看到。能不能不等飞机被吹偏，就先把风估出来？',
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, spin: 1 },
        beats: [{ at: 0.6, strike: 1 }, { at: 1.4, type: 1 }] },

      /* ---------- 扰动观测器 ---------- */
      { sec: '扰动观测器：从加速度反推', id: 'dob', kick: '第二种办法', say: '加速度计一下子就感觉到：被推了。', toc: '加速度计马上感觉到被推',
        sub: '第 5 章讲过：<b>加速度计</b>测机身的加速度。<b>观测器</b>：一段算法，用能测的量推算测不到的量。这里用加速度推算扰动，估计值写作 <b>d̂</b>（读“d 帽”，帽子表示“估出来的”）。橙色箭头 = 测到的“质量 × 加速度”。',
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, spin: 1 },
        beats: [{ at: 0.6, set: { maA: 1 }, dur: 0.6, focus: { t: 'arrow:ma', label: '测到的' } }, { at: 2.6, focus: null }] },
      { id: 'dobfig', kick: '观测器怎么“看见”风', say: '扰动 = 测到的合力 − 已知的力，再滤平滑。', small: 1, toc: '观测器：测到的 − 已知的',
        fig: figDob, figCap: '框图：青色 = 观测器那一路，红色 = 风，虚线 = 测量。',
        sub: '<b>低通滤波</b>：只让慢慢变的部分通过，把乱跳的噪声平均掉。<b>截止频率 fc</b>（单位 Hz，每秒几次）：比它慢的变化放过，比它快的挡掉。',
        cap: '<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.awind', '.nplane'], focus: { t: '.awind', label: '风' }, cap: '<b>风推飞机</b>：飞机多了一个加速度。' },
          { click: true, on: ['.nimu', '.afb'], focus: { t: '.nimu', label: '加速度计' }, cap: '<b>加速度计</b>测到实际的加速度 a（第 5 章）。' },
          { click: true, on: ['.ndiff', '.nkn', '.nimu', '.aimu'], focus: { t: '.ndiff', label: '相减' }, cap: '<b>减去已知的力</b>：m·a − 推力 − 重力，剩下的就是 d。' },
          { click: true, on: ['.nlpf', '.adf'], focus: { t: '.nlpf', label: '低通' }, cap: '<b>低通滤波</b>：加速度计很吵，只信慢慢变的部分。' },
          { click: true, on: ['.nctl', '.nplane', '.adh'], focus: { t: '.nctl', label: '减掉 d̂' }, cap: '<b>从力里减掉 d̂</b>：不用先被吹偏。' }] },
      { id: 'dobfx', kick: '观测器的式子', type: 'formula', say: '扰动的估计 = 低通[ 测到的合力 − 已知的力 ]，再从控制力里减掉。', small: 1, toc: '式子：d̂ = 低通[ m a − 已知 ]',
        tex: TX_DOB,
        sym: [['\\hat{\\mathbf d}', '估出的扰动（N）'], ['m\\,\\mathbf a_{\\text{测}}', '质量 × 加速度计测到的加速度 = 实际合力'], ['\\mathbf R T\\mathbf e_z + m\\mathbf g', '已知的力：自己的推力 + 重力'], ['\\text{低通}[\\ ]', '把括号里的数滤平滑'], ['\\mathbf F_{\\text{PD}}', 'PD 算出的力；减掉 d̂ 就是最后要的力 F']],
        sub: '这叫<b>扰动观测器</b>（disturbance observer，简称 DOB）。依据就是牛顿第二定律：合力 = 质量 × 加速度，减掉已知的，剩下的就是不知道的。',
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, maA: 1 },
        more: [{ t: '要注意的地方', html: `<p>加速度计测的是“比力”，不含重力那部分，换算成 a<sub>测</sub> 时要补上（第 5 章）。估出 d̂ 以后，第 12 章 SE(3) 的期望力 F 里减掉它就行。</p><p>注意：质量、推力算得不准，误差也会被当成“外力”一起估进来，这常常反而是好事，顺便补偿了模型误差。</p>` }] },

      /* ---------- 观测器，用数字走一遍 ---------- */
      { sec: '观测器，用数字走一遍', id: 'w1', kick: '第 1 步 · 风刚吹来', type: 'count', say: `风吹来：${f2(FW)} N。控制器的估计还是 0。`, toc: '走一遍 ①：风刚吹来',
        sub: `观测器截止 4 Hz，每 2 ms（0.002 s）算一次。此刻推力 ${f1(W)} N、竖直朝上，倾角 0°。`,
        read: [ro('真实风力', FW, 2, 'N', 'bad'), ro('悬停推力', W, 1, 'N', 'acc', `${M} × 9.81 =`), ro('估计 d̂', 0, 2, 'N', 'b')],
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, dh: 1, dhN: 0, spin: 1 },
        beats: [{ at: 0.3, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.7, show: '.r2' }] },
      { id: 'w2', kick: '第 2 步 · 测到的和预期的', type: 'count', say: `测到往右 ${f2(AX)} m/s²，按推力算应该是 0。`, toc: '走一遍 ②：对不上',
        sub: '推力竖直朝上，没有水平的一截，所以按自己的推力算，水平加速度应该是 0。两者对不上：有一个看不见的力在推。<b>m/s²</b> = 每秒速度变多少。',
        read: [ro('测到的水平加速度', AX, 2, 'm/s²', 'warn', `${f2(FW)} ÷ ${M} =`), ro('按推力算应该是', 0, 0, 'm/s²', 'acc', 'T × sin 0° ÷ m =')],
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, maA: 1, spin: 1 },
        beats: [{ at: 0.4, show: '.r0', focus: { t: 'arrow:ma', label: '测到的' } }, { at: 1.6, show: '.r1' }, { at: 3.0, focus: null }] },
      { id: 'w3', kick: '第 3 步 · 相减', type: 'count', say: `差出来的 ${f2(FW)} N，就算作扰动。`, toc: '走一遍 ③：差 = 扰动',
        sub: `竖直方向也算一遍：${M} × (0 + 9.81) − ${f1(W)} = 0，没有未知力。`,
        read: [ro('测到的合力 m·a', M * AX, 2, 'N', 'warn', `${M} × ${f2(AX)} =`), ro('已知的水平力', 0, 0, 'N', 'acc', 'T × sin 0° ='), ro('没解释掉的力', FW, 2, 'N', 'bad', `${f2(FW)} − 0 =`)],
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, maA: 1, spin: 1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 2.0, show: '.r2' }] },
      { id: 'w4', kick: '第 4 步 · 低通', say: '低通：每 2 ms 只往新值走一小步。', small: 1, toc: '走一遍 ④：每步走一小段',
        fig: figFilt(false), figCap: '横轴：风吹来以后的时间（s）；纵轴：估计 d̂（N）。青色 = 截止 4 Hz，蓝色 = 截止 30 Hz，红色虚线 = 真实风力。',
        sub: `d̂ ← d̂ + ${A4.toFixed(3)} × (${f2(FW)} − d̂)：截止 4 Hz 时每步走 ${f1(A4 * 100)}%。第一次后 <b>${D1.toFixed(3)} N</b>，20 步（${f2(20 * H)} s）后 <b>${f2(D20)} N</b>，到 63%。30 Hz 每步走 ${f0(A30 * 100)}%，快得多。`,
        beats: [{ at: 0.8, on: ['.m20'], focus: { t: '.m20', label: '63%' } }] },
      { id: 'w5', kick: '第 5 步 · 噪声', say: '快了，也吵了。', toc: '走一遍 ⑤：快了也吵了',
        fig: figFilt(true), figCap: '同一张图，加上加速度计的噪声。横轴：时间（s）；纵轴：d̂（N）；红色虚线 = 真实风力。',
        sub: `加速度计每次测量都带约 1 m/s² 的随机误差（<b>噪声</b>），乘 ${M} kg 就是 ±${f2(M * Z.NOISE)} N。滤波后，4 Hz 的 d̂ 还抖 ±<b>${f2(SD(4))} N</b>，30 Hz 抖 ±<b>${f2(SD(30))} N</b>。截止频率越高，估得越快，噪声也放进来得越多。` },
      { id: 'w6', kick: '第 6 步 · 抵消', type: 'count', say: `减掉 d̂：飞机迎风歪 ${f1(TILT)}°，不用先被吹偏。`, small: 1, toc: '走一遍 ⑥：减掉 d̂',
        sub: `d̂ 稳在 ${f2(FW)} N 以后，从控制力里减掉：推力多出一截朝左的水平分量（橙色），正好顶住风。只用 PD 要先偏 ${f0(OFF * 100)} cm 才顶得住。`,
        read: [ro('估计 d̂', FW, 2, 'N', 'b', '', s => s.dhN), ro('迎风倾角', TILT, 1, '°', 'ink', `arctan(${f2(FW)} ÷ ${f1(W)}) =`, s => -s.roll), ro('只用 PD 要偏', OFF * 100, 0, 'cm', 'soft')],
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, dh: 1, dhN: 0, comp: 1, spin: 1 }, link: lean,
        beats: [{ at: 0.3, show: '.r0, .r1' }, { at: 0.5, set: { dhN: FW }, dur: 1.4, e: 'out' }, { at: 1.2, set: { roll: -TILT }, dur: 1.6, e: 'io' }, { at: 3.0, show: '.r2' }] },

      /* ---------- ESO ---------- */
      { sec: 'ESO：多开一栏“总扰动”', id: 'eso', kick: '第三种办法', say: '换个思路：不用加速度计，只看位置。', toc: 'ESO：只看位置',
        sub: '<b>状态</b>：描述飞机此刻的几个数，这里是位置和速度。<b>扩张</b>：在状态里多加一栏“总扰动”（所有说不清的力合成一个）。<b>ESO</b> = 扩张状态观测器（Extended State Observer），韩京清 1995 年提出。估计值上的帽子 ˆ 表示“估出来的”。',
        chips: [{ t: '位置 ẑ₁', s: '原来就有' }, { t: '速度 ẑ₂', s: '原来就有' }, { t: '总扰动 ẑ₃', s: '新加的一栏' }],
        st: { cam: 'hero', rot: 0.3, totA: 1, spin: 1 },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.3, chip: 1 }, { at: 2.0, chip: 2 }] },
      { id: 'esofig', kick: 'ESO 的一次更新', say: 'ESO 每一步：按模型推，再用“对不上”去修正。', small: 1, toc: 'ESO：推一步、修正一步',
        fig: figEso, figCap: '框图：中间一列是 ESO 的三栏（从上往下：总扰动 → 速度 → 位置）；橙色 = 修正，青色 = 测量和输出。',
        cap: '<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.ncmd', '.nz3', '.nz2', '.nz1', '.achain'], focus: { t: '.nz2', label: '按模型推' }, cap: '<b>按模型推</b>：用自己发的指令 u 和当前的总扰动 ẑ₃，往前推速度 ẑ₂、位置 ẑ₁。' },
          { click: true, on: ['.nmeas', '.nz1', '.nerr', '.ay'], focus: { t: '.nerr', label: '对比' }, cap: '<b>对比</b>：测到的位置 y 和推出来的 ẑ₁ 差多少，记作 e。' },
          { click: true, on: ['.nerr', '.nz1', '.nz2', '.nz3', '.abeta'], focus: { t: '.abeta', label: '修正' }, cap: '<b>修正</b>：e 乘上三个修正增益 β₁、β₂、β₃（读“贝塔”），分别加回三栏。' },
          { click: true, on: ['.nz3', '.nerr'], focus: { t: '.nz3', label: '总扰动' }, cap: '<b>总扰动长出来</b>：只要 e 不为 0，ẑ₃ 就一直变，直到推的和测的对上。' },
          { click: true, on: ['.nz3', '.nctl', '.aout'], focus: { t: '.nctl', label: '抵消' }, cap: '<b>抵消</b>：控制力里减掉 m·ẑ₃。' }] },
      { id: 'esofx', kick: 'ESO 的式子', type: 'formula', say: '三栏各自按模型往前推，再用位置对不上的 e 去修正。', small: 1, toc: '式子：ESO 的三栏',
        tex: TX_ESO,
        sym: [['\\hat z_1,\\ \\hat z_2,\\ \\hat z_3', '估计的位置、速度、总扰动（折成加速度，乘 m 就是力）'], ['y', '测到的位置'], ['u', '指令加速度：自己发的推力 ÷ m，不含扰动'], ['e', '对不上多少：测到的 − 推出来的'], ['\\beta_1,\\ \\beta_2,\\ \\beta_3', '修正增益：对不上 1 m，每秒把各栏改多少']],
        sub: '字母上面一点 = “每秒变化多少”（数学上叫<b>导数</b>）。读法：位置每秒的变化 = 速度 + 修正；速度每秒的变化 = 总扰动 + 指令 + 修正；总扰动每秒的变化 = 只有修正。',
        st: { cam: 'hero', rot: 0.3, totA: 1 },
        more: [{ t: '为什么总扰动这一栏会自己长对；文献的写法', html: `<p>只要 ẑ₃ 还不等于真实扰动，模型推出的位置就会慢慢偏离测到的位置，e 就不为 0；而 ẑ₃ 的变化速度正比于 e，所以它会一直变，直到 e 回到 0，也就是 ẑ₃ 追上真实扰动。这和积分很像，只不过积分累加的是“飞机离目标多远”，ESO 累加的是“自己的猜测和测量差多少”：前者要先被吹偏，后者只要猜测对不上（几毫米都不到）就开始动。</p>
<p>文献里常写成 ÿ = f + b₀u：f 是总扰动，b₀ 是“输入增益”的粗略估计（这里 b₀ = 1/m，u 用力）。b₀ 写得不准，差出来的部分也会被当成总扰动估进去，所以 ESO 对模型要求很低。原始 ESO 用非线性的修正函数；这里用的是线性版本（Gao 2003），更容易调。</p>` }] },
      { id: 'esok', kick: '一个旋钮', type: 'count', say: '只调一个快慢旋钮，三个修正增益就都定了。', small: 1, toc: 'ESO：一个旋钮定三个增益',
        sub: `这个旋钮写作 ω<sub>o</sub>（读“欧米伽 o”，o = observer 观测器），和观测器的截止频率是同一个意思，只是换了单位：<b>rad/s</b>（弧度每秒）= 2π × Hz。三个增益按 3 × 旋钮、3 × 旋钮²、旋钮³ 来取：这样取，估计会平滑地追上去、不来回晃。`,
        read: [ro('快慢旋钮（4 Hz）', WO, 1, 'rad/s', 'warn', '2π × 4 ='), ro('β₁ = 3 × 旋钮', B1, 1, '/s', 'warn'), ro('β₂ = 3 × 旋钮²', B2, 0, '/s²', 'warn'), ro('β₃ = 旋钮³', B3, 0, '/s³', 'warn')],
        st: { cam: 'hero', rot: 0.3, totA: 1 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.2, show: '.r1' }, { at: 1.9, show: '.r2' }, { at: 2.6, show: '.r3' }] },
      { id: 'esowalk', kick: 'ESO，用数字走一遍', say: 'ESO 从不到 1 毫米的“对不上”里，把风估出来。', small: 1, toc: 'ESO：毫米级的对不上',
        fig: figEsoWalk, figCap: '风在 0 s 吹起，ESO 设 4 Hz。上：位置猜测差多少 e（mm）；下：估出的总扰动 × 质量（N），红色虚线 = 真实风力。竖虚线 = 下面三步的时刻。',
        cap: `风吹来时，真实总扰动 = ${f2(FW)} ÷ ${M} = ${f2(AX)} m/s²；ESO 的三栏还都是 0。<b>点一下</b>，看三个时刻。`,
        beats: [
          { click: true, on: ['.k1'], focus: { t: '.k1', label: '20 ms' }, cap: `<b>20 ms</b>：飞机被推开约 ${f2(AX * 0.0004 / 2 * 1000)} mm，ESO 的位置猜测只差 e = <b>${f2(eT(0.02) * 1000)} mm</b>，估出的风力 ${f2(M * z3T(0.02))} N。差得极少，但 β₃ 很大：${f2(eT(0.02) * 1000)} mm × ${f0(B3)} ≈ ${f1(eT(0.02) * B3)} m/s² 每秒，ẑ₃ 涨得很快。` },
          { click: true, on: ['.k2'], focus: { t: '.k2', label: `${f0(TPK * 1000)} ms` }, cap: `<b>${f0(TPK * 1000)} ms</b>：e 到最大，也只有 <b>${f2(eT(TPK) * 1000)} mm</b>；估出的风力 ${f2(M * z3T(TPK))} N，已到真实值的 ${f0(Z.esoStep(2) * 100)}%。之后 ẑ₃ 越接近真实值，e 越小。` },
          { click: true, on: ['.k3'], focus: { t: '.k3', label: '63%' }, cap: `<b>${f2(ESO63)} s</b>：e 回落到 ${f2(eT(ESO63) * 1000)} mm，估出的风力 <b>${f2(M * z3T(ESO63))} N</b>（63%）。同样 4 Hz 的观测器只要 ${f2(TAU4)} s：ESO 更平滑，也更慢（下一节讲为什么）。` }] },
      { id: 'esodone', kick: '估出来以后', type: 'count', say: `估稳以后，同样迎风歪 ${f1(TILT)}°。`, toc: 'ESO：只要位置和指令',
        sub: `ẑ₃ 稳在 ${f2(AX)} m/s²，乘 ${M} kg 就是 ${f2(FW)} N，从控制力里减掉，和观测器的结果一样。ESO 需要的测量只有<b>位置</b>和<b>自己发的指令</b>：不需要加速度计，也不需要风的模型。`,
        read: [ro('估出的总扰动', AX, 2, 'm/s²', 'warn'), ro('换成力', FW, 2, 'N', 'warn', `× ${M} kg =`), ro('迎风倾角', TILT, 1, '°', 'ink', '', s => -s.roll)],
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, comp: 1, spin: 1 }, link: lean,
        beats: [{ at: 0.3, show: '.r0, .r1' }, { at: 0.8, set: { roll: -TILT }, dur: 1.8, e: 'io' }, { at: 1.6, show: '.r2' }] },

      /* ---------- 近亲与 ADRC ---------- */
      { sec: '近亲，和 ADRC', id: 'cousin', kick: '两者的关系', say: '观测器和 ESO 是近亲：差在滤波器串了几节。', small: 1, toc: '观测器和 ESO 是近亲',
        fig: figCousin, figCap: '上：两者的结构。下：风在 0 s 吹起，两者都设 4 Hz 时估出的风力（N），横轴时间（s）。',
        sub: '<b>几节低通串联</b>：一节滤完再过下一节。节数越多，输出越平滑，但跟得越慢。数学上，三个增益按同一个旋钮取时，ESO 估扰动的效果正好等于三节相同的低通串起来。',
        cap: '同一个想法：没解释掉的力 → 滤波 → 减掉。<b>点一下</b>，看不同在哪。',
        beats: [
          { click: true, on: ['.rdob'], focus: { t: '.rdob', label: '1 节' }, cap: '<b>观测器</b>：读加速度计，减掉已知的力，过<b>一节</b>低通。' },
          { click: true, on: ['.reso'], focus: { t: '.reso', label: '3 节' }, cap: '<b>ESO</b>：读位置，用模型和修正推，相当于<b>三节</b>低通。' },
          { click: true, on: ['.rplot'], focus: { t: '.rplot', label: '快慢' }, cap: `<b>结果</b>：一节 ${f2(TAU4)} s 到 63%，三节 ${f2(ESO63)} s，但三节的曲线起步更平缓、更平滑。` }],
        more: [{ t: '我们怎么验证“近亲”', html: `<p>在本章的演示模型里，把观测器的一节低通换成三节同样 4 Hz 的低通串联（其余完全不变），有阵风时指令抖动是 ${TG.dob3[2]} °/s，ESO 是 ${TG.eso[3][2]} °/s；平稳风里两者都是 ${TS.dob3[2]} °/s。抖动几乎一样，说明 ESO “更平滑”主要来自滤波器的形状，而不是什么特别的魔法。</p>
<p>误差上两者不完全一样（有阵风：三节观测器 ${f2(TG.dob3[1])} cm，ESO ${f2(TG.eso[3][1])} cm）：ESO 读的是位置估计，本模型里位置估计每约 1 秒被纠正一次，慢的噪声被压掉了，这比真机乐观。文献里（Chen 等 2016 的综述）也把 ESO 和扰动观测器归为同一家族的方法。</p>` }] },
      { id: 'adrc', kick: '整套控制器', say: 'ESO + PD = ADRC：两个旋钮调全部。', small: 1, toc: 'ADRC = ESO + PD',
        fig: figAdrc, figCap: '框图：蓝色 = PD（控制器旋钮），橙色 / 亮框 = ESO（观测器旋钮），红色 = 总扰动。',
        sub: `<b>ADRC</b> = 自抗扰控制（Active Disturbance Rejection Control），韩京清 1998 年提出。<b>带宽</b>（第 9 章讲过）：反应快慢的尺度，单位 rad/s，越大反应越快。Gao 2003 把所有增益收成两个带宽旋钮：控制器 ω<sub>c</sub>、观测器 ω<sub>o</sub>。`,
        cap: '<b>点一下</b>，一步一步看。',
        beats: [
          { click: true, on: ['.npd'], focus: { t: '.npd', label: '控制器旋钮' }, cap: `<b>控制器旋钮 ω<sub>c</sub></b>：PD 的两个增益都由它定。` },
          { click: true, on: ['.neso', '.ay'], focus: { t: '.neso', label: '观测器旋钮' }, cap: `<b>观测器旋钮 ω<sub>o</sub></b>：ESO 的三个 β 全由它定。` },
          { click: true, on: ['.neso', '.awind', '.az3'], focus: { t: '.az3', label: '减掉' }, cap: '<b>减掉总扰动</b>：ẑ₃ 送到 PD 后面，把扰动抵消掉。' },
          { click: true, on: ['.neso', '.npd', '.az12'], focus: { t: '.az12', label: '估计的状态' }, cap: '<b>PD 用估计的状态</b>：ẑ₁、ẑ₂ 当作位置和速度，去追目标。' }] },
      { id: 'adrcfx', kick: 'ADRC 的式子', type: 'formula', say: '控制器旋钮管 PD 的两个增益，观测器旋钮管 ESO 的三个增益。', small: 1, toc: '式子：两个旋钮',
        tex: TX_ADRC,
        sym: [['\\omega_c', `控制器旋钮（rad/s）；例子 ${f1(WC)} rad/s → K<sub>p</sub> = ${f2(KPC)} /s²、K<sub>d</sub> = ${f1(KDC)} /s`], ['\\omega_o', `观测器旋钮（rad/s）；4 Hz = ${f1(WO)} rad/s → β = ${f1(B1)}、${f0(B2)}、${f0(B3)}`], ['K_p,\\ K_d', 'PD 的两个增益'], ['\\beta_1,\\ \\beta_2,\\ \\beta_3', 'ESO 的三个修正增益']],
        sub: `经验：观测器比控制器快好几倍（例子里 ${f0(WO / WC)} 倍）：先估准，再控制。ω<sub>o</sub> 也不能无限大：越大放进来的噪声越多，@{jit}会看到。`,
        st: { cam: 'hero', rot: 0.3, totA: 1 },
        more: [{ t: '为什么这样取；韩京清原版 ADRC 还有什么', html: `<p>这样取，三个观测器“极点”都在 −ω<sub>o</sub>：估计会平滑地追上去，不会来回振荡；PD 同理，相当于临界阻尼（刚好不冲过头，第 9 章）。</p>
<p>韩京清的原版 ADRC 还有两件：<b>跟踪微分器</b>（把突变的目标变成平滑的过渡过程）和<b>非线性误差反馈</b>（误差小时增益大、误差大时增益小）。Gao 2003 的线性版本（LADRC）只保留 ESO + 线性 PD，因为两个旋钮好调，工业里用得最多。本章的演示为了公平，四架飞机都用同一个 PD（K<sub>p</sub> = K<sub>d</sub> = 3），只换扰动估计。</p>` }] },

      /* ---------- 动手 ---------- */
      { sec: '动手：四种方法同场抗风', id: 'p9', kick: '停一下，想一想', type: 'pause', say: '估计快慢都设 4 Hz，风突然加大 6 m/s。谁最先把风估出来？', small: 1, toc: '谁最先把风估出来？',
        sub: '四个选项：A 积分；B 扰动观测器；C ESO；D 三个一样快。提示：积分要等位置先偏；ESO 的估计相当于三节低通串起来（@{cousin}）。',
        think: { a: 'B：扰动观测器。', why: `观测器只有一节低通，约 ${f2(TAU4)} s 到 63%；ESO 相当于三节，约 ${f2(ESO63)} s，慢一点但更平滑；积分要等飞机被吹偏，要好几秒（${f1(INT63)} s）。下一幕自己吹一阵突风看看。` },
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, spin: 1 },
        more: [{ t: '三种估计追上风力的快慢（同一个模型，没有噪声）', mount: el => { el.innerHTML = K.fig(figStepAll(), `风在第 1 秒吹起，三种方法都设 4 Hz（积分 K<sub>i</sub> = 1.5）。到 63% 的时间：观测器 ${f2(DOB63)} s，ESO ${f2(ESO63S)} s，积分 ${f1(INT63)} s。`); } }] },
      { id: 'wind4', kick: '动手', type: 'demo', place: 'plate', say: '四架一样的飞机，同一阵风，只有扰动估计不同。', small: 1, toc: '动手：四种方法同场抗风',
        task: '<ol><li>点“来一阵突风”：看右下图里三条估计线谁先追上红色虚线（真实风力）。</li><li>把“估计快慢”拉到 20 Hz 以上，等两秒：看两个“抖动”格变红。</li><li>阵风选“无”，等 10 秒：比较积分和另外两种的误差。</li></ol>',
        mount: wind4 },

      /* ---------- 快了就抖 ---------- */
      { sec: '快了就抖', id: 'jit', kick: '代价', say: '估得快，噪声也一起进来，指令跟着抖。', toc: '估得越快越抖',
        sub: '<b>指令抖动</b>：控制器给出的倾斜角指令每秒变化多少（°/s）。取的是“<b>均方根</b>”：先平方、再平均、再开方，相当于抖动的典型大小。太抖的指令会让电机发热、机身振动，所以比较方法时，误差和抖动要一起看。',
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, spin: 1 },
        beats: [{ at: 0.5, set: { roll: -3 }, dur: 0.12 }, { at: 0.62, set: { roll: 2.5 }, dur: 0.12 }, { at: 0.74, set: { roll: -2 }, dur: 0.12 }, { at: 0.86, set: { roll: 1.5 }, dur: 0.12 }, { at: 0.98, set: { roll: 0 }, dur: 0.2 }] },
      { id: 'p10', kick: '停一下，想一想', type: 'pause', say: `观测器从 4 Hz 调到 15 Hz：误差 ${f2(J4[1])} → ${f2(J15[1])} cm。抖动会？`, small: 1, toc: '4 → 15 Hz：抖动会？',
        sub: `有阵风时。四个选项：A 基本不变；B 涨到约 ${f1(J15[2] / J4[2])} 倍；C 变小一半；D 降到 0。提示：截止频率高，放进来的噪声也多；噪声直接变成指令的抖动。`,
        think: { a: `B：${J4[2]} → ${J15[2]} °/s，约 ${f1(J15[2] / J4[2])} 倍。`, why: `误差只再降 ${f2(J4[1] - J15[1])} cm，抖动却涨了 ${f1(J15[2] / J4[2])} 倍。噪声没有被“估”掉，而是被更高的截止频率放了进来。` },
        st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, spin: 1 } },
      { id: 'gust', kick: '取舍', say: '有阵风：越往右越准，也越抖。', small: 1, toc: '有阵风：快 = 准 + 抖',
        fig: figTradeG, figCap: '每个点是演示模型飞 30 秒的结果。圆点 = 观测器，菱形 = ESO，旁边的数字是截止频率；蓝方块 = 积分。横轴：指令抖动（°/s），越右越抖；纵轴：平均位置误差（cm），越低越好。',
        cap: '<b>点一下</b>，看两个关键点。',
        beats: [
          { click: true, on: ['.m4d', '.m15'], focus: { t: '.m4d, .m15', label: '4 → 15 Hz' }, cap: `<b>观测器</b>：4 Hz → 15 Hz，误差 ${f2(J4[1])} → ${f2(J15[1])} cm，抖动 ${J4[2]} → ${J15[2]} °/s。越往右，误差降得越少，抖动涨得越多。` },
          { click: true, on: ['.m4e', '.m4d', '.mint'], focus: { t: '.m4e', label: 'ESO 4 Hz' }, cap: `<b>ESO</b>：同样 4 Hz，误差 ${f2(TG.eso[3][1])} cm，抖动只有 ${TG.eso[3][2]} °/s（它相当于三节低通，且本模型的位置估计偏乐观）。<b>积分</b>在阵风里误差 ${f2(TG.int[0])} cm，比两者都大。` }] },
      { id: 'steady', kick: '另一种风', say: '平稳的风里，积分反而最准。', toc: '平稳的风：积分最准',
        fig: figTradeS, figCap: '同样的图，风换成平稳的 8 m/s（没有阵风）。圆点 = 观测器，菱形 = ESO，蓝方块 = 积分。横轴：指令抖动（°/s）；纵轴：平均位置误差（cm）。',
        sub: `积分 <b>${f2(TS.int[0])} cm</b>，观测器 ${f2(TS.dob[3][1])} cm，ESO ${f2(TS.eso[3][1])} cm（都是 4 Hz）。风不变时，积分有足够的时间慢慢攒准，而且它不读加速度计，没有噪声放进来。这就是@{rw}那句“只有风平稳时，它才最准”。`,
        beats: [{ at: 0.8, on: ['.mint'], focus: { t: '.mint', label: '积分' } }],
        more: [{ t: '这两张图的局限', html: `<p>每个点是演示模型飞 30 秒的结果（加速度计噪声 1 m/s²，同一个随机种子）。点来自二维简化模型，加速度测量只有白噪声，没有零偏和延迟；ESO 读的位置估计在本模型里偏乐观（每约 1 秒被纠正一次）。噪声更大或有延迟时，截止频率太高甚至会让误差变大。同样抖动下 ESO 更准，主要因为它相当于三节低通（@{cousin}）。所以这两张图只说明“有取舍”和“平稳风里积分可以赢”，不能推出某种方法绝对更好。</p>` }] },

      /* ---------- 前后章与真实系统 ---------- */
      { sec: '前后章与真实系统', id: 'rel', kick: '和前后章的关系', say: '积分是最慢的 d̂；估出的 d̂ 还能送进别的控制器。', small: 1, toc: '和其他章的关系',
        fig: figRel, figCap: '中间亮框是本章；蓝框是其他章；顶上是下一章。箭头 = 谁的东西送到哪里。',
        cap: '<b>点一下</b>，看本章接着谁、送给谁。',
        beats: [
          { click: true, on: ['.rin'], focus: { t: '.rin', label: '来自' }, cap: '<b>来自</b>：第 7 章的积分就是最慢的一种 d̂；第 5 章的状态估计给出带噪声的加速度、位置。' },
          { click: true, on: ['.rout'], focus: { t: '.rout', label: '送给' }, cap: '<b>送给</b>：第 12 章的期望力 F 里减掉 d̂；第 16 章 MPC 把 d̂ 放进预测模型；第 17 章机械臂的力也能当扰动来估。' },
          { click: true, on: ['.rnext'], focus: { t: '.rnext', label: '下一章' }, cap: '<b>下一章（第 15 章）换思路</b>：INDI（增量非线性动态逆）直接用测到的推力和加速度算“还差多少”；MRAC（模型参考自适应控制）和 L1 自适应控制边飞边改模型参数。这一章先不展开。' }] },
      { id: 'px4', kick: '在真实飞控里', say: 'PX4 主要靠积分抗风；更快的估计器要自己在外环加。', small: 1, toc: 'PX4 里的抗扰',
        fig: img('px4_mc_control_arch.jpg', 'PX4 多旋翼级联控制结构图', '图：PX4 User Guide，CC BY 4.0', 640), figCap: 'PX4 官方文档里的多旋翼控制结构（英文原图），从左往右：位置 → 速度 → 姿态 → 角速度。速度环和角速度环里的积分就是它的抗扰手段。',
        sub: '<b>外环</b>：管位置和速度、算出想要的力的那一层（第 8 章）。<b>CTBR</b>：机载电脑只给 PX4 发总推力和机身角速度的接口（第 6 章），外环可以完全自己写，观测器、ESO 就加在这里。',
        st: { cam: 'hero' },
        more: [{ t: 'PX4 里和抗扰有关的参数（v1.18 默认值）', html: `<div class="tblwrap"><table class="tbl">
<tr><th>参数</th><th>默认</th><th>作用</th></tr>
<tr><td class="mono">MPC_XY_VEL_I_ACC</td><td>0.4</td><td>水平速度环的积分增益：持续的风靠它顶住（第 8 章的级联里每环一个积分）</td></tr>
<tr><td class="mono">MPC_Z_VEL_I_ACC</td><td>2.0</td><td>竖直速度环的积分：补偿悬停推力估不准、电压下降</td></tr>
<tr><td class="mono">MC_ROLLRATE_I</td><td>0.2</td><td>横滚角速度环积分（俯仰、偏航各有一个），限幅 <span class="mono">MC_RR_INT_LIM</span> 0.3：补偿重心偏、电机不一致</td></tr>
<tr><td class="mono">HTE_*</td><td>—</td><td>悬停推力估计器（mc_hover_thrust_estimator）：用竖直加速度在线估计“悬停要多少油门”，其实就是一个小观测器</td></tr>
</table></div>
<p>我们没有在原版 PX4 多旋翼控制里找到 ESO/ADRC、INDI 或 L1 模式（未逐一核实所有版本）。数值取自 PX4 v1.18 源码里的参数定义（mc_pos_control、mc_rate_control 的 yaml）。</p>` },
          { t: K.ours('', '论文里的对比（Neural-Fly 风洞实验）'),
            html: K.ours('',
              `<p>O'Connell 等（2022，Science Robotics）在 Caltech 风洞里飞 8 字（2.6 kg 四旋翼，原版 PX4 姿态环，外环 50 Hz）：12.1 m/s 风中位置 RMS 误差，只用非线性（积分）控制器 23.9 cm，几种“直接估外力”的方法 9.4–22.7 cm（具体是哪几种，第 15 章再讲）。强风里，用加速度“直接看见”外力的方法明显好于只靠积分。但不同论文的绝对数字（平台、风洞、指标）不能直接比较。</p>`) }] },
      { id: 'px4b', kick: '原版 PX4 里', say: '和抗扰有关的，有这四样。', toc: 'PX4：四样东西',
        sub: '四格依次亮起。参数名的意思和默认值在上一幕的“深入”里。',
        chips: [{ t: '速度环积分', s: 'MPC_XY_VEL_I_ACC = 0.4：持续的风靠它顶住' }, { t: '悬停推力估计器', s: '用竖直加速度估“悬停要多少油门”：一个小观测器' },
          { t: '没有观测器、ESO', s: '要在机载电脑的外环（CTBR 之上）自己加' }, { t: '强风里', s: '风洞实验：直接估外力的方法好于只靠积分（第 15 章）' }],
        chipCols: 2,
        st: { cam: 'hero', rot: 0.3, totA: 1, spin: 1 },
        beats: [{ at: 0.5, chip: 0 }, { at: 1.3, chip: 1 }, { at: 2.1, chip: 2 }, { at: 2.9, chip: 3 }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '风一直稳定地吹，只用 PD 控制器悬停，会怎样？',
        o: ['完全不受影响', '被吹偏一个固定的距离，一直回不去', '越吹越远直到飞走', '会翻'], a: 1,
        e: `PD 的力和误差成正比，风力要靠“误差 × K<sub>p</sub>”去抵消，所以必须偏一段才有足够的力（8 m/s 的风要偏约 ${f0(OFF * 100)} cm）。容易选的“越吹越远”不对：偏到这个距离，PD 的力正好等于风力，就停住了。加积分能消掉这段偏差，但要几秒。`,
        w: { 0: `PD 要靠误差才出力：没有偏，就没有顶风的力，所以一定会被吹偏（约 ${f0(OFF * 100)} cm）。`, 2: '偏得越多，PD 顶回去的力越大；偏到力和风力相等时就停住了，不会一直远去。', 3: `${f2(FW)} N 的风只有重量的 ${f0(FW / W * 100)}%，飞机迎风歪 ${f1(TILT)}° 就顶住了，远没到翻的程度。` },
        h: 'PD 的力和误差成正比。没有误差，哪来的力？（@{offset}）', st: Object.assign({ cam: 'rearW', cfol: 0, rot: 0.3, totA: 1, wind: 1, wf: 1, tgA: 1, y: OFF }, LEAN), link: lean },
      { type: 'quiz', q: `飞机 ${M} kg，推力竖直（倾角 0°），测到水平加速度 ${f2(AX)} m/s²。观测器（滤波前）估出的水平扰动是多少？`,
        o: ['0 N', `${f2(AX)} N`, `约 ${f2(FW)} N`, `${f1(W)} N`], a: 2,
        e: `合力 = ${M} × ${f2(AX)} ≈ ${f2(FW)} N；推力的水平分量 = 0。差出来的 ${f2(FW)} N 就是扰动。容易选的 ${f2(AX)} N：那是加速度，还要乘质量才是力。`,
        w: { 0: '0 N 是推力的水平分量（已知的力）；测到的合力不是 0，差出来的才是扰动。', 1: `${f2(AX)} 是加速度（m/s²），还要乘质量 ${M} kg 才是力。`, 3: `${f1(W)} N 是悬停推力（= 重力），是竖直方向的，和水平扰动无关。` },
        h: '牛顿第二定律：测到的合力（质量 × 加速度）减去已知的力（@{w3}）。', st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1, maA: 1 } },
      { type: 'quiz', q: 'ESO 名字里的“扩张”指什么？', o: ['把飞机的尺寸做大', '在状态（位置、速度）之外多加一栏“总扰动”一起估', '多装几个传感器', '把控制器的增益放大'], a: 1,
        e: '扩张的是状态：除了位置和速度，再多估一栏“所有说不清的力合起来”，估出来直接从控制力里减掉。它不需要新传感器，只用位置测量和自己发的指令。容易选的“把增益放大”不对：增益由一个快慢旋钮定，和“扩张”无关；扩张说的是多估一个量。',
        w: { 0: '“扩张”说的是算法里多估一个量，和飞机的尺寸无关。', 2: 'ESO 不需要新传感器：它只用位置测量和自己发的指令。', 3: '增益由快慢旋钮 ω<sub>o</sub> 定，和“扩张”无关；扩张说的是多估一个量。' },
        h: '回想@{eso}的“多开一栏”。', st: { cam: 'hero', rot: 0.3, totA: 1 } },
      { type: 'quiz', q: '和扰动观测器相比，ESO 必须用到的测量是？', o: ['风速计', '只要位置测量，和自己发出的指令', '每个电机的转速', '必须先知道风的模型'], a: 1,
        e: 'ESO 用模型从指令推出位置，再和测到的位置比，对不上的部分记到总扰动上。扰动观测器才需要加速度计。两者都不需要风的模型，这正是“把不知道的都算一个”的好处。容易选的“必须先知道风的模型”说反了：ESO 恰恰不需要。',
        w: { 0: '飞机上没有风速计；ESO 也不需要，它把风算进“总扰动”里一起估。', 2: '电机转速不是 ESO 的输入；它只用位置测量和自己发的指令。', 3: '说反了：ESO 不需要风的模型，所有说不清的力都合成一个“总扰动”。' },
        h: 'ESO 的框图里，从外面进来的只有两个箭头（@{esofig}）。', st: { cam: 'hero', rot: 0.3, totA: 1 } },
      { type: 'quiz', q: '同样设 4 Hz，演示里 ESO 的指令比观测器平滑得多，主要原因是？', o: ['ESO 用了更好的传感器', 'ESO 的估计相当于三节低通串联：更平滑，也更慢', 'ESO 不需要知道质量', '只是随机噪声的运气'], a: 1,
        e: `把观测器也换成三节 4 Hz 低通，抖动 ${TG.dob3[2]} °/s，和 ESO 的 ${TG.eso[3][2]} °/s 几乎一样，说明差别来自滤波器节数。代价是慢：63% 要 ${f2(ESO63)} s，一节只要 ${f2(TAU4)} s。容易选的“运气”不对：所有方法用的是同一串噪声，比较是公平的。`,
        w: { 0: 'ESO 读的是位置，不是更好的传感器；差别来自滤波器的节数。', 2: '质量两者都要用（把加速度换成力）；这和平滑与否无关。', 3: '所有方法用的是同一串噪声，比较是公平的；把观测器换成三节低通，抖动就和 ESO 几乎一样。' },
        h: '@{cousin}：滤波器串了几节？', st: { cam: 'hero', rot: 0.3, totA: 1 } },
      { type: 'quiz', q: '把观测器的截止频率从 4 Hz 调到 15 Hz，会怎样？', o: ['误差变大，指令更平滑', '反应更快、误差略小，但指令明显更抖', '没有任何变化', '飞机马上会翻'], a: 1,
        e: `演示模型里误差 ${f2(J4[1])} → ${f2(J15[1])} cm，抖动 ${J4[2]} → ${J15[2]} °/s。截止频率高，变化快的风能放进来，噪声也一起放进来。噪声更大或有延迟时，截止频率太高甚至会让误差变大。容易选的“误差变大，指令更平滑”正好反了：截止频率高 = 放进来的东西更多、更快，所以更抖。`,
        w: { 0: '正好反了：截止频率高 = 放进来的东西更多、更快，所以更抖，误差略小。', 2: `变化很明显：抖动从 ${J4[2]} 涨到 ${J15[2]} °/s。`, 3: '演示里不会翻：只是指令更抖、电机更累。' },
        h: '截止频率越高，放进来的噪声越多（@{gust}）。', st: { cam: 'rear', rot: 0.3, totA: 1, wind: 1, wf: 1 } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 14 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>扰动 = 控制器不知道的力</b>：风、机械臂、近地气流、电压下降；只能从“动作和预期不符”里反推。', `<b>积分要等，观测器和 ESO 直接估</b>：观测器看加速度、ESO 看位置，都是“估出总扰动再减掉”的近亲；4 Hz 时 ${f2(TAU4)} s / ${f2(ESO63)} s 就跟上，积分要 ${f1(INT63)} s。`, '<b>估得越快越抖</b>：截止频率（ESO 的 ω<sub>o</sub>）是速度和噪声的取舍；平稳的风里积分反而最准。'],
        st: Object.assign({ cam: 'wide', caz: PI + 0.6, rot: 0, totA: 1, wind: 1, wf: 1, lab: 0, spin: 1 }, LEAN), link: lean,
        beats: [{ at: 0.2, set: { caz: PI - 0.3 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>W.-H. Chen, J. Yang, L. Guo, S. Li, 2016. Disturbance-Observer-Based Control and Related Methods — An Overview. <i>IEEE Transactions on Industrial Electronics</i> 63(2):1083–1095. —— 扰动观测器、ESO 等方法的综述。</li>
<li>韩京清, 1995. 一类不确定对象的扩张状态观测器. <i>控制与决策</i> 10(1):85–88. —— ESO 的最早提出。</li>
<li>韩京清, 1998. 自抗扰控制器及其应用. <i>控制与决策</i> 13(1):19–23. —— ADRC（跟踪微分器 + ESO + 非线性反馈）。</li>
<li>J. Han, 2009. From PID to Active Disturbance Rejection Control. <i>IEEE Transactions on Industrial Electronics</i> 56(3):900–906. —— ADRC 的英文总结，适合入门。</li>
<li>Z. Gao, 2003. Scaling and Bandwidth-Parameterization Based Controller Tuning. <i>Proceedings of the American Control Conference</i>, pp. 4989–4996. —— 线性 ESO 和“两个带宽旋钮”的调参法。</li>
<li>M. O'Connell, G. Shi, X. Shi, K. Azizzadenesheli, A. Anandkumar, Y. Yue, S.-J. Chung, 2022. Neural-Fly Enables Rapid Learning for Agile Flight in Strong Winds. <i>Science Robotics</i> 7(66):eabm6597. —— 风洞里各种抗风方法的对比（第 15 章细讲）。</li></ul>
<p><b>图片与模型来源：</b>X500 三维模型：PX4-gazebo-models，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。${K.ours('', '')}PX4 多旋翼控制结构图：PX4 User Guide，CC BY 4.0，未修改。公式排版：KaTeX（MIT）。其余图都是本课程自己画的。</p>` }] },
    ],
  });
})();

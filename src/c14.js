/* Chapter 14 · 抗干扰：积分、扰动观测器、ESO/ADRC (revised 2026-12-01 from the former chapter 11; INDI / L1 moved to chapter 15).
   The demo model (K._c14) is defined outside render so tests_basics/c14/numbers.js can recompute every number in node.
   Modes 'indi' and 'l1' are kept in the model (not shown in this chapter) so chapter 15 can reuse the same wind world. */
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
  /* one vehicle + one estimator; mode 'pd' | 'int' | 'dob' | 'dob3' | 'eso' (| 'indi' | 'l1' for chapter 15);
     est = its current estimate of the wind force (N, +x) */
  class Agent {
    constructor(mode) { this.mode = mode; this.q = new K.Quad({ x: 0, z: 2 }); this.reset(); }
    reset() {
      this.q.reset(0, 2); this.Ix = this.Iz = 0; this.d = [0, 0]; this.Ff = [0, M * K.g]; this.af = [0, 0]; this.vh = [0, 0]; this.sl = [0, 0];
      this.z = [[0, 0, 0], [2, 0, 0]]; this.c3 = [[0, 0, 0], [0, 0, 0]];
      this.Tc = M * K.g; this.prev = 0; this.rate = 0; this.est = 0;
    }
    /* one tick: wind force Fw (N, +x), accelerometer error na [x, z] (m/s^2), velocity-estimate error nv (m/s),
       cutoff fc (Hz; the ESO uses wo = 2 pi fc), position-estimate error np (m) */
    step(h, Fw, na, nv, fc, np) {
      const q = this.q, m = M, g = K.g, md = this.mode, al = lpa(fc, h);
      const ex = -q.x, ez = 2 - q.z, adx = KP * ex - KD * q.vx, adz = KP * ez - KD * q.vz;   /* the wanted acceleration (PD) */
      const axm = q.ax + na[0], azm = q.az + na[1];      /* accelerometer reading converted to acceleration (gravity added back) */
      let Fx = m * adx, Fz = m * (g + adz);
      if (md === 'int') {
        this.Ix = K.clamp(this.Ix + ex * h, -6, 6); this.Iz = K.clamp(this.Iz + ez * h, -6, 6);
        Fx += m * KI * this.Ix; Fz += m * KI * this.Iz; this.est = -m * KI * this.Ix;
      } else if (md === 'dob' || md === 'dob3') {   /* known force = the thrust it commanded (no actuator feedback), along the measured attitude */
        const r = [m * axm - this.Tc * Math.sin(q.th), m * (azm + g) - this.Tc * Math.cos(q.th)];
        for (let i = 0; i < 2; i++) {
          if (md === 'dob') this.d[i] += (r[i] - this.d[i]) * al;
          else { const c = this.c3[i]; c[0] += (r[i] - c[0]) * al; c[1] += (c[0] - c[1]) * al; c[2] += (c[1] - c[2]) * al; this.d[i] = c[2]; }
        }
        Fx -= this.d[0]; Fz -= this.d[1]; this.est = this.d[0];
      } else if (md === 'eso') {   /* linear ESO per axis on the measured position; input = the commanded acceleration */
        const wo = 2 * Math.PI * fc, [b1, b2, b3] = esoGains(wo), y = [q.x + np[0], q.z + np[1]];
        const u = [this.Tc * Math.sin(q.th) / m, this.Tc * Math.cos(q.th) / m - g];
        for (let i = 0; i < 2; i++) {
          const z = this.z[i], e = y[i] - z[0];
          z[0] += h * (z[1] + b1 * e); z[1] += h * (z[2] + u[i] + b2 * e); z[2] += h * (b3 * e);
        }
        Fx -= m * this.z[0][2]; Fz -= m * this.z[1][2]; this.est = m * this.z[0][2];
      } else if (md === 'indi') {  /* (chapter 15) filtered measured thrust + m (wanted a - filtered measured a), same filter */
        const Tx = q.T * Math.sin(q.th), Tz = q.T * Math.cos(q.th);
        this.Ff[0] += (Tx - this.Ff[0]) * al; this.Ff[1] += (Tz - this.Ff[1]) * al;
        this.af[0] += (axm - this.af[0]) * al; this.af[1] += (azm - this.af[1]) * al;
        Fx = this.Ff[0] + m * (adx - this.af[0]); Fz = this.Ff[1] + m * (adz - this.af[1]);
        this.est = m * this.af[0] - this.Ff[0];
      } else if (md === 'l1') {    /* (chapter 15) velocity predictor + piecewise-constant adaptation + low-pass C(s) at fc */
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
  /* shared wind + sensor noise: every method sees the same sequence */
  class World {
    constructor(seed, live) { this.live = live; if (!live) { this.Rg = gauss(rng(seed)); this.Rn = gauss(rng(seed + 99)); } this.t = 0; this.ou = 0; this.nv = [0, 0]; this.np = [0, 0]; this.vw = 0; }
    reset() { this.t = 0; this.ou = 0; this.nv = [0, 0]; this.np = [0, 0]; }
    /* o: {wind, gust, noise, stepAt, extra, extraAt, extraDur} */
    tick(h, o) {
      const rg = this.live ? K.randn : this.Rg, rn = this.live ? K.randn : this.Rn;
      this.t += h;
      this.ou += -this.ou * h / 1.5 + Math.sqrt(2 * h / 1.5) * rg();
      let vw = o.wind * (1 + (o.gust ? 0.3 * this.ou + 0.25 * Math.sin(2 * Math.PI * this.t / 3.7) : 0));
      if (o.stepAt != null && this.t < o.stepAt) vw = 0;
      if (o.extraAt != null && this.t >= o.extraAt && this.t < o.extraAt + o.extraDur) vw += o.extra;
      this.vw = vw;
      const s = o.noise === false ? 0 : NOISE, na = [s * rn(), s * rn()];
      /* velocity estimate = integrated accel error, position estimate = integrated velocity error; each corrected over ~1 s */
      for (let i = 0; i < 2; i++) { this.nv[i] += (na[i] - this.nv[i] / TAUV) * h; this.np[i] += (this.nv[i] - this.np[i] / TAUV) * h; }
      return { na, nv: this.nv.slice(), np: this.np.slice() };
    }
  }
  const windF = (vw, vx) => { const r = vw - vx; return CW * r * Math.abs(r); };
  /* offline side-by-side run; returns per method: mean error (cm, after t0), jitter (deg/s), peak x (cm), trace [t, x cm, est N, true N] */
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
  /* trade-off points, computed offline with run() (30 s, seed 1, noise on, wind 8 m/s; tests_basics/c14/numbers.js checks them):
     dob / eso: [fc Hz, error cm, jitter deg/s]; pd / int: [error, jitter]; dob3: the observer with three low-pass stages at 4 Hz */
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

K.add({ id: 'c14', num: 14, title: '抗干扰：积分、扰动观测器、ESO/ADRC', sub: '风、载荷、机械臂带来的看不见的力：先估出来，再抵消掉', render(el) {
const S = K.S, Z = K._c14, M = Z.M, H = Z.H;
const f1 = (v, d) => (+v).toFixed(d == null ? 2 : d);
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const pop = (svg, d) => `<g class="pop" style="--d:${d}s">${svg}</g>`;
const ln = (x1, y1, x2, y2, c, o) => { o = o || {};
  return `<line x1="${(+x1).toFixed(1)}" y1="${(+y1).toFixed(1)}" x2="${(+x2).toFixed(1)}" y2="${(+y2).toFixed(1)}" pathLength="1" class="sv-l-${c}${o.draw === false ? '' : ' draw'}${o.cls ? ' ' + o.cls : ''}"${o.dash ? ' stroke-dasharray="5 4"' : ''} style="--d:${o.d || 0.3}s${o.w ? ';stroke-width:' + o.w : ''}" marker-end="url(#AH-${c})"/>`; };
const pl = (pts, c, o) => { o = o || {};
  return `<polyline points="${pts.map(p => p.join(',')).join(' ')}" pathLength="1" class="sv-l-${c} draw${o.cls ? ' ' + o.cls : ''}"${o.dash ? ' stroke-dasharray="5 4"' : ''} style="fill:none;--d:${o.d || 0.3}s${o.w ? ';stroke-width:' + o.w : ''}" marker-end="url(#AH-${c})"/>`; };
const glowSvg = s => s.replace(/<polyline points="([^"]*)" class="sv-l-(acc|b|soft|warn)"( stroke-dasharray="6 4")?\/>/g, (m, p, c, d) => d ? `<polyline points="${p}" class="sv-l-${c}"${d} style="stroke-width:1.6"/>` : `<polyline points="${p}" pathLength="1" class="sv-l-${c} trace draw" style="--d:.3s"/>`);
const glowStatic = s => s.replace(/<polyline points="([^"]*)" class="sv-l-(acc|b|soft|warn)"\/>/g, (m, p, c) => `<polyline points="${p}" class="sv-l-${c} trace"/>`);
const tex = s => K.tex ? K.tex(s, { display: true }) : s;
const stage = (sel, o) => K.stage ? K.stage(el.querySelector(sel), o) : (el.querySelector(sel).innerHTML = K.fig(o.svg, ''));
const range = (a, b, st) => { const r = []; for (let v = a; v <= b + 1e-9; v += st) r.push(v); return r; };
const gl = html => `<p class="c14-gl">${html}</p>`;            /* visible "名词" box: every new term explained where it first appears */

/* ---------- walkthrough numbers: hover, an 8 m/s wind arrives; observer at 4 Hz, updated every 2 ms ---------- */
const W = M * K.g, FW = Z.CW * 8 * 8, AX = FW / M, A4 = Z.lpa(4, H), A30 = Z.lpa(30, H), D1 = A4 * FW, D20 = FW * (1 - Math.pow(1 - A4, 20));
const SD = f => M * Z.NOISE * Math.sqrt(Z.lpa(f, H) / (2 - Z.lpa(f, H)));
const TILT = K.deg(Math.atan2(FW, W)), OFF = FW / (M * Z.KP);
/* ESO walkthrough (continuous-time theory; the sim agrees, see numbers.js): wo = 2 pi 4 Hz, constant disturbance f = FW / m */
const WO = 2 * Math.PI * 4, [B1, B2, B3] = Z.esoGains(WO), TAU4 = 1 / WO;
const eT = t => AX * t * t * Math.exp(-WO * t) / 2, z3T = t => AX * Z.esoStep(WO * t);
const X63 = (() => { let a = 0, b = 10; for (let i = 0; i < 60; i++) { const c = (a + b) / 2; if (Z.esoStep(c) < 1 - Math.exp(-1)) a = c; else b = c; } return a; })();
const ESO63 = X63 / WO, TPK = 2 / WO;
const WC = 1.5, KPC = WC * WC, KDC = 2 * WC;            /* ADRC example: controller bandwidth 1.5 rad/s (Kd = 3, like the demo PD) */

/* ---------- the wind step (8 m/s from t = 1 s, steady, NO noise): PD / integral / observer; computed once ---------- */
const STEP = Z.run(['pd', 'int', 'dob'], { wind: 8, gust: false, noise: false, T: 10, fc: 4, stepAt: 1, t0: 0, every: 5 });
const t63 = r => { const p = r.tr.find(q => q[0] > 1 && q[2] >= 0.632 * FW); return p ? p[0] - 1 : NaN; };
const INT63 = t63(STEP[1]), DOB63 = t63(STEP[2]);
function figStep(which, w, h) {
  const ser = [{ pts: STEP[0].tr.map(p => [p[0], p[1]]), c: 'soft', dash: 1, label: '只用 PD' }];
  if (which > 0) ser.push({ pts: STEP[1].tr.map(p => [p[0], p[1]]), c: 'b', label: 'PD + 积分' });
  if (which > 1) ser.push({ pts: STEP[2].tr.map(p => [p[0], p[1]]), c: 'acc', label: 'PD + 观测器' });
  return S.svg(w, h, glowSvg(S.plot(0, 0, w, h, { title: '被吹偏的距离（cm），风在第 1 秒吹起', x: [0, 10], y: [-10, 55], xu: ' s', yt: [0, 20, 40], series: ser })) +
    (which === 0 ? pop(S.text(w - 20, 60, `停在 ${f1(OFF * 100, 0)} cm，回不去`, 'sv-n', 'end'), 0.9) : ''), '风突然吹起时的偏离');
}

/* ---------- page 1: the forces the controller knows / does not know (staged) ---------- */
const QX = 150, QY = 150;
const figForces = S.svg(460, 300,
  S.quad(QX, QY, 0, 70, {}) +
  g('k-T', ln(QX, QY - 14, QX, 46, 'acc', { w: 3.5 }) + S.text(QX + 10, 52, '推力 T（知道）', 'sv-s acc', 'start')) +
  g('k-W', ln(QX, QY + 12, QX, 222, 'ink', { w: 3 }) + S.text(QX - 10, 216, '重力 mg（知道）', 'sv-s', 'end')) +
  g('u-w', [118, 140, 162].map((y, i) => ln(8, y, 58, y, 'bad', { w: 2.5, d: 0.2 + 0.1 * i })).join('') + S.text(8, 108, '风', 'sv-nb', 'start')) +
  g('u-a', `<polyline points="${QX + 6},${QY + 8} ${QX + 30},${QY + 48} ${QX + 64},${QY + 60}" class="sv-l-ink" style="fill:none;stroke-width:3"/><circle cx="${QX + 66}" cy="${QY + 60}" r="6" class="sv-fill-ink"/>` +
    `<path d="M${QX + 86} ${QY + 34} A34 34 0 0 1 ${QX + 80} ${QY + 78}" pathLength="1" class="sv-l-bad draw" style="fill:none;stroke-width:2.5" marker-end="url(#AH-bad)"/>` + S.text(QX + 90, QY + 40, '机械臂甩', 'sv-s bad', 'start')) +
  g('u-g', `<line x1="40" y1="282" x2="260" y2="282" class="sv-l-ink" style="stroke-width:3"/>` + [70, 110, 190, 230].map(x => ln(x, 276, x, 252, 'bad', { w: 2 })).join('') + S.text(150, 270, '贴地 / 贴顶的气流', 'sv-s bad')) +
  g('u-v', `<rect x="300" y="200" width="40" height="22" rx="3" class="sv-box"/><rect x="304" y="204" width="12" height="14" class="sv-fill-bad"/><rect x="340" y="206" width="4" height="10" class="sv-fill-ink"/>` + S.text(350, 216, '电压下降', 'sv-s bad', 'start')) +
  g('ledger', `<rect x="290" y="20" width="164" height="150" rx="8" class="sv-box"/>` + S.text(372, 44, '控制器的账本', 'sv-t') +
    S.text(302, 74, '✓ 推力 T', 'sv-s acc', 'start') + S.text(302, 98, '✓ 重力 mg', 'sv-s', 'start') + S.text(302, 130, '✗ 其余所有力', 'sv-s bad', 'start') + S.text(302, 152, '合起来记作 d', 'sv-nb', 'start')) +
  g('res', `<rect x="290" y="236" width="164" height="46" rx="8" class="sv-box"/>` + S.text(372, 256, `只用 PD：8 m/s 风`, 'sv-s') + S.text(372, 275, `偏 ${f1(OFF * 100, 0)} cm 才顶得住`, 'sv-nb')),
  '控制器只知道推力和重力；风、机械臂、近地气流、电压下降都看不见');

/* ---------- page 2: integral — estimate source = the position error ---------- */
const figInt = S.svg(460, 250,
  g('n-ref', S.box(6, 30, 78, 46, '目标', '悬停点')) +
  `<circle cx="112" cy="53" r="13" class="sv-box"/>` + S.text(112, 58, '−', 'sv-t') +
  ln(84, 53, 97, 53, 'soft', { cls: 'a1' }) +
  ln(125, 53, 162, 53, 'acc', { cls: 'a-e' }) + S.text(142, 46, 'e', 'sv-nb') +
  g('n-pd', S.box(164, 30, 86, 46, 'PD', '比例 + 微分')) +
  g('n-int', S.box(164, 112, 86, 50, '∫ 积分', '累加 e', 'hl')) +
  pl([[142, 53], [142, 137], [162, 137]], 'acc', { cls: 'a-ei' }) +
  `<circle cx="286" cy="53" r="13" class="sv-box"/>` + S.text(286, 58, '+', 'sv-t') +
  ln(250, 53, 271, 53, 'soft', { cls: 'a-pd' }) +
  pl([[250, 137], [286, 137], [286, 68]], 'b', { cls: 'a-i' }) +
  ln(299, 53, 336, 53, 'soft', { cls: 'a-f' }) + S.text(318, 46, 'F', 'sv-s') +
  g('n-plane', S.box(338, 30, 110, 46, '飞机', '加速度 → 位置')) +
  g('a-wind', ln(393, 2, 393, 28, 'bad', { w: 2.5 }) + S.text(400, 14, '风 d', 'sv-s bad', 'start')) +
  pl([[448, 53], [456, 53], [456, 222], [112, 222], [112, 68]], 'soft', { cls: 'a-fb', dash: 1 }) + S.text(284, 240, '测到的位置', 'sv-s') +
  pop(S.text(207, 190, '估计来自：位置误差 e', 'sv-nb'), 0.8),
  '积分：误差一直在，就一直加力');

/* ---------- page 3: disturbance observer — estimate source = the accelerometer ---------- */
const figDob = S.svg(460, 290,
  g('n-imu', S.box(30, 20, 112, 50, '加速度计', '测到 a')) +
  g('n-known', S.box(30, 104, 112, 50, '已知的力', '推力 + 重力')) +
  g('n-diff', S.box(176, 60, 120, 54, 'm·a − 已知', '= 没解释掉的力', 'hl')) +
  g('n-lpf', S.box(334, 60, 120, 54, '低通滤波', '截止频率 fc')) +
  g('n-ctl', S.box(334, 196, 120, 50, '控制器', 'F − d̂')) +
  g('n-plane', S.box(176, 196, 120, 50, '飞机', '')) +
  ln(142, 45, 174, 76, 'acc', { cls: 'a-imu' }) + ln(142, 129, 174, 100, 'soft', { cls: 'a-kn' }) +
  ln(296, 87, 332, 87, 'acc', { cls: 'a-df' }) +
  ln(394, 114, 394, 194, 'acc', { cls: 'a-dh' }) + S.text(402, 160, 'd̂', 'sv-nb', 'start') +
  ln(334, 221, 298, 221, 'soft', { cls: 'a-cp' }) +
  g('a-wind', ln(236, 288, 236, 248, 'bad', { w: 2.5, cls: 'a-w' }) + S.text(244, 280, '风 d', 'sv-s bad', 'start')) +
  pl([[176, 221], [14, 221], [14, 45], [28, 45]], 'soft', { cls: 'a-fb', dash: 1 }) + S.text(95, 240, '真实运动', 'sv-s') +
  pop(S.text(236, 170, '估计来自：加速度计', 'sv-nb'), 0.8),
  '扰动观测器：测到的加速度 × 质量，减去已知的力，滤波后就是 d̂');

/* ---------- page 5: ESO — model chain z1 <- z2 <- z3, corrected by e = y - z1 ---------- */
const figEso = S.svg(460, 300,
  g('n-cmd', S.box(6, 20, 124, 50, '指令加速度 u', '自己发的推力 ÷ m')) +
  g('n-meas', S.box(6, 214, 124, 50, '测到的位置 y', '来自状态估计')) +
  g('n-z3', S.box(170, 20, 120, 50, '总扰动 ẑ₃', '新加的一栏', 'hl')) +
  g('n-z2', S.box(170, 110, 120, 50, '速度 ẑ₂', '')) +
  g('n-z1', S.box(170, 200, 120, 50, '位置 ẑ₁', '')) +
  g('n-err', S.box(336, 140, 118, 50, '对不上 e', 'e = y − ẑ₁')) +
  g('n-ctl', S.box(336, 20, 118, 50, '控制力', '减掉 m·ẑ₃')) +
  ln(230, 70, 230, 108, 'soft', { cls: 'a-32' }) + ln(230, 160, 230, 198, 'soft', { cls: 'a-21' }) +
  pl([[68, 70], [68, 135], [168, 135]], 'soft', { cls: 'a-u' }) + S.text(76, 128, 'u', 'sv-nb', 'start') +
  ln(290, 238, 360, 192, 'soft', { cls: 'a-z1' }) +
  pl([[130, 278], [420, 278], [420, 192]], 'acc', { cls: 'a-y' }) +
  ln(336, 152, 292, 58, 'warn', { cls: 'a-b3' }) + S.text(318, 96, 'β₃', 'sv-s warn', 'start') +
  ln(336, 165, 292, 135, 'warn', { cls: 'a-b2' }) + S.text(312, 142, 'β₂', 'sv-s warn', 'start') +
  ln(336, 178, 292, 212, 'warn', { cls: 'a-b1' }) + S.text(312, 214, 'β₁', 'sv-s warn', 'start') +
  ln(290, 32, 334, 32, 'acc', { cls: 'a-out' }) +
  pop(S.text(275, 296, '只用：位置测量 + 自己发的指令', 'sv-nb'), 0.8),
  'ESO：按模型推算位置、速度和总扰动，用位置对不上的部分去修正这三栏');

/* ---------- page 7: DOB vs ESO (close cousins) ---------- */
const chain = (y, c, items, cls) => g(cls, items.map(([x, w, t, s, hl], i) => S.box(x, y, w, 46, t, s, hl ? 'hl' : '') +
  (i < items.length - 1 ? ln(x + w, y + 23, items[i + 1][0] - 2, y + 23, c, { d: 0.2 + 0.1 * i }) : '')).join(''));
const figCousin = S.svg(820, 250,
  S.text(0, 18, '扰动观测器（第 3 页）', 'sv-t acc', 'start') +
  chain(28, 'acc', [[0, 96, '加速度计', 'm·a'], [118, 96, '− 已知的力', '推力 + 重力'], [236, 70, '低通', '1 节', 1]], 'r-dob') +
  S.text(330, 56, 'd̂', 'sv-nb', 'start') +
  S.text(0, 120, 'ESO（第 5 页）', 'sv-t warn', 'start') +
  chain(130, 'warn', [[0, 96, '位置测量', 'y'], [118, 96, '模型 + 修正', 'u 和 e'], [230, 36, '低通', '1', 1], [276, 36, '低通', '2', 1], [322, 36, '低通', '3', 1]], 'r-eso') +
  S.text(366, 158, 'ẑ₃', 'sv-nb', 'start') +
  S.text(0, 210, '同一个想法：没解释掉的力 → 滤波 → 减掉', 'sv-s', 'start') +
  S.text(0, 232, '不同：用什么测量、滤波器串了几节', 'sv-s', 'start') +
  glowSvg(S.plot(400, 0, 420, 250, { title: '估出的风力（N）', x: [0, 0.3], y: [0, 4.5], xu: ' s', xt: [0, 0.1, 0.2, 0.3], yt: [0, 2, +f1(FW)],
    hl: [{ v: FW, c: 'bad', label: '真实 ' + f1(FW) + ' N' }],
    series: [{ pts: range(0, 0.3, 0.004).map(t => [t, FW * (1 - Math.exp(-WO * t))]), c: 'acc', label: '观测器 1 节' },
             { pts: range(0, 0.3, 0.004).map(t => [t, FW * Z.esoStep(WO * t)]), c: 'warn', label: 'ESO 3 节' }] })),
  '扰动观测器和 ESO 的结构对比，以及同为 4 Hz 时它们的反应快慢（风在 0 s 吹起）');

/* ---------- page 8: ADRC = ESO + PD, two bandwidth knobs ---------- */
const figAdrc = S.svg(460, 250,
  g('n-ref', S.box(6, 30, 70, 46, '目标', '位置')) +
  `<circle cx="104" cy="53" r="13" class="sv-box"/>` + S.text(104, 58, '−', 'sv-t') + ln(76, 53, 89, 53, 'soft') +
  g('n-pd', S.box(130, 30, 96, 46, 'PD', '旋钮 ω<tspan baseline-shift="sub" font-size="72%">c</tspan>', 'b')) + ln(117, 53, 128, 53, 'soft', { cls: 'a-e' }) +
  `<circle cx="254" cy="53" r="13" class="sv-box"/>` + S.text(254, 58, '−', 'sv-t') + ln(226, 53, 239, 53, 'soft', { cls: 'a-pd' }) +
  g('n-plane', S.box(290, 30, 90, 46, '飞机', '')) + ln(267, 53, 288, 53, 'soft', { cls: 'a-u' }) +
  g('a-wind', ln(335, 2, 335, 28, 'bad', { w: 2.5 }) + S.text(346, 16, '总扰动', 'sv-s bad', 'start')) +
  pl([[380, 53], [440, 53], [440, 153], [402, 153]], 'acc', { cls: 'a-y' }) + S.text(446, 104, 'y', 'sv-nb', 'start') +
  g('n-eso', S.box(250, 128, 150, 50, 'ESO', '旋钮 ω<tspan baseline-shift="sub" font-size="72%">o</tspan>', 'hl')) +
  ln(290, 128, 256, 69, 'warn', { cls: 'a-z3' }) + S.text(282, 104, 'ẑ₃', 'sv-nb warn', 'start') +
  pl([[250, 153], [104, 153], [104, 68]], 'b', { cls: 'a-z12', dash: 1 }) + S.text(176, 146, 'ẑ₁、ẑ₂', 'sv-s b') +
  pop(S.text(230, 214, 'ADRC = ESO + PD', 'sv-nb') + S.text(230, 236, '两个旋钮：ω<tspan baseline-shift="sub" font-size="72%">c</tspan> 管控制，ω<tspan baseline-shift="sub" font-size="72%">o</tspan> 管估计', 'sv-s'), 0.8),
  'ADRC：ESO 估出总扰动减掉，再用 PD 按估计的位置和速度去追目标');

/* ---------- walkthrough figures (820 wide) ---------- */
const windQuad = (th, extra) => S.quad(210, 120, th, 70, {}) + ln(20, 120, 80, 120, 'bad', { w: 3, draw: false }) + S.text(20, 105, '风 ' + f1(FW) + ' N', 'sv-t bad', 'start') + (extra || '');
const wk1 = S.svg(820, 220, windQuad(0, ln(210, 100, 210, 30, 'acc', { w: 3, draw: false }) + S.text(220, 40, 'T = ' + f1(W, 1) + ' N，竖直', 'sv-n', 'start')) +
  S.text(380, 60, '风速 8 m/s → 风力 0.06 × 8² = ' + f1(FW) + ' N', 'sv-t', 'start') +
  S.text(380, 90, '是重力 ' + f1(W, 1) + ' N 的 ' + f1(FW / W * 100, 0) + '%', 'sv-s', 'start') +
  S.text(380, 130, '控制器此刻：推力 ' + f1(W, 1) + ' N、倾角 0°', 'sv-t', 'start') +
  S.text(380, 158, '扰动的估计 d̂ = 0（还什么都不知道）', 'sv-n', 'start'), '风刚吹来');
const wk2 = S.svg(820, 220, windQuad(0, ln(210, 175, 290, 175, 'warn', { w: 2.5, draw: false }) + S.text(250, 200, '实际在加速', 'sv-s warn')) +
  S.text(380, 50, '加速度计测到的水平加速度', 'sv-s', 'start') + S.text(380, 76, 'a = ' + f1(FW) + ' ÷ ' + M + ' = ' + f1(AX) + ' m/s²', 'sv-nw', 'start') +
  S.text(380, 120, '自己的推力本该产生的水平加速度', 'sv-s', 'start') + S.text(380, 146, 'T·sin 0° ÷ m = 0 m/s²', 'sv-n', 'start') +
  S.text(380, 186, '两者对不上：有一个看不见的力在推', 'sv-t', 'start'), '测到的和预期的对不上');
const bar = (x, y, v, cls, lab) => `<rect x="${x}" y="${y}" width="${v * 90}" height="26" rx="4" class="${cls}"/>` + S.text(x - 8, y + 18, lab, 'sv-s', 'end');
const wk3 = S.svg(820, 220,
  bar(250, 40, FW, 'sv-fill-warn', '测到的合力 m·a') + S.text(260 + FW * 90, 58, f1(M * AX) + ' N', 'sv-nw', 'start') +
  `<line x1="250" y1="86" x2="252" y2="86" class="sv-l-acc" style="stroke-width:8"/>` + S.text(242, 92, '已知的力 T·sinθ', 'sv-s', 'end') + S.text(262, 92, '0 N', 'sv-n', 'start') +
  S.text(250, 140, '差 = ' + f1(M * AX) + ' − 0 = ' + f1(FW) + ' N：这就是“没解释掉的力”', 'sv-t', 'start') +
  S.text(250, 172, '竖直方向：' + M + ' × (0 + 9.81) − ' + f1(W, 1) + ' = 0，没有未知力', 'sv-s', 'start'), '没解释掉的力');
function filtPlot(noise) {
  const R = Z.gauss(Z.rng(7));
  const ser = [30, 4].map(f => { let d = 0; const p = [[0, 0]]; const a = Z.lpa(f, H); for (let k = 1; k <= 200; k++) { const r = FW + (noise ? M * Z.NOISE * R() : 0); d += (r - d) * a; p.push([k * H, d]); } return p; });
  return glowStatic(S.plot(0, 0, 820, 220, { title: noise ? '加上噪声以后的 d̂（N），虚线 = 真实风力' : '没有噪声时 d̂ 怎么长上去（N）', x: [0, 0.4], y: [0, noise ? 8 : 6], xu: ' s', yt: [0, +f1(FW), noise ? 8 : 6],
    hl: [{ v: FW, c: 'warn', label: noise ? '' : '真实风力 ' + f1(FW) + ' N' }],
    series: [{ pts: ser[0], c: 'b', label: '截止 30 Hz' }, { pts: ser[1], c: 'acc', label: '截止 4 Hz' }] }));
}
const wk4 = S.svg(820, 220, filtPlot(false), 'd̂ 的收敛');
const wk5 = S.svg(820, 220, filtPlot(true), '噪声下的 d̂');
const wk6 = S.svg(820, 220,
  S.quad(210, 130, -TILT, 70, {}) + ln(20, 130, 80, 130, 'bad', { w: 3, draw: false }) + S.text(20, 115, '风 ' + f1(FW) + ' N', 'sv-t bad', 'start') +
  ln(210, 110, 210 - 80 * Math.sin(K.rad(TILT)), 110 - 80 * Math.cos(K.rad(TILT)), 'acc', { w: 3, draw: false }) +
  S.text(210, 205, '迎着风歪 ' + f1(TILT, 1) + '°', 'sv-n') +
  S.text(380, 60, '力 F 减掉 d̂ = ' + f1(FW) + ' N', 'sv-t', 'start') +
  S.text(380, 88, '倾角 = arctan(' + f1(FW) + ' ÷ ' + f1(W, 1) + ') = ' + f1(TILT, 1) + '°', 'sv-n', 'start') +
  S.text(380, 130, '只用 PD：要偏 ' + f1(FW) + ' ÷ (' + M + ' × 3) = ' + f1(OFF * 100, 0) + ' cm', 'sv-nb', 'start') +
  S.text(380, 154, '才能让 Kp × 误差 顶住风', 'sv-s', 'start') +
  S.text(380, 190, '用观测器：不用先被吹偏', 'sv-t', 'start'), '抵消');

/* ESO walkthrough figures */
const ek1 = S.svg(820, 220,
  S.text(20, 40, '一个旋钮 ω<tspan baseline-shift="sub" font-size="72%">o</tspan> 定三个增益（截止 4 Hz）', 'sv-t', 'start') +
  S.text(20, 72, 'ω<tspan baseline-shift="sub" font-size="72%">o</tspan> = 2π × 4 = ' + f1(WO, 1) + ' rad/s', 'sv-nw', 'start') +
  [['β₁ = 3ω<tspan baseline-shift="sub" font-size="72%">o</tspan>', B1, f1(B1, 1) + ' /s'], ['β₂ = 3ω<tspan baseline-shift="sub" font-size="72%">o</tspan>²', B2, f1(B2, 0) + ' /s²'], ['β₃ = ω<tspan baseline-shift="sub" font-size="72%">o</tspan>³', B3, f1(B3, 0) + ' /s³']].map(([t, v, s], i) =>
    S.text(150, 112 + i * 36, t, 'sv-s', 'end') + `<rect x="160" y="${96 + i * 36}" width="${(Math.log10(v) / Math.log10(B3) * 300).toFixed(1)}" height="22" rx="4" class="sv-fill-warn"/>` +
    S.text(170 + Math.log10(v) / Math.log10(B3) * 300, 112 + i * 36, s, 'sv-n', 'start')).join('') +
  S.text(560, 112, '条长按对数画：', 'sv-s', 'start') + S.text(560, 136, '三个数差得很远，', 'sv-s', 'start') + S.text(560, 160, '但都只来自 ω<tspan baseline-shift="sub" font-size="72%">o</tspan>', 'sv-s', 'start'), 'ESO 的三个增益');
const ek2 = S.svg(820, 220, windQuad(0) +
  S.text(380, 50, '真实总扰动（折成加速度）', 'sv-s', 'start') + S.text(380, 78, f1(FW) + ' ÷ ' + M + ' = ' + f1(AX) + ' m/s²', 'sv-nw', 'start') +
  S.text(380, 124, 'ESO 的三栏此刻：', 'sv-s', 'start') + S.text(380, 152, 'ẑ₁ = 实际位置，ẑ₂ = 0，ẑ₃ = 0', 'sv-n', 'start') +
  S.text(380, 190, '它还不知道风来了', 'sv-t', 'start'), '风刚吹来');
function figEsoT(tm) {
  const X0 = 0, Wd = 400, Hh = 220, x = [0, 0.3];
  const plE = glowStatic(S.plot(0, 0, Wd, Hh, { title: '对不上 e = y − ẑ₁（mm）', x, y: [0, 0.8], xu: ' s', xt: [0, 0.1, 0.2, 0.3], yt: [0, 0.4, 0.8],
    series: [{ pts: range(0, 0.3, 0.003).map(t => [t, eT(t) * 1000]), c: 'acc' }] }));
  const plZ = glowStatic(S.plot(420, 0, Wd, Hh, { title: '估出的总扰动 m·ẑ₃（N）', x, y: [0, 4.5], xu: ' s', xt: [0, 0.1, 0.2, 0.3], yt: [0, 2, +f1(FW)],
    hl: [{ v: FW, c: 'bad', label: '真实 ' + f1(FW) + ' N' }], series: [{ pts: range(0, 0.3, 0.003).map(t => [t, M * z3T(t)]), c: 'warn' }] }));
  const mark = (X, yv, ymax) => { const pL = X + 44, pR = X + Wd - 8, pT = 26, pB = Hh - 26, cx = pL + tm / 0.3 * (pR - pL), cy = pB - Math.min(yv, ymax) / ymax * (pB - pT);
    return `<line x1="${cx.toFixed(1)}" y1="${pT}" x2="${cx.toFixed(1)}" y2="${pB}" class="sv-l-soft" stroke-dasharray="3 3"/><circle cx="${cx.toFixed(1)}" cy="${cy.toFixed(1)}" r="5" class="sv-fill-ink"/>`; };
  return S.svg(820, 220, plE + plZ + mark(X0, eT(tm) * 1000, 0.8) + mark(420, M * z3T(tm), 4.5), 'ESO 的对不上 e 和总扰动估计随时间的变化');
}
const ek6 = S.svg(820, 220,
  S.quad(210, 130, -TILT, 70, {}) + ln(20, 130, 80, 130, 'bad', { w: 3, draw: false }) + S.text(20, 115, '风 ' + f1(FW) + ' N', 'sv-t bad', 'start') +
  S.text(210, 205, '迎着风歪 ' + f1(TILT, 1) + '°', 'sv-n') +
  S.text(380, 60, 'ẑ₃ → ' + f1(AX) + ' m/s²，× ' + M + ' kg = ' + f1(FW) + ' N', 'sv-t', 'start') +
  S.text(380, 92, '控制力减掉它：和观测器一样迎风歪 ' + f1(TILT, 1) + '°', 'sv-n', 'start') +
  S.text(380, 134, '需要的测量：只有位置 + 自己发的指令', 'sv-nb', 'start') +
  S.text(380, 160, '不需要加速度计，也不需要风的模型', 'sv-s', 'start'), '抵消');

/* ---------- page 10: speed vs jitter (offline points, Z.TRADE) ---------- */
function scatter(X0, d, ymax, title, yt, below) {
  const Wd = 400, Hh = 280, pL = X0 + 44, pR = X0 + Wd - 8, pT = 26, pB = Hh - 26;
  const sx = v => pL + v / 1100 * (pR - pL), sy = v => pB - Math.min(v, ymax) / ymax * (pB - pT);
  let b = glowSvg(S.plot(X0, 0, Wd, Hh, { title, x: [0, 1100], y: [0, ymax], yt, xt: [0, 250, 500, 750, 1000],
    series: [{ pts: d.dob.map(r => [r[2], r[1]]), c: 'acc', label: '观测器' }, { pts: d.eso.map(r => [r[2], r[1]]), c: 'warn', label: 'ESO' }] }));
  d.dob.forEach((r, i) => { b += pop(`<circle cx="${sx(r[2]).toFixed(1)}" cy="${sy(r[1]).toFixed(1)}" r="4.5" class="sv-fill-acc"/>`, 0.4 + 0.1 * i);
    if (i === 0 || i >= 3) b += S.text(sx(r[2]) + (i === 0 ? 4 : 0), sy(r[1]) + (below ? 20 : -10), r[0] + ' Hz', 'sv-s acc', i === 0 ? 'start' : i === 6 ? 'end' : 'middle'); });
  d.eso.forEach((r, i) => { b += pop(`<rect x="${(sx(r[2]) - 4).toFixed(1)}" y="${(sy(r[1]) - 4).toFixed(1)}" width="8" height="8" transform="rotate(45 ${sx(r[2]).toFixed(1)} ${sy(r[1]).toFixed(1)})" class="sv-fill-warn"/>`, 0.5 + 0.1 * i);
    if (i === 3 || i === 6) b += S.text(sx(r[2]) + 8, sy(r[1]) + (below ? -8 : 16), r[0] + ' Hz', 'sv-s warn', 'start'); });
  b += pop(`<rect x="${(sx(d.int[1]) - 5).toFixed(1)}" y="${(sy(d.int[0]) - 5).toFixed(1)}" width="10" height="10" class="sv-fill-b"/>`, 1.2) +
    S.text(sx(d.int[1]) + 12, sy(d.int[0]) + (d.int[0] > ymax * 0.5 ? 18 : -8), '积分 ' + f1(d.int[0]) + ' cm', 'sv-s b', 'start');
  b += S.text(pR - 6, pT + 40, '只用 PD：' + f1(d.pd[0], 0) + ' cm，在图外', 'sv-s', 'end');
  return b;
}
const TG = Z.TRADE.gust, TS = Z.TRADE.steady;
const figTrade = S.svg(820, 300,
  scatter(0, TG, 12, '有阵风（平均 8 m/s）', [0, 4, 8, 12]) + scatter(420, TS, 2, '平稳的风（8 m/s）', [0, 1, 2], true) +
  S.text(410, 296, '横轴：指令抖动（°/s），越右越抖；纵轴：平均位置误差（cm），越低越好', 'sv-s'),
  '截止频率越高越抖，误差却只再降一点点');

/* ---------- page 11: relation to other chapters ---------- */
const figRel = S.svg(820, 236,
  pop(S.box(320, 84, 180, 68, '第 14 章：估计 d̂', '再从力里减掉', 'hl'), 0.2) +
  [[10, 10, '第 7 章 PID', '积分 = 最慢的 d̂', 0.3], [10, 164, '第 5 章 状态估计', '加速度、位置都带噪声', 0.4], [630, 10, '第 12 章 SE(3)', 'd̂ 从期望力里减掉', 0.5],
   [630, 164, '第 16 章 MPC', '把 d̂ 放进预测模型', 0.6], [320, 178, '第 17 章 机械臂', '手臂的力也能当扰动', 0.7]]
    .map(([x, y, t, s, d]) => pop(S.box(x, y, 180, 58, t, s, 'b'), d)).join('') +
  pop(S.box(320, 0, 180, 58, '下一章：第 15 章', 'INDI、MRAC、L1', ''), 0.35) +
  ln(190, 40, 318, 100, 'b', { d: 0.5 }) + ln(190, 192, 318, 136, 'b', { d: 0.6 }) + ln(410, 84, 410, 60, 'acc', { d: 0.55 }) +
  ln(502, 100, 628, 40, 'acc', { d: 0.7 }) + ln(502, 136, 628, 192, 'acc', { d: 0.8 }) + ln(410, 152, 410, 176, 'acc', { d: 0.9 }),
  '本章和其他章的关系');

/* ---------- formulas ---------- */
const TX_F = 'm\\,\\mathbf a = \\qc{thr}{acc}{\\mathbf R\\,T\\,\\mathbf e_z} + \\qc{grav}{ink}{m\\mathbf g} + \\qc{dist}{bad}{\\mathbf d}';
const TX_INT = '\\mathbf F = m\\big(K_p\\mathbf e + K_d\\dot{\\mathbf e}\\big) + \\qc{int}{b}{m K_i \\textstyle\\int \\mathbf e\\,dt}';
const TX_DOB = '\\hat{\\mathbf d} = \\qc{lpf}{acc}{\\text{低通}}\\big[\\,\\qc{imu}{acc}{m\\,\\mathbf a_{\\text{测}}} - \\qc{kn}{ink}{(\\mathbf R T\\mathbf e_z + m\\mathbf g)}\\,\\big],\\qquad \\qc{ctl}{acc}{\\mathbf F = \\mathbf F_{\\text{PD}} - \\hat{\\mathbf d}}';
const TX_ESO = '\\qc{e}{ink}{e = y - \\hat z_1},\\quad \\qc{z1}{ink}{\\dot{\\hat z}_1 = \\hat z_2 + \\beta_1 e},\\quad \\qc{z2}{ink}{\\dot{\\hat z}_2 = \\hat z_3 + u + \\beta_2 e},\\quad \\qc{z3}{warn}{\\dot{\\hat z}_3 = \\beta_3 e}';
const TX_ADRC = '\\qc{pd}{b}{K_p = \\omega_c^2,\\;K_d = 2\\omega_c}\\qquad \\qc{eso}{warn}{\\beta_1 = 3\\omega_o,\\;\\beta_2 = 3\\omega_o^2,\\;\\beta_3 = \\omega_o^3}';

el.innerHTML = `
<style>
.c14-gl { font-size: 14.5px; line-height: 1.65; max-width: 74ch; margin: 8px 0; padding: 6px 12px; border-left: 3px solid var(--accent);
  background: var(--tint); border-radius: 0 8px 8px 0 }
.c14-gl::before { content: "名词"; display: inline-block; font: 600 11.5px/1.6 var(--f-mono); color: var(--accent); margin-right: 8px; letter-spacing: .06em }
.c14-gl.leg::before { content: "符号" }
.c14-gl.words::before { content: "一句话" }
.c14-gl b { color: var(--accent) }
</style>
<div id="hook"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>控制器看不见风，为什么还能把它“估”出来？</li>
<li>积分、扰动观测器、ESO 的估计各从哪里来？它们是什么关系？</li>
<li>估得越快越好吗？快和抖之间怎么取舍？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c4">第 4 章</a> 牛顿第二定律 · <a href="#c5">第 5 章</a> 加速度计和状态估计 · <a href="#c7">第 7 章</a> PID 和积分 · <a href="#c9">第 9 章</a> 带宽 · <a href="#c12">第 12 章</a> 期望力 F</p>

<h2>控制器看不见的力</h2>
<p class="lead1">控制器只记得推力和重力，其余的力它都看不见，统称“扰动”。</p>
${gl('<b>扰动</b>：控制器的计算里没有、却真实推着飞机的力，记作 d。<b>PD</b>（第 7 章讲过）：P 按“偏了多少”出力，D 按“正往哪边跑多快”刹车。')}
<div id="pr1"></div>
<div id="stForces"></div>
<p>用一句话说：质量 × 加速度 = 推力 + 重力 + 扰动（第 4 章的牛顿第二定律）。</p>
<div class="formula" id="fxF">${tex(TX_F)}</div>
${gl('m 质量（2.74 kg）· a 加速度 · R T e<sub>z</sub> 推力：大小 T，方向沿机身朝上（R 是机身姿态，第 2 章）· m g 重力 · <span style="color:var(--bad)">d 扰动</span>').replace('c14-gl', 'c14-gl leg')}
${K.more('展开：扰动都有哪些，为什么不能直接测', `<p>d 是控制器模型里没有的所有力的总和：风和阵风（大小方向一直在变）；机械臂甩动的反作用力（第 17 章）；贴近地面或天花板时桨下气流被挡（第 4 章的地面效应）；电池电压下降让同样的指令推力变小；质量、推力系数本身算得不准，也会表现成一个“额外的力”。飞机上没有风速计，也没法直接测“风推了多少牛”，只能从“飞机的动作和预期不一样”里反推。</p>
<p>这里的数字：一个只看侧面的二维模型（示例飞机 ${M} kg），位置 PD 增益 Kp = Kd = 3，风力用简化公式 0.06 × 风速²：8 m/s 的风约 ${f1(FW)} N，是重力的 ${f1(FW / W * 100, 0)}%。只用 PD 时，偏差 e 要大到 m·Kp·e = ${f1(FW)} N，所以 e = ${f1(FW)} ÷ (${M} × 3) = ${f1(OFF, 3)} m。</p>`)}

<h2>积分：偏了再慢慢补</h2>
<p class="lead1">第一种办法最简单：误差一直在，就一直加力，直到把风顶回去。</p>
${gl('<b>积分</b>（第 7 章讲过）：把误差一点点累加起来；只要还偏着，累加值就一直涨，它带来的力也一直涨。')}
<div id="stInt"></div>
<p>用一句话说：总力 = PD 的力 + K<sub>i</sub> × 误差的累加。累加出来的这部分，就是控制器对扰动的“估计”。</p>
<div class="formula" id="fxInt">${tex(TX_INT)}</div>
${gl('<b>F</b> 控制器要的力 · <b>e</b> 位置误差（目标 − 实际，m）· <b>ė</b> 误差每秒变多少 · <b>∫e dt</b> 误差随时间的累加（每一小段时间的误差 × 时长，全部加起来）· K<sub>p</sub> K<sub>d</sub> K<sub>i</sub> 三个增益（这里 3、3、1.5）· <span style="color:var(--b)">m K<sub>i</sub> ∫e dt</span> 这一项就是积分对扰动的估计').replace('c14-gl', 'c14-gl leg')}
<div id="stepPlot"></div>
${K.more('展开：积分的毛病、单位', `<p>单位：∫e dt 是 m·s；K<sub>i</sub> = 1.5 /s³。积分项 m·K<sub>i</sub>·∫e dt 是控制器对扰动 d 的一个<b>估计</b>，只是这个估计要靠“先被吹偏”才能长出来。</p>
<p>上图（风在第 1 秒突然吹起，K<sub>i</sub> = 1.5，为看清楚关掉了传感器噪声）：积分要 ${f1(INT63, 1)} s 才把风力估到 63%，期间最多被吹偏 ${f1(STEP[1].pk, 0)} cm；观测器只要 ${f1(DOB63, 2)} s，最多偏 ${f1(STEP[2].pk, 1)} cm。K<sub>i</sub> 调大能快一点，但会超调、来回晃（第 7、9 章）。积分还要限幅（这里 ±6 m·s），否则大误差时“积满”了退不回来（积分饱和）。</p>`)}

<h2>观测器：从加速度反推</h2>
<p class="lead1">积分要等飞机被吹偏。能不能更早发现？加速度计一下子就能感觉到被推了。</p>
${gl('<b>观测器</b>：一段算法，用能测的量推算测不到的量。这里用加速度推算扰动，估计值写作 d̂（帽子表示“估出来的”）。<b>低通滤波</b>：只让慢慢变的部分通过，把乱跳的噪声平均掉。<b>截止频率 fc</b>（单位 Hz，每秒几次）：比它慢的变化放过，比它快的挡掉。')}
<div id="stDob"></div>
<p>用一句话说：扰动的估计 = 低通[ 测到的合力 − 已知的力 ]，再从控制力里减掉。</p>
<div class="formula" id="fxDob">${tex(TX_DOB)}</div>
${gl('这叫<b>扰动观测器</b>（disturbance observer，简称 DOB）· <b>d̂</b> 估出的扰动 · <b>m a<sub>测</sub></b> 质量 × 加速度计测到的加速度 = 实际合力 · <b>R T e<sub>z</sub> + m g</b> 已知的力（自己的推力 + 重力，上一页的式子）· <b>低通[ ]</b> 把括号里的数滤平滑 · <b>F<sub>PD</sub></b> PD 算出的力；减掉 d̂ 就是最后要的力 F').replace('c14-gl', 'c14-gl leg')}
${K.more('展开：要注意的地方', `<p>加速度计测的是“比力”，不含重力那部分，换算成 a<sub>测</sub> 时要补上（第 5 章）。估出 d̂ 以后，第 12 章 SE(3) 的期望力 F 里减掉它就行。</p>
<p>依据是牛顿第二定律（第 4 章）：合力 = 质量 × 加速度。注意：质量、推力算得不准，误差也会被当成“外力”一起估进来，这常常反而是好事，顺便补偿了模型误差。</p>`)}

<h2>观测器，用数字走一遍</h2>
<p class="lead1">把上一页的公式按 2 ms 一步真的算一遍。</p>
<div id="walk11"></div>

<h2>ESO：多开一栏“总扰动”</h2>
<p class="lead1">换个思路：不用加速度计，只看位置。把所有说不清的力合成一个“总扰动”，当成多出来的一个状态去估。</p>
${gl('<b>状态</b>：描述飞机此刻的几个数，这里是位置和速度。<b>扩张</b>：在状态里多加一栏“总扰动”。<b>ESO</b> = 扩张状态观测器（Extended State Observer），韩京清 1995 年提出。')}
<div id="stEso"></div>
<p>用一句话说：三栏各自按模型往前推（位置 ← 速度 ← 扰动），再用“位置对不上多少”去修正这三栏。</p>
<div class="formula" id="fxEso">${tex(TX_ESO)}</div>
${gl('字母上面一点 = “每秒变化多少”。ẑ₁、ẑ₂、ẑ₃：估计的位置、速度、总扰动（折成加速度，乘 m 就是力）· y 测到的位置 · u 指令加速度（自己发的推力 ÷ m，不含扰动）· β₁ β₂ β₃ 修正增益：对不上 1 m，每秒把各栏改多少').replace('c14-gl', 'c14-gl leg')}
${K.more('展开：为什么总扰动这一栏会自己长对、和 ADRC 文献的写法', `<p>只要 ẑ₃ 还不等于真实扰动，模型推出的位置就会慢慢偏离测到的位置，e 就不为 0；而 ẑ₃ 的变化速度正比于 e，所以它会一直变，直到 e 回到 0，也就是 ẑ₃ 追上真实扰动。这和积分很像，只不过积分累加的是“飞机离目标多远”，ESO 累加的是“自己的猜测和测量差多少”：前者要先被吹偏，后者只要猜测对不上（几毫米都不到）就开始动。</p>
<p>文献里常写成 ÿ = f + b₀u：f 是总扰动，b₀ 是“输入增益”的粗略估计（这里 b₀ = 1/m，u 用力）。b₀ 写得不准，差出来的部分也会被当成总扰动估进去，所以 ESO 对模型要求很低。原始 ESO 用非线性的修正函数；这里用的是线性版本（Gao 2003），更容易调。</p>`)}

<h2>ESO，用数字走一遍</h2>
<p class="lead1">同样 8 m/s 的风，看 ESO 怎么从几分之一毫米的“对不上”里把风估出来。</p>
${gl('ESO 也有一个“快慢旋钮” <b>ω<sub>o</sub></b>（读作“欧米伽 o”，o = observer 观测器），和上一个观测器的截止频率是同一个意思，只是换了单位：<b>rad/s</b>（弧度每秒）= 2π × Hz，所以 4 Hz ≈ 25.1 rad/s。三个修正增益按 β₁ = 3ω<sub>o</sub>、β₂ = 3ω<sub>o</sub>²、β₃ = ω<sub>o</sub>³ 来取：这样取，估计会平滑地追上去、不来回晃，而且只剩一个旋钮要调。')}
<div id="walkEso"></div>

<h2>观测器和 ESO 是近亲</h2>
<p class="lead1">两者是同一个想法：把没解释掉的力估出来，再减掉。差别只在用什么测量、滤波器串了几节。</p>
${gl('<b>几节低通串联</b>：一节滤完再过下一节。节数越多，输出越平滑，但跟得越慢。数学上，三个增益按 ω<sub>o</sub> 取时，ESO 估扰动的效果正好等于三节相同的低通串起来。')}
<div id="cousinFig"></div>
${K.more('展开：我们怎么验证“近亲”', `<p>在本章的演示模型里，把观测器的一节低通换成三节同样 4 Hz 的低通串联（其余完全不变），有阵风时指令抖动是 ${TG.dob3[2]} °/s，ESO 是 ${TG.eso[3][2]} °/s；平稳风里两者都是 ${TS.dob3[2]} °/s。抖动几乎一样，说明 ESO “更平滑”主要来自滤波器的形状，而不是什么特别的魔法。</p>
<p>误差上两者不完全一样（有阵风：三节观测器 ${f1(TG.dob3[1])} cm，ESO ${f1(TG.eso[3][1])} cm）：ESO 读的是位置估计，本模型里位置估计每约 1 秒被纠正一次，慢的噪声被压掉了，这比真机乐观。文献里（Chen 等 2016 的综述）也把 ESO 和扰动观测器归为同一家族的方法。</p>`)}

<h2>ADRC：两个旋钮调全部</h2>
<p class="lead1">ESO 估出总扰动减掉以后，剩下的就是一个“干净”的飞机，再用 PD 去追目标。这一整套叫 ADRC。</p>
${gl('<b>ADRC</b> = 自抗扰控制（Active Disturbance Rejection Control），韩京清 1998 年提出。<b>带宽</b>（<a href="#c9-3">第 9 章</a>讲过）：反应快慢的尺度，单位 rad/s（= 2π × Hz，4 Hz ≈ 25.1 rad/s），越大反应越快。Gao 2003 把所有增益收成两个带宽旋钮：控制器 ω<sub>c</sub>、观测器 ω<sub>o</sub>。')}
<div id="stAdrc"></div>
<p>用一句话说：PD 的两个增益只由 ω<sub>c</sub> 决定，ESO 的三个增益只由 ω<sub>o</sub> 决定。</p>
<div class="formula" id="fxAdrc">${tex(TX_ADRC)}</div>
<div class="tblwrap"><table class="tbl">
<tr><th>旋钮</th><th>例子</th><th>得到的增益</th></tr>
<tr><td>控制器 ω<sub>c</sub></td><td>${f1(WC, 1)} rad/s</td><td>K<sub>p</sub> = ${f1(KPC)} /s²，K<sub>d</sub> = ${f1(KDC, 1)} /s</td></tr>
<tr><td>观测器 ω<sub>o</sub></td><td>${f1(WO, 1)} rad/s（4 Hz）</td><td>β₁ = ${f1(B1, 1)}，β₂ = ${f1(B2, 0)}，β₃ = ${f1(B3, 0)}</td></tr>
</table></div>
${K.more('展开：为什么这样取、韩京清原版 ADRC 还有什么', `<p>这样取，三个观测器“极点”都在 −ω<sub>o</sub>：估计会平滑地追上去，不会来回振荡；PD 同理，相当于临界阻尼（刚好不冲过头，第 9 章）。常见经验是让观测器比控制器快好几倍（例子里 ${f1(WO / WC, 1)} 倍）：先估准，再控制。ω<sub>o</sub> 也不能无限大：越大放进来的噪声越多，后面“快了就抖”一页会看到。</p>
<p>韩京清的原版 ADRC 还有两件：<b>跟踪微分器</b>（把突变的目标变成平滑的过渡过程）和<b>非线性误差反馈</b>（误差小时增益大、误差大时增益小）。Gao 2003 的线性版本（LADRC）只保留 ESO + 线性 PD，因为两个旋钮好调，工业里用得最多。本章的演示为了公平，四架飞机都用同一个 PD（K<sub>p</sub> = K<sub>d</sub> = 3），只换扰动估计。</p>`)}

<h2>动手：四种方法同场抗风</h2>
<p class="lead1">四架一样的飞机，同一阵风、同样的传感器噪声，只有扰动估计不同。</p>
<div id="pr7"></div>
<div id="d11"></div>

<h2>快了就抖</h2>
<p class="lead1">截止频率调高，估得更快，但噪声也一起进来，指令跟着抖。</p>
${gl('<b>指令抖动</b>：控制器给出的倾斜角指令每秒变化多少（°/s；取“均方根”：先平方、再平均、再开方，相当于抖动的典型大小）。太抖的指令会让电机发热、机身振动，所以比较方法时误差和抖动要一起看。')}
<div id="pr8"></div>
<div id="tradeFig"></div>
${K.more('展开：这张图的局限', `<p>每个点是演示模型飞 30 秒的结果（加速度计噪声 1 m/s²，同一个随机种子）。点来自二维简化模型，加速度测量只有白噪声，没有零偏和延迟；ESO 读的位置估计在本模型里偏乐观（每约 1 秒被纠正一次）。噪声更大或有延迟时，截止频率太高甚至会让误差变大。同样抖动下 ESO 更准，主要因为它相当于三节低通（上一页“近亲”）。所以这张图只说明“有取舍”和“平稳风里积分可以赢”，不能推出某种方法绝对更好。</p>`)}

<h2>和前后章的关系</h2>
<p class="lead1">积分是最慢的 d̂；估出的 d̂ 可以送进第 12 章的几何控制、第 16 章的模型预测控制。下一章换思路：直接用测到的推力，或在线调参数。</p>
${K.fig(figRel, '蓝框是其他章，亮框是本章，顶上是下一章。')}
<div id="tlRel"></div>

<h2>在真实系统里</h2>
<p class="lead1">PX4 主要靠积分抗扰；观测器、ESO 这类更快的估计器，要自己在外环加。</p>
${gl('<b>外环</b>：管位置和速度、算出想要的力的那一层（第 8 章）。<b>CTBR</b>：机载电脑只给 PX4 发总推力和角速度的接口（第 6 章），外环可以完全自己写。')}
<div id="tlReal"></div>
${K.more('展开：PX4 里和抗扰有关的参数（v1.18 默认值）', `<div class="tblwrap"><table class="tbl">
<tr><th>参数</th><th>默认</th><th>作用</th></tr>
<tr><td class="mono">MPC_XY_VEL_I_ACC</td><td>0.4</td><td>水平速度环的积分增益：持续的风靠它顶住（第 8 章的级联里每环一个积分）</td></tr>
<tr><td class="mono">MPC_Z_VEL_I_ACC</td><td>2.0</td><td>竖直速度环的积分：补偿悬停推力估不准、电压下降</td></tr>
<tr><td class="mono">MC_ROLLRATE_I</td><td>0.2</td><td>横滚角速度环积分（俯仰、偏航各有一个），限幅 <span class="mono">MC_RR_INT_LIM</span> 0.3：补偿重心偏、电机不一致</td></tr>
<tr><td class="mono">HTE_*</td><td>—</td><td>悬停推力估计器（mc_hover_thrust_estimator）：用竖直加速度在线估计“悬停要多少油门”，其实就是一个小观测器</td></tr>
</table></div>
<p>我们没有在原版 PX4 多旋翼控制里找到 ESO/ADRC、INDI 或 L1 模式（未逐一核实所有版本）。数值取自 PX4 v1.18 源码里的参数定义（mc_pos_control、mc_rate_control 的 yaml）。</p>
<figure class="svgfig"><img src="assets/img/px4_mc_control_arch.jpg" alt="PX4 多旋翼级联控制结构图" style="width:100%;background:#fff;border-radius:6px"><figcaption>PX4 多旋翼控制结构：速度环和角速度环里的积分就是它的抗扰手段。Image: PX4 User Guide, CC BY 4.0</figcaption></figure>`)}
${K.ours('', K.more('展开：论文里的对比（Neural-Fly 风洞实验）', `<p>O'Connell 等（2022，Science Robotics）在 Caltech 风洞里飞 8 字（2.6 kg 四旋翼，原版 PX4 姿态环，外环 50 Hz）：12.1 m/s 风中位置 RMS 误差，只用非线性（积分）控制器 23.9 cm，几种“直接估外力”的方法 9.4–22.7 cm（具体是哪几种，第 15 章再讲）。强风里，用加速度“直接看见”外力的方法明显好于只靠积分。但不同论文的绝对数字（平台、风洞、指标）不能直接比较。</p>`))}

<h2>记住三件事 + 小测验</h2>
<div id="tlKey"></div>
<div id="q11"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>W.-H. Chen, J. Yang, L. Guo, S. Li, 2016. Disturbance-Observer-Based Control and Related Methods — An Overview. <i>IEEE Transactions on Industrial Electronics</i> 63(2):1083–1095. —— 扰动观测器、ESO 等方法的综述。</li>
<li>韩京清, 1995. 一类不确定对象的扩张状态观测器. <i>控制与决策</i> 10(1):85–88. —— ESO 的最早提出。</li>
<li>韩京清, 1998. 自抗扰控制器及其应用. <i>控制与决策</i> 13(1):19–23. —— ADRC（跟踪微分器 + ESO + 非线性反馈）。</li>
<li>J. Han, 2009. From PID to Active Disturbance Rejection Control. <i>IEEE Transactions on Industrial Electronics</i> 56(3):900–906. —— ADRC 的英文总结，适合入门。</li>
<li>Z. Gao, 2003. Scaling and Bandwidth-Parameterization Based Controller Tuning. <i>Proceedings of the American Control Conference</i>, pp. 4989–4996. —— 线性 ESO 和“两个带宽旋钮”的调参法。</li>
<li>M. O'Connell, G. Shi, X. Shi, K. Azizzadenesheli, A. Anandkumar, Y. Yue, S.-J. Chung, 2022. Neural-Fly Enables Rapid Learning for Agile Flight in Strong Winds. <i>Science Robotics</i> 7(66):eabm6597. —— 风洞里各种抗风方法的对比（第 15 章细讲）。</li>
</ul>
<p class="credits"><b>素材来源：</b>封面 3D 模型：PX4 x500 仿真模型（PX4-gazebo-models x500_base，© 2022 Rudis Laboratories，BSD-3-Clause；桨缩放到 10 英寸）。PX4 控制结构图：PX4 User Guide，CC BY 4.0，未修改。图标：Tabler Icons（MIT）。公式排版：KaTeX（MIT）。</p>`;

if (K.texAll) K.texAll(el);

/* ---------- page 0: hook — the X500 leaning into a world-frame wind arrow ---------- */
const hk = K.hook ? K.hook(el.querySelector('#hook'), {
  title: '第 14 章 · 抗干扰',
  lead: '风看不见，但飞机被推动的样子会出卖它。',
  stats: [{ v: +f1(FW), unit: 'N', label: '8 m/s 风的推力', dec: 2 }, { v: Math.round(FW / W * 100), unit: '%', label: '相当于机重' },
          { v: Math.round(OFF * 100), unit: 'cm', label: '只用 PD 被吹偏' }, { v: 3, unit: '种', label: '估计办法' }],
  visual: 'x500', model3d: { arrows: true, spin: 0, bob: true, view: { az: Math.PI - 0.3, el: 0.3, dist: 1.45 },
    hud: () => `<span>迎风歪 <b>${f1(TILT, 1)}°</b>，抵消 <b>${f1(FW)} N</b></span>` } }) : null;
if (hk && hk.viewer) {
  hk.viewer.set({ roll: -TILT, thrust: [0.53, 0.53, 0.53, 0.53] });
  hk.viewer.arrow('wind', { dir: [0, 1, 0], frame: 'world', origin: [0, -0.8, 0], length: 0.4, color: 'bad', label: '风' });
}

/* ---------- page 1: predict (PD offset), staged forces, linked formula ---------- */
if (K.predict) K.predict(el.querySelector('#pr1'), { q: '8 m/s 的风一直稳定地吹，飞机只用 PD 控制器悬停，会怎样？',
  options: ['完全不受影响', `偏约 ${f1(OFF * 100, 0)} cm，停住回不去`, '越吹越远，直到飞走', '马上翻掉'], answer: 1,
  hint: 'PD 的力 = Kp × 误差：没有误差，就没有顶风的力。',
  reveal: box => { box.innerHTML = K.fig(figStep(0, 460, 200), `偏到 m·Kp·e = ${f1(FW)} N 才停：e = ${f1(FW)} ÷ (${M} × 3) = ${f1(OFF * 100, 0)} cm。`); if (K.glow) K.glow(box.querySelector('svg')); } });
stage('#stForces', { title: '控制器的账本', svg: figForces, steps: [
  { t: '<b>知道的</b>：自己给的推力 T，和重力 mg。', on: ['.k-T', '.k-W', '.ledger'] },
  { t: '<b>风</b>：大小方向一直在变，没有传感器能直接测。', on: '.u-w', draw: '.u-w line', dot: '.u-w line' },
  { t: '<b>机械臂</b>甩动时，反作用力推着机身。', on: '.u-a', draw: '.u-a path' },
  { t: '<b>近地气流、电压下降</b>：同样的指令，力却变了。', on: ['.u-g', '.u-v'], draw: '.u-g line' },
  { t: `<b>后果</b>：只用 PD，要被吹偏 ${f1(OFF * 100, 0)} cm 才顶得住。`, on: ['.res', '.u-w'] },
] });
if (K.link) K.link(el.querySelector('#fxF'), { thr: '.k-T', grav: '.k-W', dist: '.u-w, .u-a, .u-g, .u-v' });

/* ---------- page 2: integral ---------- */
stage('#stInt', { title: '积分怎么“估”出风', svg: figInt, steps: [
  { t: '<b>风推飞机</b>，位置开始偏。', on: ['.a-wind', '.n-plane'], dot: '.a-wind line' },
  { t: '<b>误差 e 出现</b>：测到的位置和目标比较。', on: ['.n-ref', '.n-plane'], dot: ['.a-fb', '.a-e'] },
  { t: '<b>积分一直累加</b> e：只要还偏，力就继续涨。', on: '.n-int', dot: '.a-ei' },
  { t: `<b>慢慢补上</b>：${f1(INT63, 1)} s 才估到风力的 63%，期间最多偏 ${f1(STEP[1].pk, 0)} cm。`, on: ['.n-int', '.n-plane'], dot: ['.a-i', '.a-f'] },
] });
{
  const sp = el.querySelector('#stepPlot');
  sp.innerHTML = K.fig(figStep(2, 820, 200), `风在第 1 秒吹起（为看清楚，关掉了噪声）。“估到 63%”= 估计长到真实值 63% 所用的时间，常用来比快慢：积分 ${f1(INT63, 1)} s，观测器（下一页）${f1(DOB63, 2)} s。`);
  if (K.glow) K.glow(sp.querySelector('svg'));
}
if (K.link) K.link(el.querySelector('#fxInt'), { int: '.n-int' });

/* ---------- page 3: observer ---------- */
stage('#stDob', { title: '观测器怎么“看见”风', svg: figDob, steps: [
  { t: '<b>风推飞机</b>：飞机多了一个加速度。', on: ['.a-wind', '.n-plane'], dot: '.a-w' },
  { t: '<b>加速度计</b>测到实际的加速度 a（第 5 章）。', on: '.n-imu', dot: '.a-fb' },
  { t: '<b>减去已知的力</b>：m·a − 推力 − 重力，剩下的就是 d。', on: ['.n-diff', '.n-known', '.n-imu'], dot: ['.a-imu', '.a-kn'] },
  { t: '<b>低通滤波</b>：加速度计很吵，只信慢慢变的部分。', on: '.n-lpf', dot: '.a-df' },
  { t: '<b>从力里减掉 d̂</b>：不用先被吹偏。', on: ['.n-ctl', '.n-plane'], dot: ['.a-dh', '.a-cp'] },
] });
if (K.link) K.link(el.querySelector('#fxDob'), { imu: '.n-imu', kn: '.n-known', lpf: '.n-lpf', ctl: '.n-ctl' });

/* ---------- page 4: observer walkthrough ---------- */
K.steps(el.querySelector('#walk11'), { title: `悬停时 8 m/s 的风吹来，观测器（截止 4 Hz，每 2 ms 算一次）怎么算`, steps: [
  { svg: wk1, t: `飞机 ${M} kg，悬停推力 ${f1(W, 1)} N。风吹来，风力 <b>${f1(FW)} N</b>，控制器的估计还是 <b>0 N</b>。` },
  { svg: wk2, t: `下一刻测到水平加速度 <b>${f1(AX)} m/s²</b>。推力是竖直的，按自己的推力算应该是 <b>0 m/s²</b>。` },
  { svg: wk3, t: `合力 ${M} × ${f1(AX)} = <b>${f1(FW)} N</b>，已知的水平力 <b>0 N</b>。差出来的 ${f1(FW)} N 就算作扰动。` },
  { svg: wk4, t: `低通的做法：每步只往新值走一小段，4 Hz 时每步走 ${f1(A4 * 100, 1)}%：d̂ ← d̂ + ${f1(A4, 3)} × (${f1(FW)} − d̂)。第一次后 <b>${f1(D1, 3)} N</b>，20 步（${f1(20 * H, 2)} s）后 <b>${f1(D20)} N</b>（63%）。30 Hz 每步走 ${f1(A30 * 100, 0)}%，快得多。` },
  { svg: wk5, t: `每次测量带 ±${f1(M * Z.NOISE)} N 噪声（1 m/s² × ${M} kg）。滤波后 4 Hz 的 d̂ 还抖 ±<b>${f1(SD(4))} N</b>，30 Hz 抖 ±<b>${f1(SD(30))} N</b>：快了，也吵了。` },
  { svg: wk6, t: `d̂ 稳在 ${f1(FW)} N 后从力里减掉，飞机迎风歪 <b>${f1(TILT, 1)}°</b> 顶住风。只用 PD 要偏 <b>${f1(OFF * 100, 0)} cm</b>。` },
] });

/* ---------- page 5: ESO ---------- */
stage('#stEso', { title: 'ESO 的一次更新', svg: figEso, steps: [
  { t: '<b>按模型推</b>：用自己发的指令 u 和当前的 ẑ₃，往前推速度 ẑ₂、位置 ẑ₁。', on: ['.n-cmd', '.n-z3', '.n-z2', '.n-z1'], dot: ['.a-u', '.a-32', '.a-21'] },
  { t: '<b>对比</b>：测到的位置 y 和推出来的 ẑ₁ 差多少，记作 e。', on: ['.n-meas', '.n-z1', '.n-err'], dot: ['.a-y', '.a-z1'] },
  { t: '<b>修正</b>：e 乘上 β₁、β₂、β₃，分别加回三栏。', on: ['.n-err', '.n-z1', '.n-z2', '.n-z3'], dot: ['.a-b1', '.a-b2', '.a-b3'] },
  { t: '<b>总扰动长出来</b>：只要 e 不为 0，ẑ₃ 就一直变，直到推的和测的对上。', on: ['.n-z3', '.n-err'], dot: '.a-b3' },
  { t: '<b>抵消</b>：控制力里减掉 m·ẑ₃。', on: ['.n-z3', '.n-ctl'], dot: '.a-out' },
] });
if (K.link) K.link(el.querySelector('#fxEso'), { e: '.n-err', z1: '.n-z1', z2: '.n-z2', z3: '.n-z3' });

/* ---------- page 6: ESO walkthrough ---------- */
K.steps(el.querySelector('#walkEso'), { title: 'ESO（ω<sub>o</sub> = 2π × 4 Hz）在风吹来后的 0.3 秒里', steps: [
  { svg: ek1, t: `只调一个旋钮 ω<sub>o</sub> = 2π × 4 = <b>${f1(WO, 1)}</b> rad/s，三个增益跟着定：β₁ = <b>${f1(B1, 1)}</b>，β₂ = <b>${f1(B2, 0)}</b>，β₃ = <b>${f1(B3, 0)}</b>。` },
  { svg: ek2, t: `风吹来：真实总扰动 ${f1(FW)} ÷ ${M} = <b>${f1(AX)}</b> m/s²。ESO 的三栏还没变，ẑ₃ = <b>0</b>。` },
  { svg: figEsoT(0.02), t: `20 ms：飞机被推开约 ${f1(AX * 0.0004 / 2 * 1000, 2)} mm，ESO 的位置猜测只差 e = <b>${f1(eT(0.02) * 1000, 2)}</b> mm，估出的风力 <b>${f1(M * z3T(0.02), 2)}</b> N。差得极少，但 β₃ 很大：${f1(eT(0.02) * 1000, 2)} mm × ${f1(B3, 0)} ≈ ${f1(eT(0.02) * B3, 1)} m/s² 每秒，ẑ₃ 涨得很快。` },
  { svg: figEsoT(TPK), t: `${f1(TPK * 1000, 0)} ms：e 到最大，也只有 <b>${f1(eT(TPK) * 1000, 2)}</b> mm；估出的风力 <b>${f1(M * z3T(TPK), 2)}</b> N，已到真实值的 ${f1(Z.esoStep(2) * 100, 0)}%。之后 ẑ₃ 越接近真实值，e 越小。` },
  { svg: figEsoT(ESO63), t: `${f1(ESO63, 2)} s：e 回落到 <b>${f1(eT(ESO63) * 1000, 2)}</b> mm，估出的风力 <b>${f1(M * z3T(ESO63), 2)}</b> N（63%）。同样 4 Hz 的观测器只要 ${f1(TAU4, 2)} s：ESO 相当于三节低通，更平滑也更慢。` },
  { svg: ek6, t: `ẑ₃ 稳在 ${f1(AX)} m/s²，即 <b>${f1(FW)}</b> N，从控制力里减掉：飞机迎风歪 <b>${f1(TILT, 1)}°</b>，不用先被吹偏。` },
] });

/* ---------- page 7: cousin figure ---------- */
{
  const cf = el.querySelector('#cousinFig');
  cf.innerHTML = K.fig(figCousin, `右图：风在 0 s 吹起，两者都设 4 Hz。一节低通（观测器）${f1(TAU4, 3)} s 到 63%，三节（ESO）${f1(ESO63, 3)} s，但曲线更平滑。演示里把观测器也换成三节，指令抖动 ${TG.dob3[2]} °/s，和 ESO 的 ${TG.eso[3][2]} °/s 几乎一样。`);
  if (K.glow) K.glow(cf.querySelector('svg'));
}

/* ---------- page 8: ADRC ---------- */
stage('#stAdrc', { title: 'ADRC 的两个旋钮', svg: figAdrc, steps: [
  { t: `<b>控制器旋钮 ω<sub>c</sub></b>：PD 的 K<sub>p</sub> = ω<sub>c</sub>²、K<sub>d</sub> = 2ω<sub>c</sub>。ω<sub>c</sub> = ${f1(WC, 1)} 时是 ${f1(KPC)} 和 ${f1(KDC, 1)}。`, on: '.n-pd' },
  { t: `<b>观测器旋钮 ω<sub>o</sub></b>：三个 β 全由它定。4 Hz 时 ω<sub>o</sub> = ${f1(WO, 1)} rad/s。`, on: '.n-eso', dot: '.a-y' },
  { t: '<b>减掉总扰动</b>：ẑ₃ 送到 PD 后面，把扰动抵消掉。', on: ['.n-eso', '.a-wind'], dot: '.a-z3' },
  { t: '<b>PD 用估计的状态</b>：ẑ₁、ẑ₂ 当作位置和速度，去追目标。', on: ['.n-eso', '.n-pd'], dot: '.a-z12' },
  { t: `<b>经验</b>：观测器比控制器快好几倍（这里 ${f1(WO / WC, 0)} 倍）：先估准，再控制。`, on: ['.n-pd', '.n-eso'] },
] });
if (K.link) K.link(el.querySelector('#fxAdrc'), { pd: '.n-pd', eso: '.n-eso' });

/* ---------- page 9: predict + live side-by-side demo ---------- */
const MODES = [['pd', '只用 PD', 'soft'], ['int', '积分', 'b'], ['dob', '观测器', 'acc'], ['eso', 'ESO', 'warn']];
const d = K.demo(el.querySelector('#d11'), '动手', '四架同样的飞机，同一阵风、同样的传感器噪声',
  '① 点“来一阵突风”：看右图三条估计线谁先追上红虚线。② 把“估计快慢”拉到 20 Hz 以上：看两个“抖动”格变红。③ 阵风选“无”，等 10 秒：比较积分和另外两种的误差。');
const cA = K.canvas(d, 0.26, 190), cB = K.canvas(d, 0.3, 200);
if (K.glow) K.glow(cB);
const tl = K.telemetry ? K.telemetry(d, [
  { key: 'fw', label: '真实风力', unit: 'N', fmt: v => v.toFixed(1), bar: [0, 15] },
  { key: 'int', label: '积分 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 8 ? 'warn' : '' },
  { key: 'dob', label: '观测器 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 8 ? 'warn' : '' },
  { key: 'eso', label: 'ESO 误差', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 8 ? 'warn' : '' },
  { key: 'jd', label: '观测器 抖动', unit: '°/s', fmt: v => v.toFixed(0), warn: v => v > 400 ? 'bad' : v > 150 ? 'warn' : 'ok' },
  { key: 'je', label: 'ESO 抖动', unit: '°/s', fmt: v => v.toFixed(0), warn: v => v > 400 ? 'bad' : v > 150 ? 'warn' : 'ok' },
]) : null;
const ctl = K.box(d, 'controls');
const sW = K.slider(ctl, { id: 'c14-w', label: '平均风速', min: 0, max: 12, step: 0.5, value: 6, fmt: v => v.toFixed(1) + ' m/s' });
const sF = K.slider(ctl, { id: 'c14-f', label: '估计快慢（观测器截止频率；ESO 的 ω<sub>o</sub> = 2π × 它）', min: 0.5, max: 30, step: 0.5, value: 4, fmt: v => v.toFixed(1) + ' Hz' });
const gu = K.seg(ctl, { label: '阵风', options: [['1', '有'], ['0', '无']], value: '1' });
const nz = K.seg(ctl, { label: '加速度计噪声', options: [['1', '1 m/s²'], ['0', '无']], value: '1' });
const br = K.box(ctl, 'btnrow');
const world = new Z.World(0, true), agents = MODES.map(m => new Z.Agent(m[0]));
const hb = K.buf(8), eb = K.buf(5);
let gustAt = -1;
const gust = () => { gustAt = world.t; };
K.btn(br, '来一阵突风 +6 m/s', gust, 'primary');
K.btn(br, '重来', () => { world.reset(); agents.forEach(a => a.reset()); hb.clear(); eb.clear(); gustAt = -1; });
const ro = tl ? null : K.box(d, 'readout');
if (K.predict) K.predict(el.querySelector('#pr7'), { q: '估计快慢都设 4 Hz，风突然加大 6 m/s。谁最先把风估出来？',
  options: ['积分', '扰动观测器', 'ESO', '三个一样快'], answer: 1,
  hint: '积分要等位置先偏；ESO 的估计相当于三节低通串起来（“近亲”那页）。',
  reveal: `对：观测器只有一节低通，约 ${f1(TAU4, 2)} s 到 63%；ESO 相当于三节，约 ${f1(ESO63, 2)} s，慢一点但更平滑；积分要等飞机被吹偏，要好几秒。选 ESO 的同学：它确实很快，但同样 4 Hz 时三节比一节慢。下面已经吹来一阵突风。`,
  onReveal: gust });
K.loop(dt => {
  if (!d.offsetParent) return;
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
  K.plot(b.ctx, w2, 0, w2, b.h, { title: '风力：真实（红虚线）vs 估计', unit: 'N', x: Wn, y: [-2, 14], xfmt: x => x.toFixed(0) + 's',
    series: [{ buf: hb, i: 5, color: c.bad, dash: [6, 4], w: 2, label: '真实' }].concat(MODES.slice(1).map((m, k) => ({ buf: hb, i: 6 + k, color: col(m[2]), w: 1.8 }))) });
  /* telemetry: mean error and jitter over the last 5 s */
  const N = eb.d.length || 1, mean = j => eb.d.reduce((s, p) => s + p[j], 0) / N * 100, jit = j => K.deg(Math.sqrt(eb.d.reduce((s, p) => s + p[j] * p[j], 0) / N));
  const vals = { fw: fwNow, int: mean(2), dob: mean(3), eso: mean(4), jd: jit(5), je: jit(6) };
  if (tl) tl.set(vals);
  else ro.innerHTML = `<span>风力 <b>${fwNow.toFixed(1)} N</b></span><span>误差 积分 <b>${vals.int.toFixed(1)}</b> · 观测器 <b>${vals.dob.toFixed(1)}</b> · ESO <b>${vals.eso.toFixed(1)} cm</b></span><span>抖动 观测器 <b>${vals.jd.toFixed(0)}</b> · ESO <b>${vals.je.toFixed(0)} °/s</b></span>`;
});
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只看侧面（二维）；风力用简化公式 0.06 × 相对风速²，不是完整的气动模型；四架飞机用同一个位置 PD（Kp = Kd = 3），PD 读真实位置和速度，只有扰动估计用带噪声的测量；加速度计只有白噪声（1 m/s²），没有零偏和延迟；观测器读加速度计，ESO 读位置估计（= 真值 + 加速度计噪声积分两次、约 1 s 纠正一次，偏乐观）；两者都用指令推力当“已知的力”。这比真机乐观，不能从这里推出某种方法绝对更好。');

/* ---------- page 10: predict + trade-off ---------- */
const j4 = TG.dob[3], j15 = TG.dob[5];
if (K.predict) K.predict(el.querySelector('#pr8'), { q: `有阵风时，把观测器截止频率从 4 Hz 调到 15 Hz：误差从 ${f1(j4[1])} cm 降到 ${f1(j15[1])} cm。指令抖动会？`,
  options: ['基本不变', `涨到约 ${f1(j15[2] / j4[2], 1)} 倍`, '变小一半', '降到 0'], answer: 1,
  hint: '截止频率高，放进来的噪声也多；噪声直接变成指令的抖动。',
  reveal: `对：${j4[2]} → ${j15[2]} °/s。误差只再降 ${f1(j4[1] - j15[1])} cm。选“基本不变”的同学：噪声没有被“估”掉，而是被更高的截止频率放了进来。` });
{
  const tf = el.querySelector('#tradeFig');
  tf.innerHTML = K.fig(figTrade, `圆点 = 观测器，菱形 = ESO，标的是截止频率。左：两条线都是越往右越准、也越抖；同样抖动下 ESO 更准（它相当于三节低通，且本模型的位置估计偏乐观）。右：平稳的风里<b>积分反而最准</b>（${f1(TS.int[0])} cm，观测器 ${f1(TS.dob[3][1])} cm，ESO ${f1(TS.eso[3][1])} cm）。`);
  if (K.glow) K.glow(tf.querySelector('svg'));
}

/* ---------- tiles ---------- */
if (K.tiles) {
  K.tiles(el.querySelector('#tlRel'), [
    { title: '第 7 章：积分项', text: '本章第一种方法就是它', href: '#c7', go: '回顾第 7 章' },
    { title: '第 12 章：期望力 F', text: 'd̂ 直接从 F 里减掉', href: '#c12', go: '回顾第 12 章' },
    { title: '下一章 · 第 15 章：INDI、MRAC、L1', text: 'INDI 直接用测到的推力和加速度算“还差多少”；MRAC、L1 在线调参数', href: '#c15', go: '去第 15 章' },
  ]);
  K.tiles(el.querySelector('#tlReal'), [
    { icon: 'adjustments', stat: { v: 0.4, unit: '' }, title: 'MPC_XY_VEL_I_ACC', text: '水平速度环积分：PX4 主要靠它抗风' },
    { icon: 'gauge', title: '悬停推力估计器', text: 'mc_hover_thrust_estimator：用竖直加速度估悬停油门，是个小观测器' },
    { icon: 'cpu', title: '观测器、ESO 不在原版 PX4 里', text: '要在机载电脑的外环（CTBR 之上）自己加' },
    { icon: 'wind', title: '强风里看得见外力的方法占优', text: '风洞实验：直接估外力的方法好于只靠积分（第 15 章）' },
  ]);
  K.tiles(el.querySelector('#tlKey'), [
    { icon: 'wind', title: '扰动 = 控制器不知道的力', text: '风、机械臂、近地气流、电压下降；只能从“动作和预期不符”里反推。' },
    { icon: 'clock', stat: { v: +f1(INT63, 1), unit: 's' }, title: '积分要等，观测器和 ESO 直接估', text: `观测器看加速度、ESO 看位置，都是“估出总扰动再减掉”的近亲：4 Hz 时 ${f1(TAU4, 2)} s / ${f1(ESO63, 2)} s 就跟上。` },
    { icon: 'wave-sine', title: '估得越快越抖', text: '截止频率（ESO 的 ω<sub>o</sub>）是速度和噪声的权衡；平稳风里积分可能更好。' },
  ]);
}

/* ---------- quiz ---------- */
K.quiz(el.querySelector('#q11'), 'c14', [
  { q: '风一直稳定地吹，只用 PD 控制器悬停，会怎样？', o: ['完全不受影响', '被吹偏一个固定的距离，一直回不去', '越吹越远直到飞走', '会翻'], a: 1,
    e: `PD 的力和误差成正比，风力要靠“误差 × Kp”去抵消，所以必须偏一段才有足够的力（8 m/s 的风要偏约 ${f1(OFF * 100, 0)} cm）。不会越吹越远：偏到这个距离，PD 的力正好等于风力，就停住了。加积分能消掉这段偏差，但要几秒。`, h: 'PD 的力和误差成正比。没有误差，哪来的力？' },
  { q: `飞机 ${M} kg，推力竖直（倾角 0°），测到水平加速度 ${f1(AX)} m/s²。观测器（滤波前）估出的水平扰动是多少？`, o: ['0 N', `${f1(AX)} N`, `约 ${f1(FW)} N`, `${f1(W, 1)} N`], a: 2,
    e: `合力 = ${M} × ${f1(AX)} ≈ ${f1(FW)} N；推力的水平分量 = 0。差出来的 ${f1(FW)} N 就是扰动。选 ${f1(AX)} N 的同学：那是加速度，还要乘质量才是力。`, h: '牛顿第二定律：测到的合力减去已知的力。' },
  { q: 'ESO 名字里的“扩张”指什么？', o: ['把飞机的尺寸做大', '在状态（位置、速度）之外多加一栏“总扰动”一起估', '多装几个传感器', '把控制器的增益放大'], a: 1,
    e: '扩张的是状态：除了位置和速度，再多估一栏“所有说不清的力合起来”，估出来直接从控制力里减掉。它不需要新传感器，只用位置测量和自己发的指令。选“把增益放大”的同学：增益由 ω<sub>o</sub> 定，和“扩张”无关；扩张说的是多估一个量。', h: '回想 ESO 那页的“多开一栏”。' },
  { q: '和扰动观测器相比，ESO 必须用到的测量是？', o: ['风速计', '只要位置测量，和自己发出的指令', '每个电机的转速', '必须先知道风的模型'], a: 1,
    e: 'ESO 用模型从指令推出位置，再和测到的位置比，对不上的部分记到总扰动上。扰动观测器才需要加速度计。两者都不需要风的模型，这正是“把不知道的都算一个”的好处。', h: 'ESO 的图里，从外面进来的只有两个箭头。' },
  { q: '同样设 4 Hz，演示里 ESO 的指令比观测器平滑得多，主要原因是？', o: ['ESO 用了更好的传感器', 'ESO 的估计相当于三节低通串联：更平滑，也更慢', 'ESO 不需要知道质量', '只是随机噪声的运气'], a: 1,
    e: `把观测器也换成三节 4 Hz 低通，抖动 ${TG.dob3[2]} °/s，和 ESO 的 ${TG.eso[3][2]} °/s 几乎一样，说明差别来自滤波器节数。代价是慢：63% 要 ${f1(ESO63, 2)} s，一节只要 ${f1(TAU4, 2)} s。选“运气”的同学：所有方法用的是同一串噪声，比较是公平的。`, h: '“近亲”那页：滤波器串了几节？' },
  { q: '把观测器的截止频率从 4 Hz 调到 15 Hz，会怎样？', o: ['误差变大，指令更平滑', '反应更快、误差略小，但指令明显更抖', '没有任何变化', '飞机马上会翻'], a: 1,
    e: `演示模型里误差 ${f1(j4[1])} → ${f1(j15[1])} cm，抖动 ${j4[2]} → ${j15[2]} °/s。截止频率高，变化快的风能放进来，噪声也一起放进来。噪声更大或有延迟时，截止频率太高甚至会让误差变大。选“误差变大，指令更平滑”的同学：正好反了，截止频率高 = 放进来的东西更多、更快，所以更抖。`, h: '截止频率越高，放进来的噪声越多。' },
]);
} });

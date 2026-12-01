/* 第 5 章 · 传感器与状态估计 — film tour (engine: src/film.js; manual: FILM_GUIDE.md; storyboard: storyboards/c5film.md).
   Content source: src/c5.js (readability-reviewed text, numbers, demos, quiz, K.more) and tests_basics/c56/numbers.js.

   Numbers (recomputed in node, see storyboards/c5film.md): accelerometer bias 0.1 m/s² -> 1/2 * 0.1 * t^2 = 5 cm at 1 s, 5 m at 10 s;
   one step: 1.500 + 0.50 * 0.02 = 1.510 m; baro 1.66 m, difference 0.15 m; K = 3 * w * 0.02 = 0.06 (w = 1);
   1.510 + 0.06 * 0.15 = 1.519 m (truth 1.52); R = 0.25^2 = 0.0625 m², P- = 0.06 * R / 0.94 = 0.0040 m² (6.3 cm);
   the three offline runs and the weight curve are the demo's own model (estSim, seeds as in the old chapter) run at load. */
(function () {
  const PI = Math.PI, S = K.S, ro = K.film.ro;
  const G = K.g;
  const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';

  /* ---------------- the demo's model: one height-only flight with a selectable height source ---------------- */
  const ESTM = 2.74, EST_KP = 6, EST_KD = 4.5, BARO_DT = 0.02;
  function rng(seed) { let s = seed >>> 0; const u = () => { s = (s * 1664525 + 1013904223) >>> 0; return (s + 0.5) / 4294967296; }; return () => Math.sqrt(-2 * Math.log(u())) * Math.cos(2 * Math.PI * u()); }
  function estSim() {
    const St = { z: 1.5, vz: 0, T: ESTM * G, t: 0, ze: 1.5, ve: 0, be: 0, zb: 1.5, vb: 0, zbPrev: 1.5, tb: 0, zr: 1.5, zc: 1.5 };
    /* one step of h seconds; o = {src, w, noise, bias, randn} */
    St.step = (h, o) => {
      St.t += h;
      const zr = St.zr = (Math.floor(St.t / 4) % 2) ? 2.5 : 1.5;
      /* accelerometer along z, gravity already removed with the (here: exact) attitude: true acc + bias + noise */
      const am = St.T / ESTM - G + o.bias + 0.3 * o.randn();
      /* barometer at 50 Hz: true height + noise; the "baro velocity" is a filtered difference */
      St.tb += h;
      if (St.tb >= BARO_DT) { St.tb -= BARO_DT; const zNew = St.z + o.noise * o.randn(); St.vb += ((zNew - St.zbPrev) / BARO_DT - St.vb) * 0.15; St.zbPrev = zNew; St.zb = zNew; }
      /* estimators: prediction = the translational model of chapter 4 driven by the accelerometer; correction = the baro */
      const w = o.w, e = St.zb - St.ze;
      if (o.src === 'fuse') { St.ze += (St.ve + 3 * w * e) * h; St.ve += (am - St.be + 3 * w * w * e) * h; St.be -= w * w * w * e * h; }
      else { St.ze += St.ve * h; St.ve += am * h; }
      let zc, vc;
      if (o.src === 'true') { zc = St.z; vc = St.vz; }
      else if (o.src === 'baro') { zc = St.zb; vc = St.vb; }
      else { zc = St.ze; vc = St.ve; }
      St.zc = zc;
      /* a simple height controller: thrust from the height and climb rate it READS (how it is designed: part 2) */
      const u = ESTM * (G + EST_KP * (zr - zc) - EST_KD * vc);
      St.T += (K.clamp(u, 0, 1.95 * ESTM * G) - St.T) * Math.min(1, h / 0.03);
      St.vz += (St.T / ESTM - G) * h; St.z += St.vz * h;
      if (St.z < 0) { St.z = 0; if (St.vz < 0) St.vz = 0; }
      if (St.z > 8) { St.z = 8; if (St.vz > 0) St.vz = 0; }
    };
    return St;
  }
  /* offline run with a fixed random seed: samples [t, true z, estimate the controller used, baro reading] and the rms estimate error */
  function estRun(src, w, dur, seed, noise, bias) {
    const St = estSim(), rn = rng(seed), out = []; let se = 0, n = 0;
    for (let k = 1; k <= Math.round(dur / 0.004); k++) {
      St.step(0.004, { src, w, noise: noise == null ? 0.25 : noise, bias: bias == null ? 0.1 : bias, randn: rn });
      if (k % 5 === 0) out.push([St.t, St.z, St.zc, St.zb]);
      if (St.t > 4) { se += (St.zc - St.z) ** 2; n++; }
    }
    return { out, rms: Math.sqrt(se / Math.max(1, n)) };
  }

  /* ---------------- numbers ---------------- */
  const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2), f3 = v => v.toFixed(3);
  const BIAS = 0.1, DT = 0.02;
  const ERR1 = 0.5 * BIAS * 1, ERR10 = 0.5 * BIAS * 100;            // 0.05 m, 5 m
  const PREV = 1.5, VEL = 0.5, PRED = PREV + VEL * DT;               // 1.510
  const BARO = 1.66, TRUE = 1.52, DIFF = BARO - PRED, KW = 3 * 1 * DT;  // 0.15, 0.06
  const FUSED = PRED + KW * DIFF;                                    // 1.519
  const RR = 0.25 * 0.25, PM = KW * RR / (1 - KW);                   // 0.0625, 0.0040
  const RUNS = [['acc', '只用加速度计积分'], ['baro', '只用气压计'], ['fuse', '融合']].map(r => [estRun(r[0], 1, 12, 3), r[1], r[0]]);
  const tgt = []; for (let t = 0; t <= 12; t += 0.02) tgt.push([t, (Math.floor(t / 4 + 1e-9) % 2) ? 2.5 : 1.5]);
  const WS = [0.1, 0.2, 0.3, 0.5, 0.7, 1, 1.5, 2, 3, 5, 7, 10];
  const curve = WS.map(w => { let a = 0; for (let sd = 1; sd <= 4; sd++) a += estRun('fuse', w, 24, sd).rms; return [Math.log10(w), a / 4 * 100]; });
  const best = curve.reduce((a, p) => p[1] < a[1] ? p : a);
  const BIASRUN = (() => { const Sb = estSim(), rn = rng(1), bb = [[0, 0]]; let lo = 9, hi = -9, sum = 0, n = 0;
    for (let k = 1; k <= 1500; k++) { Sb.step(0.004, { src: 'fuse', w: 1, noise: 0.25, bias: 0.1, randn: rn }); if (k % 10 === 0) bb.push([k * 0.004, Sb.be]);
      if (k * 0.004 >= 3) { lo = Math.min(lo, Sb.be); hi = Math.max(hi, Sb.be); sum += Sb.be; n++; } }
    return { pts: bb, lo, hi, mean: sum / n }; })();

  /* ---------------- figures ---------------- */
  const g = (cls, body) => `<g class="${cls}">${body}</g>`;
  const img = (file, alt, credit, w, bg) => `<figure class="svgfig narrow" style="margin:0"><img src="${IMG + file}" alt="${alt}" loading="lazy" style="width:100%;max-width:${w || 360}px;height:auto;display:block;margin:0 auto${bg ? ';background:#fff;border-radius:6px' : ''}"><figcaption>${credit}</figcaption></figure>`;

  /* noise and bias, illustrative (not measured data) */
  const figNB = (() => {
    const rn = rng(7), a = [], b = [], tr = [], tb = [];
    for (let i = 0; i <= 60; i++) { const t = i / 60 * 10; a.push([t, 1.5 + 0.13 * rn()]); tr.push([t, 1.5]); b.push([t, 0.1 + 0.025 * t / 10 * 0 + 0.012 * Math.sin(t * 0.5) + 0.006 * rn() + 0.012 * t / 10]); tb.push([t, 0]); }
    return S.svg(560, 232,
      S.plot(0, 0, 272, 215, { title: '噪声（示意）', x: [0, 10], y: [1, 2], xu: 's', xt: [0, 5, 10], yt: [1, 1.5, 2], series: [{ pts: a, c: 'soft' }, { pts: tr, c: 'acc' }] }) +
      S.plot(288, 0, 272, 215, { title: '零偏（示意）', x: [0, 10], y: [-0.1, 0.3], xu: 's', xt: [0, 5, 10], yt: [0, 0.1, 0.2, 0.3], series: [{ pts: tb, c: 'acc' }, { pts: b, c: 'bad' }] }) +
      S.text(180, 229, '蓝绿线 = 真实值；灰线 / 红线 = 传感器读数', 'sv-s'),
      '噪声围着真实值抖；零偏整体偏一块并且慢慢变');
  })();

  /* the three offline runs, one panel each (560 wide) */
  const drFig = r => S.svg(560, 262,
    S.plot(0, 0, 560, 250, { title: r[1] + '：误差 ' + (r[0].rms * 100).toFixed(0) + ' cm', x: [0, 12], y: [0, 3.5], xu: 's', xt: [0, 4, 8, 12], yt: [0, 1.5, 2.5],
      series: [...(r[2] === 'fuse' ? [{ pts: r[0].out.map(p => [p[0], p[3]]), c: 'soft' }] : []), { pts: tgt, c: 'warn', dash: 1 },
        { pts: r[0].out.map(p => [p[0], p[2]]), c: 'b' }, { pts: r[0].out.map(p => [p[0], p[1]]), c: 'acc' }] }),
    r[1] + '时，目标、估计值和真实高度');

  /* the prediction step IS the model of chapter 4 */
  const figPred = S.svg(560, 330,
    g('f-prev', S.box(0, 10, 262, 64, '上一刻的估计', '高度 1.500 m · 速度 0.50 m/s', 'b')) +
    g('f-imu', S.box(298, 10, 262, 64, 'IMU 读数（已扣掉重力）', '竖直加速度 ≈ 0 m/s²', 'hl')) +
    g('f-a1', S.arrow(131, 74, 200, 118, { c: 'b' })) + g('f-a2', S.arrow(429, 74, 360, 118, { c: 'acc' }) + S.text(470, 108, '代替“力 ÷ 质量”', 'sv-s acc', 'start')) +
    g('f-model', S.box(60, 120, 440, 104, '运动方程（第 4 章）\n高度 ← 高度 + 速度 × Δt\n速度 ← 速度 + 加速度 × Δt', 'Δt = 0.02 s：向前推一小步')) +
    g('f-a3', S.arrow(280, 224, 280, 262, { c: 'b' })) + g('f-pred', S.box(150, 264, 260, 58, '预测', '高度 1.510 m', 'b')),
    '预测这一步，就是第 4 章仿真往前推的同一套算法');

  /* the predict -> measure -> correct cycle; a dot runs round it */
  const CY = 'M80 58 H280 H480 V122 H80 Z';
  const figCycle = S.svg(560, 160,
    `<path d="${CY}" class="sv-l-soft" fill="none" stroke-dasharray="5 5" style="stroke-width:1.2"/>` +
    S.arrow(160, 58, 198, 58, { c: 'b' }) + S.arrow(360, 58, 398, 58, { c: 'acc' }) + S.arrow(400, 122, 120, 122, { c: 'soft' }) +
    g('nl-pred', S.box(0, 30, 160, 56, '① 预测', 'IMU + 运动方程', 'b')) + g('nl-meas', S.box(200, 30, 160, 56, '② 测量', '气压计等')) + g('nl-est', S.box(400, 30, 160, 56, '③ 纠正', '往测量拉 K 倍', 'hl')) +
    `<circle r="7" class="sv-fill-warn"><animateMotion dur="3s" repeatCount="indefinite" path="${CY}"/></circle>` +
    S.text(280, 150, '每来一个测量（气压计：每 0.02 s）转一圈', 'sv-s'),
    '预测、测量、纠正，一圈一圈地转');

  /* number line (height in m): used by the walk-through and by the K slider */
  const NL0 = 1.45, NL1 = 1.70, nx = v => 40 + (v - NL0) / (NL1 - NL0) * 480, BL = 150;
  const nlAxis = () => { let b = `<line x1="24" y1="${BL}" x2="540" y2="${BL}" class="sv-l-ink" style="stroke-width:1.2"/>`;
    [1.45, 1.5, 1.55, 1.6, 1.65, 1.7].forEach(v => { b += `<line x1="${nx(v)}" y1="${BL - 4}" x2="${nx(v)}" y2="${BL + 4}" class="sv-l-ink" style="stroke-width:1"/>` + S.text(nx(v), BL + 20, v.toFixed(2), 'sv-s'); });
    return b + S.text(540, BL + 40, '高度（m）', 'sv-s', 'end'); };
  /* one point: [value, label, colour, stalk height, anchor] */
  const nlPt = (v, lab, c, up, an) => { const x = nx(v), y = BL - up;
    return `<line x1="${x}" y1="${BL}" x2="${x}" y2="${up > 0 ? y + 4 : y - 14}" class="sv-l-${c}" style="stroke-width:1.5"/><circle cx="${x}" cy="${BL}" r="5.5" class="sv-fill-${c}"/>` +
      S.text(x + (an === 'end' ? -5 : an === 'start' ? 5 : 0), y - 4, lab, c === 'soft' ? 'sv-t' : 'sv-s ' + c, an || undefined); };
  const nlTruth = () => g('w-true', `<line x1="${nx(TRUE)}" y1="${BL}" x2="${nx(TRUE)}" y2="${BL + 56}" class="sv-l-acc" style="stroke-width:1.5"/><circle cx="${nx(TRUE)}" cy="${BL}" r="4" class="sv-fill-acc"/>` + S.text(nx(TRUE) + 6, BL + 72, '真实 1.52（估计器不知道）', 'sv-s acc', 'start'));
  const figWalk = S.svg(560, 236, nlAxis() +
    g('w-prev', nlPt(PREV, '上一刻 1.500', 'b', 30, 'end')) + g('w-pred', nlPt(PRED, '预测 1.510', 'b', 62, 'end')) +
    g('w-meas', nlPt(BARO, '气压计 1.66', 'soft', 40) + `<path d="M${nx(PRED)} 36 v-6 H${nx(BARO)} v6" class="sv-l-warn" fill="none" style="stroke-width:1.5"/>` + S.text((nx(PRED) + nx(BARO)) / 2 + 30, 22, '差 = 1.66 − 1.510 = 0.15 m', 'sv-s warn')) +
    g('w-fuse', nlPt(FUSED, '融合 1.519', 'acc', 94, 'start')) + nlTruth(),
    '高度数轴：预测、测量、融合');
  const kLine = k => { const f = PRED + k * DIFF, bad = k < 0.03 || k > 0.3;
    return S.svg(560, 236, nlAxis() + nlPt(PRED, '预测 1.510', 'b', 40, 'end') + nlPt(BARO, '气压计 1.66', 'soft', 40) + nlPt(f, '融合 ' + f3(f), bad ? 'bad' : 'acc', 78, f > 1.6 ? 'end' : 'start') + nlTruth() +
      S.text(280, 22, `${f3(f)} = 1.510 + ${f2(k)} × 0.15`, 'sv-n') + S.text(540, BL + 72, '离真实 1.52：' + (Math.abs(f - TRUE) * 100).toFixed(1) + ' cm', 'sv-s', 'end'), '高度数轴：预测、气压计读数、融合值'); };

  /* IMU-only bias drift, and the bias estimated online */
  const drift = []; for (let t = 0; t <= 10; t += 0.1) drift.push([t, 0.5 * BIAS * t * t]);
  const figDrift = S.svg(560, 250, S.plot(0, 0, 560, 240, { title: '只用 IMU：零偏 0.1 m/s² 造成的高度误差（m）', x: [0, 10], y: [0, 5], xu: 's', xt: [0, 2, 4, 6, 8, 10], yt: [0, 1, 2, 3, 4, 5], series: [{ pts: drift, c: 'bad' }] }) +
    S.text(120, 190, '1 s：5 cm', 'sv-s', 'start') + S.text(540, 60, '10 s：5 m', 'sv-s bad', 'end'), '零偏造成的误差随时间平方增长');
  const figBias = S.svg(560, 250, S.plot(0, 0, 560, 240, { title: '融合时顺便估计出的零偏（m/s²）', x: [0, 6], y: [-0.05, 0.2], xu: 's', xt: [0, 1, 2, 3, 4, 5, 6], yt: [0, 0.1, 0.2], series: [{ pts: BIASRUN.pts, c: 'b' }], hl: [{ v: 0.1, c: 'acc', label: '实际零偏 0.1' }] }), '估计出的零偏逐渐靠近实际值');

  /* trade-off of the fusion weight (log axis) */
  const lx = w => 44 + (Math.log10(w) + 1) / 2 * (560 - 52);
  const rmsAt = lw => { for (let k = 0; k < curve.length - 1; k++) if (lw <= curve[k + 1][0]) { const [a, b] = [curve[k], curve[k + 1]]; return a[1] + (b[1] - a[1]) * (lw - a[0]) / (b[0] - a[0]); } return curve[curve.length - 1][1]; };
  const figTradeBase = S.svg(560, 266,
    S.plot(0, 0, 560, 250, { title: '估计误差（cm，均方根）随融合权重变化', x: [-1, 1], y: [0, 40], xt: [], yt: [0, 10, 20, 30, 40], series: [{ pts: curve, c: 'b' }] }) +
    [0.1, 0.3, 1, 3, 10].map(w => S.text(lx(w), 242, w === 1 ? '1（实验默认）' : String(w), 'sv-s')).join('') + S.text(300, 262, '横轴：融合权重 w（按倍数排，越往右越信气压计）', 'sv-s') +
    g('t-left', S.text(190, 62, '← 太信加速度计：零偏纠得慢', 'sv-s bad', 'start') + S.text(190, 80, '（权重 0.1 时误差约 1 m，超出图外）', 'sv-s', 'start')) +
    g('t-right', S.text(548, 208, '太信气压计：噪声传进来 →', 'sv-s bad', 'end')),
    '融合权重两头都不好');
  const bestG = g('t-best', `<circle cx="${lx(Math.pow(10, best[0]))}" cy="${224 - best[1] / 40 * 198}" r="6" class="sv-fill-acc"/>` + S.text(lx(Math.pow(10, best[0])), 224 - best[1] / 40 * 198 - 14, '最低约 ' + best[1].toFixed(0) + ' cm', 'sv-n'));
  const figTrade = figTradeBase.replace('</svg>', bestG + '</svg>');
  const tradeFig = w => { const lw = Math.log10(w), xx = lx(w), r = rmsAt(lw), yy = 224 - Math.min(r, 40) / 40 * 198;
    return figTradeBase.replace('</svg>', `<line x1="${xx}" y1="26" x2="${xx}" y2="224" class="sv-l-warn" style="stroke-width:1.5"/><circle cx="${xx}" cy="${yy}" r="6" class="sv-fill-warn"/>` +
      `<text x="${xx + (w > 3 ? -8 : 8)}" y="${Math.max(44, yy - 12)}" text-anchor="${w > 3 ? 'end' : 'start'}" class="sv-nw">权重 ${w.toFixed(1)}：${r > 40 ? '> 40' : r.toFixed(0)} cm</text></svg>`); };

  /* where this chapter sits */
  const figLink = S.svg(560, 250,
    g('l-sens', S.box(0, 90, 122, 62, '传感器', '第 1 章')) + g('l-est', S.box(146, 90, 122, 62, '状态估计', '本章', 'hl')) + g('l-ctl', S.box(292, 90, 122, 62, '控制器', '第二部分', 'b')) + S.box(438, 90, 122, 62, '电机 → 飞机', '第 3 章') +
    g('l-model', S.box(98, 8, 220, 44, '动力学模型（第 4 章）', '', 'b') + S.arrow(207, 52, 207, 88, { c: 'b' }) + S.text(222, 74, '预测时用', 'sv-s b', 'start')) +
    g('l-a1', S.arrow(122, 121, 144, 121)) + g('l-a2', S.arrow(268, 121, 290, 121, { c: 'acc' }) + S.text(279, 108, '估计值', 'sv-s acc')) + S.arrow(414, 121, 436, 121) +
    S.path([[499, 152], [499, 196], [61, 196], [61, 154]], { c: 'soft' }) + S.text(280, 190, '飞机动了，传感器读数跟着变', 'sv-s') +
    g('l-px4', `<rect x="136" y="80" width="288" height="82" rx="10" class="sv-l-warn" fill="none" stroke-dasharray="6 5"/>` + S.text(280, 228, '橙色虚线框：这两块都是 PX4 里的模块，第 6 章细讲', 'sv-s warn')),
    '状态估计在传感器和控制器之间，预测时用到动力学模型');

  /* EKF2: fuse at the measurement time, then push to now with the IMU */
  const figEKF = S.svg(560, 232,
    `<line x1="20" y1="150" x2="545" y2="150" class="sv-l-ink" style="stroke-width:1.2" marker-end="url(#AH-ink)"/>` + S.text(545, 172, '时间', 'sv-s', 'end') +
    g('e-imu', Array.from({ length: 25 }, (_, i) => `<line x1="${30 + i * 20}" y1="143" x2="${30 + i * 20}" y2="157" class="sv-l-acc" style="stroke-width:1.2"/>`).join('') + S.text(20, 192, 'IMU 读数：每一小格一个，很密', 'sv-s acc', 'start')) +
    `<line x1="500" y1="40" x2="500" y2="160" class="sv-l-warn" stroke-dasharray="4 4"/>` + S.text(500, 32, '现在', 'sv-t') +
    g('e-meas', `<line x1="380" y1="70" x2="380" y2="160" class="sv-l-b" stroke-dasharray="4 4"/>` + S.text(380, 62, '测量那一刻', 'sv-t') + `<circle cx="380" cy="150" r="7" class="sv-fill-b"/>`) +
    g('e-delay', `<path class="e-dp sv-l-soft" d="M386 100 H496" marker-end="url(#AH-soft)" fill="none"/>` + S.text(440, 90, '要几十 ms 才传到', 'sv-s')) +
    g('e-fuse', S.text(235, 120, '① 在“测量那一刻”融合', 'sv-s b')) +
    g('e-arc', `<path class="e-ap sv-l-acc" d="M380 136 Q440 112 496 136" fill="none" style="stroke-width:2.6" marker-end="url(#AH-acc)"/>` + S.text(400, 218, '② 用这段 IMU 把结果推到“现在”', 'sv-s acc')),
    'EKF2 先在稍早的时刻融合，再用 IMU 推到现在');

  /* our sensing model (drawer, K.ours) */
  const card = (x, y, w, h, title, lines, cls) => `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="8" class="sv-box ${cls || ''}"/>` + S.text(x + 12, y + 24, title, 'sv-t', 'start') + lines.map((l, i) => S.text(x + 12, y + 48 + i * 20, l[0], l[1] || 'sv-s', 'start')).join('');
  const figS = K.ours('', '');

  /* sensor facts for the chip scenes and the drawer table */
  const sensorTable = `<div class="tblwrap"><table class="tbl">
<tr><th>传感器</th><th>直接测到的是什么</th><th>优点</th><th>主要毛病</th></tr>
<tr><td><b>陀螺仪</b>（IMU 的一部分）</td><td>机身转动的角速度</td><td>快（PX4 里可到每秒上千次）、短时间内很准</td><td>有一个缓慢变化的偏差（零偏）；积分成角度后误差越积越大</td></tr>
<tr><td><b>加速度计</b>（IMU 的一部分）</td><td>“比力”：除重力以外的合力产生的加速度，也就是推力和空气阻力等。悬停时读数约 9.8 m/s² 朝上，自由落体时读数为 0</td><td>快、反应灵敏</td><td>也有零偏；要先用姿态把重力补回去才能得到真实加速度；积分两次才得到位置，误差增长更快</td></tr>
<tr><td><b>气压计</b></td><td>大气压。海平面附近每升高 1 米，气压约下降 12 帕（= 空气密度 1.225 kg/m³ × g）</td><td>便宜，随时可用</td><td>噪声常有几十厘米；天气变化会让气压在几小时内变化上百帕，相当于几米的漂移；桨下气流、靠近地面或墙面也会干扰读数</td></tr>
<tr><td><b>卫星定位</b>（GNSS，全球导航卫星系统，常说的 GPS 是其中一个）</td><td>经纬度和海拔，许多接收机也给速度</td><td>户外有绝对参考，误差不会随时间累积</td><td>普通单频接收机的误差在米级，高度通常比水平方向更差；每秒只更新几次到十几次；室内基本不可用。RTK（实时动态差分）等技术可以做到厘米级</td></tr>
<tr><td><b>测距仪</b>（激光或超声波，朝下）</td><td>沿着光束方向到下方物体的距离</td><td>近距离离地高度很准</td><td>量程有限；机身倾斜时读数变长（离地高度 ≈ 读数 × cos 倾角）；下面是桌子、草地还是地面，它分不清</td></tr>
<tr><td><b>磁力计</b></td><td>地磁场方向，用来定朝向</td><td>给出绝对朝向</td><td>电机电流和金属物体会干扰</td></tr>
<tr><td><b>动作捕捉 / 视觉</b></td><td>外部相机看机身上的标记点，或机载相机看环境，得到位置和朝向</td><td>室内动作捕捉可到毫米级</td><td>需要专门场地或足够的光照和纹理；数据要经过无线传输，有几十毫秒延迟</td></tr>
</table></div>`;

  /* ---------------- demos ---------------- */
  /* K slider on the number line */
  function kdemo(box, api) {
    const d = K.demo(box, '动手', '拖动 K，看融合后的点落在哪', '');
    const view = K.box(d, 'kview'), c = K.box(d, 'controls');
    let seenHi = false;
    const draw = v => { view.innerHTML = K.fig(kLine(v), ''); if (v > 0.9) seenHi = true;
      if (seenHi && v >= 0.03 && v <= 0.12) api.done('看到了：K 取 ' + f2(v) + ' 时，融合值离真实 1.52 只差 ' + (Math.abs(PRED + v * DIFF - TRUE) * 100).toFixed(1) + ' cm；K = 1 时差 14 cm，K = 0 时差 1 cm 但永远纠不了零偏。'); };
    const kS = K.slider(c, { id: 'c5-k', label: 'K（0 = 完全不信测量，1 = 完全照搬测量）', min: 0, max: 1, step: 0.01, value: KW, fmt: f2, on: draw });
    K.btn(K.box(c, 'btnrow'), '回到 K = 0.06', () => kS.set(KW), 'primary');
    draw(kS.v);
    K.box(d, 'legend', '蓝点 = 预测 1.510 m，灰点 = 气压计读数 1.66 m，绿点（蓝绿色）= 真实高度 1.52 m，彩色点 = 融合后的估计。融合点离真实超过 3 cm 或 K 太小、太大时变红。');
    K.box(d, 'assume', '<b>简化：</b>只看一次“预测 + 纠正”，而且这里能画出“离真实多远”，是因为我们<b>知道</b>真实高度 1.52 m；真正的估计器并不知道，它只能凭经验（K）去取舍。');
  }
  /* weight scrub on the trade-off curve */
  function tradeDemo(box, api) {
    const d = K.demo(box, '动手', '拖动融合权重，橙点沿曲线走', '');
    const view = K.box(d, 'tview'), c = K.box(d, 'controls');
    let lo = false, hi = false;
    const upd = v => { view.innerHTML = K.fig(tradeFig(WS[v]), ''); if (K.glow) K.glow(view);
      if (WS[v] <= 0.2) lo = true; if (WS[v] >= 5) hi = true;
      if (lo && hi) api.done('两头你都看到了：权重太小，零偏纠得慢（误差超过 50 cm）；权重太大，噪声传进来（15 cm 左右）。最低约 ' + best[1].toFixed(0) + ' cm。'); };
    const s = K.slider(c, { id: 'c5-tw', label: '融合权重', min: 0, max: WS.length - 1, step: 1, value: 5, fmt: v => WS[v].toFixed(1), on: upd });
    upd(s.v);
    K.box(d, 'assume', '<b>简化：</b>同一个模型，每个权重用 4 个随机种子各跑 24 秒，取第 4 秒以后估计误差的均方根再平均。权重 0.1 时误差约 1 m，超出图外。');
  }
  /* the height-estimation experiment (old chapter's demo, same model) */
  function estDemo(box, api) {
    const d = K.demo(box, '动手', '控制器读估计出来的高度', '');
    const row = K.box(d, 'pn-row'); row.style.cssText = 'display:flex;flex-wrap:wrap;gap:12px;align-items:stretch';
    const bA = K.box(row, 'pn-a'); bA.style.cssText = 'flex:1 1 150px;min-width:0';
    const bB = K.box(row, 'pn-b'); bB.style.cssText = 'flex:2 1 260px;min-width:0';
    const cA = K.canvas(bA, 0.9, 220), cB = K.canvas(bB, 0.5, 220);
    if (K.glow) K.glow(cB);
    const tlm = K.telemetry(d, [
      { key: 'e', label: '估计误差（6 s 均方根）', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 10 ? 'bad' : '' },
      { key: 'b', label: '估计出的零偏', unit: 'm/s²' },
      { key: 'h', label: '稳定后离目标（均方根）', unit: 'cm', fmt: v => v.toFixed(0), warn: v => v > 10 ? 'warn' : '' }]);
    const ctl = K.box(d, 'controls');
    const src = K.seg(ctl, { label: '控制器读的高度来源', options: [['true', '真实值'], ['baro', '只用气压计'], ['acc', '只用加速度计积分'], ['fuse', '融合']], value: 'true', on: () => reset() });
    const sW = K.slider(ctl, { id: 'c5-w', label: '融合权重（左：更信加速度计，右：更信气压计）', min: 0.1, max: 10, step: 0.1, value: 1, fmt: v => v.toFixed(1) });
    const sN = K.slider(ctl, { id: 'c5-n', label: '气压计噪声', min: 0.02, max: 0.5, step: 0.01, value: 0.25, fmt: v => (v * 100).toFixed(0) + ' cm' });
    const sB = K.slider(ctl, { id: 'c5-b', label: '加速度计零偏', min: 0, max: 0.3, step: 0.01, value: 0.1, fmt: v => v.toFixed(2) + ' m/s²' });
    K.btn(K.box(ctl, 'btnrow'), '重来', () => reset(), 'primary');
    K.box(d, 'legend', '左：<b>半透明蓝色飞机</b> = 控制器“以为”的位置，实心的 = 真实位置。右：横轴时间（s），纵轴高度（m）；橙色虚线 = 目标，蓝线 = 估计值，蓝绿线 = 真实高度，灰线 = 气压计读数。飞机在 1.5 m 和 2.5 m 之间每 4 秒来回飞一次。');
    K.box(d, 'assume', '<b>简化：</b>只有上下一个方向；上面几张图就是用这个模型离线跑出来的（固定了随机数种子）；融合用的是固定权重的互补滤波（三个增益 3w、3w²、w³），不是完整的卡尔曼滤波；把“加速度计读数扣掉重力”这一步当作已经做好（真实飞机要靠估计出来的姿态去扣，姿态错了也会带来误差）；没有延迟；气压计没有天气漂移和桨下气流干扰；噪声和零偏的大小是为了让现象明显而选的示意值；高度控制器是一个固定增益的简单控制器，第二部分再讲它怎么来的。');
    let sim, tAcc = 0, tLo = 0, tHi = 0, usedAcc = false;
    const hb = K.buf(12), eb = K.buf(6), ebEst = K.buf(6);
    function reset() { sim = estSim(); hb.clear(); eb.clear(); ebEst.clear(); }
    reset();
    api.loop(dt => {
      K.sub(dt, 0.004, h => {
        if (src.v === 'acc' && sim.t > 16) reset();
        sim.step(h, { src: src.v, w: sW.v, noise: sN.v, bias: sB.v, randn: K.randn });
        if (sim.t % 4 > 2) eb.push(sim.t, (sim.zr - sim.z) ** 2);
        ebEst.push(sim.t, (sim.zc - sim.z) ** 2);
      });
      const t = sim.t, z = sim.z, zr = sim.zr, zb = sim.zb;
      const zShow = src.v === 'true' ? z : src.v === 'baro' ? zb : sim.ze;
      hb.push(t, z, zShow, zr, zb);
      if (src.v === 'acc') { tAcc += dt; if (tAcc > 6) usedAcc = true; }
      if (src.v === 'fuse') { if (sW.v <= 0.3) tLo += dt; if (sW.v >= 5) tHi += dt; }
      if (usedAcc && tLo > 3 && tHi > 3) api.done('三种情况都看到了：只用加速度计，真实高度漂走；融合权重太小，纠偏慢；太大，噪声传进来。');
      if (!cA.wrap.offsetParent) return;
      const c = K.col(), a = cA.fit(), v = K.view(a.w, a.h, -1.2, 1.2, -0.1, 3.6, 10), ctx = a.ctx;
      K.grid(ctx, v, c, 1);
      ctx.strokeStyle = c.warn; ctx.setLineDash([6, 5]); ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(v.X(-1.2), v.Y(zr)); ctx.lineTo(v.X(1.2), v.Y(zr)); ctx.stroke(); ctx.setLineDash([]);
      K.text(ctx, '目标', v.X(-1.15), v.Y(zr) - 5, c.warn);
      const zs = K.clamp(zShow, -0.1, 3.5);
      ctx.globalAlpha = 0.45; K.drawQuad(ctx, v.X(0.55), v.Y(zs), 0, v.s * 1.1, { color: c.b, label: '它以为的位置' }); ctx.globalAlpha = 1;
      K.drawQuad(ctx, v.X(-0.35), v.Y(K.clamp(z, -0.1, 3.5)), 0, v.s * 1.1, { label: '真实位置' });
      const b = cB.fit(), W = K.win(t, 12);
      K.plot(b.ctx, 0, 0, b.w, b.h, { title: '高度', unit: 'm', x: W, y: [0, 3.5], series: [
        ...(src.v === 'baro' || src.v === 'fuse' ? [{ buf: hb, i: 4, color: c.line, w: 1, label: '气压计读数' }] : []),
        { buf: hb, i: 3, color: c.warn, dash: [6, 4], label: '目标' },
        ...(src.v === 'true' ? [] : [{ buf: hb, i: 2, color: c.b, label: '估计值' }]),
        { buf: hb, i: 1, color: c.acc, label: '真实' }], xfmt: x => x.toFixed(0) + 's' });
      const rms = q => Math.sqrt(q.d.reduce((s, p) => s + p[1], 0) / (q.d.length || 1)) * 100;
      tlm.set({ e: rms(ebEst), b: src.v === 'fuse' ? +sim.be.toFixed(2) : '—', h: rms(eb) });
    });
  }

  /* ---------------- the film ---------------- */
  K.film({
    id: 'c5', num: 5, part: 1, title: '传感器与状态估计', sub: '传感器各有毛病，用模型预测、用测量纠正', minutes: 20,
    model: 'x500',
    phys: { m: ESTM, twr: 1.95 }, kf: 0.028,
    next: { id: 'c6', num: 6, title: 'PX4 飞控软件' },
    state: { err: 0, errA: 0 },
    cams: { hero: { caz: PI + 0.8, cel: 0.32, cdist: 2.0, cty: -0.05 }, low: { caz: PI + 0.5, cel: 0.1, cdist: 1.55, cty: 0.02 }, top: { caz: PI, cel: 1.36, cdist: 1.45, cty: 0 }, wide: { caz: PI + 1.15, cel: 0.18, cdist: 3.1, cty: -0.4 } },
    overlays: {
      arrows: [{ id: 'err', at: [0, 0.55, -0.05], dir: [0, 0, 1], len: s => Math.max(0.01, s.err), op: 'errA', color: 'bad', w: 0.012, label: '误差越积越大', lpad: 0.02, loff: [0, -0.1, 0] }],
    },
    scenes: [
      /* ---------- 开场 ---------- */
      { sec: '开场', kick: '第 5 章', say: '飞机怎么知道自己在哪？', toc: '飞机怎么知道自己在哪？',
        sub: '这一章回答三个问题：① 陀螺仪、加速度计、气压计、卫星定位、动捕各有什么毛病？② “预测 → 测量 → 纠正”一次怎么算？③ PX4 里的 EKF2 做什么？',
        note: '先修：第 1 章（传感器）、第 2 章（姿态）、第 4 章（动力学模型）。点击任意处（或按 → / 空格）进入下一幕，← 回上一幕。',
        model: K.ours('', 'x500'),
        st: { cam: 'low', h: 'land', spin: 0, rot: 0, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.05, cel: 0.2, cdist: 1.75 }, dur: 7, e: 'io', amb: 1 }, { at: 0.6, show: '.flm-note' }],
        more: [{ t: '三维模型说明', html: `<p>三维外观取自 PX4 仿真用的 x500 模型（PX4-gazebo-models，Copyright (c) 2022, Rudis Laboratories，BSD-3-Clause），桨按 Holybro X500 V2 的 10 英寸缩放。${K.ours('', '')}画面里的箭头和位置只是示意，不是仿真。</p>` }] },
      { id: 'hook', kick: '一个数字', say: '加速度计只差 0.1 m/s²，10 秒后高度就差 5 米。', small: 1,
        sub: '<b>加速度计</b>是飞控板上测加速度的传感器（第 1 章讲过）。<b>零偏</b>：真实值是 0，读数却总多出一点点。想从加速度算出高度，要把读数<b>积分</b>两次：加速度加起来得速度，速度加起来得高度（第 4 章）。小偏差也被加了两次，越积越大。',
        read: [ro('加速度计零偏', BIAS, 1, 'm/s²', 'bad'), ro('时间', 10, 0, 's', 'ink'), ro('高度误差', ERR10, 1, 'm', 'bad', '½ × 0.1 × 10² =')],
        note: '画面里的红色箭头只是示意“误差越积越大”，长度不按比例（真实是 5 m）。',
        st: { cam: 'hero', cdist: 2.6, cty: 0.2 },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.6, set: { errA: 1 }, dur: 0.3 }, { at: 1.8, set: { err: 0.5 }, dur: 3, e: 'in', show: '.r2' }, { at: 4.8, show: '.flm-note' }] },
      { id: 'rw1', kick: '第一个直觉', rw: { from: '只用加速度计积分，就知道飞机在哪？', to: '读数里的小零偏越积越大：10 秒后，高度就差 5 m。' }, toc: '只用加速度计积分：10 秒差 5 m',
        sub: '加速度计很灵敏，但它每个读数里都带着一点点零偏。积分把这点偏差累加起来，误差随时间的平方增长：误差 ≈ ½ × 零偏 × 时间²。',
        st: { cam: 'hero', cdist: 2.6, cty: 0.2, errA: 1, err: 0.5 },
        beats: [{ at: 1.2, strike: 1 }, { at: 2.0, type: 1 }] },

      /* ---------- 传感器的毛病 ---------- */
      { sec: '传感器的毛病', id: 'trouble', kick: '两种毛病', say: '传感器常有两种毛病：噪声和零偏。',
        sub: '<b>噪声</b>：读数围着真实值上下乱抖。<b>零偏</b>：真实值是 0，读数却总多出（或少）一点点，而且这一点点还会慢慢变。零偏被一次次累加（积分）后越积越大，算出的值慢慢离开真实值，叫<b>漂</b>（漂移）。',
        fig: figNB, figCap: '两张图的横轴都是时间（s）。左：真实值恒为 1.5（蓝绿线），读数（灰线）围着它抖，这是噪声。右：真实值恒为 0（蓝绿线），读数（红线）整体偏高并慢慢变，这是零偏。两张图是示意，不是实测数据。', st: { cam: 'hero' } },
      { id: 'accel', kick: '一个容易糊涂的词', say: '加速度计测的不是加速度，而是“比力”。',
        sub: '<b>比力</b> = 除重力以外的力（推力、空气阻力）产生的加速度。所以悬停时它读约 9.8 m/s² <b>朝上</b>（推力正托着机身）；自由落体时反而读 0。要得到真正的加速度，得先把重力补回去（第 4 章的运动方程里，重力是单独一项）。',
        read: [ro('悬停时读数', G, 2, 'm/s²', 'acc', '推力托着：朝上'), ro('自由落体时读数', 0, 1, 'm/s²', 'ink', '只有重力：读不到')],
        st: { cam: 'hero', h: 0 },
        beats: [{ at: 0.5, show: '.r0' }, { at: 1.4, show: '.r1' }] },
      { id: 'imu', kick: '第一类：IMU', say: 'IMU 很快，但会漂。', toc: 'IMU：快，但会漂',
        sub: '<b>IMU</b>（惯性测量单元）= <b>陀螺仪</b>（测机身转多快）+ <b>加速度计</b>，装在飞控板上（第 1 章讲过）。',
        chipCols: 1, chips: [{ t: '陀螺仪', s: '测角速度。每秒上千次，短时间很准；零偏积成角度，越漂越远。' }, { t: '加速度计', s: '测比力，也很快；零偏积分两次得高度，漂得更快。' }],
        st: { cam: 'top', cdist: 1.6, h: 'land', spin: 0, rot: 0 },
        beats: [{ at: 0.8, chip: 0 }, { at: 2.4, chip: [0, 1] }],
        more: [{ t: 'PX4 怎么清理陀螺仪读数', html: img('px4_imu_pipeline.png', 'PX4 陀螺仪处理流程图', 'PX4 里陀螺仪读数先校准、减去估计的零偏 b̂<sub>G</sub>、再陷波和低通滤波，才给角速度环用。Image: PX4 User Guide, CC BY 4.0', 640, 1) }] },
      { id: 'others', kick: '第二类：其余传感器', say: '其余的不漂，但慢、抖或晚到。', toc: '其余传感器：不漂，但慢、抖或晚',
        sub: '它们直接测位置或高度，所以不会越积越大；代价是更新慢、噪声大，或者数据晚到。点开“深入”可以看完整对照表。',
        chipCols: 1, chips: [{ t: '气压计', s: '每升高 1 m，气压约少 12 Pa。不累积，但噪声几十 cm。' }, { t: '卫星定位', s: '户外有绝对参考；米级误差，室内基本不能用。' }, { t: '测距仪', s: '离地近时很准；量程有限，倾斜时读数变长。' }, { t: '磁力计', s: '给绝对朝向；电机电流、金属会干扰。' }, { t: '动捕 / 视觉', s: '室内可到毫米级；要场地，晚几十 ms。' }],
        st: { cam: 'top', cdist: 1.6, h: 'land', spin: 0, rot: 0 },
        beats: [{ at: 0.6, chip: 0 }, { at: 1.6, chip: 1 }, { at: 2.6, chip: 2 }, { at: 3.6, chip: 3 }, { at: 4.6, chip: 4 }],
        more: [{ t: '完整对照表', html: sensorTable + '<p>要估计的是位置（含高度）、速度、姿态（倾角和朝向）、角速度，还要顺带估计传感器自己的偏差。</p>' }] },

      /* ---------- 只用一个都不行 ---------- */
      { sec: '只用一个都不行', kick: '同一个实验', say: '同一个实验，控制器换三种方式读高度。', small: 1,
        sub: '飞机在 1.5 m 和 2.5 m 之间每 4 秒来回飞一次。控制器要根据“现在多高”来调推力，这个高度可以来自：<b>只用加速度计积分</b>、<b>只用气压计</b>，或者<b>融合</b>两者（后面讲怎么融）。下面三幕是同一个实验（就是本章“动手”那一幕的模型，固定了随机数）。',
        st: { cam: 'hero', cdist: 2.4 } },
      { id: 'run-acc', kick: '只信加速度计', say: '估计贴着目标，真实高度却漂走了。', small: 1,
        sub: '读数要积分两次（第 4 章：加速度 → 速度 → 高度），零偏也跟着越积越大。控制器一直觉得自己在目标上，实际越飘越远。',
        fig: drFig(RUNS[0]), figCap: `横轴：时间（s）；纵轴：高度（m）。橙色虚线：目标；蓝色：控制器读到的高度（估计值）；蓝绿：真实高度。标题里的“误差”是第 4–12 秒估计值离真实高度的<b>均方根</b>：把每一刻的误差平方、取平均、再开方，可以理解成“平均差多少”。这里是 ${(RUNS[0][0].rms * 100).toFixed(0)} cm。`,
        st: { cam: 'hero' } },
      { id: 'run-baro', kick: '只信气压计', say: '不漂，但噪声直接传给控制器，飞机跟着抖。', small: 1,
        sub: '气压计每 0.02 s 给一个读数（50 次/秒），每个读数带着约 25 cm 的噪声。控制器把它当真，推力跟着乱动。',
        fig: drFig(RUNS[1]), figCap: `横轴：时间（s）；纵轴：高度（m）。橙色虚线：目标；蓝色：控制器读到的高度，也就是气压计读数；蓝绿：真实高度。误差（均方根）${(RUNS[1][0].rms * 100).toFixed(0)} cm。`,
        st: { cam: 'hero' } },
      { id: 'run-fuse', kick: '融合', say: '两个一起用，误差降到约 5 cm。', small: 1,
        sub: '加速度计管“快”，气压计管“不漂”：每一刻先用加速度计往前推，再用气压计把它拉回来。怎么拉，是接下来几幕的内容。',
        fig: drFig(RUNS[2]), figCap: `横轴：时间（s）；纵轴：高度（m）。橙色虚线：目标；蓝色：融合后的估计值；蓝绿：真实高度；灰色：气压计读数。误差（均方根）${(RUNS[2][0].rms * 100).toFixed(0)} cm，比只信气压计小得多，也没有漂。`,
        st: { cam: 'hero' } },

      /* ---------- 预测 ---------- */
      { sec: '预测', id: 'pred', kick: '第一步：预测', say: '先“预测”：用上一刻的估计，往前推一小步。', small: 1, toc: '预测：往前推一小步',
        sub: '<b>状态估计</b> = 根据模型和各种传感器，算出飞机此刻的位置、速度、姿态的最好猜测。每一步先预测：第 4 章的仿真器用“力 ÷ 质量”算加速度，再一步步积分；估计器做同一件事，只是加速度直接拿加速度计的读数（已扣掉重力）。',
        fig: figPred, figCap: '预测一步：从上一刻的估计（蓝）和 IMU 读数（蓝绿）出发，经第 4 章的运动方程，得到预测（蓝）。高度单位 m，速度 m/s，加速度 m/s²，Δt = 0.02 s。点一下，一步一步看。',
        cap: '点一下，看这一步怎么算。',
        beats: [
          { click: true, on: ['.f-prev'], focus: { t: '.f-prev', label: '上一刻' }, cap: '<b>上一刻</b>：高度 1.500 m，速度 0.50 m/s。' },
          { click: true, on: ['.f-imu', '.f-a2'], focus: { t: '.f-imu', label: 'IMU' }, cap: '<b>IMU 读数</b>代替第 4 章里的“力 ÷ 质量”：悬停附近，扣掉重力后的加速度约 0。' },
          { click: true, on: ['.f-prev', '.f-imu', '.f-a1', '.f-a2', '.f-model', '.f-a3', '.f-pred'], focus: { t: '.f-pred', label: '预测' }, cap: '<b>1.500 + 0.50 × 0.02 = 1.510 m</b>：往前推 0.02 s。' }] },
      { kick: '预测的式子', type: 'formula', say: '预测 = 上一刻的值 + 变化的快慢 × 一步的时间。',
        tex: ['\\cb{\\hat p^-_{k+1}} = \\cb{\\hat p_k} + \\cb{\\hat v_k}\\,\\Delta t', '\\cb{\\hat v^-_{k+1}} = \\cb{\\hat v_k} + (\\cacc{a_m} - \\hat b)\\,\\Delta t'],
        sym: [['\\hat p,\\ \\hat v', '估计的高度（m）、速度（m/s）；头上的帽子 ^ = “估计值，不是真实值”'], ['\\hat p^-,\\ \\hat v^-', '刚预测出来的值；右上角的 − = 还没被测量纠正'], ['k,\\ k+1', '第 k 步、下一步'], ['a_m', '加速度计读数（m = measured，测到的），已扣掉重力（m/s²）'], ['\\hat b', '估计出的零偏（m/s²），要从读数里减掉'], ['\\Delta t', '一步的时间，这里 0.02 s（读“德尔塔 t”）']],
        sub: '读法：<b>预测高度 = 上一刻的高度 + 速度 × 一步的时间</b>；<b>预测速度 = 上一刻的速度 + (加速度计读数 − 零偏) × 一步的时间</b>。第一行就是“走了多远 = 速度 × 时间”，第二行是“速度多了多少 = 加速度 × 时间”。',
        st: { cam: 'hero' } },
      { kick: '代进数', say: '1.500 + 0.50 × 0.02 = 1.510 m。',
        sub: '这一步只用 IMU，很快；但加速度计一旦有零偏，预测就会一点点偏。所以每一步还要用测量来纠正。',
        read: [ro('上一刻高度', PREV, 3, 'm', 'b'), ro('速度', VEL, 2, 'm/s', 'ink'), ro('一步', DT, 2, 's', 'ink'), ro('预测高度', PRED, 3, 'm', 'b', '1.500 + 0.50 × 0.02 =')],
        st: { cam: 'hero' },
        beats: [{ at: 0.4, show: '.r0' }, { at: 1.0, show: '.r1' }, { at: 1.6, show: '.r2' }, { at: 2.4, show: '.r3' }] },

      /* ---------- 纠正 ---------- */
      { sec: '纠正', id: 'cycle', kick: '第二步：纠正', say: '预测之后，测量一来就纠正。', small: 1,
        sub: '测量就是传感器读到的值，比如气压计的高度读数。预测和测量一般不一致，要把预测<b>往测量那边拉一点</b>。',
        fig: figCycle, figCap: '估计器的一圈：① 用 IMU 和运动方程预测；② 来了一个测量（比如气压计，每 0.02 s 一个）；③ 把预测往测量拉一点。橙色圆点沿虚线走一圈。点一下，一步一步看。',
        cap: '点一下，一步一步看。',
        beats: [{ click: true, on: ['.nl-pred'], focus: { t: '.nl-pred', label: '①' }, cap: '<b>① 预测</b>：上一幕刚算完（1.510 m）。' },
          { click: true, on: ['.nl-meas'], focus: { t: '.nl-meas', label: '②' }, cap: '<b>② 测量</b>：气压计读到 1.66 m。' },
          { click: true, on: ['.nl-pred', '.nl-meas', '.nl-est'], focus: { t: '.nl-est', label: '③' }, cap: '<b>③ 纠正</b>：把预测往 1.66 拉一点，拉多少由 K 决定。' }] },
      { id: 'kform', kick: '纠正的式子', type: 'formula', say: '新的估计 = 预测 + K × (测量 − 预测)。',
        tex: '\\cacc{\\hat x} = \\cb{\\hat x^-} + \\cwarn{K}\\,(\\csoft{y} - \\cb{\\hat x^-})',
        sym: [['\\hat x^-', '预测值（上一页算的 1.510 m）'], ['y', '测量值，这里是气压计读数（1.66 m）'], ['y - \\hat x^-', '测量和预测的差（0.15 m）'], ['K', '权重，0 到 1 之间：往测量那边挪差的几分之几'], ['\\hat x', '纠正后的估计']],
        sub: 'K = 0：完全不理测量，估计 = 预测；K = 1：直接照搬测量；中间：往测量挪 K 倍的差。<b>K 越大越信测量。</b>',
        st: { cam: 'hero' } },
      { id: 'k1q', kick: '停一下，想一想', say: '预测 1.510 m，气压计读到 1.66 m。K = 1 时，融合后的估计是多少？', small: 1, type: 'pause',
        sub: '三个选项：A 1.510 m（只信预测）；B 1.66 m（等于读数）；C 1.585 m（两者平均）。',
        think: { a: 'B：1.66 m，等于读数。', why: 'K = 1 时 1.510 + 1 × 0.15 = 1.66，就是“只用气压计”，14 cm 的噪声原样进来（真实是 1.52）。下一幕拖 K 试试。' },
        st: { cam: 'hero' } },
      { id: 'kdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖动 K，看融合点往哪边走。', toc: '动手：拖 K',
        task: '<ol><li>把 K 拖到 0：融合点停在预测（蓝点）上，估计 = 1.510 m。</li><li>拖到 1：融合点跳到气压计读数（灰点）1.66 m，红色，离真实差 14 cm。</li><li>再慢慢拖回 0.06 附近：融合点几乎落在真实 1.52 m 上（离真实只差 1 mm 左右）。K 约 0.07 时刚好是 1.52。</li></ol>',
        st: { cam: 'hero' }, mount: kdemo },
      { id: 'cf', kick: '两种定 K 的办法', say: 'K 固定不变，叫互补滤波；自动算 K，叫卡尔曼滤波。', small: 1, toc: '互补滤波与卡尔曼滤波',
        sub: '<b>互补滤波</b>：K 固定，本章的实验用的就是它。<b>卡尔曼滤波</b>：除了估计值，还记着“它有多不确定”，根据预测和测量各自有多不准，<b>每一步自动算出 K</b>。PX4 里用的是它的一个版本，后面讲。',
        st: { cam: 'hero' },
        more: [{ t: '卡尔曼滤波怎么“自动算 K”', html: `<p>卡尔曼滤波除了估计值，还记着它“有多不确定”（方差 P：不确定度的平方）。一维时 ${K.tex('K = \\dfrac{P^-}{P^- + R}')}，R 是测量噪声的方差；预测让 P 变大，每次融合后 ${K.tex('P = (1-K)\\,P^-')}。</p>
<p>代进数：气压计噪声 25 cm，R = 0.25² = ${RR} m²。要得到 K = ${KW}，需要 P⁻ = K·R ÷ (1 − K) = ${KW} × ${RR} ÷ ${1 - KW} ≈ ${PM.toFixed(4)} m²，也就是预测的不确定度约 ${(Math.sqrt(PM) * 100).toFixed(1)} cm：预测约 6 cm 准、读数约 25 cm 准，所以只往读数那边挪一点点。</p>` }] },

      /* ---------- 用数字走一遍 ---------- */
      { sec: '用数字走一遍', id: 'walk', kick: '用数字走一遍', say: '一次“预测 → 测量 → 融合”，用真实数字走一遍。', small: 1, toc: '用数字走一遍',
        fig: figWalk, figCap: '横轴：高度（m），只画 1.45–1.70 一小段。蓝点：估计（上一刻、预测）；灰点：气压计读数；橙色括号：测量与预测的差；蓝绿点：真实高度 1.52 m（估计器不知道）。点一下，一步一步看。',
        cap: '点一下，一步一步看。',
        beats: [
          { click: true, on: ['.w-prev'], focus: { t: '.w-prev', label: '上一刻' }, cap: '<b>上一刻</b>：估计高度 1.500 m，用加速度计积分出的速度 0.50 m/s。气压计每 0.02 s 来一次读数（50 次/秒）。' },
          { click: true, on: ['.w-pred'], focus: { t: '.w-pred', label: '预测' }, cap: '<b>预测</b>：1.500 + 0.50 × 0.02 = <b>1.510 m</b>。这一步只用 IMU，很快，但有零偏就会一点点偏。' },
          { click: true, on: ['.w-pred', '.w-meas', '.w-true'], focus: { t: '.w-meas', label: '测量' }, cap: '<b>测量</b>：气压计读到 <b>1.66 m</b>；真实其实是 1.52 m，这次读数正好多抖了 14 cm。测量减预测，差 <b>0.15 m</b>。' },
          { click: true, on: ['.w-pred', '.w-meas', '.w-fuse', '.w-true'], focus: { t: '.w-fuse', label: '融合' }, cap: '<b>融合</b>：1.510 + 0.06 × 0.15 = <b>1.519 m</b>，离真实 1.52 只差 1 mm。K = 0.06 的来历：实验里调的旋钮叫“融合权重” w，每来一个气压计读数 K = 3 × w × 0.02，默认 w = 1，所以 K = 0.06。' },
          { click: true, on: ['.w-prev', '.w-pred', '.w-meas', '.w-fuse', '.w-true'], focus: null, cap: '<b>K 怎么选</b>：K = 1 就是“只用气压计”，噪声原样进来（差 14 cm）；K = 0 就是“只用 IMU”，这一次看着不错，但零偏永远纠不回来。所以取中间。' }] },
      { id: 'drift', kick: '零偏造成的误差', say: '零偏 0.1 m/s²：1 秒差 5 cm，10 秒差 5 m。',
        sub: '只用 IMU 时，高度误差 = ½ × 零偏 × 时间²。1 s：½ × 0.1 × 1² = 0.05 m；10 s：½ × 0.1 × 10² = 5 m。',
        fig: figDrift, figCap: '横轴：时间（s）；纵轴：高度误差（m）。红线：零偏 0.1 m/s² 造成的误差，开口越来越大，这就是“漂”。', st: { cam: 'hero' } },
      { id: 'biasest', kick: '顺便估计零偏', say: '融合时顺便估计出零偏，扣掉它，预测就不再漂。', small: 1,
        sub: `融合时“测量减预测”老是同一个方向，说明 IMU 有零偏。估计器把这个偏差一点点估出来（公式里的 b̂），预测时扣掉。本图是实验里权重 1 的一次运行：3 秒后，估计出的零偏在 ${f2(BIASRUN.lo)}–${f2(BIASRUN.hi)} 之间摆动，平均约 ${f2(BIASRUN.mean)}，已接近实际值 0.1。`,
        fig: figBias, figCap: '横轴：时间（s）；纵轴：估计出的加速度计零偏（m/s²）。蓝线：估计值；绿色虚线：实际零偏 0.1。起初从 0 开始，几秒内靠近实际值，并有一些上下摆动。', st: { cam: 'hero' } },

      /* ---------- 权重 ---------- */
      { sec: '权重两头都不好', id: 'trade', kick: '权重怎么取', say: '太信 IMU，零偏纠得慢；太信测量，噪声传进来。', small: 1, toc: '权重：两头都不好',
        sub: '实验里调的不是 K 本身，而是<b>融合权重</b> w：w 越大越信气压计（K = 3 × w × 0.02，默认 w = 1 时 K = 0.06）。图把 w 从 0.1 扫到 10，横轴按倍数排：0.1、0.3、1、3、10，每格约放大 3 倍。',
        fig: figTrade, figCap: '横轴：融合权重 w（对数刻度）；纵轴：估计误差（均方根，cm）。曲线呈“U”形：左边零偏纠得慢，右边噪声传进来，最低约 ' + best[1].toFixed(0) + ' cm。点一下，看三个位置。',
        cap: '点一下，看三个位置。',
        beats: [{ click: true, on: ['.t-left'], focus: { t: '.t-left', label: '太小' }, cap: '<b>w 太小</b>：几乎只信加速度计，零偏纠得慢，误差大（w = 0.1 时约 1 m，超出图外）。' },
          { click: true, on: ['.t-right'], focus: { t: '.t-right', label: '太大' }, cap: '<b>w 太大</b>：几乎只信气压计，噪声原样传进来，误差又慢慢变大。' },
          { click: true, on: ['.t-left', '.t-right', '.t-best'], focus: { t: '.t-best', label: '最低' }, cap: `<b>取中间</b>：最低约 ${best[1].toFixed(0)} cm；默认 w = 1 时约 5 cm。` }] },
      { id: 'tdemo', kick: '动手', type: 'demo', place: 'plate', say: '拖动融合权重，橙点沿曲线走。', toc: '动手：拖权重',
        task: '<ol><li>把权重拖到最左（0.1）：误差远超过 50 cm，超出图外。</li><li>慢慢往右拖：误差先快速下降，在 0.5–1 附近最低（约 5 cm）。</li><li>继续拖到最右（10）：误差又慢慢升到 15 cm 以上，原因是噪声传进来。</li></ol>',
        st: { cam: 'hero' }, mount: tradeDemo,
        more: [{ t: '这条曲线怎么来的', html: '<p>同一个模型，融合权重从 0.1 扫到 10，每个值用 4 个随机种子各跑 24 秒，取第 4 秒以后估计误差的均方根再平均。</p>' }] },

      /* ---------- 动手 ---------- */
      { sec: '动手', id: 'estq', kick: '停一下，想一想', say: '控制器只读“加速度计积分”出来的高度，飞 10 秒后，真实高度会怎样？', small: 1, type: 'pause',
        sub: '前面几章的实验，控制器读的都是仿真里的<b>真实</b>状态，没有噪声也没有延迟。真飞机做不到。下一幕让控制器改读估计值。三个选项：A 一直在目标上；B 越漂越远；C 围着目标小幅抖动。',
        think: { a: 'B：越漂越远。', why: '零偏积分两次，误差 ≈ ½ × 零偏 × t²。控制器以为自己在目标上，真实高度却越漂越远。下一幕选“只用加速度计积分”就能看到。' },
        st: { cam: 'hero' } },
      { id: 'est', kick: '动手', type: 'demo', place: 'plate', say: '换三种高度来源，看飞机飞得怎么样。', toc: '动手：读估计高度',
        task: '<ol><li>先选“只用加速度计积分”：蓝色半透明飞机（它以为的位置）贴着目标，实心飞机（真实）越漂越远，估计误差越来越大。</li><li>选“融合”，权重保持 1：估计误差约几 cm，真实高度跟得上目标，零偏读数靠近 0.1。</li><li>仍选“融合”，把权重拖到最左再拖到最右，各停几秒：左边纠偏慢，右边噪声传进来。</li></ol>',
        st: { cam: 'hero' }, mount: estDemo,
        more: [{ t: '一个提醒', html: '<p>前面几章的实验读的是真实值。这里是第一次让控制器读估计值。真飞机的控制器永远只能读到估计值。</p>' }] },

      /* ---------- 前后章 ---------- */
      { sec: '前后章', id: 'link', kick: '这一章的位置', say: '状态估计夹在传感器和控制器中间。', small: 1,
        sub: '传感器的读数进来，估计值出去给控制器。预测时用到第 4 章的动力学模型。',
        fig: figLink, figCap: '从左到右：传感器的读数进来，状态估计算出估计值，交给控制器，控制器给电机，飞机动了，传感器读数又变。橙色虚线框里的状态估计和控制器，在 PX4 里都是软件模块。点一下，一步一步看。',
        cap: '点一下，一步一步看。',
        beats: [{ click: true, on: ['.l-sens', '.l-a1'], focus: { t: '.l-sens', label: '读数' }, cap: '<b>传感器</b>（第 1 章）的读数进来。' },
          { click: true, on: ['.l-est', '.l-model'], focus: { t: '.l-model', label: '第 4 章' }, cap: '<b>预测</b>用第 4 章的动力学模型。' },
          { click: true, on: ['.l-ctl', '.l-a2'], focus: { t: '.l-a2', label: '估计值' }, cap: '<b>估计值</b>交给控制器（第二部分）。' },
          { click: true, on: ['.l-sens', '.l-a1', '.l-est', '.l-model', '.l-ctl', '.l-a2', '.l-px4'], focus: { t: '.l-px4', label: 'PX4' }, cap: '两者都是 <b>PX4</b> 的模块（第 6 章）。' }] },

      /* ---------- EKF2 ---------- */
      { sec: 'PX4 里叫 EKF2', id: 'ekf', kick: 'PX4 里的名字', say: 'PX4 里做状态估计的模块，叫 EKF2。', small: 1,
        sub: '<b>PX4</b> 是最常用的开源飞控软件（第 6 章细讲）。<b>EKF</b> = 扩展卡尔曼滤波器（Extended Kalman Filter）：卡尔曼滤波（自动算 K）的一个版本，能处理旋转这类“不成简单比例”的情况。它的预测和本章一样用“IMU + 运动方程”，同时估计姿态、速度、位置和传感器零偏。',
        st: { cam: 'hero' } },
      { id: 'href', kick: '高度跟着谁走', say: '高度长期跟着哪个传感器，由参数 EKF2_HGT_REF 选。', small: 1,
        sub: '<b>参考源</b> = 估计出的高度长期跟随的那个传感器；其他传感器（比如气压计）也同时融合进来。出厂值是 1（卫星定位）；室内用动捕时通常改成 3。',
        chipCols: 2, chips: [{ t: '0', s: '气压计' }, { t: '1（出厂）', s: '卫星定位' }, { t: '2', s: '测距仪' }, { t: '3', s: '视觉（室内动捕常用）' }],
        st: { cam: 'hero' }, beats: [{ at: 0.6, chip: 0 }, { at: 1.4, chip: 1 }, { at: 2.2, chip: 2 }, { at: 3.0, chip: 3 }] },
      { id: 'delay', kick: '慢传感器晚到', say: '慢传感器晚到：先在测量那一刻融合，再用 IMU 推到现在。', small: 1, toc: '延迟的测量：先融合，再推到现在',
        fig: figEKF, figCap: '横轴：时间。蓝绿小竖线：IMU 读数，很密。蓝点：一次测量，它测的是“稍早的那一刻”，传到估计器已是几十毫秒（ms）后。橙色虚线：现在。点一下，一步一步看。',
        cap: '点一下，一步一步看。',
        beats: [{ click: true, on: ['.e-imu'], focus: { t: '.e-imu', label: 'IMU' }, cap: 'IMU 读数很密，一直在来。' },
          { click: true, on: ['.e-meas', '.e-delay'], focus: { t: '.e-meas', label: '测量' }, cap: '测量<b>晚到几十 ms</b>。' },
          { click: true, on: ['.e-meas', '.e-fuse'], focus: { t: '.e-fuse', label: '①' }, cap: '<b>① 在“测量那一刻”融合</b>。' },
          { click: true, on: ['.e-imu', '.e-meas', '.e-delay', '.e-fuse', '.e-arc'], focus: { t: '.e-arc', label: '②' }, cap: '<b>② 用这段 IMU 推到“现在”</b>。' }] },
      { id: 'ekfn', kick: '一个数字', say: '预测周期 10 ms：EKF2_PREDICT_US = 10 000 µs。', small: 1,
        sub: '估计值永远有误差，也有延迟。控制器能做到的精度，不可能好过它所用的估计值。',
        read: [ro('EKF2_PREDICT_US', 10000, 0, 'µs', 'ink'), ro('= 周期', 10, 0, 'ms', 'acc', '10 000 µs ÷ 1000 =')],
        st: { cam: 'hero' }, beats: [{ at: 0.5, show: '.r0' }, { at: 1.4, show: '.r1' }],
        more: [{ t: 'EKF2 还估计什么、倾角怎么估', html: `<ul>
<li>EKF2 估计的量还包括地磁场、风速等。它的预测不用电机推力模型。气压计的偏差也会被估计掉。</li>
<li><b>倾角是怎么估出来的</b>：陀螺仪积分会漂；加速度计在飞行时主要测到的是推力方向，不能直接当作“重力朝哪”。EKF2 通过比较“用 IMU 推算的速度”和“测量到的速度或位置”来发现倾角误差。</li>
<li>预测周期由 EKF2_PREDICT_US 设定，出厂值 10000 微秒（10 ms）。</li></ul>` },
          { t: '真机上会碰到的 EKF2 参数和现象', html: `<div class="tblwrap"><table class="tbl">
<tr><th>你会碰到的</th><th>是什么</th></tr>
<tr><td>EKF2_HGT_REF</td><td>高度参考源（出厂 1 = 卫星定位）；室内动捕常改为 3 = 视觉</td></tr>
<tr><td>EKF2_EV_CTRL、EKF2_EV_DELAY</td><td>是否融合外部视觉 / 动捕的位置、速度、朝向；它们晚到多少毫秒</td></tr>
<tr><td>EKF2_GPS_CTRL、EKF2_BARO_CTRL</td><td>是否融合卫星定位、气压计</td></tr>
<tr><td>地面站里的“估计器未就绪”</td><td>EKF2 还没收敛时，PX4 不让进需要位置的飞行模式（第 6 章）</td></tr>
<tr><td>飞行日志里的 innovation（新息）</td><td>就是本章的“测量 − 预测”；长期偏向一边，说明有零偏或参数（比如延迟）设错</td></tr>
</table></div>` }] },

      /* ---------- 小测验 ---------- */
      { sec: '小测验', type: 'quiz', q: '飞机悬停不动时，机上加速度计在竖直方向读到的大约是多少？',
        o: ['0', '约 9.8 m/s²，朝上', '约 9.8 m/s²，朝下', '取决于飞行高度'], a: 1,
        e: '加速度计测的是除重力以外的力产生的加速度（比力）。悬停时推力正好托住重力，所以读数约 9.8 m/s² 朝上；要得到真实加速度（此时为 0），必须先把重力补回去。容易选的“0”是自由落体时的读数。',
        w: { 0: '0 是自由落体时的读数（只有重力，没有推力）。悬停时推力托着机身，加速度计测得到它。', 2: '朝下是重力的方向；加速度计测的是除重力以外的力，悬停时就是向上的推力。', 3: '读数取决于推力产生的加速度，和飞行高度无关；悬停就是约 9.8 m/s² 朝上。' },
        h: '翻回@{accel}：比力是“除重力以外”的力产生的加速度。', st: { cam: 'hero' } },
      { type: 'quiz', q: '只用加速度计积分来算高度，为什么很快就不行了？',
        o: ['加速度计太慢', '读数里的小零偏积分两次后，误差随时间平方增长', '加速度计测不到竖直方向', '积分在计算机里算不准'], a: 1,
        e: '误差 ≈ ½ × 零偏 × 时间²。0.05 m/s² 的零偏，10 秒后约 2.5 米。实验里选“只用加速度计积分”就能看到它飘走。加速度计其实很快，也能测竖直方向；计算机的积分本身也算得准，问题出在零偏被一次次累加。',
        w: { 0: '加速度计其实很快、很灵敏，慢的不是它。问题出在零偏被累加。', 2: '它能测竖直方向（悬停时正读着约 9.8 m/s²）。', 3: '计算机的积分本身算得准；是读数里的零偏被一次次累加，越积越大。' },
        h: '想想@{drift}：误差 ≈ ½ × 零偏 × 时间²。', st: { cam: 'hero' } },
      { type: 'quiz', q: '状态估计里的“预测”一步，用的是什么？',
        o: ['只用气压计的读数', '上一刻的估计 + IMU 读数，按第 4 章的运动方程往前推一小步', '控制器的目标值', '随机猜一个值'], a: 1,
        e: '高度 ← 高度 + 速度 × Δt，速度 ← 速度 + 加速度 × Δt，加速度用加速度计读数（扣掉重力）代替“力 ÷ 质量”。这正是第 4 章仿真器往前推的方法。气压计读数是下一步“纠正”时才用的。',
        w: { 0: '气压计读数是下一步“纠正”时才用的，预测这一步只用 IMU 和运动方程。', 2: '目标值是要飞到哪里，和“此刻在哪”无关；预测用的是上一刻的估计和 IMU。', 3: '预测有明确的公式，不是猜（@{pred}）。' },
        h: '翻回@{pred}：预测用的是上一刻的估计和 IMU。', st: { cam: 'hero' } },
      { type: 'quiz', q: '融合时把权重调得非常“信气压计”，会怎样？',
        o: ['估计值最准', '气压计的噪声几乎原样传进估计值，控制器跟着抖', '零偏会变大', '估计值会越飘越远'], a: 1,
        e: '权重越大，每次测量都把估计值往读数上拉得越狠，噪声也就越多地进入估计值。反过来权重太小，零偏和漂移纠正得慢。两头都不好，要取中间。',
        w: { 0: '权重太大时误差反而变大（@{trade}曲线的右端翘起），最准的是中间。', 2: '零偏纠得慢是权重太小的问题；权重大时零偏纠得很快。', 3: '“越飘越远”是只用加速度计积分（权重太小）的现象，不是权重太大。' },
        h: '想想@{trade}：曲线右端是“太信气压计”。', st: { cam: 'hero' } },
      { type: 'quiz', q: '预测高度 1.510 m，气压计读到 1.66 m，融合权重 K = 0.06。融合后的估计值是多少？',
        o: ['1.510 m', '1.519 m', '1.585 m', '1.66 m'], a: 1,
        e: '估计值 = 预测值 + K × (测量值 − 预测值) = 1.510 + 0.06 × 0.15 = 1.519 m。K = 1 就是直接用读数 1.66 m（把噪声原样搬进来），K = 0 就是只信预测 1.510 m。',
        w: { 0: '1.510 m 是 K = 0（完全不理测量）的结果。', 2: '1.585 m 是两者平均，相当于 K = 0.5，不是 0.06。', 3: '1.66 m 是 K = 1（完全照搬测量）的结果。' },
        h: '用@{kform}的式子：1.510 + K × (1.66 − 1.510)。', st: { cam: 'hero' } },
      { type: 'quiz', q: '关于 PX4 的高度估计，下面哪一句是对的？',
        o: ['只用气压计', '只用卫星定位', '由 EKF2 融合多个传感器，长期跟随参数 EKF2_HGT_REF 选定的参考源', '直接用测距仪读数'], a: 2,
        e: '高度参考源可以选气压计、卫星定位、测距仪或视觉，出厂值是卫星定位，同时融合气压计；室内动作捕捉时通常改为视觉。“只用气压计”“只用卫星定位”都不对：EKF2 总是把多个传感器融合起来。',
        w: { 0: 'EKF2 不会只用一个传感器；气压计只是可选的参考源之一，同时也融合其他传感器。', 1: '卫星定位是出厂的参考源，但气压计等其他传感器也同时融合进来。', 3: '测距仪只是可选的参考源之一，不是“直接用读数”：读数还要经过融合。' },
        h: '翻回@{href}和@{ekf}。', st: { cam: 'hero' } },

      /* ---------- 收尾 ---------- */
      { sec: '收尾', type: 'index', kick: '本章要点', say: '想回看哪一幕，点它就跳过去。', toc: '本章要点（目录）' },
      { type: 'end', kick: '第 5 章 · 完', say: '这一章，就这三件事。',
        take: ['<b>控制器用的是估计值</b>，不是真实值：估计值有误差，也有延迟。', '<b>预测 + 纠正</b>：IMU + 第 4 章的模型往前推，测量把它拉回来，顺便估计零偏。', '<b>K 是取舍</b>：越信测量越抖，越信 IMU 纠偏越慢；卡尔曼滤波（PX4 里的 EKF2）自动算 K。'],
        st: { cam: 'wide', caz: PI + 0.6, cel: 0.24, lab: 0 },
        beats: [{ at: 0.2, set: { caz: PI + 1.4 }, dur: 10, e: 'io', amb: 1 }, { at: 0.6, show: '.k0' }, { at: 1.4, show: '.k1' }, { at: 2.2, show: '.k2' }, { at: 2.8, show: '.k3' }],
        more: [{ t: '延伸阅读与图片、模型来源', html: `<ul>
<li>PX4 官方文档：Using the ECL EKF（EKF2 原理、参数、调参）。<span class="mono">docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf.html</span></li>
<li>PX4 官方文档：用动作捕捉 / 视觉给 PX4 提供位置。<span class="mono">docs.px4.io/main/en/ros/external_position_estimation.html</span></li>
<li>R. E. Kalman, 1960. A New Approach to Linear Filtering and Prediction Problems. <i>Journal of Basic Engineering</i> (ASME), 82(1).</li>
<li>S. Thrun, W. Burgard, D. Fox, 2005. <i>Probabilistic Robotics</i>, 第 3 章. MIT Press.</li>
<li>R. Mahony, T. Hamel, J.-M. Pflimlin, 2008. Nonlinear Complementary Filters on the Special Orthogonal Group. <i>IEEE Trans. Automatic Control</i>, 53(5).</li></ul>
<p><b>图片与模型来源：</b>陀螺仪处理流程图：PX4 User Guide，CC BY 4.0，未修改。X500 三维模型：PX4-gazebo-models x500，© 2022 Rudis Laboratories，BSD-3-Clause（NXP HoverGames 机架，桨按 10 英寸缩放）。${K.ours('', '')}</p>` }] },
    ],
  });
})();

K.add({ id: 'c5', num: 5, title: '传感器与状态估计', sub: '传感器各有毛病，用模型预测、用测量纠正', render(el) {
const S = K.S;
/* page-enter motion: lines draw themselves in (not dashed / grid ones), groups pop in; delays in seconds */
const drawify = (b, d) => `<g style="--d:${d || 0.25}s">` + b.replace(/<(line|polyline|path)\b[^>]*>/g, t => (/stroke-dasharray|sv-l-grid|pathLength/.test(t) || !/class="sv-l-/.test(t)) ? t : t.replace(/class="(sv-l-[a-z]+)"/, 'class="$1 draw" pathLength="1"')) + '</g>';
const pop = (b, d) => `<g class="pop" style="--d:${d}s">${b}</g>`;
/* K.stage with the figure on top (full width, readable) and the step cards as a compact row below */
const stage = (host, o) => { const s = K.stage(host, o); s.el.style.gridTemplateColumns = 'minmax(0, 1fr)';
  const cl = s.el.querySelector('.stage-cards'); if (cl) cl.style.cssText = 'display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:8px';
  const fg = s.el.querySelector('.stage-fig'); if (fg) fg.style.position = 'static'; return s; };
/* ---- the demo's model: one height-only flight with a selectable height source (also run offline for the figures) ---- */
const ESTM = 2.74, EST_KP = 6, EST_KD = 4.5, BARO_DT = 0.02;
function rng(seed) { let s = seed >>> 0; const u = () => { s = (s * 1664525 + 1013904223) >>> 0; return (s + 0.5) / 4294967296; }; return () => Math.sqrt(-2 * Math.log(u())) * Math.cos(2 * Math.PI * u()); }
function estSim() {
  const St = { z: 1.5, vz: 0, T: ESTM * K.g, t: 0, ze: 1.5, ve: 0, be: 0, zb: 1.5, vb: 0, zbPrev: 1.5, tb: 0, zr: 1.5, zc: 1.5 };
  /* one step of h seconds; o = {src, w, noise, bias, randn} */
  St.step = (h, o) => {
    St.t += h;
    const zr = St.zr = (Math.floor(St.t / 4) % 2) ? 2.5 : 1.5;
    /* accelerometer along z, gravity already removed with the (here: exact) attitude: true acc + bias + noise */
    const am = St.T / ESTM - K.g + o.bias + 0.3 * o.randn();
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
    const u = ESTM * (K.g + EST_KP * (zr - zc) - EST_KD * vc);
    St.T += (K.clamp(u, 0, 1.95 * ESTM * K.g) - St.T) * Math.min(1, h / 0.03);
    St.vz += (St.T / ESTM - K.g) * h; St.z += St.vz * h;
    if (St.z < 0) { St.z = 0; if (St.vz < 0) St.vz = 0; }
    if (St.z > 8) { St.z = 8; if (St.vz > 0) St.vz = 0; }
  };
  return St;
}
/* offline run with a fixed random seed: returns samples [t, true z, estimate the controller used, baro reading] and the rms estimate error */
function estRun(src, w, dur, seed, noise, bias) {
  const S = estSim(), rn = rng(seed), out = []; let se = 0, n = 0;
  for (let k = 1; k <= Math.round(dur / 0.004); k++) {
    S.step(0.004, { src, w, noise: noise == null ? 0.25 : noise, bias: bias == null ? 0.1 : bias, randn: rn });
    if (k % 5 === 0) out.push([S.t, S.z, S.zc, S.zb]);
    if (S.t > 4) { se += (S.zc - S.z) ** 2; n++; }
  }
  return { out, rms: Math.sqrt(se / Math.max(1, n)) };
}

/* card with a title and several short lines: lines = [[text, cls], ...] */
function card(x, y, w, h, title, lines, cls) {
  return `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="8" class="sv-box ${cls || ''}"/>` + S.text(x + 12, y + 24, title, 'sv-t', 'start') +
    lines.map((l, i) => S.text(x + 12, y + 48 + i * 20, l[0], l[1] || 'sv-s', 'start')).join('');
}

/* ---------- figure: drift vs noise, the demo's own model run offline ---------- */
const RUNS = [['acc', '只用加速度计积分'], ['baro', '只用气压计'], ['fuse', '融合']].map(r => [estRun(r[0], 1, 12, 3), r[1], r[0]]);
const tgt = []; for (let t = 0; t <= 12; t += 0.02) tgt.push([t, (Math.floor(t / 4 + 1e-9) % 2) ? 2.5 : 1.5]);
const drPanel = (x0, r) => S.plot(x0, 0, 272, 236, { title: r[1] + '：误差 ' + (r[0].rms * 100).toFixed(0) + ' cm', x: [0, 12], y: [0, 3.5], xu: 's', xt: [0, 4, 8, 12], yt: [0, 1.5, 2.5],
  series: [...(r[2] === 'fuse' ? [{ pts: r[0].out.map(p => [p[0], p[3]]), c: 'soft' }] : []), { pts: tgt, c: 'warn', dash: 1 },
    { pts: r[0].out.map(p => [p[0], p[2]]), c: 'b' }, { pts: r[0].out.map(p => [p[0], p[1]]), c: 'acc' }] });

/* ---------- figure: the trade-off of the fusion weight (offline, same model, 4 random seeds each) ---------- */
const WS = [0.1, 0.2, 0.3, 0.5, 0.7, 1, 1.5, 2, 3, 5, 7, 10];
const curve = WS.map(w => { let a = 0; for (let sd = 1; sd <= 4; sd++) a += estRun('fuse', w, 24, sd).rms; return [Math.log10(w), a / 4 * 100]; });
const lx = w => 44 + (Math.log10(w) + 1) / 2 * (820 - 52);
const best = curve.reduce((a, p) => p[1] < a[1] ? p : a);
const figTrade = S.svg(820, 260,
  S.plot(0, 0, 820, 250, { title: '估计误差（cm，均方根）随融合权重变化', x: [-1, 1], y: [0, 40], xt: [], yt: [0, 10, 20, 30, 40], series: [{ pts: curve, c: 'b' }] }) +
  [0.1, 0.3, 1, 3, 10].map(w => S.text(lx(w), 239, w === 1 ? '1（实验默认）' : String(w), 'sv-s')).join('') +
  S.text(430, 257, '横轴：融合权重 w（按倍数排，越往右越信气压计）', 'sv-s') +
  S.text(290, 62, '← 太信加速度计：零偏纠得慢', 'sv-s bad', 'start') + S.text(290, 80, '（权重 0.1 时误差约 1 m，超出图外）', 'sv-s', 'start') +
  S.text(800, 150, '太信气压计：噪声传进来 →', 'sv-s bad', 'end') +
  S.text(lx(Math.pow(10, best[0])), 224 - best[1] / 40 * 198 - 36, '最低约 ' + best[1].toFixed(0) + ' cm', 'sv-n'),
  '融合权重两头都不好');

/* ---------- walkthrough: one predict → measure → correct cycle (numbers) ---------- */
const NL0 = 1.45, NL1 = 1.70, nx = v => 80 + (v - NL0) / (NL1 - NL0) * 680;
function nline(items, extra) {
  let b = `<line x1="60" y1="120" x2="780" y2="120" class="sv-l-ink" style="stroke-width:1.2"/>`;
  [1.45, 1.5, 1.55, 1.6, 1.65, 1.7].forEach(v => { b += `<line x1="${nx(v)}" y1="116" x2="${nx(v)}" y2="124" class="sv-l-ink" style="stroke-width:1"/>` + S.text(nx(v), 142, v.toFixed(2), 'sv-s'); });
  b += S.text(780, 160, '高度（m）', 'sv-s', 'end');
  items.forEach(it => {
    const [v, lab, c, up, an, cls] = it, x = nx(v), y = 120 - up;
    b += (cls ? `<g class="${cls}">` : '') + `<line x1="${x}" y1="120" x2="${x}" y2="${up > 0 ? y + 6 : y - 16}" class="sv-l-${c}" style="stroke-width:1.4"/><circle cx="${x}" cy="120" r="5.5" class="sv-fill-${c}"/>` +
      S.text(x + (an === 'end' ? -5 : an === 'start' ? 5 : 0), y, lab, c === 'soft' ? 'sv-t' : 'sv-s ' + c, an || undefined) + (cls ? '</g>' : '');
  });
  return S.svg(820, 200, b + (extra || ''), '高度数轴');
}
const tr = [1.52, '真实 1.52（估计器不知道）', 'acc', -62, 'start'];
const walk = [
  { svg: nline([[1.5, '上一刻的估计 1.500', 'b', 40]], S.text(410, 30, 'IMU 说：正以 0.50 m/s 上升', 'sv-t')),
    t: '<b>上一刻</b>：估计高度 <b>1.500 m</b>，用加速度计积分出的速度 0.50 m/s。气压计每 0.02 s 来一次读数（50 次/秒）。' },
  { svg: nline([[1.5, '1.500', 'b', 40, 'end'], [1.51, '预测 1.510', 'b', 70, 'start']], S.arrow(nx(1.5), 100, nx(1.51) - 4, 100, { c: 'b' }) + S.text(800, 36, '预测：1.500 + 0.50 × 0.02 = 1.510 m', 'sv-nb', 'end')),
    t: '<b>预测</b>：用第 4 章的运动方程往前推 0.02 s：1.500 + 0.50 × 0.02 = <b>1.510 m</b>（这 0.02 s 里扣掉重力后的加速度读数约为 0，速度不变）。这一步只用 IMU，很快，但有零偏就会一点点偏。' },
  { svg: nline([[1.51, '预测 1.510', 'b', 40], [1.66, '气压计 1.66', 'soft', 40], tr],
      `<path d="M${nx(1.51)} 70 v-8 H${nx(1.66)} v8" class="sv-l-warn" style="stroke-width:1.5"/>` + S.text((nx(1.51) + nx(1.66)) / 2, 54, '差 = 1.66 − 1.510 = 0.15 m', 'sv-nw')),
    t: '<b>测量</b>：气压计读到 <b>1.66 m</b>。真实高度其实是 1.52 m，这次读数正好多抖了 14 cm。测量减预测，差 <b>0.15 m</b>。' },
  { svg: nline([[1.51, '预测 1.510', 'b', 40, 'end'], [1.519, '融合后 1.519', 'b', 70, 'start'], [1.66, '气压计 1.66', 'soft', 40], tr],
      S.text(800, 36, '1.510 + 0.06 × 0.15 = 1.519 m', 'sv-nb', 'end')),
    t: '<b>融合</b>：估计值 ← 预测值 + K × 差。K = 0.06（为什么是 0.06：本章实验里调的旋钮叫“融合权重” w，每来一个气压计读数，它相当于 K = 3 × w × 0.02；默认 w = 1，所以 K = 0.06），得到 <b>1.519 m</b>，离真实 1.52 只差 1 mm。' },
  { svg: nline([[1.51, 'K = 0：1.510', 'b', 40, 'end'], [1.519, 'K = 0.06：1.519', 'acc', 70, 'start'], [1.66, 'K = 1：1.66', 'bad', 40]],
      S.text(410, 186, 'K = 1 把 14 cm 噪声原样搬进来；K = 0 永远纠不了零偏', 'sv-s')),
    t: '<b>K 怎么选</b>：K = 1 就是“只用气压计”，噪声原样进来（差 14 cm）；K = 0 就是“只用 IMU”，这一次看着不错，但零偏永远纠不回来。所以取中间。' },
  { svg: (() => {
      const drift = []; for (let t = 0; t <= 10; t += 0.1) drift.push([t, 0.5 * 0.1 * t * t]);
      const Sb = estSim(), rn = rng(1), bb = [[0, 0]];
      for (let k = 1; k <= 1500; k++) { Sb.step(0.004, { src: 'fuse', w: 1, noise: 0.25, bias: 0.1, randn: rn }); if (k % 10 === 0) bb.push([k * 0.004, Sb.be]); }
      return S.svg(820, 230, S.plot(0, 0, 400, 228, { title: '只用 IMU：零偏 0.1 m/s² 造成的高度误差', x: [0, 10], y: [0, 5], xu: 's', yt: [0, 1, 2, 3, 4, 5], series: [{ pts: drift, c: 'bad' }] }) +
        S.text(160, 150, '1 s：5 cm', 'sv-s', 'start') + S.text(330, 60, '10 s：5 m', 'sv-s bad', 'end') +
        S.plot(420, 0, 400, 228, { title: '融合时顺便估计出的零偏（m/s²）', x: [0, 6], y: [-0.05, 0.2], xu: 's', yt: [0, 0.1, 0.2], series: [{ pts: bb, c: 'b' }], hl: [{ v: 0.1, c: 'acc' }] }) + S.text(470, 88, '实际零偏 0.1', 'sv-s acc', 'start'), '零偏');
    })(),
    t: '<b>顺便估计零偏</b>：加速度计零偏 0.1 m/s²，只用 IMU 时误差 = ½ × 0.1 × t²，1 s 才 5 cm，10 s 就 5 m。融合时“测量减预测”老是同一个方向，说明 IMU 有零偏；实验里权重 1 时，3–4 秒后估计出的零偏就在 0.1 附近（上下抖约 0.03），扣掉它，预测就不再漂。' },
];

/* ---------- figure (stage): the prediction step IS the model of chapter 4 ---------- */
const figPred = S.svg(820, 210,
  `<g class="f-prev">${S.box(10, 18, 210, 70, '上一刻的估计', '高度 1.500 m，速度 0.50 m/s', 'b')}</g>` +
  `<g class="f-imu">${S.box(10, 122, 210, 70, 'IMU 读数（扣掉重力）', '竖直加速度 ≈ 0 m/s²', 'hl')}</g>` +
  `<g class="f-a1">${S.arrow(220, 53, 288, 80, { c: 'b' })}</g><g class="f-a2">${S.arrow(220, 157, 288, 130, { c: 'acc' })}${S.text(300, 196, '↑ 代替“力 ÷ 质量”', 'sv-s acc', 'start')}</g>` +
  `<g class="f-model">${S.box(290, 40, 250, 130, '运动方程（第 4 章）\n高度 ← 高度 + 速度 × Δt\n速度 ← 速度 + 加速度 × Δt', 'Δt = 0.02 s，向前推一步')}</g>` +
  `<g class="f-a3">${S.arrow(540, 105, 608, 105, { c: 'b' })}</g><g class="f-pred">${S.box(610, 70, 200, 70, '预测', '高度 1.510 m', 'b')}</g>`,
  '预测这一步，就是第 4 章仿真往前推的同一套算法');

/* ---------- figure: the predict → measure → correct cycle (a dot runs round it, one lap per baro sample) ---------- */
const CY = 'M130 55 H690 V120 H130 Z';
const figCycle = S.svg(820, 150,
  `<path d="${CY}" class="sv-l-soft draw" pathLength="1" fill="none" style="stroke-width:1.5"/>` +
  drawify(S.arrow(220, 55, 328, 55, { c: 'b' }) + S.arrow(490, 55, 598, 55, { c: 'acc' }) + S.arrow(400, 120, 380, 120, { c: 'soft' }), 0.9) +
  pop(`<g class="nl-pred">${S.box(40, 30, 180, 50, '① 预测', 'IMU + 运动方程', 'b')}</g>`, 0.3) + pop(`<g class="nl-meas">${S.box(330, 30, 160, 50, '② 测量', '气压计等', '')}</g>`, 0.6) +
  pop(`<g class="nl-est">${S.box(600, 30, 180, 50, '③ 纠正', '往测量拉 K 倍', 'hl')}</g>`, 0.9) +
  `<circle r="7" class="sv-fill-warn"><animateMotion dur="2.4s" repeatCount="indefinite" path="${CY}"/></circle>` +
  S.text(410, 143, '每来一个测量（气压计：每 0.02 s）转一圈', 'sv-s'), '预测、测量、纠正，一圈一圈地转');

/* ---------- interactive number line: drag K, see where the fused estimate lands ---------- */
const kLine = k => {
  const f = 1.51 + k * 0.15;
  return nline([[1.51, '预测 1.510', 'b', 40, 'end', 'nl-pred'], [1.66, '气压计 1.66', 'soft', 40, null, 'nl-meas'], [f, '融合 ' + f.toFixed(3), k < 0.03 || k > 0.3 ? 'bad' : 'acc', 72, f > 1.6 ? 'end' : 'start', 'nl-est'], tr],
    `<g class="nl-k">${S.text(410, 30, `${f.toFixed(3)} = 1.510 + ${k.toFixed(2)} × 0.15`, 'sv-n')}</g>` + S.text(800, 186, '离真实 1.52：' + (Math.abs(f - 1.52) * 100).toFixed(1) + ' cm', 'sv-s', 'end'));
};

/* ---------- figure (stage): EKF2 fuses on a delayed time horizon, then IMU pushes the result to now ---------- */
const figEKF = S.svg(820, 230,
  `<line x1="40" y1="150" x2="790" y2="150" class="sv-l-ink" style="stroke-width:1.2" marker-end="url(#AH-ink)"/>` + S.text(790, 172, '时间', 'sv-s', 'end') +
  `<g class="e-imu">${Array.from({ length: 36 }, (_, i) => `<line x1="${60 + i * 20}" y1="143" x2="${60 + i * 20}" y2="157" class="sv-l-acc" style="stroke-width:1.2"/>`).join('')}${S.text(60, 190, 'IMU 读数：每一小格一个，很密', 'sv-s acc', 'start')}</g>` +
  `<line x1="740" y1="40" x2="740" y2="160" class="sv-l-warn" stroke-dasharray="4 4"/>` + S.text(740, 32, '现在', 'sv-t') +
  `<g class="e-meas"><line x1="560" y1="70" x2="560" y2="160" class="sv-l-b" stroke-dasharray="4 4"/>${S.text(560, 62, '测量那一刻', 'sv-t')}<circle cx="560" cy="150" r="7" class="sv-fill-b"/></g>` +
  `<g class="e-delay"><path class="e-dp sv-l-soft" d="M566 100 H736" marker-end="url(#AH-soft)"/>${S.text(650, 92, '测量传过来要几十 ms', 'sv-s')}</g>` +
  `<g class="e-fuse">${S.text(400, 120, '① 在“测量那一刻”把测量融合进去', 'sv-s b')}</g>` +
  `<g class="e-arc"><path class="e-ap sv-l-acc" d="M560 136 Q650 112 736 136" style="stroke-width:2.6" marker-end="url(#AH-acc)"/>${S.text(650, 216, '② 用这段 IMU 把结果推到“现在”', 'sv-s acc')}</g>`,
  'EKF2 先在稍早的时刻融合，再用 IMU 推到现在');

/* ---------- figure (stage): this chapter between chapters 1, 4 and 6 ---------- */
const figLink = S.svg(820, 230,
  `<g class="l-sens">${S.box(10, 70, 130, 64, '传感器', '第 1 章：在飞控板上')}</g>` +
  `<g class="l-est">${S.box(190, 70, 190, 64, '状态估计', '本章（PX4 里叫 EKF2）', 'hl')}</g>` +
  `<g class="l-ctl">${S.box(430, 70, 170, 64, '控制器', '第二部分', 'b')}</g>` + S.box(650, 70, 160, 64, '电机 → 飞机', '第 3 章') +
  `<g class="l-model">${S.box(190, 4, 190, 44, '动力学模型（第 4 章）', '', 'b')}${S.arrow(285, 48, 285, 68, { c: 'b' })}${S.text(395, 32, '预测时用', 'sv-s b', 'start')}</g>` +
  `<g class="l-a1">${S.arrow(140, 102, 188, 102)}</g><g class="l-a2">${S.arrow(380, 102, 428, 102, { c: 'acc', label: '估计值', side: 'below' })}</g>` + S.arrow(600, 102, 648, 102) +
  S.path([[730, 134], [730, 176], [75, 176], [75, 136]], { c: 'soft' }) + S.text(400, 170, '飞机动了，传感器读数跟着变', 'sv-s') +
  `<g class="l-px4"><rect x="180" y="60" width="430" height="84" rx="10" class="sv-l-warn" fill="none" stroke-dasharray="6 5"/>${S.text(395, 214, '橙色虚线框：这两块都是 PX4 里的模块，第 6 章细讲', 'sv-s warn')}</g>`,
  '状态估计在传感器和控制器之间，预测时用到动力学模型');

const figS = K.ours('');

/* ---------- trade-off figure with a draggable weight cursor ---------- */
const rmsAt = lw => { for (let k = 0; k < curve.length - 1; k++) if (lw <= curve[k + 1][0]) { const [a, b] = [curve[k], curve[k + 1]]; return a[1] + (b[1] - a[1]) * (lw - a[0]) / (b[0] - a[0]); } return curve[curve.length - 1][1]; };
const tradeFig = w => { const lw = Math.log10(w), xx = lx(w), r = rmsAt(lw), yy = 224 - Math.min(r, 40) / 40 * 198;
  return figTrade.replace('</svg>', `<line x1="${xx}" y1="26" x2="${xx}" y2="224" class="sv-l-warn" style="stroke-width:1.5"/><circle cx="${xx}" cy="${yy}" r="6" class="sv-fill-warn"/>` +
    `<text x="${xx + (w > 3 ? -8 : 8)}" y="${Math.max(44, yy - 12)}" text-anchor="${w > 3 ? 'end' : 'start'}" class="sv-nw">权重 ${w.toFixed(1)}：${r > 40 ? '> 40' : r.toFixed(0)} cm</text></svg>`); };

el.innerHTML = `
<div id="hook5"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>陀螺仪、加速度计、气压计、卫星定位、动捕各有什么毛病？</li>
<li>“预测 → 测量 → 纠正”一次怎么算？</li>
<li>PX4 的 EKF2 做什么？</li>
</ol></div>
<p><b>先修：</b><a href="#c1">第 1 章</a> 传感器 · <a href="#c2">第 2 章</a> 姿态 · <a href="#c4">第 4 章</a> 动力学模型</p>

<h2>每个传感器都有毛病</h2>
<p class="lead1">IMU 快但会漂；其余的不漂，但慢、抖或晚到。</p>
<p>第 1 章讲过：<span class="term">IMU</span>（惯性测量单元）= 陀螺仪 + 加速度计，装在飞控板上。传感器最常见的两种毛病：<span class="term">零偏</span>：真实值是 0，读数却总多出（或少）一点点，而且这一点点还会慢慢变；<span class="term">噪声</span>：读数围着真实值上下乱抖。零偏被一次次累加（积分）以后越积越大，算出来的值慢慢离开真实值，叫<span class="term">漂</span>（漂移）。还有一个容易糊涂的词：加速度计测的不是加速度本身，而是<span class="term">比力</span>：除重力以外的力（推力、空气阻力）产生的加速度。所以悬停时它读约 9.8 m/s² 朝上，自由落体时反而读 0；要得到真正的加速度，得先把重力补回去。</p>
<div id="tiles5"></div>
${K.more('展开：完整对照表；PX4 怎么清理陀螺仪读数', `<div class="tblwrap"><table class="tbl">
<tr><th>传感器</th><th>直接测到的是什么</th><th>优点</th><th>主要毛病</th></tr>
<tr><td><b>陀螺仪</b>（IMU 的一部分）</td><td>机身转动的角速度</td><td>快（PX4 里可到每秒上千次）、短时间内很准</td><td>有一个缓慢变化的偏差（零偏）；积分成角度后误差越积越大</td></tr>
<tr><td><b>加速度计</b>（IMU 的一部分）</td><td>“比力”：除重力以外的合力产生的加速度，也就是推力和空气阻力等。悬停时读数约 9.8 m/s² 朝上，自由落体时读数为 0</td><td>快、反应灵敏</td><td>也有零偏；要先用姿态把重力补回去才能得到真实加速度；积分两次才得到位置，误差增长更快</td></tr>
<tr><td><b>气压计</b></td><td>大气压。海平面附近每升高 1 米，气压约下降 12 帕（= 空气密度 1.225 kg/m³ × g）</td><td>便宜，随时可用</td><td>噪声常有几十厘米；天气变化会让气压在几小时内变化上百帕，相当于几米的漂移；桨下气流、靠近地面或墙面也会干扰读数</td></tr>
<tr><td><b>卫星定位</b>（GNSS，全球导航卫星系统，常说的 GPS 是其中一个）</td><td>经纬度和海拔，许多接收机也给速度</td><td>户外有绝对参考，误差不会随时间累积</td><td>普通单频接收机的误差在米级，高度通常比水平方向更差；每秒只更新几次到十几次；室内基本不可用。RTK（实时动态差分）等技术可以做到厘米级</td></tr>
<tr><td><b>测距仪</b>（激光或超声波，朝下）</td><td>沿着光束方向到下方物体的距离</td><td>近距离离地高度很准</td><td>量程有限；机身倾斜时读数变长（离地高度 ≈ 读数 × cos 倾角）；下面是桌子、草地还是地面，它分不清</td></tr>
<tr><td><b>磁力计</b></td><td>地磁场方向，用来定朝向</td><td>给出绝对朝向</td><td>电机电流和金属物体会干扰</td></tr>
<tr><td><b>动作捕捉 / 视觉</b></td><td>外部相机看机身上的标记点，或机载相机看环境，得到位置和朝向</td><td>室内动作捕捉可到毫米级</td><td>需要专门场地或足够的光照和纹理；数据要经过无线传输，有几十毫秒延迟</td></tr>
</table></div>
<p>要估计的是位置（含高度）、速度、姿态（倾角和朝向）、角速度，还要顺带估计传感器自己的偏差。<span class="term">IMU</span> = 惯性测量单元（陀螺仪 + 加速度计）。</p>
<figure class="svgfig"><img src="assets/img/px4_imu_pipeline.png" alt="PX4 陀螺仪处理流程图" style="width:100%;max-width:760px;background:#fff;border-radius:6px"><figcaption>PX4 里陀螺仪读数先校准、减去估计的零偏 b̂<sub>G</sub>、再陷波和低通滤波，才给角速度环用。Image: PX4 User Guide, CC BY 4.0</figcaption></figure>`)}

<h2>只用一个都不行</h2>
<p class="lead1">控制器要知道“现在多高”。只靠一个传感器，要么漂、要么抖。</p>
<p class="legend">三张图是同一个实验：控制器让飞机在 1.5 m 和 2.5 m 之间来回飞，只是读的高度来源不同（就是本章“动手”实验的模型，固定了随机数）。横轴：时间（s）；纵轴：高度（m）。<b>橙色虚线</b>：目标；<b>蓝色</b>：控制器读到的高度（估计值）；<b>蓝绿</b>：真实高度；<b>灰色</b>：气压计读数。只用加速度计时，要把读数<b>积分两次</b>（第 4 章：加速度 → 速度 → 高度），零偏也跟着越积越大。标题里的“误差”是第 4–12 秒估计值离真实高度的<span class="term">均方根</span>：把每一刻的误差平方、取平均、再开方，可以理解成“平均差多少”。</p>
<div id="stDrift"></div>

<h2>预测：用第 4 章的模型</h2>
<p class="lead1">估计器每一步先“预测”：用上一刻的估计和 IMU 读数，往前推一小步。</p>
<p>第 4 章的仿真器用“力 ÷ 质量”算出加速度，再一步步积分。估计器做的是同一件事，只是加速度不用算，直接拿加速度计的读数（已扣掉重力）。<span class="term">状态估计</span>就是：根据模型和各种传感器，算出飞机此刻的位置、速度、姿态的最好猜测。</p>
<div id="stPred"></div>
<div class="formula" id="fPred">${K.tex('\\q{pred}{\\cb{\\hat p^-_{k+1}}} = \\q{prev}{\\cb{\\hat p_k + \\hat v_k}}\\,\\Delta t \\qquad \\hat v^-_{k+1} = \\hat v_k + (\\q{imu}{\\cacc{a_m}} - \\hat b)\\,\\Delta t', { display: true })}</div>
<p class="legend">读法：<b>预测高度 = 上一刻的高度 + 速度 × 一步的时间</b>；<b>预测速度 = 上一刻的速度 + (加速度计读数 − 零偏) × 一步的时间</b>。字母头上的帽子 ^ 表示“估计值”（不是真实值）；右上角的 − 表示“刚预测出来、还没被测量纠正”；下标 k 表示第 k 步。p̂：估计高度；v̂：估计速度；a<sub>m</sub>：加速度计读数（m 指 measured，测到的）；b̂：估计出的零偏；Δt：一步的时间，这里 0.02 s。</p>

<h2>纠正：把预测拉向测量</h2>
<p class="lead1">测量来了，把预测往测量那边拉一点；拉多少，由权重 K 决定。</p>
${K.fig(figCycle, '')}
<div class="formula" id="fK">${K.tex('\\q{nl-est}{\\cacc{\\hat x}} = \\q{nl-pred}{\\cb{\\hat x^-}} + \\q{nl-k}{\\cwarn{K}}\\,(\\q{nl-meas}{\\csoft{y}} - \\cb{\\hat x^-})', { display: true })}</div>
<p class="legend">读法：<b>新的估计 = 预测 + K × (测量 − 预测)</b>。x̂<sup>−</sup>：预测值（上一页算的）；x̂：纠正后的估计；y：测量值，这里是气压计读数；括号里“测量 − 预测”是两者的差。K：0 到 1 之间的权重，K = 0 完全不理测量，K = 1 直接照搬测量，中间就往测量挪 K 倍的差。K 一直固定不变的叫<span class="term">互补滤波</span>（本章实验用的就是它）；根据预测和测量各自有多不准、每一步自动算出 K 的叫<span class="term">卡尔曼滤波</span>。</p>
<div id="pK"></div>
<div id="kfig"></div>
<p class="try" data-chip="试一试">拖 K：K = 0 时融合点停在预测（蓝），K = 1 时跳到气压计读数（灰）。看右下角“离真实 1.52”在 K 多大时最小。</p>
${K.more('展开：卡尔曼滤波怎么“自动算 K”', `
<p>卡尔曼滤波除了估计值，还记着它“有多不确定”（方差 P）。一维时 ${K.tex('K = \\dfrac{P^-}{P^- + R}')}，R 是测量噪声的方差；预测让 P 变大，每次融合后 ${K.tex('P = (1-K)\\,P^-')}。</p>
<p>代进数：气压计噪声 25 cm，R = 0.25² = 0.0625 m²。要得到 K = 0.06，需要 P⁻ = K·R ÷ (1 − K) = 0.06 × 0.0625 ÷ 0.94 ≈ 0.0040 m²，也就是预测的不确定度约 6.3 cm：预测约 6 cm 准、读数约 25 cm 准，所以只往读数那边挪一点点。</p>`)}

<h2>用数字走一遍</h2>
<div id="walkest"></div>

<h2>权重两头都不好</h2>
<p class="lead1">太信 IMU，零偏纠得慢；太信测量，噪声传进来。</p>
<p>实验里调的不是 K 本身，而是<b>融合权重</b> w：w 越大越信气压计（每来一个读数，K = 3 × w × 0.02，默认 w = 1 时 K = 0.06）。下图把 w 从 0.1 扫到 10，看估计误差（均方根，cm）怎么变。横轴按倍数排：0.1、0.3、1、3、10，每格约放大 3 倍。<b>试一试</b>：拖下面的滑杆，橙点沿曲线走，找到误差最低的地方。</p>
<div id="trade"></div>
${K.more('展开：这条曲线怎么来的', `<p>同一个模型，融合权重从 0.1 扫到 10，每个值用 4 个随机种子各跑 24 秒，取第 4 秒以后估计误差的均方根再平均。权重 0.1 时误差约 1 m，超出图外。</p>`)}

<h2>动手</h2>
<p class="lead1">前面几章的实验，控制器读的都是仿真里的<b>真实</b>状态，没有噪声也没有延迟。真飞机做不到。这个实验让控制器改读估计值。</p>
<div id="p5"></div>
<div id="dest"></div>

<h2>和前后章的关系</h2>
<p class="lead1">状态估计夹在传感器和控制器中间：读数进来，估计值出去。</p>
<div id="stLink"></div>

<h2>PX4 里叫 EKF2</h2>
<p class="lead1">PX4 里做状态估计的模块叫 EKF2，做的就是本章的“预测 + 纠正”。</p>
<p><b>EKF</b> = 扩展卡尔曼滤波器（Extended Kalman Filter）：卡尔曼滤波（自动算 K）的一个版本，能处理旋转这类“不成简单比例”的情况。它的预测和本章一样用“IMU + 运动方程”，同时估计姿态、速度、位置和传感器零偏。高度长期跟着哪个传感器走，叫<span class="term">参考源</span>，由参数 EKF2_HGT_REF 选：0 气压计、1 卫星定位（出厂值）、2 测距仪、3 视觉；其他传感器（比如气压计）也同时融合进来。室内用动捕时通常改成 3。下面看它怎么处理一个实际问题：慢的传感器晚到。</p>
<div id="stEKF"></div>
${K.more('展开：EKF2 还估计什么、倾角怎么估', `<ul>
<li>EKF2 估计的量还包括地磁场、风速等。它的预测不用电机推力模型。气压计的偏差也会被估计掉。</li>
<li><b>倾角是怎么估出来的</b>：陀螺仪积分会漂；加速度计在飞行时主要测到的是推力方向，不能直接当作“重力朝哪”。EKF2 通过比较“用 IMU 推算的速度”和“测量到的速度或位置”来发现倾角误差。</li>
<li>预测周期由 EKF2_PREDICT_US 设定，出厂值 10000 微秒（10 ms）。</li>
<li>估计值永远有误差，也有延迟。控制器能做到的精度，不可能好过它所用的估计值。</li>
</ul>`)}
${K.more('展开：真机上你会碰到的 EKF2 参数和现象', `<div class="tblwrap"><table class="tbl">
<tr><th>你会碰到的</th><th>是什么</th></tr>
<tr><td>EKF2_HGT_REF</td><td>高度参考源（出厂 1 = 卫星定位）；室内动捕常改为 3 = 视觉</td></tr>
<tr><td>EKF2_EV_CTRL、EKF2_EV_DELAY</td><td>是否融合外部视觉 / 动捕的位置、速度、朝向；它们晚到多少毫秒</td></tr>
<tr><td>EKF2_GPS_CTRL、EKF2_BARO_CTRL</td><td>是否融合卫星定位、气压计</td></tr>
<tr><td>地面站里的“估计器未就绪”</td><td>EKF2 还没收敛时，PX4 不让进需要位置的飞行模式（第 6 章）</td></tr>
<tr><td>飞行日志里的 innovation（新息）</td><td>就是本章的“测量 − 预测”；长期偏向一边，说明有零偏或参数（比如延迟）设错</td></tr>
</table></div>`)}
${K.ours('')}

<h2>小测验</h2>
<div id="key5"></div>
<div id="qest"></div>

<h2>延伸阅读</h2>
<ul>
<li>PX4 官方文档：Using the ECL EKF（EKF2 原理、参数、调参）。<a href="https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf.html">docs.px4.io/…/tuning_the_ecl_ekf.html</a></li>
<li>PX4 官方文档：用动作捕捉 / 视觉给 PX4 提供位置。<a href="https://docs.px4.io/main/en/ros/external_position_estimation.html">docs.px4.io/…/external_position_estimation.html</a></li>
<li>R. E. Kalman, 1960. A New Approach to Linear Filtering and Prediction Problems. <i>Journal of Basic Engineering</i> (ASME), 82(1).</li>
<li>S. Thrun, W. Burgard, D. Fox, 2005. <i>Probabilistic Robotics</i>, 第 3 章. MIT Press.</li>
<li>R. Mahony, T. Hamel, J.-M. Pflimlin, 2008. Nonlinear Complementary Filters on the Special Orthogonal Group. <i>IEEE Trans. Automatic Control</i>, 53(5).</li>
</ul>
<p class="credits" style="font-size:13px;color:var(--soft)">图片与模型：陀螺仪处理流程图 — PX4 User Guide, CC BY 4.0；X500 三维模型 — PX4-gazebo-models x500，© 2022 Rudis Laboratories，BSD-3-Clause（NXP HoverGames 机架，桨按 10 英寸缩放）。</p>`;

/* page 0: cover */
K.hook(el.querySelector('#hook5'), { title: '第 5 章 · 传感器与状态估计',
  lead: '加速度计只差一点点，只靠它算高度，10 秒后就差 5 米。',
  stats: [{ v: 0.1, dec: 1, unit: 'm/s²', label: '加速度计零偏' }, { v: 10, unit: 's', label: '只靠积分飞' }, { v: 5, unit: 'm', label: '高度误差 = ½·0.1·10²' }],
  visual: 'x500', model3d: { view: { az: -0.9, el: 0.35, dist: 1.25 } } });

/* page 1: sensor tiles */
K.tiles(el.querySelector('#tiles5'), [
  { icon: 'rotate-360', title: '陀螺仪（IMU）', text: '测角速度。上千次/秒，短时很准；零偏积成角度会越漂越远。', span: [2, 1] },
  { icon: 'axis-x', title: '加速度计（IMU）', text: '测比力（推力等产生的加速度，不含重力）。零偏积分两次，漂得更快。' },
  { icon: 'gauge', title: '气压计', text: '每升 1 m 少约 12 Pa。不累积，但噪声几十 cm。' },
  { icon: 'satellite', title: '卫星定位', text: '户外绝对参考；米级误差，室内基本不能用。' },
  { icon: 'ruler-measure', title: '测距仪', text: '离地近时很准；量程有限，倾斜时读数变长。' },
  { icon: 'compass', title: '磁力计', text: '给绝对朝向；电机电流、金属会干扰。' },
  { icon: 'focus-2', title: '动捕 / 视觉', text: '室内可到毫米级；要场地，晚几十 ms。', span: [2, 1] },
]);

/* page 2: drift / noise / fusion, one panel per step */
const drFig = S.svg(820, 250, RUNS.map((r, i) => `<g class="pn-${r[2]}">${drPanel(i * 274, r)}</g>`).join(''), '三种高度来源下的真实高度和估计值');
stage(el.querySelector('#stDrift'), { svg: drFig, title: '控制器读哪个高度？', steps: [
  { t: `只信加速度计：估计贴着目标，真实高度却漂走（误差 ${(RUNS[0][0].rms * 100).toFixed(0)} cm）`, on: '.pn-acc' },
  { t: `只信气压计：噪声直接传给控制器，飞机跟着抖（${(RUNS[1][0].rms * 100).toFixed(0)} cm）`, on: '.pn-baro' },
  { t: `融合：两者都好得多（${(RUNS[2][0].rms * 100).toFixed(0)} cm）`, on: '.pn-fuse' } ] });

/* page 3: prediction stage + linked formula */
stage(el.querySelector('#stPred'), { svg: figPred, title: '拿上一刻的估计往前推一小步', steps: [
  { t: '上一刻：高度 1.500 m，速度 0.50 m/s', on: '.f-prev' },
  { t: 'IMU 读数代替“力 ÷ 质量”（第 4 章）', on: ['.f-imu', '.f-a2'], dot: '.f-a2 line' },
  { t: '1.500 + 0.50 × 0.02 = 1.510 m', on: ['.f-model', '.f-pred', '.f-a3'], dot: ['.f-a1 line', '.f-a3 line'] } ] });
K.link(el.querySelector('#fPred'), { prev: '.f-prev', imu: '.f-imu', pred: '.f-pred' });

/* page 4: predict K = 1, then the K slider on the number line */
const kBox = el.querySelector('#kfig'), kSvg = document.createElement('div'); kBox.appendChild(kSvg);
const kc = K.box(kBox, 'controls');
let kLink = null;
const drawK = v => { kSvg.innerHTML = K.fig(kLine(v), ''); if (kLink) kLink.clear(); kLink = K.link(el.querySelector('#fK'), { 'nl-est': '.nl-est', 'nl-pred': '.nl-pred', 'nl-meas': '.nl-meas', 'nl-k': '.nl-k' }); };
const kS = K.slider(kc, { id: 'c5-k', label: '拖动 K', min: 0, max: 1, step: 0.01, value: 0.06, fmt: v => v.toFixed(2), on: drawK });
drawK(kS.v);
K.predict(el.querySelector('#pK'), { q: '预测 1.510 m，气压计读到 1.66 m。K = 1 时，融合后的估计是多少？', options: ['1.510 m（只信预测）', '1.66 m（等于读数）', '1.585 m（两者平均）'], answer: 1,
  hint: 'K 越大越信测量；K = 1 就是完全照搬读数。', reveal: '对：K = 1 就是“只用气压计”，14 cm 的噪声原样进来。下面拖 K 试试。', onReveal: () => kS.set(1) });

K.steps(el.querySelector('#walkest'), { title: '用数字走一遍：一次“预测 → 测量 → 融合”', steps: walk });

/* page 6: trade-off with a draggable weight */
const trBox = el.querySelector('#trade'), trSvg = document.createElement('div'); trBox.appendChild(trSvg);
const tc = K.box(trBox, 'controls');
const WIDX = [0.1, 0.2, 0.3, 0.5, 0.7, 1, 1.5, 2, 3, 5, 7, 10];
const tS = K.slider(tc, { id: 'c5-tw', label: '融合权重', min: 0, max: WIDX.length - 1, step: 1, value: 5, fmt: v => WIDX[v].toFixed(1), on: v => { trSvg.innerHTML = K.fig(tradeFig(WIDX[v]), ''); if (K.glow) K.glow(trSvg); } });
trSvg.innerHTML = K.fig(tradeFig(WIDX[tS.v]), '同一个模型，每个权重跑 4 次取平均。'); if (K.glow) K.glow(trSvg);

/* page 8: chapter links */
stage(el.querySelector('#stLink'), { svg: figLink, title: '这一章在整条链里的位置', steps: [
  { t: '传感器（第 1 章）的读数进来', on: ['.l-sens', '.l-a1'], dot: '.l-a1 line' },
  { t: '预测用第 4 章的动力学模型', on: ['.l-est', '.l-model'], dot: '.l-model line' },
  { t: '估计值交给控制器（第二部分）', on: ['.l-ctl', '.l-a2'], dot: '.l-a2 line' },
  { t: '两者都是 PX4 的模块（第 6 章）', on: '.l-px4' } ] });

/* page 9: EKF2 delayed fusion */
stage(el.querySelector('#stEKF'), { svg: figEKF, title: '慢传感器晚到，EKF2 怎么办', steps: [
  { t: 'IMU 读数很密，一直在来', on: '.e-imu' },
  { t: '测量晚到几十 ms', on: ['.e-meas', '.e-delay'], dot: '.e-dp' },
  { t: '① 在“测量那一刻”融合', on: ['.e-meas', '.e-fuse'] },
  { t: '② 用这段 IMU 推到“现在”', on: '.e-arc', draw: '.e-ap', dot: '.e-ap' } ] });

/* page 10: key tiles */
K.tiles(el.querySelector('#key5'), [
  { icon: 'eye', title: '控制器用的是估计值', text: '估计值有误差，也有延迟。' },
  { icon: 'refresh', title: '预测 + 纠正', text: 'IMU + 第 4 章的模型预测，测量纠正，顺便估计零偏。' },
  { icon: 'adjustments', title: 'K 是取舍', text: '越信测量越抖，越信 IMU 纠偏越慢；卡尔曼滤波自动算 K。' },
  { title: 'EKF2 在 PX4 里怎么用', text: '下一章：PX4 的模块和消息。', href: '#c6', go: '去第 6 章' } ]);

/* page 7: the demo, now with a guess first and a telemetry strip */
const d = K.demo(el.querySelector('#dest'), '动手', '控制器读估计出来的高度',
  '飞机在 1.5 m 和 2.5 m 之间来回飞，控制器读的高度来自下面选的来源。<b>试一试：</b>选“融合”，把权重拖到最左再拖到最右。');
const cvs = K.box(d, 'cvs');
const cA = K.canvas(cvs, 1.0, 260), cB = K.canvas(cvs, 1.0, 260);
if (K.glow) K.glow(cB);
const ctl = K.box(d, 'controls');
const tlm = K.telemetry ? K.telemetry(d, [
  { key: 'e', label: '估计误差（6 s 均方根）', unit: 'cm', fmt: v => v.toFixed(1), warn: v => v > 10 ? 'bad' : '' },
  { key: 'b', label: '估计出的零偏', unit: 'm/s²' },
  { key: 'h', label: '稳定后离目标（均方根）', unit: 'cm', fmt: v => v.toFixed(0), warn: v => v > 10 ? 'warn' : '' }]) : null;
const ro = tlm ? null : K.box(d, 'readout');
const src = K.seg(ctl, { label: '控制器读的高度来源', options: [['true', '真实值'], ['baro', '只用气压计'], ['acc', '只用加速度计积分'], ['fuse', '融合']], value: 'true', on: () => reset() });
const sW = K.slider(ctl, { id: 'c5-w', label: '融合权重（左：更信加速度计，右：更信气压计）', min: 0.1, max: 10, step: 0.1, value: 1, fmt: v => v.toFixed(1) });
const sN = K.slider(ctl, { id: 'c5-n', label: '气压计噪声', min: 0.02, max: 0.5, step: 0.01, value: 0.25, fmt: v => (v * 100).toFixed(0) + ' cm' });
const sB = K.slider(ctl, { id: 'c5-b', label: '加速度计零偏', min: 0, max: 0.3, step: 0.01, value: 0.1, fmt: v => v.toFixed(2) + ' m/s²' });
const br = K.box(ctl, 'btnrow'); K.btn(br, '重来', () => reset(), 'primary');
let sim; const hb = K.buf(12), eb = K.buf(6), ebEst = K.buf(6);
function reset() { sim = estSim(); hb.clear(); eb.clear(); ebEst.clear(); }
reset();
K.predict(el.querySelector('#p5'), { q: '控制器只读“加速度计积分”出来的高度，飞 10 秒后，真实高度会怎样？', options: ['一直在目标上', '越漂越远', '围着目标小幅抖动'], answer: 1,
  hint: '零偏积分两次：误差 ≈ ½ × 零偏 × t²。', reveal: '对：控制器以为自己在目标上，真实高度却越漂越远。下面已经切到这种来源，看看。', onReveal: () => src.set('acc') });
K.loop(dt => {
  K.sub(dt, 0.004, h => {
    if (src.v === 'acc' && sim.t > 16) reset();
    sim.step(h, { src: src.v, w: sW.v, noise: sN.v, bias: sB.v, randn: K.randn });
    if (sim.t % 4 > 2) eb.push(sim.t, (sim.zr - sim.z) ** 2);
    ebEst.push(sim.t, (sim.zc - sim.z) ** 2);
  });
  const t = sim.t, z = sim.z, zr = sim.zr, zb = sim.zb;
  const zShow = src.v === 'true' ? z : src.v === 'baro' ? zb : sim.ze;
  hb.push(t, z, zShow, zr, zb);
  if (!cvs.offsetParent) return;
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
  if (tlm) tlm.set({ e: rms(ebEst), b: src.v === 'fuse' ? +sim.be.toFixed(2) : '—', h: rms(eb) });
  else ro.innerHTML = `<span>估计误差 <b>${rms(ebEst).toFixed(1)} cm</b></span><span>估计出的零偏 <b>${src.v === 'fuse' ? sim.be.toFixed(2) : '—'}</b></span><span>离目标 <b>${rms(eb).toFixed(0)} cm</b></span>`;
});
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>只有上下一个方向；上面几张图就是用这个模型离线跑出来的（固定了随机数种子）；融合用的是固定权重的互补滤波（三个增益 3w、3w²、w³），不是完整的卡尔曼滤波；把“加速度计读数扣掉重力”这一步当作已经做好（真实飞机要靠估计出来的姿态去扣，姿态错了也会带来误差）；没有延迟；气压计没有天气漂移和桨下气流干扰；噪声和零偏的大小是为了让现象明显而选的示意值；高度控制器是一个固定增益的简单控制器，第二部分再讲它怎么来的。');
K.texAll(el);

K.quiz(el.querySelector('#qest'), 'c5', [
  { q: '飞机悬停不动时，机上加速度计在竖直方向读到的大约是多少？', o: ['0', '约 9.8 m/s²，朝上', '约 9.8 m/s²，朝下', '取决于飞行高度'], a: 1,
    e: '加速度计测的是除重力以外的力产生的加速度（比力）。悬停时推力正好托住重力，所以读数约 9.8 m/s² 朝上；要得到真实加速度（此时为 0），必须先把重力补回去。' },
  { q: '只用加速度计积分来算高度，为什么很快就不行了？', o: ['加速度计太慢', '读数里的小零偏积分两次后，误差随时间平方增长', '加速度计测不到竖直方向', '积分在计算机里算不准'], a: 1,
    e: '误差 ≈ ½ × 零偏 × 时间²。0.05 m/s² 的零偏，10 秒后约 2.5 米。实验里选“只用加速度计积分”就能看到它飘走。加速度计其实很快，也能测竖直方向；计算机的积分本身也算得准，问题出在零偏被一次次累加。' },
  { q: '状态估计里的“预测”一步，用的是什么？', o: ['只用气压计的读数', '上一刻的估计 + IMU 读数，按第 4 章的运动方程往前推一小步', '控制器的目标值', '随机猜一个值'], a: 1,
    e: '高度 ← 高度 + 速度 × Δt，速度 ← 速度 + 加速度 × Δt，加速度用加速度计读数（扣掉重力）代替“力 ÷ 质量”。这正是第 4 章仿真器往前推的方法。气压计读数是下一步“纠正”时才用的。' },
  { q: '融合时把权重调得非常“信气压计”，会怎样？', o: ['估计值最准', '气压计的噪声几乎原样传进估计值，控制器跟着抖', '零偏会变大', '估计值会越飘越远'], a: 1,
    e: '权重越大，每次测量都把估计值往读数上拉得越狠，噪声也就越多地进入估计值。反过来权重太小，零偏和漂移纠正得慢。两头都不好，要取中间。' },
  { q: '预测高度 1.510 m，气压计读到 1.66 m，融合权重 K = 0.06。融合后的估计值是多少？', o: ['1.510 m', '1.519 m', '1.585 m', '1.66 m'], a: 1,
    e: '估计值 = 预测值 + K × (测量值 − 预测值) = 1.510 + 0.06 × 0.15 = 1.519 m。K = 1 就是直接用读数 1.66 m（把噪声原样搬进来），K = 0 就是只信预测 1.510 m。' },
  { q: '关于 PX4 的高度估计，下面哪一句是对的？', o: ['只用气压计', '只用卫星定位', '由 EKF2 融合多个传感器，长期跟随参数 EKF2_HGT_REF 选定的参考源', '直接用测距仪读数'], a: 2,
    e: '高度参考源可以选气压计、卫星定位、测距仪或视觉，出厂值是卫星定位，同时融合气压计；室内动作捕捉时通常改为视觉。“只用气压计”“只用卫星定位”都不对：EKF2 总是把多个传感器融合起来。' },
]);
} });

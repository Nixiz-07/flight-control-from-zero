K.add({ id: 'c8', num: 8, title: '级联控制：一环套一环', sub: '为什么一个 PID 不够、每一环管什么、内环为什么要快、PX4 每一环用什么控制器', render(el) {
const S = K.S;
/* page-enter motion: solid strokes draw in (not dashed / grid), groups pop in */
const drawify = (b, d) => `<g style="--d:${d || 0.25}s">` + b.replace(/<(line|polyline|path)\b[^>]*>/g, t => (/stroke-dasharray|sv-l-grid|pathLength/.test(t) || !/class="sv-l-/.test(t)) ? t : t.replace(/class="(sv-l-[a-z]+)"/, 'class="$1 draw" pathLength="1"')) + '</g>';
const pop = (b, d) => `<g class="pop" style="--d:${d}s">${b}</g>`;
const g = (cls, body) => `<g class="${cls}">${body}</g>`;
const trace = svg => svg.replace(/(<polyline [^>]*class=")(sv-l-)/g, '$1trace $2');
/* K.stage with the figure on top (full width) and the cards as a compact row below (as in c6) */
const stageTop = (host, o) => { const s = K.stage(host, o); s.el.style.gridTemplateColumns = 'minmax(0, 1fr)';
  const cl = s.el.querySelector('.stage-cards'); if (cl) cl.style.cssText = 'display:grid;grid-template-columns:repeat(auto-fit,minmax(165px,1fr));gap:8px';
  const fg = s.el.querySelector('.stage-fig'); if (fg) fg.style.position = 'static'; return s; };
const IMG = (K.drone3d && K.drone3d.base || 'assets/') + 'img/';
const TX = s => K.tex(s, { display: true });

/* ---------- numbers (course demo aircraft = K.Quad; cascade gains of the course model; tests_basics/c8/numbers.js) ---------- */
const M = 2.74, W = M * K.g, TMAX = 1.95 * W, I = 0.03, L = 0.25, rad = K.rad, deg = K.deg;
const KP = 1.2, KV = 3, KA = 8, KR = 25;                     /* position, velocity, attitude (K.att), rate (K.att) in 1/s */
const f1 = v => v.toFixed(1), f2 = v => v.toFixed(2);
/* walkthrough: target 2 m ahead, x = 0, v = 0.5 m/s, already tilted 5 deg forward, rate 0 */
const VSP = KP * 2, ASP = KV * (VSP - 0.5), TH = Math.atan2(ASP, K.g), TT = W / Math.cos(TH);
const WSP = KA * (TH - rad(5)), TQ = I * KR * WSP, DF = TQ / (2 * L);
/* braking snapshot: 0.4 m to go, 1.5 m/s, still tilted +20 deg */
const VSP2 = KP * 0.4, ASP2 = KV * (VSP2 - 1.5), TH2 = Math.atan2(ASP2, K.g), TT2 = W / Math.cos(TH2);
const WSP2 = K.clamp(KA * (TH2 - rad(20)), -7, 7), TQ2 = I * KR * WSP2, DF2 = TQ2 / (2 * L);
/* the same example with PX4 v1.18 defaults (I and D terms zero at this instant) */
const PV = 0.95 * 2, PA = 1.8 * (PV - 0.5), PTH = Math.atan2(PA, K.g), PW = 4 * 2 * Math.sin((PTH - rad(5)) / 2), PTQ = 0.15 * PW;

/* ---------- shared simulation: the course cascade on K.Quad (same as the demo) ---------- */
function cascStep(q, h, xt, so, si, zt) {
  const vdx = K.clamp(KP * so * (xt - q.x), -3, 3), vdz = K.clamp(1.5 * ((zt == null ? 2 : zt) - q.z), -2, 2);
  const ax = KV * so * (vdx - q.vx), az = 3 * (vdz - q.vz);
  const thd = K.clamp(Math.atan2(ax, K.g), -rad(35), rad(35));
  q.step(h, q.m * (K.g + az) / Math.max(0.5, Math.cos(q.th)), K.att(q, thd, si));
  return { vdx, ax, thd };
}

/* ---------- page 1: one PD from position error straight to torque, three gain sets; vs the cascade ---------- */
function runSingle(kp, kd) {
  const q = new K.Quad({ x: 0, z: 2 }), pts = [[0, 0]]; let flip = null;
  for (let n = 1; n <= 3000; n++) {
    q.step(0.002, q.m * K.g / Math.max(0.5, Math.cos(q.th)), q.I * (kp * (2 - q.x) - kd * q.vx));
    if (Math.abs(q.th) > rad(90)) { flip = [n * 0.002, q.x]; pts.push([n * 0.002, q.x]); break; }
    if (n % 20 === 0) pts.push([n * 0.002, q.x]);
  }
  return { pts, flip };
}
function runCasc(t1) { const q = new K.Quad({ x: 0, z: 2 }), pts = [[0, 0]];
  for (let n = 1; n <= t1 / 0.002; n++) { cascStep(q, 0.002, 2, 1, 1); if (n % 20 === 0) pts.push([n * 0.002, q.x]); } return pts; }
const GS = [[0.05, 0.1, '温和'], [0.1, 1, '刹车大'], [0.3, 1, '激进']];
const singles = GS.map(([a, b]) => runSingle(a, b)), cascPts = runCasc(6);
function figSingle(k) {
  const X0 = 0, Y0 = 0, Wd = 560, Hd = 260, x = [0, 6], y = [-4, 8];
  const pl = X0 + 44, pr = X0 + Wd - 8, pt = Y0 + 26, pb = Y0 + Hd - 26;
  const sx = v => pl + (v - x[0]) / (x[1] - x[0]) * (pr - pl), sy = v => pb - (K.clamp(v, y[0], y[1]) - y[0]) / (y[1] - y[0]) * (pb - pt);
  const s = singles[k];
  let b = S.plot(X0, Y0, Wd, Hd, { title: '前后位置 x（m）', x, y, xu: 's', yt: [-4, 0, 2, 4, 8],
    hl: [{ v: 2, c: 'warn', label: '目标 2 m' }],
    series: [{ pts: cascPts, c: 'acc', label: '级联' }, { pts: s.pts, c: 'bad', label: '一个 PD（' + GS[k][2] + '）' }] });
  if (s.flip) b += `<g class="pop" style="--d:.9s"><circle cx="${sx(s.flip[0]).toFixed(1)}" cy="${sy(s.flip[1]).toFixed(1)}" r="7" class="sv-fill-bad"/>` +
    S.text(sx(s.flip[0]) + 10, sy(s.flip[1]) + 18, s.flip[0].toFixed(1) + ' s 翻过去', 'sv-s bad', 'start') + '</g>';
  return trace(S.svg(Wd, Hd, b, '一个 PD 直接输出力矩：越摆越大；级联：平稳到达'));
}

/* the integrator chain from torque to position, with the single PD wrapped round both ends */
const CQ = [['力矩 τ', 'N·m'], ['角速度 ω', 'rad/s'], ['倾角 θ', 'rad'], ['加速度 a', 'm/s²'], ['速度 v', 'm/s'], ['位置 x', 'm']];
const CO = [['积分', 1], ['积分', 1], ['× g', 0], ['积分', 1], ['积分', 1]];
const figChain = S.svg(820, 150, drawify(
  CQ.map((c, i) => pop(S.box(10 + i * 144, 20, 90, 50, c[0], c[1], i === 0 || i === 5 ? 'hl' : ''), 0.15 + i * 0.12)).join('') +
  CO.map((o, i) => S.arrow(100 + i * 144, 45, 152 + i * 144, 45, { c: o[1] ? 'warn' : 'soft' }) + S.text(126 + i * 144, 36, o[0], o[1] ? 'sv-s warn' : 'sv-s')).join('') +
  `<polyline points="775,70 775,112 55,112 55,72" class="sv-l-bad" stroke-dasharray="6 4" marker-end="url(#AH-bad)"/>` +
  S.text(415, 134, '一个 PD 只看两头：中间的 ω、θ、a、v 都看不见', 'sv-s bad'), 0.3),
  '从力矩到位置要积分四次');

/* ---------- page 2: the cascade, every arrow with its quantity and unit ---------- */
const BX = [20, 160, 300, 440, 580, 720], BW = 100, BY = 100, BH = 58, MY = BY + BH / 2;
const BN = [['位置环', 'P'], ['速度环', 'PID'], ['加速度→姿态', '换算'], ['姿态环', 'P'], ['角速度环', 'PID'], ['混控', '第 3 章']];
const BC = ['n-pos', 'n-vel', 'n-conv', 'n-att', 'n-rate', 'n-mix'];
const AR = [['a-v', 'v_sp', 'm/s'], ['a-a', 'a_sp', 'm/s²'], ['a-q', '倾角', 'rad'], ['a-w', 'ω_sp', 'rad/s'], ['a-tau', 'τ', 'N·m']];
const FB = [[50, 'x'], [190, 'v'], [470, '姿态'], [610, 'ω']];
const figCasc = S.svg(830, 300,
  BX.map((x, i) => g(BC[i], S.box(x, BY, BW, BH, BN[i][0], BN[i][1], i === 5 ? 'px' : 'hl'))).join('') +
  g('a-in', `<line x1="70" y1="38" x2="70" y2="${BY - 2}" class="sv-l-warn" marker-end="url(#AH-warn)"/>` + S.text(80, 48, '目标位置 x_sp（m）', 'sv-s warn', 'start')) +
  AR.map((a, i) => { const x1 = BX[i] + BW, x2 = BX[i + 1] - 2, mx = (x1 + x2 + 2) / 2;
    return g(a[0], `<line x1="${x1}" y1="${MY}" x2="${x2}" y2="${MY}" class="sv-l-acc" marker-end="url(#AH-acc)"/>` +
      S.text(mx, BY - 22, a[1], 'sv-n') + S.text(mx, BY - 6, a[2], 'sv-s')); }).join('') +
  g('a-T', `<polyline points="350,${BY} 350,22 770,22 770,${BY - 2}" class="sv-l-b" marker-end="url(#AH-b)"/>` + S.text(560, 16, '总推力 T（N）直接给混控', 'sv-s', 'middle')) +
  g('a-mot', `<line x1="770" y1="${BY + BH}" x2="770" y2="208" class="sv-l-acc" marker-end="url(#AH-acc)"/>` + S.text(764, 192, '4 个推力（N）', 'sv-s', 'end') +
    S.box(720, 210, 100, 34, '电机 ×4', '', '')) +
  g('n-est', `<rect x="20" y="262" width="660" height="30" rx="7" class="sv-box px"/>` + S.text(350, 282, '状态估计（第 5 章）：位置、速度、姿态；角速度直接用陀螺仪', 'sv-s')) +
  g('a-fb', FB.map(([x, t]) => `<line x1="${x}" y1="262" x2="${x}" y2="${BY + BH + 2}" class="sv-l-soft" stroke-dasharray="5 4" marker-end="url(#AH-soft)"/>` + S.text(x + 6, 232, '测到的 ' + t, 'sv-s', 'start')).join('')),
  '级联：每一环的输出是里面一环的目标；每一环都拿自己的测量值来比');

/* ---------- page 3: acceleration -> tilt + thrust (draggable via slider) ---------- */
const OX = 230, OY = 205, SC = 14.5;
function figTri(a) {
  const th = Math.atan2(a, K.g), T = M * Math.hypot(a, K.g), over = Math.abs(th) > rad(45);
  const ax = OX + a * SC, gy = OY - K.g * SC, c = over ? 'bad' : 'acc';
  const lim = sgn => `<line x1="${OX}" y1="${OY}" x2="${OX + sgn * 150}" y2="${OY - 150}" class="sv-l-bad" stroke-dasharray="3 4" style="stroke-width:1"/>`;
  return S.svg(640, 240,
    lim(1) + lim(-1) + S.text(OX + 156, OY - 156, '45°', 'sv-s bad', 'start') + S.text(OX - 156, OY - 156, '45°', 'sv-s bad', 'end') +
    g('tG', `<line x1="${OX}" y1="${OY}" x2="${OX}" y2="${gy}" class="sv-l-b" marker-end="url(#AH-b)"/>` + S.text(OX + (a >= 0 ? -8 : 8), OY - 70, 'g = 9.81', 'sv-nb', a >= 0 ? 'end' : 'start')) +
    (Math.abs(a) > 0.05 ? g('tA', `<line x1="${OX}" y1="${OY}" x2="${ax.toFixed(1)}" y2="${OY}" class="sv-l-warn" marker-end="url(#AH-warn)"/>` + S.text((OX + ax) / 2, OY + 20, 'a = ' + f1(a), 'sv-nw')) : g('tA', '')) +
    g('tT', `<line x1="${OX}" y1="${OY}" x2="${ax.toFixed(1)}" y2="${gy.toFixed(1)}" class="sv-l-${c}" style="stroke-width:3.5" marker-end="url(#AH-${c})"/>` +
      `<line x1="${ax.toFixed(1)}" y1="${OY}" x2="${ax.toFixed(1)}" y2="${gy.toFixed(1)}" class="sv-l-grid"/>`) +
    S.quad(OX, OY + 14, deg(th), 40, {}) +
    S.text(440, 60, '倾角 θ = ' + f1(deg(th)) + '°', 'sv-big', 'start') +
    S.text(440, 92, '推力 T = ' + f1(T) + ' N', 'sv-n', 'start') +
    S.text(440, 116, '= 最大推力的 ' + (T / TMAX * 100).toFixed(0) + '%', 'sv-s', 'start') +
    S.text(440, 150, over ? '超过 45°：PX4 会限到 45°' : '推力方向 = 机身朝上的方向', over ? 'sv-s bad' : 'sv-s', 'start') +
    S.text(440, 172, '（MPC_TILTMAX_AIR）', 'sv-s', 'start'),
    '想要的加速度换算成倾角和总推力');
}
const texTri = TX('\\tan\\theta = \\frac{\\qc{ta}{warn}{a}}{\\qc{tg}{b}{g}},\\qquad \\qc{tt}{acc}{T} = m\\sqrt{\\qc{ta}{warn}{a}^2 + \\qc{tg}{b}{g}^2}');

/* ---------- page 4: two P loops = one PD ---------- */
const figPD = S.svg(820, 150,
  pop(S.box(20, 40, 190, 70, '第 7 章的 PD', 'Kp 3.6 · Kd 3', 'b'), 0.2) + S.arrow(210, 75, 252, 75) +
  S.text(282, 86, '=', 'sv-big') +
  pop(S.box(320, 40, 150, 70, '位置环', '× 1.2', 'hl'), 0.5) + S.arrow(470, 75, 568, 75, { c: 'acc', label: '想要的速度' }) +
  pop(S.box(570, 40, 150, 70, '速度环', '× 3', 'hl'), 0.8) + S.arrow(720, 75, 812, 75, { c: 'acc' }) + S.text(766, 130, '想要的加速度', 'sv-s'),
  '位置环和速度环都只有 P 时，合起来就是 PD');
const texPD = TX('a_{sp} = \\cacc{3}\\,(\\,\\cwarn{1.2}\\,e - v\\,) = \\underbrace{3.6}_{K_p}\\,e\\; - \\underbrace{3}_{K_d}\\,v');

/* ---------- page 5: bandwidth ladder (log axis, rad/s) ---------- */
const LX = v => 70 + (Math.log10(v) - Math.log10(0.5)) / (Math.log10(60) - Math.log10(0.5)) * 720;
const rung = (y, vals, names, c, d0) => vals.map((v, i) => pop(`<circle cx="${LX(v).toFixed(1)}" cy="${y}" r="9" class="sv-fill-${c}"/>` +
  S.text(LX(v), y - 18, names[i], 'sv-s') + S.text(LX(v), y + 26, String(v), c === 'acc' ? 'sv-n' : 'sv-nw'), d0 + i * 0.25)).join('') +
  vals.slice(1).map((v, i) => S.text((LX(v) + LX(vals[i])) / 2, y + 4, '×' + (v / vals[i]).toFixed(1), 'sv-s ' + c)).join('');
const figLadder = S.svg(820, 250,
  `<line x1="70" y1="210" x2="790" y2="210" class="sv-l-ink"/>` + [0.5, 1, 2, 5, 10, 20, 50].map(v => `<line x1="${LX(v)}" y1="205" x2="${LX(v)}" y2="215" class="sv-l-ink"/>` + S.text(LX(v), 232, v, 'sv-s')).join('') +
  S.text(790, 248, '增益（1/s），对数刻度 →  越往右越快', 'sv-s', 'end') +
  S.text(10, 84, '本课模型', 'sv-t', 'start') + `<line x1="${LX(1.2)}" y1="80" x2="${LX(25)}" y2="80" class="sv-l-grid"/>` +
  rung(80, [1.2, 3, 8, 25], ['位置', '速度', '姿态', '角速度'], 'acc', 0.2) +
  S.text(10, 164, 'PX4 出厂', 'sv-t', 'start') + `<line x1="${LX(0.95)}" y1="160" x2="${LX(4)}" y2="160" class="sv-l-grid"/>` +
  rung(160, [0.95, 1.8, 4], ['位置', '速度', '姿态'], 'warn', 1.2) +
  S.text(LX(4) + 24, 164, '角速度环：输出是归一化力矩，不能直接比', 'sv-s', 'start'),
  '每一环的增益：从外到里一级比一级大');

/* ---------- page 6: walkthrough figures ---------- */
const WN = ['位置环', '速度环', '换算', '姿态环', '角速度环'], WT = ['P', 'PID', '→ 倾角', 'P', 'PID'];
const WC = ['1.2 × 2', '3 × (2.4 − 0.5)', 'atan(5.7/9.81)', '8 × (30.2° − 5°)', '0.03 × 25 × 3.51'];
const WO = ['2.4 m/s', '5.7 m/s²', '30.2°，31.1 N', '3.51 rad/s', '2.63 N·m'];
function casStep(k) {
  let b = S.text(20, 22, '目标在前方 2 m；现在 x = 0，速度 0.5 m/s，已前倾 5°', 'sv-s', 'start');
  WN.forEach((n, i) => { const x = 10 + i * 162;
    b += S.box(x, 40, 140, 66, n, i <= k ? WC[i] : WT[i], i === k ? 'hl on' : i < k ? 'hl' : 'dim');
    if (i < 4) b += S.arrow(x + 140, 73, x + 160, 73, { c: i < k ? 'acc' : 'soft' });
    if (i <= k) b += S.text(x + 70, 132, '→ ' + WO[i], i === k ? 'sv-n' : 'sv-s'); });
  return S.svg(820, 150, b, '级联第 ' + (k + 1) + ' 环的计算');
}
const figTriW = S.svg(820, 220,
  `<line x1="300" y1="200" x2="457" y2="200" class="sv-l-warn" marker-end="url(#AH-warn)"/>` + S.text(378, 218, '水平 5.7 m/s²', 'sv-nw') +
  `<line x1="300" y1="200" x2="300" y2="30" class="sv-l-b" marker-end="url(#AH-b)"/>` + S.text(292, 110, '竖直 9.81 m/s²', 'sv-nb', 'end') +
  `<line x1="300" y1="200" x2="457" y2="30" class="sv-l-acc" style="stroke-width:3" marker-end="url(#AH-acc)"/>` + S.text(392, 100, '推力方向', 'sv-n', 'start') +
  `<path d="M300 150 A50 50 0 0 1 334 163" class="sv-l-ink" style="stroke-width:1.4"/>` + S.text(318, 140, '30.2°', 'sv-t', 'start') +
  S.text(540, 80, 'tan θ = 5.7 / 9.81 → θ = 30.2°', 'sv-t', 'start') +
  S.text(540, 110, '推力 = m·g / cos θ', 'sv-t', 'start') + S.text(540, 136, '= 26.88 / 0.865 = 31.1 N', 'sv-n', 'start'),
  '想要的加速度换算成倾角和总推力');
const split = (th, fl, fr, l1, l2) => S.svg(820, 210,
  S.quad(330, 130, th, 90, { fl: fl * 3.6, fr: fr * 3.6 }) +
  S.text(230, 200, '后桨 ' + f1(fl) + ' N', 'sv-n') + S.text(430, 200, '前桨 ' + f1(fr) + ' N', 'sv-n') +
  S.text(560, 90, l1, 'sv-t', 'start') + S.text(560, 120, l2, 'sv-nw', 'start') + S.text(690, 200, '机头 →', 'sv-s', 'start'), '分到电机');
const walkSteps = [
  { svg: casStep(0), t: '<b>位置环</b>：还差 2 m，乘 1.2，想要的速度 <b>2.4 m/s</b>。' },
  { svg: casStep(1), t: '<b>速度环</b>：想要 2.4，现在 0.5，差 1.9；乘 3，想要往前加速 <b>5.7 m/s²</b>。' },
  { svg: figTriW, t: '<b>换算</b>：水平要 5.7、竖直要托住 9.81，所以要前倾 <b>30.2°</b>，总推力 <b>31.1 N</b>。' },
  { svg: casStep(3), t: '<b>姿态环</b>：想倾 30.2°，现在 5°，差 25.2° = 0.44 rad（rad 是弧度，1 rad ≈ 57.3°）；乘 8，想要转速 <b>3.51 rad/s</b>（约 201°/s）。' },
  { svg: casStep(4), t: '<b>角速度环</b>：想转 3.51 rad/s，现在 0；乘 25 得想要的角加速度，再乘转动惯量 0.03 kg·m² 就是力矩（转动版的“力 = 质量 × 加速度”）：<b>2.63 N·m</b>。' },
  { svg: split(5, TT / 2 + DF, TT / 2 - DF, '31.1 ÷ 2 ± 2.63 ÷ (2 × 0.25)', '后面推得多 → 低头'), t: '<b>混控</b>：两边各分一半推力 31.1 ÷ 2 = 15.5 N；力矩靠两边推力差产生，力臂（桨到中心）0.25 m，差 2.63 ÷ (2 × 0.25) = 5.3 N。后桨 15.5 + 5.3 = <b>20.8 N</b>，前桨 <b>10.3 N</b>。机身低头，开始往前加速。' },
  { svg: split(20, TT2 / 2 + DF2, TT2 / 2 - DF2, '还差 0.4 m，速度 1.5 m/s：', '想要 3 × (0.48 − 1.5) = −3.06 m/s²'), t: '<b>快到了</b>：想要的速度只剩 0.48 m/s，加速度变成 <b>−3.06 m/s²</b>，倾角 <b>−17.3°</b>，前桨推得多：没有哪一环专门写“刹车”。' },
];

/* ---------- page 7: offline fast vs slow inner loop (same model as the demo) ---------- */
function runFS(si) { const q = new K.Quad({ x: -2, z: 2 }), out = [];
  for (let n = 0; n < 3000; n++) { const r = cascStep(q, 0.002, 2, 1, si); if (n % 20 === 0) out.push([n * 0.002, deg(r.thd), deg(q.th)]); } return out; }
const panel = (x0, data, title) => S.plot(x0, 0, 400, 230, { title: title + '（倾角 °）', x: [0, 6], y: [-40, 40], xu: 's', yt: [-30, 0, 30],
  series: [{ pts: data.map(p => [p[0], p[1]]), c: 'warn', dash: 1, label: '想要' }, { pts: data.map(p => [p[0], p[2]]), c: 'acc', label: '实际倾角' }] });
const figFS = trace(S.svg(820, 236, panel(0, runFS(1), '内环 ×1（快 2.7 倍）') + panel(420, runFS(0.2), '内环 ×0.2（慢一半）'), '内环快时倾角紧跟；内环慢时追不上，来回摆'));

/* ---------- page 8: PX4 diagrams, one per step ---------- */
const PXI = [['px4_mc_control_arch.jpg', 'PX4 多旋翼级联控制总览（Position = 位置，Velocity = 速度，Attitude = 姿态，Angular Rate = 角速度，Mixer = 混控）'], ['px4_mc_position_diagram.png', 'PX4 位置环：P 控制器 + 限幅'],
  ['px4_mc_velocity_diagram.png', 'PX4 速度环：PID，D 作用在测量值上'], ['px4_mc_angle_diagram.jpg', 'PX4 姿态环：四元数误差 × P'],
  ['px4_mc_angular_rate_diagram.jpg', 'PX4 角速度环：PID + 前馈']];
const pxFig = `<figure class="svgfig" style="margin:0"><img id="c8px" src="${IMG + PXI[0][0]}" alt="${PXI[0][1]}" style="width:100%;max-width:760px;height:auto;max-height:300px;object-fit:contain;display:block;margin:0 auto;background:#fff;border-radius:8px;padding:8px"><figcaption><span id="c8pxcap">${PXI[0][1]}</span>。图：PX4 User Guide，CC BY 4.0</figcaption></figure>`;
const texLaws = TX('\\cacc{v_{sp}} = K_{p}\\,(\\cwarn{x_{sp}} - x)') +
  TX('\\cacc{a_{sp}} = K_{vp}\\,(\\cwarn{v_{sp}} - v) + K_{vi}\\!\\int(\\cwarn{v_{sp}} - v)\\,dt - K_{vd}\\,\\dot v') +
  TX('\\cacc{\\omega_{sp}} = 2P\\,\\mathrm{sgn}(q_{e,0})\\,\\mathbf q_{e,1:3},\\qquad \\mathbf q_e = \\mathbf q^{-1}\\otimes\\cwarn{\\mathbf q_{sp}}') +
  TX('\\cacc{\\tau} = K\\big[P(\\cwarn{\\omega_{sp}} - \\omega) + I\\!\\int(\\cwarn{\\omega_{sp}} - \\omega)\\,dt - D\\,\\dot\\omega\\big] + FF\\,\\cwarn{\\omega_{sp}}');

el.innerHTML = `
<div id="hook8"></div>
<div class="idea"><h3>学完能回答的 3 个问题</h3><ol>
<li>为什么不能用一个 PID 直接把位置误差变成电机指令？</li>
<li>位置、速度、姿态、角速度四环，各吃什么、吐什么、单位是什么？</li>
<li>内环为什么要比外环快几倍？PX4 每一环用的是什么控制器？</li>
</ol></div>
<p class="try"><b>先修：</b><a href="#c3">第 3 章</a> 欠驱动（先歪再走） · <a href="#c6">第 6 章</a> 各环频率 · <a href="#c7">第 7 章</a> PID（P、I、D 三项和前馈）</p>
<p>两个词先说清：<span class="term">外环</span>是离“目标位置”近、管得慢的环（位置、速度）；<span class="term">内环</span>是离电机近、管得快的环（姿态、角速度）。外环的输出就是内环的目标。</p>
${K.more('展开：封面上的飞机在做什么', `<p>封面的三维飞机由本章的级联控制器实时驱动（侧视模型，见“动手”一页），在前后 ±1.5 m 之间来回飞：位置环 × 1.2、速度环 × 3、姿态环 × 8、角速度环 × 25。它只会前倾、后仰，因为想前后移动只能先歪（第 3 章）。800 次/秒是 Pixhawk 上 PX4 角速度环的上限（IMU_GYRO_RATEMAX，多旋翼启动脚本的设置，第 6 章）；3–10 倍是经验法则，不是定理（“内环要快几倍”一页，第 9 章会算出来）。</p>`)}

<h2>一个 PID 飞不了</h2>
<p class="lead1">力矩要经过四次积分才变成位置；一个 PID 怎么调都会越摆越大。</p>
<p>这里的<span class="term">积分</span>就是第 7 章的“一直累加”：力矩一直作用，转速就越攒越大；转速一直有，倾角就越攒越大；倾斜着，水平速度越攒越大；有速度，位置就一直变。第 7 章的高度只隔两道（推力 → 速度 → 高度），水平位置却隔了四道。</p>
${K.fig(figChain, '从左往右读：橙色箭头 = 积分（一直累加）；第一道先除以转动惯量 I（机身转起来有多难，第 4 章）。红色虚线是“一个 PD”：只拿位置去算力矩，中间四个量都没用上。')}
<div id="p8a"></div>
<p>直观地说：PD 只看位置和速度。等位置开始变化时，机身早已歪了很多、还在转；PD 这时才去纠正，已经晚了，于是越纠越过头、越摆越大。办法是把中间的倾角、转速也拿来反馈：这就是下一页的<span class="term">级联</span>。</p>
${K.more('展开：为什么怎么调都不行（用数学说）', `<p>从力矩到位置是一条积分链：力矩 ÷ 转动惯量 = 角加速度 → 积分得角速度 → 积分得倾角 → 倾角 × g ≈ 水平加速度（小角度，第 3 章）→ 积分得速度 → 积分得位置。</p>
${TX('x^{(4)} = \\frac{g}{I}\\,\\tau,\\qquad \\tau = I\\,(k_p e - k_d \\dot x)\\ \\Rightarrow\\ s^4 + g k_d\\, s + g k_p = 0')}
<p>（s 是控制课本里表示“变化快慢”的记号；稳定性第 9 章讲。）特征多项式缺了 s³ 和 s² 两项。一个多项式的根全在左半平面（稳定）的必要条件是所有系数同号且不为零，所以不管 k<sub>p</sub>、k<sub>d</sub> 取多少都不稳定；加上积分 I 变成 s⁵ + g k<sub>d</sub> s² + g k<sub>p</sub> s + g k<sub>i</sub>，还是缺项。要稳定，就得把倾角、角速度这些“中间量”也反馈回来，这正是级联做的事。图中三组增益（k<sub>p</sub>, k<sub>d</sub>）=（0.05, 0.1）（0.1, 1）（0.3, 1），分别在 5.4 s、4.0 s、2.6 s 翻过去；同一个侧视模型（第 4 章），高度用推力托住。</p>`)}

<h2>拆成六块，一环套一环</h2>
<p class="lead1">每一环只管一件事：把外面给的“想要的”变成里面一环的“想要的”。</p>
<p>图中记号：下标 <b>sp</b> = setpoint，“想要的值”（目标）；x 位置，v 速度，a 加速度，ω（读“欧米伽”）角速度，τ（读“套”）力矩，也就是让机身转动的“扭劲”（N·m）。<span class="term">混控</span>（第 3 章）把总推力和力矩分配成四个电机各自的推力。每个箭头上写着传的量和单位。</p>
<div id="st8"></div>
${K.more('展开：每一环的输入、输出和单位', `<div class="tblwrap"><table class="tbl">
<tr><th>环</th><th>输入（想要的 − 测到的）</th><th>输出</th><th>单位</th></tr>
<tr><td>位置环</td><td>位置 x<sub>sp</sub> − x</td><td>想要的速度 v<sub>sp</sub></td><td>m → m/s</td></tr>
<tr><td>速度环</td><td>速度 v<sub>sp</sub> − v</td><td>想要的加速度 a<sub>sp</sub></td><td>m/s → m/s²</td></tr>
<tr><td>加速度 → 姿态</td><td>a<sub>sp</sub> 和想要的机头朝向（偏航）</td><td>想要的姿态 + 总推力</td><td>m/s² → 四元数（第 2 章）+ N</td></tr>
<tr><td>姿态环</td><td>姿态误差</td><td>想要的角速度 ω<sub>sp</sub></td><td>rad → rad/s</td></tr>
<tr><td>角速度环</td><td>ω<sub>sp</sub> − ω（陀螺仪）</td><td>三个力矩</td><td>rad/s → N·m（PX4 里是 −1～1 的归一化值）</td></tr>
<tr><td>混控</td><td>三个力矩 + 总推力</td><td>四个电机的推力</td><td>N·m、N → N（第 3 章）</td></tr>
</table></div><p>前两环在世界坐标系里算（PX4 用 NED），后两环在机身坐标系里算（FRD，第 2 章）；中间的“换算”就是两个坐标系的交接处。各环多快见第 6 章。</p>`)}

<h2>加速度换成倾角</h2>
<p class="lead1">推力只能沿机身：要水平加速 a，就把机身歪到 tanθ = a / g。</p>
<div id="p8b"></div>
<div id="tri"></div>
<div class="formula" id="fTri">${texTri}</div>
<p>用话说：把推力拆成两份，竖直一份托住重力（对应 g = 9.81 m/s²），水平一份产生想要的加速度 a。两份是直角三角形的两条直角边，推力是斜边。θ：机身倾角；tan θ = 对边 ÷ 邻边 = a ÷ g；总推力 T 用勾股定理，m 是质量 2.74 kg。</p>
${K.more('展开：上下也要加速时；偏航；倾角上限', `<ul>
<li>如果还要向上加速 a<sub>z</sub>，竖直那一边从 g 换成 g + a<sub>z</sub>。PX4 默认（参数 MPC_ACC_DECOUPLE = 1）算倾角时竖直方向只用 g，让水平和竖直互不干扰；推力仍按 a<sub>z</sub> 加减。</li>
<li>这一步只定“机身 z 轴朝哪”；机头朝哪（偏航）是另给的目标，两者合起来才是完整的姿态。第 12 章用旋转矩阵把这一步写严谨。</li>
<li>PX4 把倾角限制在 MPC_TILTMAX_AIR（v1.18 出厂 45°），对应最大水平加速度 g·tan45° = 9.81 m/s²；示例飞机倾 45° 保持高度要 38.0 N，约最大推力的 73%。</li>
<li>PX4 里推力按悬停推力 MPC_THR_HOVER 换算成 0～1：T = 悬停推力 ÷ cosθ（无竖直加速度时）。</li>
</ul>`)}

<h2>两个 P 环 = 一个 PD</h2>
<p class="lead1">位置环和速度环合起来，正是<a href="#c7">第 7 章</a>的 PD；拆开是为了能在中间限速、插手。</p>
${K.fig(figPD, '位置环 × 1.2、速度环 × 3，代进去：K<sub>p</sub> = 1.2 × 3 = 3.6，K<sub>d</sub> = 3。')}
<div class="formula">${texPD}</div>
<p>用话说：位置环说“想要的速度 = 1.2 × 位置误差 e”；速度环说“想要的加速度 = 3 ×（想要的速度 − 现在的速度 v）”。把第一句代进第二句、乘开，就是 3.6 × e − 3 × v：正是第 7 章 P（看误差）+ D（看速度）的样子。</p>
<p>既然一样，为什么拆开？① 中间的“想要的速度”可以单独设上限（限速）；② 遥控器、外部程序可以直接给速度，从中间接进来。</p>
${K.more('展开：既然一样，为什么拆成两环', `<ul>
<li><b>中间量可以单独限幅</b>：想要的速度最多多少，在两环之间夹一下就行（PX4：MPC_XY_VEL_MAX，出厂 12 m/s）。</li>
<li><b>可以从中间接进来</b>：遥控器的位置模式推杆代表“想要的速度”，直接从速度环开始；offboard 也能只发速度（第 6 章）。</li>
<li><b>积分放在速度环</b>：PX4 的积分（MPC_XY_VEL_I_ACC）在速度环里，风一直吹、挂了东西时慢慢补上偏差（第 14 章细讲）。</li>
<li><b>水平方向必须先歪</b>：所以加速度下面还接着姿态环、角速度环；第 7 章只管高度，直接改推力就行。</li>
<li>细节：上式的 D 作用在测到的速度上，不是误差的导数；目标固定时两者一样，目标跳变时前者不会“踢”一下（叫微分冲击，第 7 章）。</li>
</ul>`)}

<h2>内环要快几倍</h2>
<p class="lead1">外环把内环当成“说到就到”。内环要比外环快几倍，这个假设才成立。</p>
<p>这里的“快”指<span class="term">带宽</span>：这个环能跟上多快变化的目标，单位 rad/s（数越大越快）。只有 P 时，带宽约等于增益，所以下图直接比增益。带宽的准确定义在<a href="#c9">第 9 章</a>。</p>
${K.fig(figLadder, '每个圆点是一个环的增益（对数刻度，越往右越快），点之间的 ×2.5 等是相邻两环的比。本课模型每级约 2.5–3 倍，PX4 出厂约 2 倍。')}
<div class="formula">${TX('\\cacc{\\text{内环带宽}} \\approx (3\\sim10)\\times\\cwarn{\\text{外环带宽}}')}</div>
<p>这是常见的经验法则。为什么要快：外环发出新目标时，假设内环“马上做到”；内环如果慢，外环的新指令还没执行完又改了，于是来回摆（“动手”一页可以看到）。差多少倍才够取决于阻尼、延迟和限幅，所以本课模型 2.5 倍、PX4 约 2 倍也能飞；<a href="#c9">第 9 章</a>会算出下限。</p>
${K.more('展开：“快”指什么；这是定理吗', `<ul>
<li>这里的“快”指闭环带宽：这一环能跟上多快变化的目标。只有 P 时，一阶系统的带宽约等于增益（单位 1/s，也就是 rad/s），所以图上直接用增益比较；有积分、微分或下面一环拖后腿时只是粗略的量。</li>
<li>级联设计时，外环把里面一环当成“立刻做到”的执行器。里面一环慢，外环的新指令还没执行完又改了，于是来回摆。这就是<span class="term">带宽分离</span>（又叫时间尺度分离）。</li>
<li>3–10 倍是经验法则，不是定理：差多少才够取决于阻尼、延迟和限幅。本课的模型里约 2.5 倍以上就很平稳（“动手”一页可以试）。PX4 出厂的 P 增益之间只差约 2 倍（0.95 → 1.8 → 4），因为速度环的 I、D 和姿态环的参考模型也在起作用。</li>
<li>环的计算频率（第 6 章：约 100 / 200 / 800 次每秒）也要比带宽高得多，一般高 10 倍以上，否则离散化本身就会带来滞后。</li>
</ul>`)}

<h2>用数字走一遍</h2>
<div id="walk8"></div>
${K.more('展开：用 PX4 出厂增益算同一个例子', `<p>同样“目标前方 2 m、速度 0.5 m/s、已前倾 5°”，换成 PX4 v1.18 出厂增益（这一瞬间积分、微分项为 0）：</p><ul>
<li>位置环：0.95 × 2 = <b>${f1(PV)} m/s</b>（MPC_XY_P）。</li>
<li>速度环：1.8 × (1.9 − 0.5) = <b>${f2(PA)} m/s²</b>（MPC_XY_VEL_P_ACC）。</li>
<li>换算：atan(2.52 / 9.81) = <b>${f1(deg(PTH))}°</b>；若悬停推力是 0.51，归一化推力 0.51 ÷ cos14.4° ≈ 0.53。</li>
<li>姿态环：误差 9.4°，2 × sin(4.7°) × 4 = <b>${PW.toFixed(3)} rad/s</b>（约 ${f1(deg(PW))}°/s，MC_PITCH_P；小角度时约等于 4 × 0.164 rad），远低于上限 220°/s。</li>
<li>角速度环：0.15 × 0.656 = <b>${PTQ.toFixed(3)}</b>（MC_PITCHRATE_P；归一化力矩，满量程 ±1）。</li>
</ul><p>PX4 出厂增益比本课模型温和，所以同一个例子只倾 14° 左右。</p>`)}

<h2>动手：把内环调慢</h2>
<div id="p8c"></div>
<div id="d8"></div>

<h2>PX4 每一环用什么</h2>
<p class="lead1">外面两环 P + PID，里面两环 P + PID；姿态误差用四元数算。</p>
<p>下面是 PX4 官方文档的原理图（英文原图）。<span class="term">四元数</span>（第 2 章）是表示姿态的四个数。参数名的读法：<span class="mono">MPC_</span> = 多旋翼位置控制（位置环、速度环），<span class="mono">MC_</span> = 多旋翼姿态和角速度控制，名字里带 <span class="mono">RATE</span> 的是角速度环；结尾 _P / _I / _D 是 PID 的三个增益，_FF 是前馈。</p>
<div id="st8px"></div>
${K.more('展开：四个控制律和 v1.18 出厂参数', `<div class="formula">${texLaws}</div>
<div class="tblwrap"><table class="tbl">
<tr><th>环</th><th>控制器</th><th>参数（v1.18 出厂值）</th><th>源码</th></tr>
<tr><td>位置</td><td>P</td><td>MPC_XY_P 0.95，MPC_Z_P 1.0；限幅 MPC_XY_VEL_MAX 12 m/s</td><td>mc_pos_control/PositionControl</td></tr>
<tr><td>速度</td><td>PID</td><td>水平 MPC_XY_VEL_P/I/D_ACC 1.8 / 0.4 / 0.2；竖直 MPC_Z_VEL_P/I/D_ACC 4.0 / 2.0 / 0</td><td>同上</td></tr>
<tr><td>姿态</td><td>P（四元数误差）</td><td>MC_ROLL_P 4.0，MC_PITCH_P 4.0，MC_YAW_P 2.8；限幅 MC_ROLLRATE_MAX / MC_PITCHRATE_MAX 220°/s</td><td>mc_att_control/AttitudeControl</td></tr>
<tr><td>角速度</td><td>PID + 前馈</td><td>MC_ROLLRATE_P / I / D 0.15 / 0.2 / 0.003，MC_ROLLRATE_FF 0，MC_ROLLRATE_K 1.0（俯仰同；偏航 MC_YAWRATE_P / I / D 0.2 / 0.1 / 0）</td><td>lib/rate_control</td></tr>
</table></div><ul>
<li>速度环和角速度环的 D 都作用在测量值的导数上（速度环用加速度估计，角速度环用滤波后的角加速度），不是误差的导数。</li>
<li>姿态环先算误差四元数 q<sub>e</sub>，取它的矢量部分乘 2P 得到想要的角速度；滚转、俯仰优先，偏航按 MC_YAW_WEIGHT（0.4）打折。前面还有一个参考模型（MC_REF_W_N 50 rad/s）把姿态目标抹平，它的前馈增益 MC_REF_FF 出厂为 0。</li>
<li>角速度环的输出是 −1～1 的归一化力矩，所以 0.15 这样的数看起来很小；MC_*RATE_K 同时放大 P、I、D。</li>
<li>位置环、速度环还会把轨迹给的速度、加速度当作前馈直接加进去（第 13 章）。</li>
<li>总览图里标的 50 Hz / 250 Hz / 1 kHz 是示意；实际频率见第 6 章。</li>
<li>核对自本地 PX4 v1.18 源码（PositionControl.cpp、AttitudeControl.cpp、rate_control.cpp 和各模块的 *_params.yaml）。</li>
</ul>`)}

<h2>前后章与真实系统</h2>
<div id="rel8"></div>
${K.more('展开：真机上调参的顺序；发 CTBR 时哪些参数还起作用', `<ul>
<li>调参从里往外：先角速度环（MC_*RATE_*），再姿态环（MC_*_P），最后速度环、位置环（MPC_*）。里面一环没调好，外面一环怎么调都不对，原因正是带宽分离。</li>
<li>offboard 发 CTBR（总推力 + 角速度，第 6 章）时，位置、速度、姿态三环由外部控制器负责：MPC_* 和 MC_ROLL_P 这类增益不起作用，只剩角速度环的 MC_*RATE_* 和混控。</li>
<li>真机上 PX4 的 Autotune（自动调参）能自动辨识并整定角速度环和姿态环（官方文档 Multicopter PID Tuning）。</li>
</ul>`)}
${K.ours('')}

<h2>记住三件事 · 小测验</h2>
<div id="key8"></div>
<div id="q8"></div>

<h2>延伸阅读</h2>
<ul class="refs">
<li>R. Mahony, V. Kumar, P. Corke, 2012. Multirotor Aerial Vehicles: Modeling, Estimation, and Control of Quadrotor. <i>IEEE Robotics &amp; Automation Magazine</i> 19(3)。级联结构和时间尺度分离。</li>
<li>K. J. Åström, R. M. Murray, 2008/2021. <i>Feedback Systems</i>, Princeton University Press（在线免费）。带宽、稳定性判据。</li>
<li>D. Brescianini, M. Hehn, R. D'Andrea, 2013. Nonlinear Quadrocopter Attitude Control. ETH Zürich 技术报告。PX4 姿态环四元数控制律的出处。</li>
<li>T. Lee, M. Leok, N. H. McClamroch, 2010. Geometric Tracking Control of a Quadrotor UAV on SE(3). <i>IEEE CDC</i>。第 12 章。</li>
<li>PX4 官方文档：Controller Diagrams；Multicopter PID Tuning Guide。<a href="https://docs.px4.io/main/en/flight_stack/controller_diagrams.html">controller_diagrams.html</a>，<a href="https://docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html">pid_tuning_guide_multicopter.html</a></li>
</ul>
<p class="credits" style="font-size:13px;color:var(--soft)">图片与模型：多旋翼控制总览图、位置环、速度环、姿态环、角速度环结构图 — PX4 User Guide，CC BY 4.0，未修改；X500 三维模型 — PX4-gazebo-models x500，© 2022 Rudis Laboratories，BSD-3-Clause（桨按 10 英寸缩放）。${K.ours('', '')}</p>`;
K.texAll(el);

/* ---------- page 0: hook — X500 flown by the cascade (pitch only) ---------- */
const hk = K.hook(el.querySelector('#hook8'), { title: '第 8 章 · 级联控制',
  lead: '飞到 2 m 外，要拆成四个小问题，一个套一个。',
  stats: [{ v: 4, label: '个环：位置 → 速度 → 姿态 → 角速度' }, { v: 800, unit: '次/秒', label: '最内环（Pixhawk）' }, { v: 3, unit: '倍以上', label: '内环比外环快（经验 3–10 倍）' }],
  visual: K.ours('', 'x500'),
  model3d: { arrows: true, spin: 0, bob: false, view: { az: -1.57, el: 0.25, dist: 1.35 },
    hud: s => `<span>${s && s.hudTxt ? s.hudTxt : '级联控制实时驱动'}</span>` } });
if (hk.viewer) {
  const hq = new K.Quad({ x: -1.5, z: 2 }); let xt = 1.5, ht = 0, hr = { vdx: 0, thd: 0 };
  K.loop(dt => { if (!hk.el.offsetParent) return;
    K.sub(dt, 0.002, h => { ht += h; if (ht > 4) { ht = 0; xt = -xt; } hr = cascStep(hq, h, xt, 0.8, 1); });
    const fT = hq.T / hq.Tmax, dm = K.clamp(hq.M / hq.L / hq.Tmax, -0.3, 0.3);
    hk.viewer.set({ pitch: -deg(hq.th), roll: 0, yaw: 0, thrust: [fT - dm, fT + dm, fT - dm, fT + dm].map(v => K.clamp(v * 1.2, 0.05, 1)),
      hudTxt: `误差 ${(xt - hq.x).toFixed(2)} m → 想要 ${hr.vdx.toFixed(2)} m/s → 倾角 ${deg(hr.thd).toFixed(0)}°` });
  });
}

/* ---------- page 1: predict, then the single-PD plot with three gain sets ---------- */
K.predict(el.querySelector('#p8a'), { q: '把“位置误差”直接喂给一个 PD，输出机身力矩。增益调好了，能稳稳飞到 2 m 吗？',
  options: ['能，调好就行', '只要加上积分 I 就能', '不能：怎么调都会越摆越大', '能，只是会慢一点'], answer: 2,
  hint: '力矩要积分四次才变成位置，中间的倾角、角速度这个 PD 都看不见。',
  reveal: box => {
    box.innerHTML = `<div class="figrow"><div id="sgFig"></div></div><div class="controls" id="sgCtl"></div>`;
    const fb = box.querySelector('#sgFig'), show = k => { fb.innerHTML = K.fig(figSingle(+k), '这一组 k<sub>p</sub> = ' + GS[+k][0] + '，k<sub>d</sub> = ' + GS[+k][1] + '。三组都会翻过去（红点）；青色是下一页要讲的级联，平稳到达 2 m。'); if (K.glow) K.glow(fb.querySelector('svg')); };
    K.seg(box.querySelector('#sgCtl'), { label: '一个 PD 的增益', options: GS.map((x, i) => [i, x[2]]), value: 1, on: show });
    show(1);
  } });

/* ---------- page 2: the cascade stage ---------- */
stageTop(el.querySelector('#st8'), { title: '信号走一圈', svg: figCasc, steps: [
  { t: '<b>位置环</b>：差几米 → 想要的速度（m/s）。', on: ['.n-pos', '.a-in'], dot: ['.a-in line', '.a-v line'] },
  { t: '<b>速度环</b>：差多少 m/s → 想要的加速度（m/s²）。', on: ['.n-vel', '.a-v'], dot: ['.a-v line', '.a-a line'] },
  { t: '<b>换算</b>：加速度 → 机身该歪多少 + 总推力（第 3 章：先歪再走）。', on: ['.n-conv', '.a-a', '.a-q', '.a-T'], dot: ['.a-q line', '.a-T polyline'] },
  { t: '<b>姿态环</b>：差几度 → 想要的转速（rad/s）。', on: ['.n-att', '.a-q', '.a-w'], dot: ['.a-w line'] },
  { t: '<b>角速度环 + 混控</b>：转速差 → 力矩 → 四个电机。', on: ['.n-rate', '.n-mix', '.a-tau', '.a-mot'], dot: ['.a-tau line', '.a-mot line'] },
  { t: '<b>反馈</b>：每一环都拿自己那一层的测量值来比。', on: ['.n-est', '.a-fb'], dot: ['.a-fb line'] },
] });

/* ---------- page 3: predict + slider-driven triangle ---------- */
const triBox = el.querySelector('#tri');
const triFig = K.h(`<figure class="svgfig">${figTri(ASP)}<figcaption>拖动滑块改想要的加速度；红色虚线是 PX4 默认的 45° 上限。</figcaption></figure>`);
triBox.appendChild(triFig);
const linkTri = () => K.link(el.querySelector('#fTri'), { ta: '.tA', tg: '.tG', tt: '.tT' });
let triLink = linkTri();
const sAcc = K.slider(K.box(triBox, 'controls'), { id: 'c8-acc', label: '想要的水平加速度 a', min: -12, max: 12, step: 0.1, value: +ASP.toFixed(1), fmt: v => v.toFixed(1) + ' m/s²',
  on: v => { triFig.querySelector('svg').outerHTML = figTri(v); if (triLink && triLink.clear) triLink.clear(); triLink = linkTri(); } });
K.predict(el.querySelector('#p8b'), { q: '速度环说：想向前加速 5.7 m/s²（高度不变）。机身大约要前倾多少？',
  options: ['约 5.7°', '约 30°', '约 60°', '不用倾，加推力就行'], answer: 1, hint: '竖直要托住 9.81，水平要 5.7：推力方向是这两个的合成。',
  reveal: '<p>tanθ = 5.7 ÷ 9.81 → θ ≈ 30.2°，总推力 26.88 ÷ cos30.2° ≈ 31.1 N。下面拖滑块试别的值。</p>', onReveal: () => sAcc.set(+ASP.toFixed(1)) });

/* ---------- page 6: walkthrough ---------- */
K.steps(el.querySelector('#walk8'), { title: '目标在前方 2 m：一环一环往里算', steps: walkSteps });

/* ---------- page 7: predict, then the demo ---------- */
K.predict(el.querySelector('#p8c'), { q: '把姿态环调慢到只有速度环的一半快，飞机去 2 m 外会怎样？',
  options: ['只是慢一点到', '来回摆，越摆越大', '完全不受影响', '会停在半路'], answer: 1,
  hint: '速度环以为倾角“说到就到”；倾角追不上时，速度环会怎样加码？',
  reveal: box => { box.innerHTML = K.fig(figFS, '同一个模型离线算：橙色虚线是速度环想要的倾角，青色是实际倾角。'); if (K.glow) K.glow(box.querySelector('svg')); } });

const d = K.demo(el.querySelector('#d8'), '动手', '调内环和外环的快慢', '目标在 ±2 m 间自动切换（或点画面设目标）。把“内环”往左拉，看倍数掉到 1 以下时会怎样。');
const cA = K.canvas(d, 0.3, 190);
const tl = K.telemetry(d, [
  { key: 'ratio', label: '内环 ÷ 外环', unit: '倍', fmt: v => v.toFixed(1), warn: v => v >= 2.5 ? 'ok' : v >= 1 ? 'warn' : 'bad' },
  { key: 'err', label: '位置误差', unit: 'm', fmt: v => v.toFixed(2) },
  { key: 'thd', label: '想要的倾角', unit: '°', fmt: v => v.toFixed(0) },
  { key: 'th', label: '实际倾角', unit: '°', fmt: v => v.toFixed(0), warn: v => Math.abs(v) > 34 ? 'warn' : '' }]);
const cB = K.canvas(d, 0.2, 130);
if (K.glow) { K.glow(cA); K.glow(cB); }
const ctl = K.box(d, 'controls');
const sI = K.slider(ctl, { id: 'c8-si', label: '内环（姿态 + 角速度）快慢', min: 0.15, max: 2, step: 0.05, value: 1, fmt: v => '× ' + v.toFixed(2) });
const sO = K.slider(ctl, { id: 'c8-so', label: '外环（位置 + 速度）快慢', min: 0.3, max: 3, step: 0.1, value: 1, fmt: v => '× ' + v.toFixed(1) });
const am = K.seg(ctl, { label: '目标', options: [['1', '自动左右切换'], ['0', '我来点']], value: '1', on: v => { auto = v === '1'; } });
const q = new K.Quad({ x: -2, z: 2 }), hb = K.buf(10);
let tx = 2, tz = 2, t = 0, auto = true, at = 0, last = { thd: 0 };
const br = K.box(ctl, 'btnrow');
K.btn(br, '重来', () => { q.reset(-2, 2); tx = 2; tz = 2; t = 0; at = 0; hb.clear(); }, 'primary');
K.btn(br, '恢复默认', () => { sO.set(1); sI.set(1); });
K.btn(br, '内环 × 0.2', () => { sI.set(0.2); });
K.box(d, 'try', '<b>试一试</b>①默认（倍数 2.7，绿色）：倾角紧跟，平稳到达。②内环拉到 × 0.3（倍数 0.8，红色）：来回摆，越过目标很多。③再把外环也调慢到 × 0.3：倍数回到 2.7，又稳了，只是走得慢。看读数栏的“内环 ÷ 外环”：绿色 ≥ 2.5，黄色 1–2.5，红色 &lt; 1。');
cA.cv.addEventListener('pointerdown', ev => {
  const r = cA.cv.getBoundingClientRect(), v = K.view(cA.w, cA.h, -4.5, 4.5, -0.1, 3.8, 8);
  tx = K.clamp(v.ix(ev.clientX - r.left), -4, 4); tz = K.clamp(v.iz(ev.clientY - r.top), 0.5, 3.5); am.set('0');
});
K.loop(dt => {
  if (!cA.wrap.offsetParent) return;
  K.sub(dt, 0.002, h => {
    t += h; if (auto) { at += h; if (at > 5) { at = 0; tx = -tx; tz = 2; } }
    last = cascStep(q, h, tx, sO.v, sI.v, tz);
    if (Math.abs(q.th) > rad(120) || Math.abs(q.x) > 12) q.reset(-2, 2);
  });
  hb.push(t, deg(last.thd), deg(q.th));
  const c = K.col(), a = cA.fit(), v = K.view(a.w, a.h, -4.5, 4.5, -0.1, 3.8, 8), ctx = a.ctx;
  K.grid(ctx, v, c, 1);
  ctx.strokeStyle = c.warn; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(v.X(tx), v.Y(tz), 9, 0, 7); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(v.X(tx) - 13, v.Y(tz)); ctx.lineTo(v.X(tx) + 13, v.Y(tz)); ctx.moveTo(v.X(tx), v.Y(tz) - 13); ctx.lineTo(v.X(tx), v.Y(tz) + 13); ctx.stroke();
  const fT = q.T / q.Tmax, dm = q.M / q.L / q.Tmax;
  K.drawQuad(ctx, v.X(q.x), v.Y(q.z), q.th, v.s * 1.5, { thrust: [fT + dm, fT - dm] });
  K.text(ctx, '点击画面设目标', a.w - 10, 18, c.soft, '12px "Noto Sans SC", sans-serif', 'right');
  const b = cB.fit();
  K.plot(b.ctx, 0, 0, b.w, b.h, { title: '倾角', unit: '°', x: K.win(t, 10), y: [-40, 40], series: [{ buf: hb, i: 1, color: c.warn, dash: [6, 4], label: '速度环想要' }, { buf: hb, i: 2, color: c.acc, label: '实际' }], xfmt: x => x.toFixed(0) + 's' });
  tl.set({ ratio: (KA * sI.v) / (KV * sO.v), err: Math.hypot(tx - q.x, tz - q.z), thd: deg(last.thd), th: deg(q.th) });
});
K.box(d, 'assume', '<b>这个实验做了哪些简化：</b>侧视二维模型（第 4 章：2.74 kg，转动惯量 0.03 kg·m²，电机延迟 30 ms）；四环都只用 P（位置 1.2、速度 3、姿态 8、角速度 25，单位 1/s），没有积分和前馈；“快慢”把对应环的增益整体乘一个系数；“倍数”= 姿态环增益 ÷ 速度环增益，只是带宽之比的粗略量；想要的速度限 ±3 m/s，倾角限 ±35°；控制器读真实状态，没有噪声和计算延迟；不计空气阻力。离线核对（外环 × 1）：内环 × 1 / 0.6 / 0.4 / 0.3 / 0.2 时，越过目标 0.02 / 0.00 / 0.13 / 0.70 / 3.16 m。');

/* ---------- page 8: PX4 controllers, one diagram per step (the stage figure is an <img>, swapped in onStep) ---------- */
stageTop(el.querySelector('#st8px'), { title: 'PX4 的四个控制器', svg: pxFig, steps: [
  { t: '<b>总览</b>：位置 P → 速度 PID → 换算 → 姿态 P → 角速度 PID → 混控。' },
  { t: '<b>位置环 · P</b>：<span class="mono" style="overflow-wrap:anywhere">MPC_XY_P</span> 0.95，<span class="mono" style="overflow-wrap:anywhere">MPC_Z_P</span> 1.0；速度限 12 m/s。' },
  { t: '<b>速度环 · PID</b>：<span class="mono" style="overflow-wrap:anywhere">MPC_XY_VEL_P/I/D_ACC</span> 1.8 / 0.4 / 0.2。' },
  { t: '<b>姿态环 · P</b>：四元数误差 × 2P；<span class="mono" style="overflow-wrap:anywhere">MC_ROLL_P</span>、<span class="mono" style="overflow-wrap:anywhere">MC_PITCH_P</span> 4.0。' },
  { t: '<b>角速度环 · PID + 前馈</b>：<span class="mono" style="overflow-wrap:anywhere">MC_ROLLRATE_P/I/D</span> 0.15 / 0.2 / 0.003，<span class="mono" style="overflow-wrap:anywhere">_FF</span> 0。' },
], onStep: k => { const im = el.querySelector('#c8px'), cp = el.querySelector('#c8pxcap'); if (!im) return; im.src = IMG + PXI[k][0]; im.alt = PXI[k][1]; cp.textContent = PXI[k][1]; } });

/* ---------- page 9: relations ---------- */
K.tiles(el.querySelector('#rel8'), [
  { title: '第 3 章 · 欠驱动', text: '水平方向没有旋钮，只能先歪：这就是“换算”那一块。', href: '#c3', go: '回顾第 3 章' },
  { title: '第 6 章 · 环路频率', text: '约 100 / 200 / 800 次每秒，以及 CTBR 从哪一环接手。', href: '#c6', go: '回顾第 6 章' },
  { title: '第 7 章 · PID', text: '每一环就是一个小 PID；位置 + 速度两环 = PD。', href: '#c7', go: '回顾第 7 章' },
  { title: '第 9 章 · 稳定性与带宽', text: '“快”和“稳”怎么量；为什么内环至少要快约 3 倍。', href: '#c9', go: '下一章' },
  { title: '第 12 章 · 几何控制 SE(3)', text: '用旋转矩阵把“加速度 → 姿态 → 姿态误差”写成一个整体。', href: '#c12', go: '去第 12 章' },
  { title: '第 13 章 · 轨迹', text: '轨迹给出速度、加速度前馈，外环只修残差。', href: '#c13', go: '去第 13 章' },
  { title: '第 14、15 章 · 抗干扰', text: '速度环的积分之外，还有观测器、ESO（第 14 章）和 INDI、L1（第 15 章）。', href: '#c14', go: '去第 14 章' },
]);

/* ---------- page 10: tiles + quiz ---------- */
K.tiles(el.querySelector('#key8'), [
  { icon: 'stack-2', title: '欠驱动逼出级联', text: '力矩到位置隔着四次积分；一个 PID 怎么调都不稳。' },
  { icon: 'gauge', stat: { v: 3, unit: '倍以上' }, title: '内环要比外环快（经验 3–10 倍）', text: '外环把内环当成“说到就到”。' },
  { icon: 'route', title: '位置 P → 速度 PID → 姿态 P → 角速度 PID', text: 'PX4 的四环；中间用 tanθ = a / g 换算。' },
  { title: '每一环都是一个 PID', text: '位置 + 速度两个 P 环 = 一个 PD。', href: '#c7', go: '回顾第 7 章' },
]);
K.quiz(el.querySelector('#q8'), 'c8', [
  { q: '为什么不能用一个 PID 直接把位置误差变成机身力矩？',
    o: ['PID 算得太慢', '力矩要积分四次才到位置，一个 PID 看不到中间的倾角和角速度，怎么调都不稳', '因为 PX4 不允许', '因为位置测不准'], a: 1,
    e: 'PD 只看位置和速度，等位置变了，机身早已歪了很多、还在转，纠正总是晚，于是越摆越大（“一个 PID 飞不了”一页的图：三组增益都会翻）。级联把倾角、角速度也反馈回来。“PID 算得太慢”不对：PID 算一次只要几微秒，问题在结构。',
    h: '数一数从力矩到位置要经过几次积分。' },
  { q: '速度环要“向前加速 5.7 m/s²、高度不变”，机身大约要前倾多少？',
    o: ['5.7°', '约 30°', '约 60°', '45°'], a: 1, e: 'tanθ = 5.7 / 9.81，θ ≈ 30.2°；总推力 = mg / cosθ ≈ 31.1 N。5.7° 是把加速度的数值直接当成角度了；45° 是 PX4 的倾角上限，对应 9.81 m/s²。',
    h: '水平要 a、竖直要托住 g，推力方向是两者的合成。' },
  { q: '位置环增益 1.2、速度环增益 3（都只有 P），合起来相当于哪种控制器？',
    o: ['K<sub>p</sub> = 4.2 的纯 P', 'K<sub>p</sub> = 3.6、K<sub>d</sub> = 3 的 PD', 'K<sub>i</sub> = 3.6 的积分控制', '和 PID 无关'], a: 1,
    e: 'a<sub>sp</sub> = 3 × (1.2 e − v) = 3.6 e − 3 v。两个增益是相乘不是相加，所以不是 4.2；而且有一项乘的是速度 v，那就是 D。拆开的好处是中间的速度可以限幅，也能从中间接入。' },
  { q: '姿态环比速度环还慢时，最可能出现什么？',
    o: ['到得慢一点，但很平稳', '来回摆，越摆越大', '高度掉下来', '没有影响'], a: 1,
    e: '速度环以为倾角马上到位，追不上时它继续加码，等倾角终于到了又已经过头，于是反向；这就是为什么内环要快几倍（经验上 3–10 倍）。“只是慢一点但平稳”是直觉，但“动手”一页的实验显示：内环 × 0.2（倍数约 0.5）时越摆越大。',
    h: '外环在设计时假设了内环“说到就到”。' },
  { q: 'PX4 的姿态环用的是什么控制器？',
    o: ['PID，输入是欧拉角误差', 'P，误差用四元数计算', 'PID + 前馈，输出力矩', 'MPC'], a: 1,
    e: 'mc_att_control 由误差四元数的矢量部分乘 2P（MC_ROLL_P / MC_PITCH_P 出厂 4.0）得到想要的角速度；PID + 前馈是角速度环。“欧拉角误差”不对：PX4 用四元数算误差，避免大角度时出问题。' },
  { q: '参数 MC_PITCHRATE_P 属于哪一环？',
    o: ['位置环', '速度环', '姿态环', '角速度环'], a: 3,
    e: 'MC_*RATE_* 是角速度环（PID + 前馈，出厂 P 0.15）；MC_PITCH_P 是姿态环；MPC_* 是位置、速度环。MC_PITCH_P（没有 RATE）才是姿态环，两个名字很像，看有没有 RATE。',
    h: '名字里的 RATE 指什么？' },
]);
} });
